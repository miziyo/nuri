# 영구 변형 (소성)이 생기는 부품들의 접촉. 하중을 여러 단계로 나누고, 단계마다 소성의 접선 강성으로 편 접촉 문제를 되풀이해 푼다.

# 부품들의 번호와, 소성이 바꾸지 않는 강성. `fixed_stiffness`는 탄성 부품과 약한 스프링의 몫이고, 접촉이 잇는 자리도 값 0으로 들어 있다.
struct PlasticAssembly
    parts::Vector{SolidPart}
    pairs::Vector{ContactPair}
    bolts::Vector{BoltSection}
    numberings::Vector{PartNumbering}
    maps::Vector{Union{Nothing, SparseMatrixCSC{Float64, Int}}}
    springs::Vector{SparseMatrixCSC{Float64, Int}}
    fixed_stiffness::SparseMatrixCSC{Float64, Int}
    # 탄성 부품의 하중 (배율 1)
    elastic_force::Vector{Float64}
    bolt_couplings::Matrix{Float64}
    bolt_stiffness::Matrix{Float64}
    contacts::Vector{Vector{ContactRows}}
    rows::Vector{ContactRows}
    # 조각마다 처음의 틈 (`rows`의 `gaps_m`은 끼우는 동안과 미끄러질 때 바뀐다)
    first_gaps_m::Vector{Vector{Float64}}
end

is_plastic(part::SolidPart) = part.problem.yield_curve !== nothing

function PlasticAssembly(parts::Vector{SolidPart}, pairs::Vector{ContactPair}, bolts::Vector{BoltSection})
    numberings = part_numberings(parts)
    contacts = Vector{ContactRows}[contact_rows(pair, numberings, bolts) for pair in pairs]
    rows = reduce(vcat, contacts; init=ContactRows[])
    maps = [free_dof_map(part.problem) for part in parts]
    springs = [weak_springs(part) for part in parts]
    fixed_stiffness = coupled_matrix(numberings, rows, springs)
    elastic_force = zeros(size(fixed_stiffness, 1))
    blocks = map(zip(parts, maps, springs)) do (part, free_map, spring)
        return is_plastic(part) ? spzeros(size(spring)...) : assemble_reduced(part.problem, zeros(dof_count(part.problem)), false, free_map)[1]
    end
    add_sparse_entries!(fixed_stiffness, blockdiag(blocks...))
    for (part, free_map, numbering) in zip(parts, maps, numberings)
        if !is_plastic(part)
            elastic_force[dof_range(numbering)] = free_part(free_map, linear_load(part.problem))
        end
    end
    return PlasticAssembly(parts, pairs, bolts, numberings, maps, springs, fixed_stiffness, elastic_force, bolt_terms(parts, numberings, maps, bolts)...,
                           contacts, rows, [copy(one.gaps_m) for one in rows])
end

full_displacement(assembly::PlasticAssembly, state, number) =
    assembly.maps[number] === nothing ? state[dof_range(assembly.numberings[number])] : assembly.maps[number] * state[dof_range(assembly.numberings[number])]

# 하중의 자리: `seating`은 볼트의 조임과 억지로 끼운 겹침의 배율 (0에서 1까지), `factor`는 하중의 배율이다.
struct LoadStage
    seating::Float64
    factor::Float64
end

# 겹쳐 놓인 자리의 틈을 `seating`배로 줄인다. 벌어진 틈과 마찰의 접선 방향은 그대로 둔다.
function seat_overlaps!(assembly::PlasticAssembly, seating::Real)
    for (rows, first_m) in zip(assembly.rows, assembly.first_gaps_m)
        is_normal(row) = (row - 1) % rows_per_point(rows.kind) == 0
        for row in eachindex(first_m)
            if is_normal(row) && first_m[row] < 0
                rows.gaps_m[row] = seating * first_m[row]
            end
        end
    end
end

has_overlap(assembly::PlasticAssembly) = any(gaps -> any(<(0), gaps), assembly.first_gaps_m)

# 지금 변위에서 편 문제: (선형 항, 하중, 새 이력, 부품이 내는 힘의 크기). 선형 항으로 푼 답의 잔차가 0이면 평형이다.
function linearized_contact(assembly::PlasticAssembly, state, histories, stage::LoadStage)
    stiffness = copy(assembly.fixed_stiffness)
    force = stage.factor .* assembly.elastic_force
    new_histories = copy(histories)
    size_n = norm(force)
    blocks = map(eachindex(assembly.parts)) do number
        problem, range = assembly.parts[number].problem, dof_range(assembly.numberings[number])
        if !is_plastic(assembly.parts[number])
            return spzeros(length(range), length(range))
        end
        u = full_displacement(assembly, state, number)
        old, new = histories[number], similar(histories[number])
        reduced, internal = assemble_reduced(problem, u, false, assembly.maps[number]; load_factor=stage.factor) do position, element_displacement
            element_force, tangent, new[position] = plastic_element(problem, position, element_displacement, false, stage.factor, old[position])
            return element_force, tangent
        end
        new_histories[number] = new
        residual = internal .+ (1 - stage.factor) .* problem.penalty_force .- stage.factor .* problem.external_force
        force[range] = symmetric_product(reduced, state[range]) .- free_part(assembly.maps[number], residual)
        material_force = internal .- (problem.penalty_stiffness * u .- problem.penalty_force)
        size_n += norm(free_part(assembly.maps[number], material_force)) + norm(stage.factor .* problem.external_force)
        return reduced
    end
    add_sparse_entries!(stiffness, blockdiag(blocks...))
    system = ContactSystem(stiffness, assembly.bolt_couplings, assembly.bolt_stiffness, assembly.rows)
    bolt_loads = [stage.seating * section.force_n for section in assembly.bolts]
    return system, [force; bolt_loads], new_histories, size_n + norm(bolt_loads)
end

const LOOSEST_FRICTION_TOLERANCE = 1e-2

# 이만큼 이어서 되풀이해도 잔차가 가장 작던 값 아래로 내려가지 않으면 그 단계는 모이지 않는 것으로 본다. 단계를 줄이는 것이 빠르다.
const MAX_WORSE_ITERATIONS = 2

# 한 단계의 풀이에 쓰는 한도.
struct PlasticContactOptions
    max_iterations::Int
    residual_tolerance::Float64
    contact_iterations::Int
    friction_updates::Int
    tolerance::Float64
    friction_tolerance::Float64
end

# 하중의 자리 `stage`의 평형을 `guess`에서 시작해 찾는다. 수렴하지 않으면 `nothing`이다. 잔차는 지금까지 가장 컸던 힘 `largest_force_n`에 견준다.
# 반복마다 소성만 접선으로 펴고, 어느 점이 미는지와 미끄러지는지는 그 안에서 끝까지 정한다 (`solve_load_step!`).
function plastic_contact_step(assembly::PlasticAssembly, tangent_solver::TangentSolver, guess, histories, limits_n, stage::LoadStage, bolts_are_free::Bool,
                              largest_force_n::Real, options::PlasticContactOptions)
    state = copy(guess)
    seat_overlaps!(assembly, stage.seating)
    contact_iterations = 0
    smallest_error, smallest_at = Inf, 0
    # 소성을 편 자리가 아직 틀렸으면 마찰의 한도도 그만큼만 정확하게 푼다. 마지막에는 늘 끝까지 푼다.
    friction_tolerance = LOOSEST_FRICTION_TOLERANCE
    for iteration in 0:options.max_iterations
        system, force, new_histories, size_n = with_blas_threads(1) do
            linearized_contact(assembly, state, histories, stage)
        end
        residual = energy_descent(system, force, limits_n, state)
        if !bolts_are_free
            residual[(size(system.base, 1) + 1):end] .= 0.0
        end
        largest_force_n = max(largest_force_n, size_n)
        # 첫 단계를 시작할 때는 아직 어느 부품도 힘을 내지 않는다. 그래서 되풀이한 뒤에만 견준다.
        error = norm(residual) / max(largest_force_n, floatmin())
        is_close = iteration > 0 && error <= options.residual_tolerance
        if is_close && friction_tolerance <= options.friction_tolerance
            if has_collapsed(new_histories)
                return nothing
            end
            return (state=state, histories=new_histories, limits_n=limits_n, iterations=contact_iterations, system=system,
                    largest_force_n=largest_force_n)
        elseif iteration > 0 && (!isfinite(error) || iteration == options.max_iterations || iteration - smallest_at > MAX_WORSE_ITERATIONS)
            return nothing
        end
        if iteration > 0
            if error < smallest_error
                smallest_error, smallest_at = error, iteration
            end
            friction_tolerance = is_close ? options.friction_tolerance : clamp(0.1 * error, options.friction_tolerance, friction_tolerance)
        end
        try
            limits_n, count = with_blas_threads(Threads.nthreads()) do
                solve_load_step!(state, system, force, bolts_are_free, limits_n, tangent_solver, options.contact_iterations, options.friction_updates,
                                 options.tolerance, friction_tolerance)
            end
            contact_iterations += count
        catch failure
            # 버티지 못하면 접선 강성이 특이해지거나 접촉의 반복이 모이지 않는다. 하중을 더 잘게 나눠 본다.
            if failure isa Union{ArgumentError, ErrorException}
                tangent_solver.last_factored = nothing
                return nothing
            end
            rethrow()
        end
    end
end

# 부품이 버티지 못하면 약한 스프링이 하중을 받을 때까지 끝없이 늘어난다. 작은 변형의 식으로는 뜻이 없는 소성 변형률이면 무너진 것으로 본다.
const COLLAPSED_PLASTIC_STRAIN = 1.0
has_collapsed(histories) = any(histories) do parts
    return parts !== nothing && any(states -> any(state -> state.accumulated > COLLAPSED_PLASTIC_STRAIN, states), parts)
end

has_new_flow(old, new) = any(zip(old, new)) do (before, after)
    return before !== nothing && any(any(b.accumulated > a.accumulated for (a, b) in zip(first, second)) for (first, second) in zip(before, after))
end

"""
    solve_plastic_contact(parts, pairs; bolts=BoltSection[], load_factors=[1.0], first_step=0.1, step_tolerance=0.1, max_cuts=8,
                          max_iterations=20, residual_tolerance=1e-5, solver=MultifrontalLDLT()) -> ContactHistory

`yield_curve`가 있는 부품은 소성으로, 나머지는 탄성으로 두고 작은 변형의 접촉 평형을 푼다. 접촉, 마찰, 볼트의 식은 `solve_contact_history`와 같다.

1. 끼우기: 볼트를 조이거나 억지로 끼운 겹침이 있으면, 하중 없이 조이는 힘과 겹침을 0에서 끝까지 늘린다.
2. 하중: 배율을 `load_factors`의 값까지 차례로 바꾼다. 예: `[1.0, 0.0]`은 하중을 준 뒤 없앤다.

각각을 `first_step`의 단계로 나눠 시작한다. 소성 변형이 늘어난 단계에서는 `solve_plastic`처럼 빠르기가 바뀐 만큼으로 단계의 오차를 재서 크기를 고친다.
볼트가 다 항복할 때까지 조이면 `step_tolerance` 0.1은 0.005보다 조인 길이가 0.3% 안으로 다르고 시간은 절반보다 짧다.
단계마다 소성을 접선으로 편 접촉 문제를 끝까지 풀고, 고친 변위에서 소성을 다시 편다. 부품이 내는 힘의 합에 견준 잔차가 `residual_tolerance` 안이면 멈춘다.
`max_cuts`번을 이어서 줄이거나 전체의 0.05%보다 작은 단계로도 풀리지 않으면 부품이 버티지 못하는 것이고, `ArgumentError`다.
"""
function solve_plastic_contact(parts::Vector{SolidPart}, pairs::Vector{ContactPair}; bolts::Vector{BoltSection}=BoltSection[],
                               load_factors::AbstractVector{<:Real}=[1.0], first_step::Real=0.1, step_tolerance::Real=0.1, max_cuts::Integer=8,
                               max_iterations::Integer=20, residual_tolerance::Real=1e-5, solver::AbstractLinearSolver=MultifrontalLDLT())
    if isempty(load_factors) || !all(isfinite, load_factors)
        throw(ArgumentError("load_factors needs at least one finite number, got $(load_factors)"))
    elseif first_step <= 0 || first_step > 1
        throw(ArgumentError("first_step must be in (0, 1], got $(first_step)"))
    end
    assembly = PlasticAssembly(parts, pairs, bolts)
    options = PlasticContactOptions(max_iterations, residual_tolerance, 60, 100, 1e-9, 1e-5)
    tangent_solver = TangentSolver(solver, elimination_plan(solver, assembly.fixed_stiffness), nothing)
    state = zeros(size(assembly.fixed_stiffness, 1) + length(bolts))
    histories = Any[is_plastic(part) ? [fill(PlasticState(), length(rule.weights_m3)) for rule in part.problem.rules] : nothing for part in parts]
    limits_n = [[gap_m <= 0 ? Inf : 0.0 for gap_m in rows.gaps_m[1:rows_per_point(rows.kind):end]] for rows in assembly.rows]
    reached, displacements = Float64[], [Vector{Float64}[] for _ in parts]
    steps, bolt_forces_n = ContactSolution[], Vector{Float64}[]
    bolt_loads_n = [pulled_side_load(parts[section.part].problem, section) for section in bolts]
    # (끝 자리, 결과로 남길지, 조이는 중인지)
    needs_seating = !isempty(bolts) || has_overlap(assembly)
    goals = [(LoadStage(1.0, Float64(factor)), true, false) for factor in load_factors]
    if needs_seating
        pushfirst!(goals, (LoadStage(1.0, 0.0), !isempty(bolts), !isempty(bolts)))
    end
    now = LoadStage(needs_seating ? 0.0 : 1.0, 0.0)
    # 하중을 없애면 힘이 0에 가까워진다. 그래서 잔차는 지금까지 가장 컸던 힘에 견준다.
    largest_force_n = 0.0
    for (goal, is_reported, is_tightening) in goals
        start, progress, step, cuts = now, 0.0, Float64(first_step), 0
        rate, last_step, largest_growth = nothing, 0.0, 2.0
        # 하중의 크기가 그대로면 (배율 0에서 0으로) 한 번에 푼다.
        if goal == start
            step = 1.0
        end
        iterations, solved = 0, nothing
        starting_gaps_m = [copy(rows.gaps_m) for rows in assembly.rows]
        while progress < 1
            next = progress + step >= 1 - 1e-9 ? 1.0 : progress + step
            taken = next - progress
            stage = LoadStage(start.seating + next * (goal.seating - start.seating), start.factor + next * (goal.factor - start.factor))
            guess = rate === nothing ? state : state .+ taken .* rate
            # 마찰의 한도도 어림한 자리의 압력에서 시작한다.
            guessed_limits_n = rate === nothing ? limits_n : [friction_limits(rows, gaps_at(rows, guess)) for rows in assembly.rows]
            solved = plastic_contact_step(assembly, tangent_solver, guess, histories, guessed_limits_n, stage, is_tightening, largest_force_n, options)
            if solved === nothing
                cuts += 1
                if cuts > max_cuts || taken < SMALLEST_LOAD_STEP / 2
                    reached_text = now.seating < 1 ? "$(round(now.seating; sigdigits=4)) of the $(is_tightening ? "bolt force" : "press fit")" :
                                   "$(round(now.factor; sigdigits=4)) of the load"
                    throw(ArgumentError("no equilibrium found beyond $(reached_text); the parts probably cannot carry more (plastic collapse)"))
                end
                step, rate = taken / 2, nothing
                continue
            end
            cuts = 0
            iterations += solved.iterations
            new_rate = (solved.state .- state) ./ taken
            # 탄성만 있는 단계는 크기와 무관하게 정확하다.
            is_flowing = has_new_flow(histories, solved.histories)
            error = rate === nothing || !is_flowing ? 0.0 : taken^2 / (taken + last_step) * largest_size(new_rate .- rate) / max(largest_size(solved.state), eps())
            growth = clamp(0.8 * sqrt(step_tolerance / max(error, eps())), 0.2, 2.0)
            if error > 1.5 * step_tolerance && taken > 1.01 * SMALLEST_LOAD_STEP
                step, largest_growth = max(growth * taken, SMALLEST_LOAD_STEP), 1.0
                continue
            end
            state, histories, limits_n, largest_force_n = solved.state, solved.histories, solved.limits_n, solved.largest_force_n
            rate, last_step, progress, now = new_rate, taken, next, stage
            # 버린 단계의 바로 다음에는 키우지 않는다. 키우면 대개 다시 버린다.
            step, largest_growth = max(min(growth, largest_growth) * taken, SMALLEST_LOAD_STEP), 2.0
            push!(reached, stage.factor)
            for number in eachindex(parts)
                push!(displacements[number], full_displacement(assembly, state, number))
            end
            carry_friction!(assembly.rows, state, limits_n)
        end
        if is_reported
            push!(steps, plastic_contact_solution(assembly, state, goal.factor, iterations, reached, displacements, starting_gaps_m))
            push!(bolt_forces_n, bolt_forces(solved.system, state, limits_n) .+ goal.factor .* bolt_loads_n)
        end
    end
    factors = isempty(bolts) ? Float64.(load_factors) : [0.0; load_factors]
    return ContactHistory(steps, factors, bolts, state[(end - length(bolts) + 1):end], bolt_forces_n)
end

# `contact_solution`에 소성 부품의 이력과, 하중 단계 전체에서 미끄러진 길이를 더한 해. 작은 단계마다 마찰을 이어 갔으므로 (`carry_friction!`)
# 마지막 상태만 보면 미끄러진 길이가 0이다. 이어 가면서 옮긴 스프링의 처음 자리가 미끄러진 만큼이다.
function plastic_contact_solution(assembly::PlasticAssembly, state, factor, iterations, reached, displacements, starting_gaps_m)
    found = contact_solution(assembly.parts, assembly.pairs, assembly.numberings, assembly.maps, assembly.contacts, assembly.springs, assembly.bolts, factor, state, iterations)
    solutions = map(enumerate(found.solutions)) do (number, solution)
        problem = solution.problem
        if problem.yield_curve === nothing
            return solution
        end
        mean_stresses = reduce(hcat, [mean_stress_terms(problem, position, element_displacement_matrix(solution.u, dofs), false, factor)[1]
                                      for (position, dofs) in enumerate(problem.element_dofs)])
        history = PlasticHistory(copy(reached), copy(displacements[number]), mean_stresses)
        return SolidSolution(problem, solution.u, false, length(reached), iterations, solution.tightenings, history)
    end
    offset = 0
    summaries = map(zip(found.contacts, assembly.contacts)) do (summary, all_rows)
        starting = starting_gaps_m[(offset + 1):(offset + length(all_rows))]
        offset += length(all_rows)
        return summary.pair.kind == :friction ? with_slip(summary, all_rows, starting) : summary
    end
    return ContactSolution(found.parts, solutions, summaries, found.spring_force_ratio, found.iterations)
end

function with_slip(summary::ContactSummary, all_rows, starting_gaps_m)
    slipping_area_m2, max_slip_m = 0.0, 0.0
    for (patch, rows, starting, pressures) in zip(summary.pair.patches, all_rows, starting_gaps_m, summary.pressures_pa), point in eachindex(patch.points)
        tangents = (3 * point - 1):(3 * point)
        slip_m = norm(starting[tangents] .- rows.gaps_m[tangents])
        # 붙어 있는 점도 반올림 오차만큼은 옮겨진다.
        if pressures[point] > 0 && slip_m > 1e-9 * summary.max_penetration_m
            slipping_area_m2 += patch.weights_m2[point]
            max_slip_m = max(max_slip_m, slip_m)
        end
    end
    return ContactSummary(summary.pair, summary.pressures_pa, summary.force_n, summary.area_m2, summary.max_pressure_pa, summary.max_tension_pa,
                          summary.max_penetration_m, summary.shear_pa, slipping_area_m2, max_slip_m)
end
