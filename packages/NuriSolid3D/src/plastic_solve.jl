# 소성 해석의 평형 풀이: 하중을 여러 단계로 나누고 단계마다 뉴턴 방법으로 푼다. 단계가 끝날 때마다 소성 이력을 확정한다.

"""
    PlasticHistory

확정된 단계마다의 하중 배율과 절점 변위, 마지막 단계에서 요소마다의 평균 응력 (`mean_stress_terms`의 1차식 계수, 4 × 요소). 재료 점의 소성 이력은 이 변위를 차례로 따라가면 다시 나온다.
그래서 적분점이 아닌 자리 (표면, 절점)의 응력도 적분점의 값을 늘이지 않고 구한다 (`replayed_state`).
"""
struct PlasticHistory
    load_factors::Vector{Float64}
    displacements::Vector{Vector{Float64}}
    mean_stresses::Matrix{Float64}
end

"""
    replayed_state(problem, history, gradients, nonlinear, x) -> (stress_pa, PlasticState)

단계마다의 변위 기울기 `gradients`를 차례로 따라간 뒤의 진응력 (3×3, Pa)과 이력. `x`는 온도를 재는 자리다.
평균 응력은 그 자리의 부피 변화로 잰 값이다. 요소의 1차식으로 바꾸는 일은 `stress_reader`가 한다. von Mises 응력은 평균 응력과 무관하다.
"""
function replayed_state(problem::SolidProblem, history::PlasticHistory, gradients, nonlinear::Bool, x)
    material = problem.material
    thermal_strain = thermal_strain_at(problem, x)
    state = PlasticState()
    piola = zeros(3, 3)
    for (factor, gradient) in zip(history.load_factors, gradients)
        piola, _, state = plastic_stress(material, problem.yield_curve, gradient, nonlinear, factor * thermal_strain, state)
    end
    if !nonlinear
        return piola, state
    end
    deformation_grad = IDENTITY3 + gradients[end]
    return deformation_grad * piola * transpose(deformation_grad) / det(deformation_grad), state
end

# 점 x의 열 변형률 α ΔT
thermal_strain_at(problem::SolidProblem, x)::Float64 =
    problem.temperature_rise === nothing ? 0.0 : problem.material.thermal_expansion_1_K * problem.temperature_rise(x)

# 적분점의 열 변형률. 열 압력은 p_T = 3K α ΔT다 (`thermal_pressure`).
thermal_strain_at(problem::SolidProblem, position::Integer, point::Integer, load_factor::Real) =
    problem.thermal_pressures === nothing ? 0.0 : load_factor * problem.thermal_pressures[position][point] / (3 * bulk_modulus(problem.material))

# 요소 안의 1차식 기저 (1, ξ, η, ζ)
linear_basis(reference) = (1.0, reference[1], reference[2], reference[3])

# 질량 행렬의 고윳값이 가장 큰 것의 이 비율보다 작은 방향은 쓰지 않는다. 재료가 얇은 조각으로만 든 요소에서 그렇다.
const FLAT_DIRECTION = 1e-3

"""
    mean_stress_terms(problem, position, element_displacement, nonlinear, load_factor) -> (coefficients, slopes, inverse_mass)

평균 응력을 요소마다의 1차식으로 나타낸다 (Q2/P1). 소성 변형은 부피를 바꾸지 않으므로, 적분점마다 따로 두면 요소가 뻣뻣해지고 평균 응력이 요소마다 튄다.

    p(x) = K Σ_m c_m φ_m(x),   c = M⁻¹ ∫ φ (θ − 3α ΔT) dV,   M = ∫ φ φᵀ dV,   φ = (1, ξ, η, ζ)

θ는 부피 변형률이다 (작은 변형: tr ε, 큰 변형: ln det F). `coefficients`는 K c, `slopes`는 ∫ φ_m ∂θ/∂u dV (4×81)다.
접선에는 K `slopes`ᵀ M⁻¹ `slopes`가 더해진다.
"""
function mean_stress_terms(problem::SolidProblem, position::Integer, element_displacement::AbstractMatrix, nonlinear::Bool, load_factor::Real)
    rule = problem.rules[position]
    mass, moments, slopes = zeros(4, 4), zeros(4), zeros(4, 3 * Q2_NODE_COUNT)
    slope_matrix = zeros(3, Q2_NODE_COUNT)
    volume_slope = vec(slope_matrix)
    for point in eachindex(rule.weights_m3)
        if !rule.is_physical[point]
            continue
        end
        gradients = rule.shape_gradients[point]
        displacement_grad = displacement_gradient(element_displacement, gradients)
        # ∂θ/∂u_ai = Σ_j ∂N_a/∂X_j (F⁻¹)_ji
        if nonlinear
            volume_ratio, inverse = determinant_and_inverse(add_identity(tensor3(displacement_grad), 1.0))
            volume_strain = volume_ratio > 0 ? log(volume_ratio) : NaN
            for a in 1:Q2_NODE_COUNT, i in 1:3
                slope_matrix[i, a] = gradients[a, 1] * inverse[1][i] + gradients[a, 2] * inverse[2][i] + gradients[a, 3] * inverse[3][i]
            end
        else
            volume_strain = tr(displacement_grad)
            transpose!(slope_matrix, gradients)
        end
        basis = linear_basis(rule.reference_points[point])
        weight = rule.weights_m3[point]
        elastic = volume_strain - 3 * thermal_strain_at(problem, position, point, load_factor)
        for m in 1:4
            moments[m] += weight * basis[m] * elastic
            for n in 1:4
                mass[m, n] += weight * basis[m] * basis[n]
            end
        end
        for dof in eachindex(volume_slope)
            weighted = weight * volume_slope[dof]
            @inbounds for m in 1:4
                slopes[m, dof] += basis[m] * weighted
            end
        end
    end
    values, vectors = eigen(Symmetric(mass))
    inverse_values = [value > FLAT_DIRECTION * values[end] ? 1 / value : 0.0 for value in values]
    inverse_mass = vectors * Diagonal(inverse_values) * transpose(vectors)
    return bulk_modulus(problem.material) .* (inverse_mass * moments), slopes, inverse_mass
end

# 요소의 내력과 접선, 새 이력. 빈 자리의 점 (`is_physical`이 거짓)은 탄성이다.
function plastic_element(problem::SolidProblem, position::Integer, element_displacement::AbstractMatrix, nonlinear::Bool, load_factor::Real,
                         states::Vector{PlasticState})
    rule = problem.rules[position]
    material = problem.material
    elasticity = voigt_elasticity(material)
    coefficients, slopes, inverse_mass = mean_stress_terms(problem, position, element_displacement, nonlinear, load_factor)
    new_states = copy(states)
    force, tangent = element_force_and_tangent(rule, element_displacement, nonlinear) do point, gradient
        thermal_strain = thermal_strain_at(problem, position, point, load_factor)
        if !rule.is_physical[point]
            return second_piola_stress(material, strain_measure(gradient, nonlinear), 3 * bulk_modulus(material) * thermal_strain), elasticity
        end
        mean_stress_pa = sum(coefficients .* linear_basis(rule.reference_points[point]))
        stress, stiffness, new_states[point] = plastic_stress(material, problem.yield_curve, gradient, nonlinear, thermal_strain, states[point], mean_stress_pa)
        return stress, stiffness
    end
    mul!(tangent, transpose(slopes), inverse_mass * slopes, bulk_modulus(material), 1.0)
    return force, tangent, new_states
end

"""
    solve_plastic(problem; nonlinear=true, load_factors=[1.0], first_step=0.1, solver=MultifrontalLDLT(), max_iterations=15,
                  residual_tolerance=1e-5, step_tolerance=0.02, max_cuts=8) -> SolidSolution

소성 재료 (`problem.yield_curve`)의 평형 f_int(u, 이력) − λ f = 0을 푼다. f는 외력, 온도 변화, 정해진 변위를 모두 뜻한다.
λ를 0에서 `load_factors`의 값까지 차례로 바꾼다. 예: `[1.0, 0.0]`은 하중을 준 뒤 없앤다 (남은 변형과 응력을 본다).

단계의 크기는 `first_step`에서 시작한다. 한 단계의 오차를 재서 `step_tolerance`를 넘으면 그 단계를 더 작게 다시 풀고, 작으면 다음 단계를 최대 2배로 늘린다.
이력을 한 단계의 끝에서만 맞추므로 (후진 오일러) 큰 단계에서는 소성 변형의 방향이 틀린다. 앞 단계의 빠르기 v₀ = Δu₀/Δλ₀와 이 단계의 빠르기 v = Δu/Δλ에서

    e = Δλ² |v − v₀| / (Δλ + Δλ₀) / max|u|      (½ Δλ² u″의 근사)

수렴하지 않으면 절반으로 줄인다.
`max_cuts`번을 이어서 줄여도 수렴하지 않으면 `ArgumentError`다. 하중이 물체가 버틸 수 있는 한계를 넘으면 이렇게 된다.
수렴: |r| ≤ `residual_tolerance` × (외력, 온도의 힘, 정해진 변위의 힘의 크기).
"""
function solve_plastic(problem::SolidProblem; nonlinear::Bool=true, load_factors=[1.0], first_step::Real=0.1,
                       solver::AbstractLinearSolver=MultifrontalLDLT(), max_iterations::Integer=15, residual_tolerance::Real=1e-5,
                       step_tolerance::Real=0.02, max_cuts::Integer=8)
    if problem.yield_curve === nothing
        throw(ArgumentError("solve_plastic needs a problem with a yield curve"))
    elseif isempty(load_factors) || !all(isfinite, load_factors)
        throw(ArgumentError("load_factors needs finite values, got $(load_factors)"))
    elseif first_step <= 0 || first_step > 1
        throw(ArgumentError("first_step must be in (0, 1], got $(first_step)"))
    end
    free_map = free_dof_map(problem)
    force_size = norm(free_residual(problem, problem.external_force)) + norm(free_residual(problem, problem.thermal_force)) + norm(free_residual(problem, problem.penalty_force))
    tolerance = residual_tolerance * max(force_size * maximum(abs, load_factors), eps())
    states = [fill(PlasticState(), length(rule.weights_m3)) for rule in problem.rules]
    u = zeros(dof_count(problem))
    reached, displacements = Float64[], Vector{Float64}[]
    factor, step, total_iterations = 0.0, Float64(first_step), 0
    pattern = StiffnessPattern(nothing, nothing)
    for goal in Float64.(load_factors)
        cuts = 0
        # 하중의 방향이 바뀌면 빠르기도 바뀌므로 앞 단계와 견주지 않는다.
        rate, last_step = nothing, 0.0
        step = Float64(first_step)
        while factor != goal
            target = abs(goal - factor) <= 1.0001 * step ? goal : factor + copysign(step, goal - factor)
            solved = plastic_step(problem, solver, free_map, u, rate === nothing ? u : u + (target - factor) * rate, states, target, nonlinear, tolerance, max_iterations, pattern)
            total_iterations += solved.iterations
            if !solved.converged
                cuts += 1
                if cuts > max_cuts
                    throw(ArgumentError("no equilibrium found beyond $(round(factor; sigdigits=4)) of the load; the part probably cannot carry more (plastic collapse)"))
                end
                step = min(step, abs(target - factor)) / 2
                continue
            end
            cuts = 0
            taken = abs(target - factor)
            new_rate = (solved.u - u) ./ (target - factor)
            error = rate === nothing ? 0.0 : taken^2 / (taken + last_step) * largest_size(new_rate - rate) / max(largest_size(solved.u), eps())
            growth = clamp(0.8 * sqrt(step_tolerance / max(error, eps())), 0.2, 2.0)
            if error > 1.5 * step_tolerance && taken > 1.01 * SMALLEST_LOAD_STEP
                step = max(growth * taken, SMALLEST_LOAD_STEP)
                continue
            end
            rate, last_step = new_rate, taken
            u, states, factor = solved.u, solved.states, target
            push!(reached, factor)
            push!(displacements, u)
            step = max(growth * taken, SMALLEST_LOAD_STEP)
        end
    end
    mean_stresses = reduce(hcat, [mean_stress_terms(problem, position, element_displacement_matrix(u, dofs), nonlinear, factor)[1]
                                  for (position, dofs) in enumerate(problem.element_dofs)])
    return SolidSolution(problem, u, nonlinear, length(reached), total_iterations, BoltTightening[], PlasticHistory(reached, displacements, mean_stresses))
end

# 오차 때문에 줄이는 하중 단계의 하한
const SMALLEST_LOAD_STEP = 1e-3

largest_size(values) = maximum(abs, values; init=0.0)

# 강성 행렬의 자리는 하중 단계와 반복이 바뀌어도 같다. 그래서 행렬의 메모리와 소거 순서를 이어서 쓴다.
mutable struct StiffnessPattern
    matrix::Union{Nothing, SparseMatrixCSC{Float64, Int}}
    plan::Any
end

# 하중 배율 λ에서의 뉴턴 반복. `guess`에서 시작하고, 이력은 앞 단계의 것에서 시작한다.
function plastic_step(problem::SolidProblem, solver::AbstractLinearSolver, free_map, u, guess, states, load_factor, nonlinear, tolerance, max_iterations, pattern)
    trial = copy(guess)
    new_states = similar(states)
    first_size = Inf
    for iteration in 0:max_iterations
        response = function (position, element_displacement)
            force, tangent, new_states[position] = plastic_element(problem, position, element_displacement, nonlinear, load_factor, states[position])
            return force, tangent
        end
        # 요소를 스레드로 나누므로 작은 행렬 곱은 CPU 1개로 한다.
        reduced, internal_force = with_blas_threads(1) do
            assemble_reduced(response, problem, trial, nonlinear, free_map; load_factor=load_factor, old_matrix=pattern.matrix)
        end
        pattern.matrix = reduced
        # 조립한 내력에는 정해진 변위의 힘이 −f_pen으로 통째로 들어 있다. λ배로 바꾼다.
        residual = internal_force .+ (1 - load_factor) .* problem.penalty_force .- load_factor .* problem.external_force
        size = norm(free_residual(problem, residual))
        if size <= tolerance
            return (converged=true, iterations=iteration, u=trial, states=new_states)
        elseif !isfinite(size) || iteration == max_iterations || size > 1e3 * first_size
            break
        end
        first_size = min(first_size, size)
        collect_garbage(problem)
        factorization = try
            pattern.plan = pattern.plan === nothing ? elimination_plan(solver, reduced) : pattern.plan
            factorize_reduced(solver, reduced, free_map, pattern.plan)
        catch failure
            # 물체가 더 버티지 못하면 접선이 특이해진다. 하중을 주기 전의 접선이 특이하면 고정이 모자란 것이므로 그 오류를 그대로 낸다.
            is_collapse = failure isa ArgumentError && any(!iszero, u)
            if !is_collapse
                rethrow()
            end
            break
        end
        trial .-= solve_factored(factorization, residual)
    end
    return (converged=false, iterations=max_iterations, u=u, states=states)
end

"""
    stress_reader(solution) -> (position, gradients, x) -> (stress_pa, plastic_strain)

요소 `position` (`mesh.active_elements`의 자리)에서 형상 함수의 기울기 `gradients` (27×3)로 잰 진응력과 누적 소성 변형률을 주는 함수.
`x`는 그 점의 자리다 (온도를 잴 때만 쓴다). 탄성 해석이면 소성 변형률은 0이다.
"""
function stress_reader(solution::SolidSolution)
    problem = solution.problem
    if solution.history === nothing
        displacements = [element_displacement_matrix(solution.u, dofs) for dofs in problem.element_dofs]
        return (position, gradients, x) -> (cauchy_stress(problem.material, displacement_gradient(displacements[position], gradients), solution.nonlinear,
                                                          thermal_pressure_at(problem, x)), 0.0)
    end
    steps = [[element_displacement_matrix(u, dofs) for u in solution.history.displacements] for dofs in problem.element_dofs]
    return function (position, gradients, x)
        slopes = [displacement_gradient(step, gradients) for step in steps[position]]
        stress, state = replayed_state(problem, solution.history, slopes, solution.nonlinear, x)
        # 진응력의 평균은 p / det F다.
        reference = physical_to_reference(problem.mesh, problem.mesh.active_elements[position], x)
        mean_stress_pa = sum(view(solution.history.mean_stresses, :, position) .* linear_basis(reference)) / (solution.nonlinear ? det(IDENTITY3 + slopes[end]) : 1.0)
        return stress + (mean_stress_pa - tr(stress) / 3) * I, state.accumulated
    end
end

"""
    largest_plastic_strain(solution, exclusion=nothing) -> (plastic_strain, point)

가장 큰 누적 소성 변형률과 그 자리. 적분점과 함께 형상 표면의 점과 요소 절점에서 잰다 (`element_stress_peaks`와 같은 점).
`exclusion`을 주면 이론 응력이 무한대인 자리의 둘레를 뺀다. 그 자리에서는 소성 변형률도 요소를 줄일수록 커진다.
"""
function largest_plastic_strain(solution::SolidSolution, exclusion::Union{Nothing, StressExclusion}=nothing)
    if solution.history === nothing
        return 0.0, (0.0, 0.0, 0.0)
    end
    read_stress = stress_reader(solution)
    mesh = solution.problem.mesh
    plastic_at(position, gradients, reference) = read_stress(position, gradients, reference_to_physical(mesh, mesh.active_elements[position], reference))[2]
    return argmax(first, element_stress_peaks(solution.problem, plastic_at, exclusion))
end

# 두 격자의 최대 변위와 영구 변형의 차이가 모두 이 비율 안이면 더 가는 격자를 풀지 않는다.
const PLASTIC_CHANGE_LIMIT = 0.05
# 탄성 응력이 고른 격자의 몇 단계 앞에서 시작할지. 항복하면 응력이 퍼져서 탄성일 때만큼 가늘 필요가 없다.
const COARSER_START = 2

"""
    plastic_change(coarse, fine, exclusion) -> Float64

두 격자의 소성 해가 다른 비율. 최대 변위의 상대 차이와, 최대 소성 변형률의 차이를 (소성 변형률 + 항복할 때의 탄성 변형률)로 나눈 값 가운데 큰 것이다.
거의 항복하지 않은 물체에서 아주 작은 소성 변형률의 상대 차이가 커 보이지 않게 탄성 변형률을 더한다.
"""
function plastic_change(coarse::SolidSolution, fine::SolidSolution, exclusion::Union{Nothing, StressExclusion})
    move_m = max_displacement(fine)[1]
    strain = largest_plastic_strain(fine, exclusion)[1]
    yield_strain = fine.problem.yield_curve.stresses_pa[1] / fine.problem.material.youngs_modulus_pa
    return max(abs(max_displacement(coarse)[1] - move_m) / max(move_m, eps()),
               abs(largest_plastic_strain(coarse, exclusion)[1] - strain) / (strain + yield_strain))
end

"""
    solve_plastic_levels(solve, problems, exclusion, log) -> SolidSolution

`problems` (성긴 격자부터)를 차례로 `solve(problem)`으로 풀고, 이어진 두 해의 차이 (`plastic_change`)가 $(PLASTIC_CHANGE_LIMIT) 이하이면 멈춰 가는 쪽을 돌려준다.
소성은 단계마다 여러 번 풀어 오래 걸리므로, 마지막 격자보다 $(COARSER_START)단계 성긴 격자에서 시작한다. 고른 까닭을 `log`에 적는다.
"""
function solve_plastic_levels(solve, problems::AbstractVector{SolidProblem}, exclusion::Union{Nothing, StressExclusion}, log::NuriCore.DecisionLog)
    levels = problems[max(1, end - COARSER_START):end]
    solution = solve(levels[1])
    for (number, problem) in enumerate(levels[2:end])
        finer = solve(problem)
        change = plastic_change(solution, finer, exclusion)
        solution = finer
        is_settled = change <= PLASTIC_CHANGE_LIMIT
        if is_settled || number == length(levels) - 1
            text = "성긴 격자와 견준 변위와 영구 변형의 차이가 $(solid_percent_text(change))"
            limit = solid_percent_text(PLASTIC_CHANGE_LIMIT)
            reason = is_settled ? "$(text)로 $(limit) 안이라 이 격자를 씀" :
                     "경고: $(text)로 $(limit)보다 큼. 영구 변형의 값이 격자에 따라 달라질 수 있음"
            push!(log, NuriCore.SettingDecision("mesh.plastic_dofs", free_dof_count(problem.mesh), :auto, reason; estimate=change))
            break
        end
    end
    return solution
end
