# 흔들리는 조립품의 부품마다의 최대 응력. 조인 볼트와 일정한 하중의 응력을 합치고, 두 격자에서 재어 오차를 본다.
# 한 진동수로 흔들 때 (`HarmonicResult`)와 불규칙하게 흔들 때 (`RandomResponse`)에 같은 순서를 쓴다.

# 흔들리는 부품 하나의 응답.
const PartShaking = Union{HarmonicResult{SolidProblem}, RandomResponse{SolidProblem}}
# 흔들리는 조립품의 응답.
const AssemblyShaking = Union{HarmonicResult{SolidAssembly}, RandomResponse{SolidAssembly}}

"""
    PartVibration(name, response, check, total_change, fatigue_change)

조립품의 부품 하나.

- `response`: 그 부품만의 응답 (`HarmonicResult` 또는 `RandomResponse`). `check`: 최대 응력 (`VibrationStressCheck` 또는 `RandomStressCheck`).
- `total_change`: 모든 요소를 $(SIZE_CHECK_RATIO)배 크게 할 때 합친 응력 (일정한 응력이 없으면 흔들리는 응력)이 바뀐 비율.
- `fatigue_change`: 같은 때 피로에 쓰는 응력이 바뀐 비율. 조인 볼트처럼 일정한 응력이 훨씬 크면 두 비율이 많이 다르다.
"""
struct PartVibration{R <: PartShaking, C}
    name::String
    response::R
    check::C
    total_change::Float64
    fatigue_change::Float64
end

# 일정한 하중을 받은 상태를 더한 조립품의 응답. 여기서는 응력을 합칠 때만 쓴다. 강성에는 `with_load_stress`로 넣는다.
with_steady_state(response::HarmonicResult{SolidAssembly}, state::Union{Nothing, ContactSolution}) =
    HarmonicResult(response.modal, state, response.damping_ratio, response.static_displacement, response.modal_loads_n, response.frequencies_hz,
                   response.displacement_amplitudes_m)

# 붙이기만 한 조립품이 일정한 하중이나 조인 볼트를 받을 때의 정적 해. 받는 힘이 없으면 `nothing`이다.
function steady_joint_state(assembly::AssemblyCase, parts, pairs, analysis)
    is_loaded = any(parts) do part
        problem = part.problem
        return any(!=(0), problem.external_force) || any(!=(0), problem.thermal_force) || any(support -> any(!=(0), support.displacement_m), problem.supports)
    end
    if !is_loaded && isempty(assembly.bolts)
        return nothing
    end
    bolts = bolt_sections!(NuriCore.DecisionLog(), assembly, parts, pairs)
    return last(solve_contact_history(parts, pairs; bolts=bolts, load_factors=load_factors_of(analysis)).steps)
end

"""
    part_response(response, number) -> HarmonicResult{SolidProblem}

조립품의 응답에서 부품 `number`의 몫만 담은 응답. 부품 하나의 결과를 다루는 함수에 그대로 쓴다.
"""
function part_response(response::HarmonicResult{SolidAssembly}, number::Integer)
    modal = response.modal
    range = part_dof_ranges(modal.problem)[number]
    return HarmonicResult(part_modes(modal, number), part_states(response)[number], response.damping_ratio, response.static_displacement[range],
                          response.modal_loads_n, response.frequencies_hz, response.displacement_amplitudes_m)
end

"""
    check_part_vibrations(coarse, fine) -> Vector{PartVibration}

부품마다 최대 응력을 두 격자에서 잰다. 접촉 해석과 같은 자리를 뺀다 (`contact_part_stresses`): 둥글기가 없는 오목한 모서리와 붙인 자리의 끝은 언제나,
접촉이 끝나는 모서리와 고정 면은 응력이 $(round(Int, 100 * LARGEST_CONTACT_STRESS_CHANGE))%보다 많이 바뀔 때만 뺀다.
"""
function check_part_vibrations(coarse::AssemblyShaking, fine::AssemblyShaking)
    assembly = solved_problem(fine)
    edges = [sharp_edges(part.problem.mesh.shape) for part in assembly.parts]
    return map(eachindex(assembly.parts)) do number
        shape = assembly.parts[number].problem.mesh.shape
        distance_m = max(automatic_singular_distance(shape)[1], largest_element_size(solved_problem(coarse).parts[number].problem.mesh))
        places = singular_places(assembly.parts, assembly.pairs, number, edges, distance_m)
        response = part_response(fine, number)
        check, changes = check_part_vibration(part_response(coarse, number), response, places, empty_exclusion(shape, distance_m))
        return PartVibration(assembly.parts[number].name, response, check, judged_changes(changes)...)
    end
end

function check_part_vibration(coarse::PartShaking, fine::PartShaking, places, exclusion::StressExclusion)
    remaining = copy(places)
    while true
        used = used_exclusion(exclusion)
        peaks, coarse_peaks = ([shaking_peak(response, used, measure) for measure in error_measures(fine)] for response in (fine, coarse))
        changes = [peak[1] > 0 ? coarse_peak[1] / peak[1] - 1 : 0.0 for (peak, coarse_peak) in zip(peaks, coarse_peaks)]
        found = findfirst_place(remaining, peaks, coarse_peaks, changes, exclusion.distance_m)
        if found === nothing
            return shaking_check(fine, maximum(abs, changes), exclusion, nothing), abs.(changes)
        end
        position, (stress_pa, point) = found
        place = popat!(remaining, position)
        push_place!(exclusion, place, ExcludedStress(place.description, stress_pa, point))
        # 남는 곳이 없으면 빼지 않는다.
        if any(response -> maximum(first, element_stress_peaks(response, exclusion)) <= 0, (fine, coarse))
            remove_place!(exclusion, place)
        end
    end
end

# 부품 하나의 응답에서 `measure`가 가장 큰 (값, 자리, ...).
shaking_peak(response::HarmonicResult{SolidProblem}, exclusion, measure) = vibration_peak(response, exclusion, measure)
shaking_peak(response::RandomResponse{SolidProblem}, exclusion, measure) = random_peak(response, exclusion, measure)

error_measures(response::RandomResponse) = random_measures(response)

# 부품 하나의 응력을 모두 재서 묶는다.
function shaking_check(response::HarmonicResult{SolidProblem}, change, exclusion::StressExclusion, refinement)
    used = used_exclusion(exclusion)
    return VibrationStressCheck(vibration_peak(response, used)..., change, exclusion, vibration_peak(with_half_damping(response), used)[1], refinement,
                                combined_stress_of(response, used))
end
shaking_check(response::RandomResponse{SolidProblem}, change, exclusion::StressExclusion, refinement) = random_check(response, change, exclusion, refinement)

# 뺄 자리의 번호와 그 자리의 (응력, 점). 고운 격자의 최대 응력을 먼저 보고, 응력이 정해지지 않았으면 굵은 격자의 최대 응력도 본다.
function findfirst_place(places, peaks, coarse_peaks, changes, distance_m)
    for (peak, coarse_peak, change) in zip(peaks, coarse_peaks, changes)
        is_unsettled = abs(change) > LARGEST_CONTACT_STRESS_CHANGE
        position = findfirst(place -> (place.is_always || is_unsettled) && is_near(place, peak[2], distance_m), places)
        if position !== nothing
            return position, peak[1:2]
        end
        position = is_unsettled ? findfirst(place -> is_near(place, coarse_peak[2], distance_m), places) : nothing
        if position !== nothing
            return position, coarse_peak[1:2]
        end
    end
    return nothing
end

# 조립품에서 부품 하나의 요소를 나눠 가는 상태. `places`는 아직 빼지 않은 무한대 응력의 자리, `measure`는 요소를 고르는 응력 (`balanced_measure`, 없으면 흔들리는 응력)이다.
# `is_even_settled`는 고른 격자 두 개의 응력이 허용 안으로 같은지다. 그러면 한 번 나눠서 또 같을 때 멈춘다.
# `status`는 `StressRefinement`의 값이다. 더 나눌 수 있으면 `:continue`.
mutable struct PartRefinement{V <: PartVibration}
    even::V
    places::Vector{SingularPlace}
    measure::Union{Nothing, Function}
    is_even_settled::Bool
    steps::Vector{StressRefinementStep}
    status::Symbol
    limit::String
end

# 처음 나눌 때 부품의 자유도가 이 배보다 많아지면 (모든 요소를 나누면 8배) 최대에 가까운 응력이 부품의 절반쯤에 고르게 있는 것이다.
const BROAD_STRESS_GROWTH = 4
# 그때 늘어나는 자유도가 부품 하나의 몫 (한도 / 부품의 수)의 이 비율보다 크면 나누지 않는다. 작은 부품은 나눠도 싸다.
const BROAD_STRESS_SHARE = 0.25

"""
    refine_part_vibrations(solve, response, step_log, parts; tolerance=0.03, max_refinements=4, max_dofs=300_000) -> (response, step_log, Vector{PartVibration})

조립품의 부품마다 최대 응력 근처의 요소만 나누며 응답을 다시 구한다. `solve(meshes)`는 부품마다의 격자로 푼 조립품의 응답과 판단 기록을 준다.
`response`, `step_log`, `parts`는 고른 격자의 응답, 판단 기록, 부품마다의 결과 (`check_part_vibrations`)다. 마지막 풀이의 기록을 돌려준다.

고른 격자 두 개의 차이가 `tolerance` 안인 부품도 한 번은 나눈다. 구멍보다 성긴 두 격자는 틀린 답이 우연히 같을 수 있다. 나눈 답도 `tolerance` 안으로 같으면 멈춘다.
최대에 가까운 응력이 넓게 퍼진 큰 부품은 나누지 않는다 (`is_broadly_stressed`). 요소만 많아지고 답은 거의 그대로이며, 자유도의 한도를 혼자 써서 다른 부품을 끝까지 나누지 못한다.
그런 부품의 `check.refinement`는 `nothing`이다.
나머지 규칙은 부품 하나일 때 (`solve_stress_refined`)와 같다. 부품마다 따로 멈추고, 멈춘 부품의 격자는 그대로 둔다. 한 번 풀 때 아직 멈추지 않은 부품을 함께 나눈다.
자유도의 합이 `max_dofs`를 넘으면 고른 격자 두 개가 같았던 부품, 자유도가 많이 느는 부품의 차례로 나누기를 멈춘다.
다른 부품을 나누면 전해지는 힘과 진동 모양이 바뀐다. 그래서 먼저 멈춘 부품의 응력도 마지막 응답에서 다시 견준다.
"""
function refine_part_vibrations(solve, response::AssemblyShaking, step_log::NuriCore.DecisionLog, parts::Vector{<:PartVibration};
                                tolerance::Real=0.03, max_refinements::Integer=4, max_dofs::Integer=300_000)
    if tolerance <= 0
        throw(ArgumentError("stress tolerance must be positive, got $(tolerance)"))
    end
    assembly = solved_problem(response)
    edges = [sharp_edges(part.problem.mesh.shape) for part in assembly.parts]
    known_spots = [length(part.check.exclusion.spots) for part in parts]
    states = map(enumerate(parts)) do (number, part)
        exclusion = part.check.exclusion
        excluded = [spot.description for spot in exclusion.spots]
        places = filter(place -> place.description ∉ excluded, singular_places(assembly.parts, assembly.pairs, number, edges, exclusion.distance_m))
        measure = needs_balance(part) ? balanced_measure(part.response, used_exclusion(exclusion)) : nothing
        return PartRefinement(part, places, measure, max(part.total_change, part.fatigue_change) <= tolerance, StressRefinementStep[], :continue, "나누기 $(max_refinements)번")
    end
    meshes = [part.problem.mesh for part in assembly.parts]
    finer = Union{Nothing, SolidMesh}[next_part_mesh!(state, state.even.response, tolerance, max_refinements) for state in states]
    for (number, state) in enumerate(states)
        if finer[number] !== nothing && is_broadly_stressed(meshes[number], finer[number], max_dofs / length(states))
            finer[number] = nothing
            empty!(state.steps)
        end
    end
    # 마지막 응답에서 응력을 잰 부품인지.
    is_current = trues(length(parts))
    while true
        limit_dofs!(finer, states, meshes, max_dofs)
        if all(isnothing, finer)
            break
        end
        meshes = [something(new, old) for (new, old) in zip(finer, meshes)]
        response, step_log = solve(meshes)
        is_current = .!isnothing.(finer)
        finer = Union{Nothing, SolidMesh}[new === nothing ? nothing : next_part_mesh!(state, part_response(response, number), tolerance, max_refinements)
                 for (number, (state, new)) in enumerate(zip(states, finer))]
    end
    refined = [refined_part(state, part_response(response, number), known_spots[number], tolerance, is_current[number]) for (number, state) in enumerate(states)]
    return response, step_log, refined
end

# 최대에 가까운 응력이 부품에 넓게 퍼져 있어서, 나누면 자유도만 많이 느는지. `share_dofs`는 부품 하나의 몫이다.
function is_broadly_stressed(mesh::SolidMesh, finer::SolidMesh, share_dofs::Real)
    before, after = free_dof_count(mesh), free_dof_count(finer)
    return after > BROAD_STRESS_GROWTH * before && after - before > BROAD_STRESS_SHARE * share_dofs
end

# 자리가 서로 다를 수 있는 응력이 여럿이라 함께 나눠야 하는지.
needs_balance(part::PartVibration{<:HarmonicResult}) = part.response.loaded_state !== nothing && part.check.stress_pa > 0
needs_balance(part::PartVibration{<:RandomResponse}) = rms_stress(part.check.highest.stress) > 0

measured_response(state::PartRefinement, response) = state.measure === nothing ? response : with_measure(response, state.measure)
with_measure(response::HarmonicResult, measure) = MeasuredResponse(response, measure)
with_measure(response::RandomResponse, measure) = MeasuredRandom(response, measure)

# 부품의 응답 하나를 기록하고, 더 나눌 격자를 준다. 멈추면 `nothing`이다.
function next_part_mesh!(state::PartRefinement, response::PartShaking, tolerance, max_refinements)
    while true
        exclusion = used_exclusion(state.even.check.exclusion)
        mesh = solved_problem(response).mesh
        measured = measured_response(state, response)
        peaks = element_stress_peaks(measured, exclusion)
        stress_pa, point = argmax(first, peaks)
        push!(state.steps, StressRefinementStep(free_dof_count(mesh), length(mesh.active_elements), stress_pa, point, separate_stresses(measured, exclusion, stress_pa)))
        changes = stress_changes(state.steps)
        status = state.is_even_settled && length(changes) == 1 && abs(changes[1]) <= tolerance ? :converged : stress_refinement_status(changes, tolerance)
        if exclude_part_place!(state, status, max_refinements)
            # 고른 격자에서 다시 시작한다. 뺀 자리를 나눈 요소는 필요 없다.
            empty!(state.steps)
            state.is_even_settled = false
            response = state.even.response
            continue
        end
        can_refine = status == :continue && length(state.steps) <= max_refinements && stress_pa > 0
        # 응력이 없는 부품은 나눌 것이 없다.
        state.status = stress_pa <= 0 ? :converged : status == :continue && !can_refine ? :limit : status
        return can_refine ? refine_elements(mesh, [mesh.active_elements[position] for (position, peak) in enumerate(peaks) if peak[1] > REFINED_STRESS_FRACTION * stress_pa]) : nothing
    end
end

# 마지막 최대 응력이 이론 응력이 무한대인 자리에 있으면 빼고 참을 준다. 모서리는 바로 빼고, 고정 면처럼 유한할 수도 있는 자리는 응력이 계속 커질 때만 뺀다.
function exclude_part_place!(state::PartRefinement, status::Symbol, max_refinements)
    exclusion, step, changes = state.even.check.exclusion, state.steps[end], stress_changes(state.steps)
    is_growing = status == :growing || (status == :continue && length(changes) >= max_refinements && !isempty(changes) && changes[end] > SINGULAR_GROWTH)
    while step.stress_pa > 0
        position = findfirst(place -> (place.is_always || is_growing) && is_near(place, step.point, exclusion.distance_m), state.places)
        if position === nothing
            return false
        end
        place = popat!(state.places, position)
        push_place!(exclusion, place, ExcludedStress(place.description, step.stress_pa, step.point))
        if maximum(first, element_stress_peaks(state.even.response, exclusion)) > 0
            return true
        end
        remove_place!(exclusion, place) # 남는 곳이 없으면 빼지 않는다.
    end
    return false
end

# 자유도의 합이 한도 안에 들 때까지, 자유도가 가장 많이 느는 부품의 나누기를 멈춘다. 고른 격자 두 개가 같았던 부품을 먼저 멈춘다.
function limit_dofs!(finer, states, meshes, max_dofs)
    added(number) = finer[number] === nothing ? 0 : free_dof_count(finer[number]) - free_dof_count(meshes[number])
    while any(!isnothing, finer) && sum(free_dof_count(something(new, old)) for (new, old) in zip(finer, meshes)) > max_dofs
        largest = argmax(number -> (finer[number] !== nothing, states[number].is_even_settled, added(number)), eachindex(finer))
        finer[largest] = nothing
        states[largest].status, states[largest].limit = :limit, "조립품의 자유도 $(max_dofs)개"
        # 한 번도 나누지 못했으면 고른 격자 두 개의 차이가 답의 오차다.
        if states[largest].is_even_settled && length(states[largest].steps) == 1
            empty!(states[largest].steps)
        end
    end
    return finer
end

# 부품을 마지막으로 잰 뒤에 조립품을 다시 풀어 생긴 응력마다의 변화 (`error_measures`의 차례).
function later_changes(state::PartRefinement, response::PartShaking)
    exclusion = used_exclusion(state.even.check.exclusion)
    if isempty(state.steps)
        now_pa, before_pa = ([shaking_peak(result, exclusion, measure)[1] for measure in error_measures(response)] for result in (response, state.even.response))
    else
        measured = measured_response(state, response)
        now_pa = separate_stresses(measured, exclusion, maximum(first, element_stress_peaks(measured, exclusion)))
        before_pa = state.steps[end].separate_pa
    end
    return [before > 0 ? abs(now / before - 1) : 0.0 for (now, before) in zip(now_pa, before_pa)]
end

# (항복에 쓰는 응력, 피로에 쓰는 응력)의 변화. `changes`의 차례는 `error_measures`와 같다: 흔들리는 응력, 합친 응력 (일정한 하중이 있을 때만), 피로에 해로운 응력.
judged_changes(changes) = length(changes) == 3 ? (changes[2], max(changes[1], changes[3])) : (changes[1], maximum(changes))

# 마지막 응답에서 다시 잰 부품의 결과. 한 번도 나누지 못했으면 응력의 변화는 고른 격자 두 개의 차이다.
# `is_current`가 거짓이면 이 부품이 멈춘 뒤에 조립품을 다시 풀었다. 그동안의 변화도 센다.
function refined_part(state::PartRefinement, response::PartShaking, known_spots, tolerance, is_current)
    even, steps = state.even, state.steps
    exclusion = even.check.exclusion
    if state.measure !== nothing
        restore_spot_stresses!(exclusion.spots, known_spots, response)
    end
    total_change, fatigue_change = even.total_change, even.fatigue_change
    if length(steps) > 1
        total_change, fatigue_change = judged_changes(abs.(steps[end].separate_pa ./ steps[end - 1].separate_pa .- 1))
    end
    if !is_current
        later = judged_changes(later_changes(state, response))
        total_change, fatigue_change = max.((total_change, fatigue_change), later)
        if state.status == :converged && maximum(later) > tolerance
            state.status, state.limit = :limit, "다른 부품의 요소를 나누자 응력이 $(solid_percent_text(maximum(later))) 바뀜"
        end
    end
    refinement = isempty(steps) ? nothing : StressRefinement(steps, exclusion, state.status, stress_refinement_reason(steps, exclusion, state.status, tolerance, state.limit))
    check = shaking_check(response, max(total_change, fatigue_change), exclusion, refinement)
    return PartVibration(even.name, response, check, total_change, fatigue_change)
end

# 일정한 하중이 만든 응력이 진동수를 이보다 많이 바꾸면, 그 효과를 뺀 조립품의 응답을 믿기 어렵다.
# 넣었어도 진동수를 이보다 많이 낮추면, 작은 변형으로 구한 일정한 하중의 응력이 실제보다 작을 수 있다 (누르는 힘이 굽힘을 키운다).
const LARGEST_LOAD_STIFFENING = 0.05

"""
    load_stiffening(response) -> (Float64, Float64)
    load_stiffening(modal, states[, modes]) -> (Float64, Float64)

일정한 하중이 만든 응력이 진동수를 바꾸는 비율의 (가장 작은 값, 가장 큰 값). 낮추면 음수다. 응답이면 진동수 범위 안의 모드 (없으면 첫 모드)에서 잰다.
`states`는 부품마다의 일정한 하중을 받은 상태다.
모드 φ마다 a = φᵀ K_σ φ와 k = φᵀ K₀ φ로 √(1 + a / k) − 1을 구한다. 강성에 K_σ를 넣은 조립품이면 φᵀ K φ에서 a를 빼서 k를 얻는다.
"""
function load_stiffening(response::HarmonicResult{SolidAssembly})
    if response.loaded_state === nothing
        return 0.0, 0.0
    end
    in_range = count(<=(response.frequencies_hz[end]), response.modal.frequencies_hz)
    return load_stiffening(response.modal, part_states(response), 1:max(in_range, 1))
end

function load_stiffening(modal::ModalResult{SolidAssembly}, states, modes=eachindex(modal.frequencies_hz))
    added = zeros(length(modes))
    for (problem, range, state) in zip(system_problems(modal.problem), part_dof_ranges(modal.problem), states)
        shapes = modal.modes[range, modes][free_dofs(problem), :]
        change = geometric_stiffness(state.problem, state.u) * shapes
        added .+= [dot(shapes[:, mode], change[:, mode]) for mode in modes]
    end
    stiffness = (2 * pi .* modal.frequencies_hz[modes]) .^ 2 .* modal.modal_masses_kg[modes]
    unloaded = modal.problem.loaded_parts === nothing ? stiffness : stiffness .- added
    return extrema(sqrt.(max.(1 .+ added ./ unloaded, 0.0)) .- 1)
end

function record_load_stiffening!(log::NuriCore.DecisionLog, response::HarmonicResult{SolidAssembly})
    if response.loaded_state === nothing
        return log
    end
    lowest, highest = load_stiffening(response)
    share = max(-lowest, highest)
    effect = "일정한 하중이 만든 응력이 진동수를 많아야 $(solid_percent_text(share)) 바꿈"
    limit = solid_percent_text(LARGEST_LOAD_STIFFENING)
    if response.modal.problem.loaded_parts === nothing
        warning = share > LARGEST_LOAD_STIFFENING ? "경고: 한도 ($(limit))보다 커서 응답이 부정확할 수 있음. " : ""
        reason = "$(warning)$(effect). 강성에는 넣지 않음"
    else
        warning = -lowest > LARGEST_LOAD_STIFFENING ? "경고: 누르는 응력이 진동수를 한도 ($(limit))보다 많이 낮춤. 일정한 하중의 응력은 작은 변형으로 구해서 실제보다 작을 수 있음. " : ""
        reason = "$(warning)$(effect). 강성에 넣고 풂"
    end
    push!(log, NuriCore.SettingDecision("result.load_stiffening", round(share; sigdigits=2), :auto, reason; estimate=share))
    return log
end
