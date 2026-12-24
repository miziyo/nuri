# 흔들리는 조립품의 부품마다의 최대 응력. 조인 볼트와 일정한 하중의 응력을 합치고, 두 격자에서 재어 오차를 본다.

"""
    PartVibration(name, response, check, total_change, fatigue_change)

조립품의 부품 하나.

- `response`: 그 부품만의 응답 (`HarmonicResult`). `check`: 최대 응력 (`VibrationStressCheck`).
- `total_change`: 모든 요소를 $(SIZE_CHECK_RATIO)배 크게 할 때 합친 응력 (일정한 응력이 없으면 흔들리는 응력)이 바뀐 비율.
- `fatigue_change`: 같은 때 피로에 쓰는 응력이 바뀐 비율. 조인 볼트처럼 일정한 응력이 훨씬 크면 두 비율이 많이 다르다.
"""
struct PartVibration
    name::String
    response::HarmonicResult{SolidProblem}
    check::VibrationStressCheck
    total_change::Float64
    fatigue_change::Float64
end

# 일정한 하중을 받은 상태를 더한 조립품의 응답. 강성은 바꾸지 않고, 응력을 합칠 때만 쓴다.
with_steady_state(response::HarmonicResult{SolidAssembly}, state::Union{Nothing, ContactSolution}) =
    HarmonicResult(response.modal, state, response.damping_ratio, response.static_displacement, response.modal_loads_n, response.frequencies_hz,
                   response.displacement_amplitudes_m)

# 붙이기만 한 조립품이 일정한 하중이나 조인 볼트를 받을 때의 정적 해. 받는 힘이 없으면 `nothing`이다.
function steady_joint_state(assembly::AssemblyCase, parts, pairs, analysis)
    is_loaded = any(part -> any(!=(0), part.problem.external_force) || any(support -> any(!=(0), support.displacement_m), part.problem.supports), parts)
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
    part_modal = ModalResult(modal.problem.parts[number].problem, modal.frequencies_hz, modal.modes[range, :], modal.modal_masses_kg,
                             modal.effective_mass_fraction, modal.mass_kg, modal.rigid_mode_count, modal.iterations)
    return HarmonicResult(part_modal, part_states(response)[number], response.damping_ratio, response.static_displacement[range],
                          response.modal_loads_n, response.frequencies_hz, response.displacement_amplitudes_m)
end

"""
    check_part_vibrations(coarse, fine) -> Vector{PartVibration}

부품마다 최대 응력을 두 격자에서 잰다. 접촉 해석과 같은 자리를 뺀다 (`contact_part_stresses`): 둥글기가 없는 오목한 모서리와 붙인 자리의 끝은 언제나,
접촉이 끝나는 모서리와 고정 면은 응력이 $(round(Int, 100 * LARGEST_CONTACT_STRESS_CHANGE))%보다 많이 바뀔 때만 뺀다.
"""
function check_part_vibrations(coarse::HarmonicResult{SolidAssembly}, fine::HarmonicResult{SolidAssembly})
    assembly = fine.modal.problem
    edges = [sharp_edges(part.problem.mesh.shape) for part in assembly.parts]
    return map(eachindex(assembly.parts)) do number
        shape = assembly.parts[number].problem.mesh.shape
        distance_m = max(automatic_singular_distance(shape)[1], largest_element_size(coarse.modal.problem.parts[number].problem.mesh))
        places = singular_places(assembly.parts, assembly.pairs, number, edges, distance_m)
        response = part_response(fine, number)
        check, changes = check_part_vibration(part_response(coarse, number), response, places, empty_exclusion(shape, distance_m))
        # 차례는 `error_measures`와 같다: 흔들리는 응력, 합친 응력, 피로에 해로운 응력.
        has_steady = length(changes) > 1
        return PartVibration(assembly.parts[number].name, response, check, changes[has_steady ? 2 : 1], maximum(changes[has_steady ? [1, 3] : [1]]))
    end
end

function check_part_vibration(coarse::HarmonicResult{SolidProblem}, fine::HarmonicResult{SolidProblem}, places, exclusion::StressExclusion)
    remaining = copy(places)
    while true
        used = used_exclusion(exclusion)
        peaks, coarse_peaks = ([vibration_peak(response, used, measure) for measure in error_measures(fine)] for response in (fine, coarse))
        changes = [peak[1] > 0 ? coarse_peak[1] / peak[1] - 1 : 0.0 for (peak, coarse_peak) in zip(peaks, coarse_peaks)]
        found = findfirst_place(remaining, peaks, coarse_peaks, changes, exclusion.distance_m)
        if found === nothing
            check = VibrationStressCheck(peaks[1]..., maximum(abs, changes), exclusion, vibration_peak(with_half_damping(fine), used)[1], nothing,
                                         combined_stress_of(fine, used))
            return check, abs.(changes)
        end
        position, (stress_pa, point) = found
        place = popat!(remaining, position)
        push_place!(exclusion, place, ExcludedStress(place.description, stress_pa, point))
        # 남는 곳이 없으면 빼지 않는다.
        if any(response -> largest_vibration_stress(response, exclusion)[1] <= 0, (fine, coarse))
            remove_place!(exclusion, place)
        end
    end
end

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

# 일정한 하중이 만든 응력이 진동수를 이보다 많이 바꾸면, 그 효과를 뺀 조립품의 응답을 믿기 어렵다.
const LARGEST_LOAD_STIFFENING = 0.05

"""
    load_stiffening(response) -> Float64

일정한 하중이 만든 응력이 진동수를 바꾸는 비율의 어림값. 조립품은 이 효과를 강성에 넣지 않으므로 빠뜨린 크기를 알린다.
모드 φ마다 φᵀ (K_T − K) φ / (2 φᵀ K φ)를 재고, 진동수 범위 안의 모드 (없으면 첫 모드) 가운데 가장 큰 값을 준다.
"""
function load_stiffening(response::HarmonicResult{SolidAssembly})
    if response.loaded_state === nothing
        return 0.0
    end
    modal, last_hz = response.modal, response.frequencies_hz[end]
    modes = 1:max(count(<=(last_hz), modal.frequencies_hz), 1)
    added = zeros(length(modes))
    for (problem, range, state) in zip(system_problems(modal.problem), part_dof_ranges(modal.problem), part_states(response))
        free_map = free_dof_map(problem)
        change = free_stiffness(problem, state.u, true, free_map) - free_stiffness(problem, zero(state.u), false, free_map)
        shapes = modal.modes[range, modes][free_dofs(problem), :]
        added .+= [dot(shapes[:, mode], change * shapes[:, mode]) for mode in modes]
    end
    stiffness = (2 * pi .* modal.frequencies_hz[modes]) .^ 2 .* modal.modal_masses_kg[modes]
    return maximum(abs, added ./ stiffness) / 2
end

function record_load_stiffening!(log::NuriCore.DecisionLog, response::HarmonicResult{SolidAssembly})
    share = load_stiffening(response)
    if response.loaded_state !== nothing
        warning = share > LARGEST_LOAD_STIFFENING ? "경고: 한도 ($(solid_percent_text(LARGEST_LOAD_STIFFENING)))보다 커서 응답이 부정확할 수 있음. " : ""
        push!(log, NuriCore.SettingDecision("result.load_stiffening", round(share; sigdigits=2), :auto,
            "$(warning)일정한 하중이 만든 응력이 진동수를 약 $(solid_percent_text(share)) 바꾸지만, 조립품의 강성에는 넣지 않음"; estimate=share))
    end
    return log
end
