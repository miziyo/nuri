# 흔들릴 때의 최대 응력을 얼마나 믿을 수 있는지 잰다: 이론 응력이 무한대인 자리를 빼고, 요소 크기와 감쇠비를 바꿔 본다.

"""
    VibrationStressCheck

- `stress_pa`, `point`, `frequency_hz`: 뺀 자리 밖에서 가장 큰 von Mises 응력 (한 주기의 최대), 자리, 진동수.
- `change`: 요소를 마지막으로 바꿨을 때 그 응력이 바뀐 비율. 최대 응력 근처의 요소를 나눴으면 마지막으로 나눌 때, 아니면 모든 요소를 $(SIZE_CHECK_RATIO)배 크게 할 때의 변화다.
- `exclusion`: 뺀 자리 (`StressExclusion`). 뺀 자리의 목록은 `exclusion.spots`다.
- `half_damping_stress_pa`: 감쇠비가 절반일 때의 최대 응력.
- `refinement`: 최대 응력 근처의 요소를 나눈 기록 (`StressRefinement`). 나누지 않았으면 `nothing`이다.
- `combined`: 일정한 하중의 응력과 합친 값 (`CombinedStress`). 일정한 하중을 받은 상태에서 흔들지 않았으면 `nothing`이다.
  있으면 `change`는 흔들리는 응력, 합친 응력, 피로에 해로운 응력의 변화 가운데 가장 큰 값이다.
"""
struct VibrationStressCheck
    stress_pa::Float64
    point::Point3
    frequency_hz::Float64
    change::Float64
    exclusion::StressExclusion
    half_damping_stress_pa::Float64
    refinement::Union{Nothing, StressRefinement}
    combined::Union{Nothing, CombinedStress}
end

# 고정 면의 가장자리에서 요소를 줄였을 때 응력이 이 비율보다 많이 커지면 이론 응력이 무한대인 자리로 본다.
const FIXED_EDGE_GROWTH = 0.05

"""
    check_vibration_stress(coarse, fine, singular_distance_m=automatic_singular_distance(shape)[1]) -> VibrationStressCheck

굵은 격자의 응답 `coarse`와 고운 격자의 응답 `fine`의 최대 응력을 견준다. 부품 하나의 결과에만 쓴다.
최대 응력이 둥글기가 없는 오목한 모서리에 있으면 그 둘레를 뺀다. 고정 면의 가장자리에 있으면 요소를 줄일 때 $(round(Int, 100 * FIXED_EDGE_GROWTH))%보다 많이 커질 때만 뺀다.
"""
function check_vibration_stress(coarse::HarmonicResult{SolidProblem}, fine::HarmonicResult{SolidProblem},
                                singular_distance_m::Real=automatic_singular_distance(fine.modal.problem.mesh.shape)[1])
    exclusion = StressExclusion(fine.modal.problem.mesh.shape, singular_distance_m)
    while true
        used = used_exclusion(exclusion)
        peaks = [vibration_peak(fine, used, measure) for measure in error_measures(fine)]
        growths = [peak[1] / vibration_peak(coarse, used, measure)[1] - 1 for (peak, measure) in zip(peaks, error_measures(fine))]
        if !any(exclude_vibration_spot!(exclusion, fine, peak[1], peak[2], growth) for (peak, growth) in zip(peaks, growths))
            return VibrationStressCheck(peaks[1]..., maximum(abs, growths), exclusion, vibration_peak(with_half_damping(fine), used)[1], nothing,
                                        combined_stress_of(fine, used))
        end
    end
end

# 뺀 자리가 없으면 `nothing`으로 불러 모든 점을 센다.
used_exclusion(exclusion::StressExclusion) = isempty(exclusion.spots) ? nothing : exclusion

with_half_damping(response::HarmonicResult) =
    HarmonicResult(response.modal, response.loaded_state, response.damping_ratio / 2, response.static_displacement, response.modal_loads_n,
                   response.frequencies_hz, response.displacement_amplitudes_m)

"""
    refine_vibration_stress(solve, response, check; tolerance=0.03, max_refinements=4, max_dofs=300_000) -> (response, VibrationStressCheck)

최대 응력 근처의 요소만 나누며 응답을 다시 구한다 (`solve_stress_refined`). `solve(mesh)`는 그 격자의 응답을 준다.
`check`는 고른 격자 두 개를 견준 결과다. 그때 뺀 자리에서 시작한다.
일정한 하중을 받은 채 흔들면 흔들리는 응력, 합친 응력, 피로에 해로운 응력이 가장 큰 자리를 함께 나눈다 (`balanced_measure`).
"""
function refine_vibration_stress(solve, response::HarmonicResult{SolidProblem}, check::VibrationStressCheck; limits...)
    mesh = response.modal.problem.mesh
    known_spots = length(check.exclusion.spots)
    if response.loaded_state === nothing
        refined, refinement = solve_stress_refined(finer -> finer === mesh ? response : solve(finer), mesh, check.exclusion; limits...)
    else
        measure = balanced_measure(response, used_exclusion(check.exclusion))
        result, refinement = solve_stress_refined(finer -> MeasuredResponse(finer === mesh ? response : solve(finer), measure), mesh, check.exclusion; limits...)
        refined = result.response
        restore_spot_stresses!(refinement.exclusion.spots, known_spots, refined)
    end
    changes = stress_changes(refinement.steps)
    used = used_exclusion(refinement.exclusion)
    return refined, VibrationStressCheck(vibration_peak(refined, used)..., isempty(changes) ? check.change : abs(changes[end]), refinement.exclusion,
                                         vibration_peak(with_half_damping(refined), used)[1], refinement, combined_stress_of(refined, used))
end

# 요소를 나누며 뺀 자리에는 크기를 맞춘 값 (`balanced_measure`)이 적혀 있다. 그 자리의 합친 응력으로 바꾼다.
function restore_spot_stresses!(spots, known_count, response)
    sampler = vibration_sampler(response)
    for position in (known_count + 1):length(spots)
        spot = spots[position]
        stresses = [sample_combined_stress(response, sampler, vibration_at(response, frequency_hz), spot.point, (0.0, 0.0, 0.0))
                    for frequency_hz in stress_peak_frequencies(response)]
        spots[position] = ExcludedStress(spot.description, maximum(stress -> stress === nothing ? 0.0 : stress.total_pa, stresses), spot.point)
    end
    return spots
end

# `largest_vibration_stress`는 요소마다 정한 점만 본다. 그 자리의 둘레를 더 촘촘히 보고 가장 큰 응력으로 옮긴다. 그래야 화면이 표면에서 잰 값과 같다.
const PEAK_SEARCH_STEPS = 6

# `measure`를 주면 일정한 하중까지 합친 응력 (`ShakingStress`)에서 그 값이 가장 큰 자리를 `frequencies_hz` 가운데서 찾는다. 없으면 흔들리는 응력만 본다.
function vibration_peak(response::HarmonicResult, exclusion::Union{Nothing, StressExclusion}, measure=nothing, frequencies_hz=stress_peak_frequencies(response))
    stress_pa, point, frequency_hz = measure === nothing ? largest_vibration_stress(response, exclusion) :
                                     largest_measured_stress(MeasuredResponse(response, measure), exclusion, frequencies_hz)
    mesh = response.modal.problem.mesh
    sampler, u = vibration_sampler(response), vibration_at(response, frequency_hz)
    function sample_at(place)
        if measure === nothing
            found = sample_vibration(response, sampler, u, place, (0.0, 0.0, 0.0))
            return found === nothing ? 0.0 : found[2]
        end
        stress = sample_combined_stress(response, sampler, u, place, (0.0, 0.0, 0.0))
        return stress === nothing ? 0.0 : measure(stress)
    end
    step_m = smallest_element_size(mesh) / 4
    for _ in 1:PEAK_SEARCH_STEPS
        for direction in AROUND
            moved = into_shape(mesh.shape, point .+ step_m .* direction, step_m)
            is_usable = signed_distance(mesh.shape, moved) <= 1e-6 * step_m && (exclusion === nothing || !is_excluded(exclusion, moved))
            found_pa = is_usable ? sample_at(moved) : 0.0
            if found_pa > stress_pa
                stress_pa, point = found_pa, moved
            end
        end
        step_m /= 2
    end
    return stress_pa, point, frequency_hz
end

# 형상 바깥의 점을 가장 가까운 표면으로 옮긴다. 안쪽의 점은 그대로 둔다. 모서리에서는 한 번에 닿지 않아서 되풀이한다.
function into_shape(shape::Shape, point::Point3, step_m::Real)
    for _ in 1:3
        distance_m = signed_distance(shape, point)
        if distance_m <= 0
            break
        end
        point = sub3(point, scale3(surface_normal(shape, point, 1e-3 * step_m), distance_m * (1 + 1e-9)))
    end
    return point
end

# 최대 응력의 자리를 빼야 하면 `exclusion`에 더하고 참을 준다. 빼고 남는 곳이 없으면 빼지 않는다.
function exclude_vibration_spot!(exclusion::StressExclusion, response::HarmonicResult, stress_pa, point, growth)
    trigger_m = exclusion.distance_m / 2
    is_corner = !exclusion.sharp_corners && near_sharp_corner(exclusion, point, trigger_m)
    supports = response.modal.problem.supports
    numbers = [number for (number, support) in enumerate(supports)
               if growth > FIXED_EDGE_GROWTH && restrains_tangent(support) && face_distance(support.face.selector, point) <= trigger_m]
    if !is_corner && isempty(numbers)
        return false
    end
    faces = [supports[number].face.selector for number in numbers]
    description = is_corner ? "둥글기가 없는 오목한 모서리" : "고정 면 (fixed $(join(numbers, ", ")))"
    wider = StressExclusion(exclusion.shape, exclusion.distance_m, [exclusion.faces; is_corner ? SurfaceSelector[] : faces], exclusion.sharp_corners || is_corner,
                            exclusion.spots, exclusion.corner_segments, exclusion.corner_points)
    if largest_vibration_stress(response, wider)[1] <= 0
        return false
    end
    exclusion.faces, exclusion.sharp_corners = wider.faces, wider.sharp_corners
    push!(exclusion.spots, ExcludedStress(description, stress_pa, point))
    return true
end
