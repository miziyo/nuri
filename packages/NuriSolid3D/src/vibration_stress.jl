# 흔들릴 때의 최대 응력을 얼마나 믿을 수 있는지 잰다: 이론 응력이 무한대인 자리를 빼고, 요소 크기와 감쇠비를 바꿔 본다.

"""
    VibrationStressCheck

- `stress_pa`, `point`, `frequency_hz`: 뺀 자리 밖에서 가장 큰 von Mises 응력 (한 주기의 최대), 자리, 진동수.
- `change`: 요소를 $(SIZE_CHECK_RATIO)배 크게 했을 때 그 응력이 바뀌는 비율.
- `exclusion`: 뺀 자리 (`StressExclusion`). 뺀 자리의 목록은 `exclusion.spots`다.
- `half_damping_stress_pa`: 감쇠비가 절반일 때의 최대 응력.
"""
struct VibrationStressCheck
    stress_pa::Float64
    point::Point3
    frequency_hz::Float64
    change::Float64
    exclusion::StressExclusion
    half_damping_stress_pa::Float64
end

# 고정 면의 가장자리에서 요소를 줄였을 때 응력이 이 비율보다 많이 커지면 이론 응력이 무한대인 자리로 본다.
const FIXED_EDGE_GROWTH = 0.05

"""
    check_vibration_stress(coarse, fine) -> VibrationStressCheck

굵은 격자의 응답 `coarse`와 고운 격자의 응답 `fine`의 최대 응력을 견준다. 부품 하나의 결과에만 쓴다.
최대 응력이 둥글기가 없는 오목한 모서리에 있으면 그 둘레를 뺀다. 고정 면의 가장자리에 있으면 요소를 줄일 때 $(round(Int, 100 * FIXED_EDGE_GROWTH))%보다 많이 커질 때만 뺀다.
"""
function check_vibration_stress(coarse::HarmonicResult{SolidProblem}, fine::HarmonicResult{SolidProblem})
    shape = fine.modal.problem.mesh.shape
    exclusion = StressExclusion(shape, automatic_singular_distance(shape)[1])
    while true
        used = isempty(exclusion.spots) ? nothing : exclusion
        stress_pa, point, frequency_hz = vibration_peak(fine, used)
        growth = stress_pa / vibration_peak(coarse, used)[1] - 1
        if !exclude_vibration_spot!(exclusion, fine, stress_pa, point, growth)
            half_damped = HarmonicResult(fine.modal, fine.loaded_state, fine.damping_ratio / 2, fine.static_displacement, fine.modal_loads_n,
                                         fine.frequencies_hz, fine.displacement_amplitudes_m)
            return VibrationStressCheck(stress_pa, point, frequency_hz, abs(growth), exclusion, vibration_peak(half_damped, used)[1])
        end
    end
end

# `largest_vibration_stress`는 요소마다 정한 점만 본다. 그 자리의 둘레를 더 촘촘히 보고 가장 큰 응력으로 옮긴다. 그래야 화면이 표면에서 잰 값과 같다.
const PEAK_SEARCH_STEPS = 6

function vibration_peak(response::HarmonicResult, exclusion::Union{Nothing, StressExclusion})
    stress_pa, point, frequency_hz = largest_vibration_stress(response, exclusion)
    mesh = response.modal.problem.mesh
    sampler, u = vibration_sampler(response), vibration_at(response, frequency_hz)
    step_m = smallest_element_size(mesh) / 4
    for _ in 1:PEAK_SEARCH_STEPS
        for direction in AROUND
            moved = into_shape(mesh.shape, point .+ step_m .* direction, step_m)
            is_usable = signed_distance(mesh.shape, moved) <= 1e-6 * step_m && (exclusion === nothing || !is_excluded(exclusion, moved))
            found = is_usable ? sample_vibration(response, sampler, u, moved, (0.0, 0.0, 0.0)) : nothing
            if found !== nothing && found[2] > stress_pa
                stress_pa, point = found[2], moved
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
