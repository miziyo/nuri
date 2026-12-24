# 일정한 하중의 응력과 흔들리는 응력을 자리마다 합친다. 항복은 합친 응력의 최대로, 피로는 흔들리는 크기와 일정한 몫의 짝으로 본다.

"""
    ShakingStress(amplitude_pa, mean_pa, total_pa)

한 자리의 von Mises 응력 (Pa).

- `amplitude_pa`: 흔들리는 응력의 크기 (한 주기의 최대). 일정한 하중의 응력은 없다.
- `mean_pa`: 일정한 하중의 응력. 누르기만 하는 응력은 피로를 줄이지 않는다고 보고 0으로 둔다 (`mean_stress`).
- `total_pa`: 둘을 합친 응력의 한 주기 최대.
"""
struct ShakingStress
    amplitude_pa::Float64
    mean_pa::Float64
    total_pa::Float64
end

"""
    StressPair(stress, point, frequency_hz)

피로를 볼 자리 하나: 그 자리의 응력 (`ShakingStress`), 자리, 응력이 가장 큰 진동수.
"""
struct StressPair
    stress::ShakingStress
    point::Point3
    frequency_hz::Float64
end

"""
    CombinedStress

일정한 하중을 받은 채 흔들릴 때의 응력.

- `highest`: 합친 응력 (`total_pa`)이 가장 큰 자리 (`StressPair`).
- `pairs`: 피로에 가장 나쁠 수 있는 자리들. 재료가 평균 응력에 얼마나 민감한지에 따라 나쁜 자리가 다르고, 흔드는 시간에 따라 나쁜 진동수가 다르다 (`MEAN_STRESS_SENSITIVITIES`와 공진마다 하나).
- `half_damping_highest`, `half_damping_pairs`: 감쇠비가 절반일 때의 같은 값.
"""
struct CombinedStress
    highest::StressPair
    pairs::Vector{StressPair}
    half_damping_highest::StressPair
    half_damping_pairs::Vector{StressPair}
end

# 피로에 나쁜 자리를 찾을 때 쓰는 평균 응력 민감도 M. 강은 0~0.3, 알루미늄은 0.1~0.6이다.
const MEAN_STRESS_SENSITIVITIES = (0.0, 0.05, 0.1, 0.2, 0.35, 0.6)
# 요소를 나눌 곳과 응력의 오차를 정할 때 쓰는 M. 위 값의 가운데쯤이다.
const TYPICAL_SENSITIVITY = 0.2

"""
    equivalent_amplitude(sensitivity, amplitude_pa, mean_pa) -> Float64

평균 응력 0에서 같은 만큼 해로운 응력의 크기 (Pa). FKM 지침의 평균 응력 계수 (응력비 R이 일정할 때)로 나눈 값이다.
`sensitivity`는 평균 응력 민감도 M이다. `mean_pa`는 0 이상이다. s = 평균 / 크기일 때:

- s ≤ 1 (R ≤ 0): 크기 × (1 + M s)
- 1 < s < 3 (0 < R < 0.5): 크기 × (1 + M) (3 + M s) / (3 + M)
- s ≥ 3 (R ≥ 0.5): 크기 × 3 (1 + M)² / (3 + M)
"""
function equivalent_amplitude(sensitivity::Real, amplitude_pa::Real, mean_pa::Real)
    if mean_pa <= amplitude_pa
        return amplitude_pa + sensitivity * mean_pa
    elseif mean_pa < 3 * amplitude_pa
        return (1 + sensitivity) * (3 * amplitude_pa + sensitivity * mean_pa) / (3 + sensitivity)
    end
    return 3 * (1 + sensitivity)^2 / (3 + sensitivity) * amplitude_pa
end

"""
    mean_stress(stress) -> Float64

피로에서 평균 응력으로 볼 크기 (Pa): von Mises 응력과 √3 × (가장 큰 주응력) 가운데 작은 값, 적어도 0.
한 방향으로 당기거나 비틀면 von Mises 응력과 같고, 누르기만 하면 0이다.
"""
mean_stress(stress::AbstractMatrix) = clamp(sqrt(3) * largest_principal(stress), 0.0, von_mises_stress(stress))

# 대칭 3×3 응력의 가장 큰 주응력 (삼각 함수 공식).
function largest_principal(stress::AbstractMatrix)
    middle = (stress[1, 1] + stress[2, 2] + stress[3, 3]) / 3
    radius = von_mises_stress(stress) / 3
    if radius == 0
        return middle
    end
    a, b, c = stress[1, 1] - middle, stress[2, 2] - middle, stress[3, 3] - middle
    xy, yz, xz = stress[1, 2], stress[2, 3], stress[1, 3]
    determinant = a * (b * c - yz^2) - xy * (xy * c - yz * xz) + xz * (xy * yz - b * xz)
    return middle + 2 * radius * cos(acos(clamp(determinant / (2 * radius^3), -1.0, 1.0)) / 3)
end

const CYCLE_DIRECTIONS = ntuple(step -> (cospi(2 * step / CYCLE_PHASE_COUNT), sinpi(2 * step / CYCLE_PHASE_COUNT)), CYCLE_PHASE_COUNT)

"""
    combine_stress(steady, shaking) -> ShakingStress

일정한 응력 텐서 `steady`에 Re(`shaking` e^{iθ})를 더한다. 한 주기를 $(CYCLE_PHASE_COUNT)개로 나누어 최대를 찾는다.
"""
function combine_stress(steady::AbstractMatrix, shaking::AbstractMatrix)
    steady_middle, shaking_middle = sum(diag(steady)) / 3, sum(diag(shaking)) / 3
    # |s + x cosθ − y sinθ|²를 펼친 곱들. s는 일정한 편차 응력, x + iy는 흔들리는 편차 응력이다.
    ss, sx, sy, xx, yy, xy = 0.0, 0.0, 0.0, 0.0, 0.0, 0.0
    for j in 1:3, i in 1:3
        s = steady[i, j] - (i == j ? steady_middle : 0.0)
        z = shaking[i, j] - (i == j ? shaking_middle : 0.0)
        x, y = real(z), imag(z)
        ss, sx, sy, xx, yy, xy = ss + s * s, sx + s * x, sy + s * y, xx + x * x, yy + y * y, xy + x * y
    end
    largest = largest_over_cycle(ss, sx, sy, xx, yy, xy)
    return ShakingStress(von_mises_stress(shaking), mean_stress(steady), sqrt(1.5 * max(largest, 0.0)))
end

function largest_over_cycle(ss, sx, sy, xx, yy, xy)
    largest = 0.0
    for (cosine, sine) in CYCLE_DIRECTIONS
        largest = max(largest, ss + 2 * (sx * cosine - sy * sine) + xx * cosine^2 + yy * sine^2 - 2 * xy * sine * cosine)
    end
    return largest
end

# 변위 기울기에서 합친 응력. 두 응력 모두 재료와 함께 도는 좌표에서 잰 둘째 피올라 응력이다.
function combined_stress(material::LinearElastic, state::SolidSolution, gradient, steady_gradient)
    steady = second_piola_stress(material, strain_measure(steady_gradient, state.nonlinear))
    return combine_stress(steady, linear_stress(material, gradient + transpose(steady_gradient) * gradient))
end

"""
    sample_loaded_vibration(result, sampler, u, point, normal) -> (변위, ShakingStress) 또는 nothing

`sample_vibration`과 같은 자리에서 일정한 하중의 응력까지 잰다. 변위는 흔들리는 몫의 복소 변위다. 일정한 하중을 받은 상태가 있는 결과에만 쓴다.
"""
function sample_loaded_vibration(result::HarmonicResult{SolidProblem}, sampler::SurfaceSampler, u::AbstractVector, point::Point3, normal::Point3)
    material, state = result.modal.problem.material, result.loaded_state
    return sample_with((gradient, gradient_of) -> combined_stress(material, state, gradient, gradient_of(state.u)), sampler, u, point, normal)
end

# `sample_loaded_vibration`의 응력만 준다.
function sample_combined_stress(result::HarmonicResult{SolidProblem}, sampler::SurfaceSampler, u::AbstractVector, point::Point3, normal::Point3)
    sample = sample_loaded_vibration(result, sampler, u, point, normal)
    return sample === nothing ? nothing : sample[2]
end

"""
    MeasuredResponse(response, measure)

요소를 나눌 때 `measure(ShakingStress)`가 큰 자리를 찾는 응답. 일정한 하중을 받은 상태가 있어야 한다.
"""
struct MeasuredResponse{F}
    response::HarmonicResult{SolidProblem}
    measure::F
end

solved_problem(result::MeasuredResponse) = result.response.modal.problem

function measured_stress_peaks(result::MeasuredResponse, frequency_hz::Real, exclusion::Union{Nothing, StressExclusion})
    problem, state = result.response.modal.problem, result.response.loaded_state
    u = vibration_at(result.response, frequency_hz)
    shaking = [element_displacement_matrix(u, dofs) for dofs in problem.element_dofs]
    steady = [element_displacement_matrix(state.u, dofs) for dofs in problem.element_dofs]
    stress_at(position, gradients, _) = result.measure(combined_stress(problem.material, state, displacement_gradient(shaking[position], gradients),
                                                                    displacement_gradient(steady[position], gradients)))
    return element_stress_peaks(problem, stress_at, exclusion)
end

function element_stress_peaks(result::MeasuredResponse, exclusion::Union{Nothing, StressExclusion}=nothing)
    peaks = [measured_stress_peaks(result, frequency_hz, exclusion) for frequency_hz in stress_peak_frequencies(result.response)]
    return [argmax(first, candidates) for candidates in zip(peaks...)]
end

function largest_measured_stress(result::MeasuredResponse, exclusion::Union{Nothing, StressExclusion}, frequencies_hz=stress_peak_frequencies(result.response))
    return argmax(first, [(argmax(first, measured_stress_peaks(result, frequency_hz, exclusion))..., frequency_hz)
                          for frequency_hz in frequencies_hz])
end

total_of(stress::ShakingStress) = stress.total_pa
harm_of(sensitivity) = stress -> equivalent_amplitude(sensitivity, stress.amplitude_pa, stress.mean_pa)

# 응력의 오차를 재는 값들. 흔들리는 응력, 합친 응력, 피로에 해로운 응력은 가장 큰 자리가 서로 다를 수 있다.
error_measures(response::HarmonicResult) =
    response.loaded_state === nothing ? (nothing,) : (nothing, total_of, harm_of(TYPICAL_SENSITIVITY))

# 묶은 값 (`balanced_measure`)으로 요소를 나눠도 세 응력이 저마다 수렴해야 한다.
separate_stresses(result::MeasuredResponse, exclusion, _) =
    [largest_measured_stress(MeasuredResponse(result.response, something(measure, stress -> stress.amplitude_pa)), exclusion)[1] for measure in error_measures(result.response)]

# 위의 값들이 고른 격자에서 모두 같은 크기가 되게 맞춘 뒤 큰 것을 고른다. 이 값으로 요소를 나누면 세 자리를 함께 나눈다.
function balanced_measure(response::HarmonicResult, exclusion::Union{Nothing, StressExclusion})
    amplitude_pa = vibration_peak(response, exclusion)[1]
    total_scale = amplitude_pa / vibration_peak(response, exclusion, total_of)[1]
    harm = harm_of(TYPICAL_SENSITIVITY)
    harm_scale = amplitude_pa / vibration_peak(response, exclusion, harm)[1]
    return stress -> max(stress.amplitude_pa, total_scale * stress.total_pa, harm_scale * harm(stress))
end

# 점이 놓인 요소마다, 그 점의 응력을 재는 요소의 자리. 점에 닿기만 하고 그 자리에 제 재료가 없는 요소는 뺀다.
# 재료가 조금만 든 요소는 `element_stress_peaks`처럼 재료가 많은 이웃 요소에서 잰다.
function stress_positions_at(mesh::SolidMesh, point::Point3)
    sources = stress_source_elements(mesh)
    holds_point(element) = !is_touching(mesh, element) && maximum(abs, physical_to_reference(mesh, element, point)) <= 1 + 1e-6 && holds_material(mesh, element, point)
    return [haskey(sources, position) ? nearest_source(mesh, sources[position], point) : position for position in findall(holds_point, mesh.active_elements)]
end

# 점이 놓인 요소마다의 응력.
function stresses_in_elements(response::HarmonicResult{SolidProblem}, u::AbstractVector, point::Point3)
    problem, state = response.modal.problem, response.loaded_state
    return map(stress_positions_at(problem.mesh, point)) do source
        gradients = shape_at(problem.mesh, source, point)[2]
        gradient_of(values) = displacement_gradient(element_displacement_matrix(values, problem.element_dofs[source]), gradients)
        return combined_stress(problem.material, state, gradient_of(u), gradient_of(state.u))
    end
end

# `measure`가 가장 큰 자리의 응력을 모두 준다.
function stress_pair(response::HarmonicResult, exclusion::Union{Nothing, StressExclusion}, measure, frequencies_hz=stress_peak_frequencies(response))
    _, point, frequency_hz = vibration_peak(response, exclusion, measure, frequencies_hz)
    u = vibration_at(response, frequency_hz)
    # 요소의 경계에서는 응력이 요소마다 다르다. 최댓값을 찾을 때처럼 점이 놓인 요소를 모두 보고, 가장 큰 값을 준 요소에서 읽는다.
    found = [stresses_in_elements(response, u, point); something(sample_combined_stress(response, vibration_sampler(response), u, point, (0.0, 0.0, 0.0)), ShakingStress[])]
    return StressPair(argmax(measure, found), point, frequency_hz)
end

"""
    combined_stress_of(response, exclusion) -> CombinedStress 또는 nothing

일정한 하중을 받은 상태가 없으면 `nothing`이다. `exclusion`은 `vibration_peak`과 같다.
"""
function combined_stress_of(response::HarmonicResult, exclusion::Union{Nothing, StressExclusion})
    if response.loaded_state === nothing
        return nothing
    end
    # 같은 시간 동안 흔들면 진동수가 높을수록 횟수가 많다. 응력이 조금 작아도 피로에는 더 나쁠 수 있어서 진동수마다 찾는다.
    pairs_of(result) = unique([stress_pair(result, exclusion, harm_of(sensitivity), [frequency_hz])
                               for frequency_hz in stress_peak_frequencies(result) for sensitivity in MEAN_STRESS_SENSITIVITIES])
    half_damped = with_half_damping(response)
    return CombinedStress(stress_pair(response, exclusion, total_of), pairs_of(response),
                          stress_pair(half_damped, exclusion, total_of), pairs_of(half_damped))
end
