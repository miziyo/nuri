# 불규칙하게 흔들릴 때의 응력이 가장 나쁜 자리를 찾고, 요소 크기와 감쇠비를 바꿔 얼마나 믿을 수 있는지 잰다.

"""
    RandomPlace(stress, point)

자리 하나의 응력 (`RandomStress`)과 그 점 (m).
"""
struct RandomPlace
    stress::RandomStress
    point::Point3
end

"""
    RandomStressCheck

- `highest`: 흔들리는 응력의 1σ가 가장 큰 자리 (`RandomPlace`).
- `peak`: 일정한 응력 + $(round(Int, PEAK_SIGMA_COUNT))σ가 가장 큰 자리. 항복을 볼 때 쓴다.
- `harmful`: 피로에 가장 나쁠 수 있는 자리들. 재료가 평균 응력에 민감한 정도 (`RANDOM_SENSITIVITIES`)와
  S-N 곡선의 기울기 ($(HARM_SLOPE)와 $(SMALL_CYCLE_HARM_SLOPE))마다 하나다. 진동수가 다른 자리끼리는 기울기에 따라 더 나쁜 자리가 바뀐다.
- `change`: 요소를 마지막으로 바꿨을 때 위의 응력들이 바뀐 비율 가운데 가장 큰 값.
- `exclusion`: 뺀 자리 (`StressExclusion`).
- `half_damping_peak`, `half_damping_harmful`: 감쇠비가 절반일 때의 같은 값.
- `refinement`: 최대 응력 근처의 요소를 나눈 기록 (`StressRefinement`). 나누지 않았으면 `nothing`이다.
"""
struct RandomStressCheck
    highest::RandomPlace
    peak::RandomPlace
    harmful::Vector{RandomPlace}
    change::Float64
    exclusion::StressExclusion
    half_damping_peak::RandomPlace
    half_damping_harmful::Vector{RandomPlace}
    refinement::Union{Nothing, StressRefinement}
end

# 최대값만 찾을 때 볼 요소: 요소의 꼭짓점과 적분점에서 잰 값이 최대값의 이 비율보다 큰 요소.
const PEAK_ONLY_FRACTION = 0.9
# 피로에 나쁜 자리를 찾을 때 쓰는 평균 응력 민감도.
const RANDOM_SENSITIVITIES = (0.0, 0.1, 0.35)

is_steady_loaded(response::RandomResponse) = response.unit_response.loaded_state !== nothing

# 저마다 수렴해야 하는 응력. 일정한 응력이 없으면 1σ와 최대 응력의 자리가 같다.
random_measures(response::RandomResponse) = is_steady_loaded(response) ? (rms_stress, peak_stress, random_harm(TYPICAL_SENSITIVITY)) : (rms_stress, random_harm(0.0))

function with_half_damping(response::RandomResponse)
    return random_response(with_half_damping(response.unit_response), response.direction, response.spectrum; surface_points=response.surface_points,
                           residual_energy_j=response.residual_energy_j)
end

function separate_stresses(result::MeasuredRandom, exclusion, _)
    return [maximum(first, element_stress_peaks(MeasuredRandom(result.response, measure), exclusion; smallest_fraction=PEAK_ONLY_FRACTION)) for measure in random_measures(result.response)]
end

# `measure`가 가장 큰 값과 자리. 요소마다 정한 점의 최대에서 시작해 둘레를 더 촘촘히 본다 (`vibration_peak`과 같다).
function random_peak(response::RandomResponse, exclusion::Union{Nothing, StressExclusion}, measure)
    stress_pa, point = argmax(first, element_stress_peaks(MeasuredRandom(response, measure), exclusion; smallest_fraction=PEAK_ONLY_FRACTION))
    mesh, sampler = solved_problem(response).mesh, random_sampler(response)
    step_m = smallest_element_size(mesh) / 4
    for _ in 1:PEAK_SEARCH_STEPS
        for direction in AROUND
            moved = into_shape(mesh.shape, point .+ step_m .* direction, step_m)
            if signed_distance(mesh.shape, moved) > 1e-6 * step_m || (exclusion !== nothing && is_excluded(exclusion, moved))
                continue
            end
            sample = sample_random_stress(response, sampler, moved, (0.0, 0.0, 0.0))
            found_pa = sample === nothing ? 0.0 : measure(sample[2])
            if found_pa > stress_pa
                stress_pa, point = found_pa, moved
            end
        end
        step_m /= 2
    end
    return stress_pa, point
end

# `measure`가 가장 큰 자리의 응력을 모두 준다. 요소의 경계에서는 응력이 요소마다 다르므로 점이 놓인 요소를 모두 본다.
function random_place(response::RandomResponse, exclusion::Union{Nothing, StressExclusion}, measure)
    _, point = random_peak(response, exclusion, measure)
    problem, state = solved_problem(response), response.unit_response.loaded_state
    found = map(stress_positions_at(problem.mesh, point)) do source
        dofs, gradients = problem.element_dofs[source], shape_at(problem.mesh, source, point)[2]
        return random_stress(response, dofs, gradients, state === nothing ? nothing : displacement_gradient(element_displacement_matrix(state.u, dofs), gradients))
    end
    sample = sample_random_stress(response, random_sampler(response), point, (0.0, 0.0, 0.0))
    if sample !== nothing
        push!(found, sample[2])
    end
    return RandomPlace(argmax(measure, found), point)
end

harmful_places(response::RandomResponse, exclusion) =
    unique([random_place(response, exclusion, random_harm(sensitivity; slope=slope))
            for sensitivity in (is_steady_loaded(response) ? RANDOM_SENSITIVITIES : (0.0,)) for slope in (HARM_SLOPE, SMALL_CYCLE_HARM_SLOPE)])

function random_check(response::RandomResponse, change, exclusion::StressExclusion, refinement)
    used, half = used_exclusion(exclusion), with_half_damping(response)
    return RandomStressCheck(random_place(response, used, rms_stress), random_place(response, used, peak_stress), harmful_places(response, used), change, exclusion,
                             random_place(half, used, peak_stress), harmful_places(half, used), refinement)
end

"""
    check_random_stress(coarse, fine, singular_distance_m) -> (change, StressExclusion)

굵은 격자의 응답 `coarse`와 고운 격자의 응답 `fine`의 응력을 견준다. 이론 응력이 무한대인 자리를 빼는 방법은 `check_vibration_stress`와 같다.
"""
function check_random_stress(coarse::RandomResponse, fine::RandomResponse, singular_distance_m::Real)
    exclusion = StressExclusion(solved_problem(fine).mesh.shape, singular_distance_m)
    while true
        used, measures = used_exclusion(exclusion), random_measures(fine)
        peaks = [random_peak(fine, used, measure) for measure in measures]
        growths = [peak[1] / random_peak(coarse, used, measure)[1] - 1 for (peak, measure) in zip(peaks, measures)]
        if !any(exclude_vibration_spot!(exclusion, fine, peak[1], peak[2], growth) for (peak, growth) in zip(peaks, growths))
            return maximum(abs, growths), exclusion
        end
    end
end

# 1σ 응력, 일정한 응력을 더한 최대 응력, 피로에 나쁜 응력이 가장 큰 자리를 함께 나누는 값. 값마다 고른 격자의 최대를 1로 맞춘 뒤 큰 것을 고른다.
function balanced_measure(response::RandomResponse, exclusion::Union{Nothing, StressExclusion})
    measures = random_measures(response)
    sizes = [random_peak(response, exclusion, measure)[1] for measure in measures]
    return stress -> sizes[1] * maximum(one(stress) / size for (one, size) in zip(measures, sizes))
end

function restore_spot_stresses!(spots, known_count, response::RandomResponse)
    sampler = random_sampler(response)
    for position in (known_count + 1):length(spots)
        sample = sample_random_stress(response, sampler, spots[position].point, (0.0, 0.0, 0.0))
        spots[position] = ExcludedStress(spots[position].description, sample === nothing ? 0.0 : peak_stress(sample[2]), spots[position].point)
    end
    return spots
end

"""
    refine_random_stress(solve, response, change, exclusion; tolerance, max_refinements, max_dofs) -> (response, RandomStressCheck)

응력이 큰 자리의 요소만 나누며 응답을 다시 구한다 (`solve_stress_refined`). `solve(mesh)`는 그 격자의 응답을 준다.
1σ 응력, 일정한 응력을 더한 최대 응력, 피로에 나쁜 응력이 가장 큰 자리를 함께 나눈다.
"""
function refine_random_stress(solve, response::RandomResponse, change::Real, exclusion::StressExclusion; limits...)
    mesh, used, known_spots = solved_problem(response).mesh, used_exclusion(exclusion), length(exclusion.spots)
    measure = balanced_measure(response, used)
    result, refinement = solve_stress_refined(finer -> MeasuredRandom(finer === mesh ? response : solve(finer), measure), mesh, exclusion; limits...)
    refined = result.response
    restore_spot_stresses!(refinement.exclusion.spots, known_spots, refined)
    changes = stress_changes(refinement.steps)
    return refined, random_check(refined, isempty(changes) ? change : abs(changes[end]), refinement.exclusion, refinement)
end
