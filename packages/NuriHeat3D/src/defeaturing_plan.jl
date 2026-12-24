# 영향 기준 defeaturing 판단: 특징을 지운 형상에서 영향을 추정하고, 영향이 작고 추정을 믿을 수 있는 특징만 지운다.
# 원칙: 크기로 지우지 않고 영향으로 지운다. 모르면 지우지 않는다.

"""
    DefeaturingPlan

판단 결과.

- `features`: 찾은 특징 모두 (`NuriGeometry.FeatureRecord`). 번호는 목록의 차례다. `sample_spacing_m`: 특징을 찾은 표본 격자의 간격.
- `removed`: 지운 특징 (추천만이면 지울 후보), `kept`: 남길 특징 번호 (보호된 특징 포함).
- `impacts`: 마지막 반복에서 추정한 특징별 영향 (`FeatureImpactEstimate`).
- `shape`: 지운 형상 (지운 것이 없으면 원래 형상). `applied`: 실제로 지웠는지 (추천만이면 거짓).
- `iterations`: 지움 → 추정 → 되살림 반복 횟수. `total_relative_bound`: 지운 특징 상대 영향 상한의 합.
"""
struct DefeaturingPlan
    features::Vector{FeatureRecord}
    sample_spacing_m::Float64
    removed::Vector{Int}
    kept::Vector{Int}
    impacts::Dict{Int, FeatureImpactEstimate}
    shape::Shape
    applied::Bool
    iterations::Int
    total_relative_bound::Float64
end

"""
    plan_defeaturing_by_impact!(log, problem, goal, scan; mesh, tolerance=0.01, mode="auto", max_iterations=4)
        -> DefeaturingPlan

1. 보호되지 않은 특징을 모두 지운 형상 Ω₀에서 u₀, z₀를 푼다 (`mesh(shape)`가 옥트리를 만든다).
2. 특징마다 `feature_impact`로 R과 상한 |R| + E(u₀)E(z₀)/k를 구한다.
3. 남김: 추정을 믿을 수 없거나 상대 상한 ≥ `tolerance`인 특징.
   나머지는 상한이 작은 순서로 더해, 합 (누적 상한)이 `tolerance`보다 작은 동안만 지운다.
4. 남긴 특징이 생기면 그 특징을 되살린 Ω₀로 1부터 다시 한다 (특징끼리 영향이 섞이므로).
5. 마지막 판단은 `NuriGeometry.plan_defeaturing!`에 맡긴다. 특징마다 넘기는 추정 영향은 누적 상대 상한이다
   (지운 특징 모두의 영향 합이 문턱 안이라는 보장). `"auto"`는 `AUTO_DEFEATURING_VALIDATED`가 참일 때만 지운다.

특징마다 R, 나머지, 상한을 `feature.N.impact` 기록으로 남긴다.
"""
function plan_defeaturing_by_impact!(log::NuriCore.DecisionLog, problem::HeatProblem3D, goal::RegionAverageTemperature,
                                     scan::FeatureScan; mesh, tolerance::Real=0.01, mode::AbstractString="auto",
                                     max_iterations::Integer=4)
    if mode ∉ DEFEATURING_MODES
        throw(ArgumentError("defeaturing mode must be one of $(DEFEATURING_MODES), got $(repr(mode))"))
    end
    if tolerance <= 0
        throw(ArgumentError("tolerance must be positive, got $(tolerance)"))
    end
    removed = [feature.id for feature in scan.features if !feature.protected]
    estimates = Dict{Int, FeatureImpactEstimate}()
    reference = reference_temperature(problem)
    iterations = 0
    cumulative = Dict{Int, Float64}()
    restored_bounds = Dict{Int, Float64}()
    while mode != "off" && iterations < max_iterations && !isempty(removed)
        iterations += 1
        defeatured_shape = accelerate_shape(defeature(scan, removed))
        defeatured_problem = with_shape(problem, defeatured_shape)
        space = Q1Space(defeatured_problem, mesh(defeatured_shape))
        solution = solve_steady(defeatured_problem, space)
        evaluation = evaluate_goal(goal, solution; reference_K=reference)
        linear_problem = with_linear_radiation(problem, space, solution.temperature_K, minimum(space.element_sizes) / 4)
        for feature_id in removed
            estimates[feature_id] = feature_impact(linear_problem, evaluation, scan, scan.features[feature_id], space,
                                                   solution.temperature_K)
        end
        candidates = [feature_id for feature_id in removed
                      if estimates[feature_id].reliable && estimates[feature_id].relative_bound < tolerance]
        sort!(candidates; by=feature_id -> estimates[feature_id].relative_bound)
        empty!(cumulative)
        accepted = Int[]
        total = 0.0
        for feature_id in candidates
            total += estimates[feature_id].relative_bound
            cumulative[feature_id] = total
            if total < tolerance
                push!(accepted, feature_id)
            end
        end
        if length(accepted) == length(removed)
            break
        end
        for feature_id in candidates
            if feature_id ∉ accepted
                restored_bounds[feature_id] = cumulative[feature_id]
            end
        end
        removed = accepted
    end
    impacts = Dict{Int, NuriGeometry.FeatureImpact}()
    for (feature_id, estimate) in estimates
        if estimate.reliable
            # 마지막 반복의 누적 상한. 앞 반복에서 되살린 특징은 되살릴 때의 누적 상한 (문턱 이상)을 쓴다.
            bound = get(cumulative, feature_id, get(restored_bounds, feature_id, estimate.relative_bound))
            impacts[feature_id] = NuriGeometry.FeatureImpact(bound, true)
        else
            impacts[feature_id] = NuriGeometry.FeatureImpact(0.0, false)
        end
    end
    for feature_id in sort!(collect(keys(estimates)))
        estimate = estimates[feature_id]
        text = "R = $(round(estimate.estimate_K; sigdigits=3)) K ($(percent_text(estimate.relative_estimate))), " *
               "나머지 상한 $(round(estimate.remainder_bound_K; sigdigits=3)) K, 상대 상한 $(percent_text(estimate.relative_bound))"
        if !estimate.reliable
            text *= "; 믿을 수 없음: $(estimate.reason)"
        end
        push!(log, NuriCore.SettingDecision("feature.$(feature_id).impact", estimate.relative_estimate, :auto, text;
                                            estimate=estimate.relative_bound))
    end
    applied = false
    if mode == "auto" && NuriGeometry.AUTO_DEFEATURING_VALIDATED
        decided = plan_defeaturing!(log, scan, mode; impacts=impacts, impact_threshold=tolerance)
        applied = !isempty(decided)
        removed = decided
    elseif mode == "off"
        push!(log, NuriCore.SettingDecision("defeaturing.mode", "off", :user, "사용자가 defeaturing을 끔"))
        removed = Int[]
    else
        if mode == "auto"
            push!(log, NuriCore.SettingDecision("defeaturing.mode", "suggest", :auto,
                "자동 지우기는 함정 벤치마크를 통과하기 전이라 추천만 합니다"))
        end
        record_suggestions!(log, scan, removed, impacts, tolerance)
    end
    kept = sort!(setdiff([feature.id for feature in scan.features], removed))
    final_shape = applied ? defeature(scan, removed) : problem.shape
    total_bound = isempty(removed) ? 0.0 : maximum(get(cumulative, feature_id, 0.0) for feature_id in removed)
    return DefeaturingPlan(scan.features, scan.grid.spacing_m, sort(removed), kept, estimates, final_shape, applied, iterations, total_bound)
end

# 추천 모드의 기록: 영향 기준을 통과한 특징만 지울 후보로, 나머지는 남김과 이유를 적는다.
function record_suggestions!(log, scan, candidates, impacts, tolerance)
    for feature in scan.features
        name = "feature.$(feature.id)"
        description = NuriGeometry.feature_description(feature)
        impact = get(impacts, feature.id, nothing)
        estimate = impact === nothing ? nothing : impact.estimate
        if feature.protected
            push!(log, NuriCore.SettingDecision(name, "keep", :auto, "$(description); 남김: $(feature.protection_reason)"))
        elseif feature.id in candidates
            push!(log, NuriCore.SettingDecision(name, "remove", :suggest,
                "$(description); 지울 후보: 누적 영향 상한 $(percent_text(impact.estimate)) < 문턱 $(percent_text(tolerance))";
                estimate=estimate))
        elseif impact === nothing || !impact.reliable
            push!(log, NuriCore.SettingDecision(name, "keep", :auto, "$(description); 남김: 영향 추정을 믿을 수 없음";
                estimate=estimate))
        else
            push!(log, NuriCore.SettingDecision(name, "keep", :auto,
                "$(description); 남김: 영향 상한 $(percent_text(impact.estimate)) ≥ 문턱 $(percent_text(tolerance))";
                estimate=estimate))
        end
    end
    return log
end

percent_text(value::Real) = isfinite(value) ? "$(round(100 * value; sigdigits=2))%" : "알 수 없음"
