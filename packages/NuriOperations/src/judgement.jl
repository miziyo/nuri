# 구조 해석의 판정: 최대 응력이 항복 강도에 견주어 얼마나 여유가 있는지, 그 값을 얼마나 믿을 수 있는지.

const DEFAULT_SAFETY_FACTOR = 1.5

# 결과를 믿을 근거. 솔버마다 더한다. status는 ok (확인함), warning (믿기 어려움), unknown (확인하지 않음)이다.
result_checks(result) = JsonRecord[]

function result_checks(result::NuriSolid3D.StaticResult)
    refinement = result.stress_refinement
    if refinement === nothing
        return [record("name" => "stress_convergence", "status" => "unknown", "text" => "요소를 줄이며 최대 응력을 다시 재지 않았습니다. 요소 크기를 자동으로 두면 확인합니다.")]
    end
    changes = NuriSolid3D.stress_changes(refinement.steps)
    depends = !isempty(refinement.exclusion.spots) && NuriSolid3D.depends_on_distance(refinement.exclusion, refinement.steps[end].point)
    status = refinement.status == :converged && !depends ? "ok" : "warning"
    found = [record("name" => "stress_convergence", "status" => status, "text" => refinement.reason, "change" => isempty(changes) ? nothing : abs(changes[end]))]
    if depends
        push!(found, record("name" => "excluded_stress", "status" => "warning", "text" => "최대 응력이 뺀 구역의 경계에 있습니다. 뺀 거리에 따라 값이 달라집니다."))
    end
    return found
end

"""
    judge(params, stored) -> JsonRecord 또는 nothing

케이스 `params`와 저장한 결과 `stored` (`result.json`)로 판정한다. 구조 정적 해석이 아니면 `nothing`이다.

- `verdict`: `"ok"` (여유가 기준보다 큼), `"fail"` (작음), `"unknown"` (항복 강도가 없거나, 최대 응력을 확인하지 못함).
- `safety_factor`: 항복 강도 / 최대 응력. 마지막으로 요소를 줄였을 때의 변화만큼 응력을 키워서 잰다.
- `required`: 케이스의 `criteria.safety_factor` (없으면 $(DEFAULT_SAFETY_FACTOR)).
"""
function judge(params, stored)
    if get(get(params, "case", Dict()), "solver", "") != "solid3d_static"
        return nothing
    end
    amount(name) = (position = findfirst(entry -> entry["name"] == name, stored["quantities"]); position === nothing ? nothing : stored["quantities"][position]["value"])
    required = get(get(params, "criteria", Dict()), "safety_factor", DEFAULT_SAFETY_FACTOR)
    strength_pa = get(get(params, "material", Dict()), "yield_strength", nothing)
    stress_pa = amount("max_von_mises")
    checks = get(stored, "checks", Any[])
    change = maximum((something(get(check, "change", nothing), 0.0) for check in checks); init=0.0)
    # 확인하지 않은 최대 응력에는 이론 응력이 무한대인 자리의 값이 들어 있을 수 있다. 그래서 어느 쪽으로도 판정하지 않는다.
    is_doubtful = isempty(checks) || any(check -> check["status"] != "ok", checks)
    reasons = String[]
    margin = strength_pa === nothing || stress_pa === nothing ? nothing : stress_pa > 0 ? strength_pa / (stress_pa * (1 + change)) : Inf
    if margin === nothing
        push!(reasons, "재질의 항복 강도가 없어 판정하지 못합니다. material.yield_strength를 적으십시오.")
    else
        push!(reasons, "항복 강도 $(megapascal(strength_pa)) MPa는 최대 응력 $(megapascal(stress_pa)) MPa의 $(round(margin; sigdigits=3))배입니다" *
                       (change > 0 ? " (응력의 오차 $(round(100 * change; sigdigits=2))%를 더해서 잼)." : "."))
    end
    if is_doubtful
        push!(reasons, "최대 응력을 확인하지 못해 판정하지 않습니다. 이유: " * (isempty(checks) ? "근거가 없는 옛 결과입니다." : first(check["text"] for check in checks if check["status"] != "ok")))
    end
    spot_count = count(entry -> startswith(entry["name"], "excluded_von_mises"), stored["quantities"])
    if spot_count > 0
        push!(reasons, "이론 응력이 무한대인 자리 $(spot_count)곳의 응력은 판정에 넣지 않았습니다. 그 자리는 따로 확인하십시오.")
    end
    buckling = amount("buckling_load_factor")
    if buckling !== nothing
        push!(reasons, "하중을 $(round(buckling; sigdigits=3))배로 키우면 좌굴합니다.")
    end
    buckles = buckling !== nothing && 0 < buckling < required
    verdict = buckles ? "fail" : margin === nothing || is_doubtful ? "unknown" : margin < required ? "fail" : "ok"
    return record("verdict" => verdict, "safety_factor" => margin === nothing || isfinite(margin) ? margin : nothing, "required" => required, "reasons" => reasons)
end

megapascal(value_pa) = round(value_pa / 1e6; sigdigits=4)
