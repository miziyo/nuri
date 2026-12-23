# 결과의 판정: 구조는 최대 응력을 항복 강도와, 열전도는 가장 높은 온도를 허용 온도와 견준다. 그 값을 얼마나 믿을 수 있는지도 본다.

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

# 칸을 두 배로 키웠을 때 온도가 온도 범위의 이 비율보다 많이 바뀌면 믿기 어렵다고 알린다.
const LARGEST_TEMPERATURE_CHANGE = 0.02
# 들어온 열과 나간 열의 차이가 오간 열의 이 비율보다 크면 알린다.
const LARGEST_HEAT_IMBALANCE = 1e-3

function result_checks(result::NuriHeat3D.Heat3DCaseResult)
    if result.steady === nothing
        return [record("name" => "temperature_convergence", "status" => "unknown", "text" => "칸과 시간 간격을 바꿔 다시 풀어 보지 않았습니다.")]
    end
    return [temperature_check(result), heat_balance_check(result.steady)]
end

function temperature_check(result::NuriHeat3D.Heat3DCaseResult)
    change = NuriHeat3D.coarser_temperature_change(result)
    share = change.span_K > 0 ? change.largest_K / change.span_K : 0.0
    text = "칸의 크기를 두 배로 해서 다시 풀면 온도가 가장 많이 바뀐 곳에서 $(round(change.largest_K; sigdigits=2)) °C 바뀝니다 (온도 범위의 $(round(100 * share; sigdigits=2))%)."
    is_small = share <= LARGEST_TEMPERATURE_CHANGE
    if !is_small
        place_mm = join((string(round(1000 * value; digits=1)) for value in change.point), ", ")
        text *= " 그 자리는 ($(place_mm)) mm입니다. 자동 설정에서 mesh.surface_level을 1 늘려 다시 푸십시오."
    end
    return record("name" => "temperature_convergence", "status" => is_small ? "ok" : "warning", "text" => text, "highest_change_K" => change.highest_K)
end

function heat_balance_check(solution::NuriHeat3D.HeatSolution)
    heat_W, source_W = NuriHeat3D.boundary_heat(solution)
    flows_W = [heat_W; source_W]
    entering_W = sum(value for value in flows_W if value > 0; init=0.0)
    is_balanced = abs(sum(flows_W)) <= LARGEST_HEAT_IMBALANCE * max(entering_W, sum(abs, flows_W) / 2)
    text = is_balanced ? "들어온 열과 나간 열이 같습니다 ($(round(entering_W; sigdigits=4)) W)." :
           "들어온 열과 나간 열이 $(round(abs(sum(flows_W)); sigdigits=2)) W 다릅니다."
    return record("name" => "heat_balance", "status" => is_balanced ? "ok" : "warning", "text" => text)
end

"""
    judge_temperature(params, stored) -> JsonRecord

가장 높은 온도를 케이스의 `criteria.max_temperature` (K)와 견준다. 칸을 키웠을 때의 변화만큼 온도를 높여서 본다.

- `verdict`: `"ok"`, `"fail"`, `"unknown"` (허용 온도가 없거나 온도를 확인하지 못함).
- `limit_K`: 허용 온도. `margin_K`: 허용 온도까지 남은 온도. 없으면 `nothing`이다.
"""
function judge_temperature(params, stored)
    limit_K = get(get(params, "criteria", Dict()), "max_temperature", nothing)
    position = findfirst(entry -> entry["name"] == "max_temperature", stored["quantities"])
    if position === nothing
        return record("verdict" => "unknown", "limit_K" => limit_K, "margin_K" => nothing,
                      "reasons" => ["가장 높은 온도를 재지 않던 때의 결과입니다. 다시 풀면 판정합니다."])
    end
    highest_K = stored["quantities"][position]["value"]
    checks = get(stored, "checks", Any[])
    error_K = maximum((something(get(check, "highest_change_K", nothing), 0.0) for check in checks); init=0.0)
    doubts = [check["text"] for check in checks if check["status"] != "ok"]
    reasons = ["가장 뜨거운 곳은 $(celsius_text(highest_K)) °C입니다."]
    if limit_K === nothing
        push!(reasons, "허용 온도를 적으면 판정합니다 (criteria.max_temperature).")
        return record("verdict" => "unknown", "limit_K" => nothing, "margin_K" => nothing, "reasons" => reasons)
    end
    margin_K = limit_K - (highest_K + error_K)
    push!(reasons, margin_K >= 0 ? "허용 온도 $(celsius_text(limit_K)) °C까지 $(round(margin_K; sigdigits=3)) °C 남습니다 (온도의 오차를 더해서 잼)." :
                                   "허용 온도 $(celsius_text(limit_K)) °C를 $(round(-margin_K; sigdigits=3)) °C 넘습니다 (온도의 오차를 더해서 잼).")
    append!(reasons, ["온도를 확인하지 못해 판정하지 않습니다. 이유: $(text)" for text in first(doubts, 1)])
    verdict = !isempty(doubts) ? "unknown" : margin_K >= 0 ? "ok" : "fail"
    return record("verdict" => verdict, "limit_K" => limit_K, "margin_K" => margin_K, "reasons" => reasons)
end

celsius_text(value_K) = string(round(value_K - 273.15; digits=1))

"""
    judge(params, stored) -> JsonRecord 또는 nothing

케이스 `params`와 저장한 결과 `stored` (`result.json`)로 판정한다. 구조 정적 해석과 정상 열전도가 아니면 `nothing`이다.
정상 열전도는 `judge_temperature`가 판정한다.

- `verdict`: `"ok"` (여유가 기준보다 큼), `"fail"` (작음), `"unknown"` (항복 강도가 없거나, 최대 응력을 확인하지 못함).
- `safety_factor`: 항복 강도 / 최대 응력. 마지막으로 요소를 줄였을 때의 변화만큼 응력을 키워서 잰다.
- `required`: 케이스의 `criteria.safety_factor` (없으면 $(DEFAULT_SAFETY_FACTOR)).
"""
function judge(params, stored)
    solver = get(get(params, "case", Dict()), "solver", "")
    if solver == "heat3d_steady"
        return judge_temperature(params, stored)
    elseif solver != "solid3d_static"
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
