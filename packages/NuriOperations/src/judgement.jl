# 결과의 판정: 구조는 (흔들릴 때도) 최대 응력을 항복 강도와, 열전도는 가장 높은 온도를 허용 온도와, 고유 진동은 고유 진동수를 흔드는 진동수와, 내부 유동은 압력 강하를 허용 압력 강하와 견준다. 그 값을 얼마나 믿을 수 있는지도 본다.

const DEFAULT_SAFETY_FACTOR = 1.5
# 영구 변형을 풀었을 때 넘으면 안 되는 소성 변형률: EN 1993-1-5 C.8의 추천값 (강구조에서 당겨지는 곳)
const DEFAULT_PLASTIC_LIMIT = 0.05

# 결과를 믿을 근거. 솔버마다 더한다. status는 ok (확인함), warning (믿기 어려움), unknown (확인하지 않음)이다.
result_checks(result) = JsonRecord[]

function result_checks(result::NuriSolid3D.StaticResult)
    refinement = result.stress_refinement
    if refinement === nothing
        return [record("name" => "stress_convergence", "status" => "unknown", "text" => "요소를 줄이며 최대 응력을 다시 재지 않았습니다. 요소 크기를 자동으로 두면 확인합니다.")]
    end
    if result.solution.history !== nothing
        return yielding_checks(result)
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

# 금속의 영구 변형을 푼 결과. 탄성으로 푼 최대 응력 대신 두 격자의 변위와 영구 변형을 견준 값을 본다.
function yielding_checks(result::NuriSolid3D.StaticResult)
    position = findlast(decision -> decision.name == "mesh.plastic_dofs", result.decisions.decisions)
    if position === nothing
        return [record("name" => "plastic_convergence", "status" => "unknown", "text" => "격자 하나로만 풀어서 영구 변형이 격자에 따라 달라지는지 확인하지 못했습니다.")]
    end
    decision = result.decisions.decisions[position]
    status = decision.estimate <= NuriSolid3D.PLASTIC_CHANGE_LIMIT ? "ok" : "warning"
    found = [record("name" => "plastic_convergence", "status" => status, "text" => decision.reason, "change" => decision.estimate)]
    exclusion = result.stress_refinement.exclusion
    strain, point = NuriSolid3D.largest_plastic_strain(result.solution, exclusion)
    if strain > 0 && !isempty(exclusion.spots) && NuriSolid3D.depends_on_distance(exclusion, point)
        push!(found, record("name" => "excluded_stress", "status" => "warning", "text" => "최대 영구 변형이 뺀 구역의 경계에 있습니다. 뺀 거리에 따라 값이 달라집니다."))
    end
    return found
end

# 칸을 두 배로 키웠을 때 온도가 온도 범위의 이 비율보다 많이 바뀌면 믿기 어렵다고 알린다.
const LARGEST_TEMPERATURE_CHANGE = 0.02
# 들어온 열과 나간 열의 차이가 오간 열의 이 비율보다 크면 알린다.
const LARGEST_HEAT_IMBALANCE = 1e-3

function result_checks(result::NuriHeat3D.Heat3DCaseResult)
    last_check = result.steady === nothing ? time_step_check(result.time_step_change) : heat_balance_check(result.steady)
    return [temperature_check(result), last_check]
end

function time_step_check(change)
    if change === nothing
        return record("name" => "time_step", "status" => "unknown", "text" => "시간 간격을 바꿔 다시 풀어 보지 않았습니다. time.time_step을 자동으로 두면 확인합니다.")
    end
    share = NuriHeat3D.change_share(change)
    text = "시간 간격 $(round(change.time_step_s; sigdigits=3))초를 두 배로 해서 다시 풀면 온도가 많아야 $(round(change.largest_K; sigdigits=2)) °C 바뀝니다 (온도 범위의 $(round(100 * share; sigdigits=2))%, 처음 10%의 시간은 뺌)."
    is_missed = NuriHeat3D.misses_change(change)
    is_small = share <= LARGEST_TEMPERATURE_CHANGE && !is_missed
    if is_missed
        text *= " 간격이 조건의 가장 짧은 변화 ($(round(change.shortest_change_s; sigdigits=3))초)의 절반보다 길어서 그 변화를 놓쳤을 수 있습니다."
    end
    if !is_small
        text *= " 자동 설정에서 time.time_step을 줄여 다시 푸십시오."
    end
    return record("name" => "time_step", "status" => is_small ? "ok" : "warning", "text" => text, "highest_change_K" => change.largest_K)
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

가장 높은 온도 (비정상이면 전체 시간에서)를 케이스의 `criteria.max_temperature` (K)와 견준다. 칸과 시간 간격을 키웠을 때의 변화만큼 온도를 높여서 본다.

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
    error_K = sum((something(get(check, "highest_change_K", nothing), 0.0) for check in checks); init=0.0)
    doubts = [check["text"] for check in checks if check["status"] != "ok"]
    moment = findfirst(entry -> entry["name"] == "max_temperature_time", stored["quantities"])
    when = moment === nothing ? "" : " ($(round(stored["quantities"][moment]["value"]; sigdigits=4))초일 때)"
    reasons = ["가장 뜨거운 곳은 $(celsius_text(highest_K)) °C입니다$(when)."]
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

function result_checks(result::NuriSolid3D.ModalCaseResult)
    # 솔버가 한도 (analysis.frequency_tolerance)와 견주어 적은 판단을 읽는다.
    decided(name) = [decision for decision in result.decisions.decisions if decision.name == name]
    is_far = any(is_warning, decided("mesh.element_size.final"))
    text = "요소를 $(NuriSolid3D.SIZE_CHECK_RATIO)배 크게 해서 다시 풀면 진동수가 많아야 $(round(100 * result.frequency_change; sigdigits=2))% 바뀝니다."
    if is_far
        text *= " 한도 (analysis.frequency_tolerance)보다 큽니다. 요소 크기를 줄이거나 mesh.max_dofs를 늘려 다시 푸십시오."
    end
    found = [record("name" => "frequency_convergence", "status" => is_far ? "warning" : "ok", "text" => text, "change" => result.frequency_change)]
    is_assembly = isa(result.modal.problem, NuriSolid3D.SolidAssembly)
    if any(is_warning, decided("result.rigid_modes")) || !isempty(decided("result.loose_part"))
        places = is_assembly ? "고정이나 접촉이 모자라" : "고정이 모자라"
        push!(found, record("name" => "supports", "status" => "warning",
                            "text" => "$(places) 부품이 통째로 움직일 수 있습니다. 고정한 면과 방향$(is_assembly ? ", 접촉의 종류" : "")를 확인하십시오."))
    end
    unstable = decided("result.unstable_modes")
    if !isempty(unstable)
        push!(found, record("name" => "stability", "status" => "warning",
                            "text" => "이 빠르기로 돌면 진동이 저절로 커지는 모드가 $(only(unstable).value)개 있습니다. 도는 빠르기를 바꾸거나 축의 두 방향 강성을 같게 하십시오."))
    end
    if is_assembly
        append!(found, joint_checks(result.decisions.decisions))
    end
    return found
end

# 고유 진동을 구한 조립품: 이은 자리와 일정한 하중의 상태.
function joint_checks(decisions)
    found = Any[]
    open_pairs = [chopprefix(decision.name, "contact.") for decision in decisions if startswith(decision.name, "contact.") && decision.value == "open"]
    if !isempty(open_pairs)
        push!(found, record("name" => "joints", "status" => "warning",
                            "text" => "서로 밀지 않아 잇지 않고 푼 자리가 있습니다: $(join(open_pairs, ", ")). 볼트로 조이거나 누르는 하중을 정하십시오. 떨어지지 않는 자리면 접촉을 붙임으로 바꾸십시오."))
    end
    if any(decision -> decision.name == "result.load_stiffening" && is_warning(decision), decisions)
        push!(found, record("name" => "load_stiffening", "status" => "warning", "text" => "일정한 하중이 진동수를 많이 바꾸는데, 그 효과를 넣지 않고 풀었습니다. 진동수가 부정확할 수 있습니다."))
    end
    return found
end


function result_checks(result::NuriSolid3D.ContactCaseResult)
    decided(name) = [decision for decision in result.decisions.decisions if decision.name == name]
    ratio = NuriSolid3D.SIZE_CHECK_RATIO
    is_far = any(is_warning, decided("mesh.element_size.final"))
    text = "요소를 $(ratio)배 크게 해서 다시 풀면 최대 변위가 $(round(100 * result.displacement_change; sigdigits=2))% 바뀝니다."
    found = [record("name" => "displacement_convergence", "status" => is_far ? "warning" : "ok",
                    "change" => result.displacement_change,
                    "text" => is_far ? "$(text) 한도 (analysis.displacement_tolerance)보다 큽니다. 요소 크기를 줄이거나 mesh.max_dofs를 늘려 다시 푸십시오." : text)]
    parts = result.solution.parts
    # 영구 변형을 푼 부품은 항복한 뒤에 응력이 거의 늘지 않으므로 응력 대신 영구 변형을 본다.
    yields = [part.problem.yield_curve !== nothing for part in parts]
    if !all(yields)
        change, position = findmax(ifelse.(yields, 0.0, NuriSolid3D.part_stress_changes(result.stresses)))
        stress_text = "요소를 $(ratio)배 크게 해서 다시 풀면 최대 응력이 많아야 $(round(100 * change; sigdigits=2))% 바뀝니다 (부품 $(parts[position].name))."
        is_small = change <= NuriSolid3D.LARGEST_CONTACT_STRESS_CHANGE
        push!(found, record("name" => "stress_convergence", "status" => is_small ? "ok" : "warning", "change" => change,
                            "text" => is_small ? stress_text : "$(stress_text) 부품의 모서리나 접촉이 끝나는 자리의 응력은 요소를 줄일수록 커질 수 있습니다."))
    end
    if any(yields)
        change, position = findmax(NuriSolid3D.plastic_strain_change.(parts, result.stresses))
        is_small = change <= NuriSolid3D.PLASTIC_CHANGE_LIMIT
        push!(found, record("name" => "plastic_convergence", "status" => is_small ? "ok" : "warning", "change" => change,
                            "text" => "요소를 $(ratio)배 크게 해서 다시 풀면 가장 큰 영구 변형률이 많아야 $(round(100 * change; sigdigits=2))% 바뀝니다 (부품 $(parts[position].name))."))
    end
    strained = [split(decision.name, ".")[2] for decision in result.decisions.decisions if endswith(decision.name, ".large_strain")]
    if !isempty(strained)
        push!(found, record("name" => "small_strain", "status" => "warning", "text" => "영구 변형이 큰 부품이 있습니다: $(join(strained, ", ")). 작은 변형으로 풀었으므로 결과가 틀릴 수 있습니다."))
    end
    if !isempty(decided("result.loose_part"))
        push!(found, record("name" => "supports", "status" => "warning", "text" => "고정과 접촉이 막지 못하는 방향으로 움직인 부품이 있습니다. 고정이나 접촉을 더하십시오."))
    end
    turned = [string(decision.value) for decision in decided("result.large_rotation")]
    if !isempty(turned)
        push!(found, record("name" => "small_rotation", "status" => "warning", "text" => "많이 돌아간 부품이 있습니다: $(join(turned, ", ")). 작은 변형으로 풀었으므로 결과가 틀릴 수 있습니다. 마찰과 볼트가 없으면 analysis.geometric_nonlinearity를 \"on\"으로 적어 다시 푸십시오."))
    end
    return found
end

const DEFAULT_FREQUENCY_MARGIN = 0.2

"""
    judge_vibration(params, stored) -> JsonRecord

고유 진동수가 부품을 흔드는 진동수 `criteria.avoid_frequency` (Hz)에서 충분히 떨어져 있는지 본다. 진동수의 오차만큼 가깝게 본다.
도는 부품은 서 있는 사람이 보는 진동수 (`standing_frequency_k`)를 쓴다. 이 값이 1초에 도는 횟수와 같으면 임계 속도다.

- `verdict`: `"ok"`, `"fail"`, `"unknown"` (흔드는 진동수가 없거나, 진동수를 확인하지 못했거나, 그 진동수보다 높은 모드를 구하지 않음).
- `avoid_Hz`: 흔드는 진동수. `required`: 떨어져야 하는 비율 (기본 $(DEFAULT_FREQUENCY_MARGIN)). `nearest_mode`: 가장 가까운 모드의 번호. `distance`: 그 모드까지의 비율.
"""
function judge_vibration(params, stored)
    criteria = get(params, "criteria", Dict())
    avoid_hz = get(criteria, "avoid_frequency", nothing)
    required = get(criteria, "frequency_margin", DEFAULT_FREQUENCY_MARGIN)
    values_of(pattern) = [entry["value"] for entry in stored["quantities"] if occursin(pattern, entry["name"])]
    solved_hz = values_of(r"^frequency_\d+$")
    turns_hz = sum(values_of(r"^turns$"); init=0.0)
    frequencies_hz = turns_hz == 0 ? solved_hz : values_of(r"^standing_frequency_\d+$")
    if avoid_hz === nothing || isempty(frequencies_hz)
        reason = isempty(frequencies_hz) ? "구한 진동수가 없습니다." : "부품을 흔드는 진동수를 적으면 판정합니다 (criteria.avoid_frequency)."
        return record("verdict" => "unknown", "avoid_Hz" => avoid_hz, "required" => required, "nearest_mode" => nothing, "distance" => nothing, "reasons" => [reason])
    end
    checks = get(stored, "checks", Any[])
    change = maximum((something(get(check, "change", nothing), 0.0) for check in checks); init=0.0)
    distances = [max(abs(value_hz - avoid_hz) - change * max(value_hz, turns_hz), 0.0) / avoid_hz for value_hz in frequencies_hz]
    distance, nearest = findmin(distances)
    reasons = ["가장 가까운 고유 진동수는 $(nearest)번 $(round(frequencies_hz[nearest]; sigdigits=4)) Hz입니다. 흔드는 진동수 $(round(avoid_hz; sigdigits=4)) Hz에서 $(round(100 * distance; sigdigits=3))% 떨어져 있습니다 (진동수의 오차를 뺌)."]
    doubts = isempty(checks) ? ["근거가 없는 옛 결과입니다. 다시 풀면 확인합니다."] : [check["text"] for check in checks if check["status"] != "ok"]
    append!(reasons, ["진동수를 확인하지 못해 판정하지 않습니다. 이유: $(text)" for text in first(doubts, 1)])
    # 구한 것보다 높은 모드가 흔드는 진동수 가까이에 있을 수 있다. 축이 휘는 모드는 서 있는 사람에게 도는 횟수만큼 낮게 보일 수 있다.
    is_covered = maximum(solved_hz) - turns_hz >= avoid_hz * (1 + required)
    verdict = !isempty(doubts) ? "unknown" : distance < required ? "fail" : is_covered ? "ok" : "unknown"
    if verdict == "unknown" && isempty(doubts)
        push!(reasons, "구한 진동수가 모두 흔드는 진동수보다 낮습니다. 그 근처의 모드를 보려면 구할 진동수의 개수 (analysis.mode_count)를 늘려 다시 푸십시오.")
    end
    return record("verdict" => verdict, "avoid_Hz" => avoid_hz, "required" => required, "nearest_mode" => nearest, "distance" => distance, "reasons" => reasons)
end

const MODE_RANGE_TEXT = "진동 모양이 너무 많아 다 넣지 못했습니다. 높은 진동수의 값은 부정확할 수 있습니다. 진동수의 범위를 줄이십시오."
const EXCLUDED_EDGE_TEXT = "최대 응력이 뺀 구역의 경계에 있습니다. 뺀 거리에 따라 값이 달라집니다."
# 요소를 크게 했을 때 흔들리는 최대 응력이 이 비율보다 많이 바뀌면 믿기 어렵다고 알린다.
const LARGEST_VIBRATION_STRESS_CHANGE = 0.15
# 두 격자의 오차가 우연히 비슷하면 변화가 실제 오차보다 작다. 구멍 가장자리의 응력은 CalculiX와 2~4% 다르다 (보고서 183). 그래서 오차를 이보다 작게 보지 않는다.
const SMALLEST_VIBRATION_STRESS_ERROR = 0.05
# 최대 응력 근처의 요소를 나눴을 때의 같은 값. 구멍 가장자리의 응력은 CalculiX와 0.4% 다르다 (보고서 188).
const SMALLEST_REFINED_STRESS_ERROR = 0.03

# 요소를 나눴으면 나누기가 끝까지 수렴해야 한다. 한도에서 멈춘 응력은 아직 정해지지 않은 값이다. 나누지 않았으면 두 격자의 차이로 본다.
is_stress_settled(change, refinement) = refinement === nothing || length(refinement.steps) == 1 ? change <= LARGEST_VIBRATION_STRESS_CHANGE : refinement.status == :converged

function result_checks(result::NuriSolid3D.HarmonicCaseResult)
    decided(name) = [decision for decision in result.decisions.decisions if decision.name == name]
    percent(value) = "$(round(100 * value; sigdigits=2))%"
    ratio = NuriSolid3D.SIZE_CHECK_RATIO
    is_far = any(is_warning, decided("mesh.element_size.final"))
    text = "요소를 $(ratio)배 크게 해서 다시 풀면 공진 진동수와 가장 큰 변위가 많아야 $(percent(result.response_change)) 바뀝니다."
    if is_far
        text *= " 한도 (analysis.response_tolerance)보다 큽니다. 요소 크기를 줄이거나 mesh.max_dofs를 늘려 다시 푸십시오."
    end
    found = [record("name" => "response_convergence", "status" => is_far ? "warning" : "ok", "text" => text)]
    if any(is_warning, decided("analysis.mode_count"))
        push!(found, record("name" => "mode_range", "status" => "warning", "text" => MODE_RANGE_TEXT))
    end
    check = result.stress_check
    if check === nothing
        append!(found, assembly_shaking_checks(result, decided))
    else
        push!(found, stress_convergence_check(check))
        if is_at_excluded_edge(check)
            push!(found, record("name" => "excluded_stress", "status" => "warning", "text" => EXCLUDED_EDGE_TEXT))
        end
    end
    half_pa = check === nothing ? maximum(part -> part.check.half_damping_stress_pa, result.parts) : check.half_damping_stress_pa
    push!(found, damping_check(result.response.damping_ratio, half_pa, decided("analysis.damping_ratio")))
    if result.has_steady_load && check !== nothing
        push!(found, steady_stress_check(result))
    end
    return found
end

# 요소의 크기를 바꿨을 때 최대 응력이 얼마나 바뀌는지. `change`는 판정에 쓰는 응력의 오차다.
function stress_convergence_check(check)
    percent(value) = "$(round(100 * value; sigdigits=2))%"
    steps = check.refinement === nothing ? 0 : length(check.refinement.steps) - 1
    is_small = is_stress_settled(check.change, check.refinement)
    error = max(check.change, steps > 0 ? SMALLEST_REFINED_STRESS_ERROR : SMALLEST_VIBRATION_STRESS_ERROR)
    stress_text = steps > 0 ? "최대 응력 근처의 요소를 $(steps)번 나눴습니다. 마지막으로 나눌 때 최대 응력이 $(percent(check.change)) 바뀌었습니다." :
                  "요소를 $(NuriSolid3D.SIZE_CHECK_RATIO)배 크게 하면 최대 응력이 $(percent(check.change)) 바뀝니다."
    stress_text *= " 판정할 때는 응력의 오차를 $(percent(error))로 봅니다."
    if !is_small
        stress_text *= " 응력이 아직 정해지지 않았습니다. 자동 설정에서 요소의 크기를 줄이거나 mesh.max_dofs를 늘려 다시 푸십시오."
    end
    return record("name" => "stress_convergence", "status" => is_small ? "ok" : "warning", "text" => stress_text, "change" => error)
end

# 일정한 하중의 응력과 합친 값. `judge_shaking`이 항복은 `total_Pa`로, 피로는 `pairs`로 판정한다.
function steady_stress_check(result)
    combined = result.stress_check.combined
    if combined === nothing
        text = "일정한 하중의 응력을 최대 응력에 넣지 않았습니다. 자동 설정에서 analysis.load_stress를 자동으로 두고 다시 푸십시오."
        return record("name" => "steady_stress", "status" => "unknown", "text" => text)
    end
    total_pa = combined.highest.stress.total_pa
    return record("name" => "steady_stress", "status" => "ok", "text" => "일정한 하중의 응력을 더한 최대 응력은 $(megapascal(total_pa)) MPa입니다. 항복과 피로를 판정할 때 이 응력을 넣었습니다.",
                  combined_entries(combined)...)
end

# 판정이 읽는 합친 응력의 열쇠 (`stored_stresses`).
function combined_entries(combined::NuriSolid3D.CombinedStress)
    pairs_of(pairs) = [record("amplitude_Pa" => pair.stress.amplitude_pa, "mean_Pa" => pair.stress.mean_pa, "frequency_Hz" => pair.frequency_hz) for pair in pairs]
    return ("total_Pa" => combined.highest.stress.total_pa, "pairs" => pairs_of(combined.pairs),
            "half_damping_total_Pa" => combined.half_damping_highest.stress.total_pa, "half_damping_pairs" => pairs_of(combined.half_damping_pairs))
end

# 판정에 쓰는 응력 가운데 하나라도 뺀 영역의 바로 바깥에 있으면 참. 흔들리는 응력, 합친 응력, 피로에 나쁜 응력은 자리가 서로 다를 수 있다.
function is_at_excluded_edge(check::NuriSolid3D.VibrationStressCheck)
    combined = check.combined
    pairs = combined === nothing ? NuriSolid3D.StressPair[] :
            [combined.highest; combined.pairs; combined.half_damping_highest; combined.half_damping_pairs]
    points = [check.point; [pair.point for pair in pairs]]
    return !isempty(check.exclusion.spots) && any(point -> NuriSolid3D.depends_on_distance(check.exclusion, point), points)
end

# 조립품: 부품마다의 응력과 오차, 이음이 버티는지, 일정한 하중이 진동수를 많이 바꾸는지.
function assembly_shaking_checks(result, decided)
    changes = [max(part.total_change, part.fatigue_change) for part in result.parts]
    change, weakest = findmax(changes)
    refined = [(part.name, length(part.check.refinement.steps) - 1) for part in result.parts if part.check.refinement !== nothing && length(part.check.refinement.steps) > 1]
    text = isempty(refined) ? "요소를 $(NuriSolid3D.SIZE_CHECK_RATIO)배 크게 하면" :
           "최대 응력 근처의 요소를 나눴습니다 ($(join(["$(name) $(count)번" for (name, count) in refined], ", "))). 요소의 크기를 마지막으로 바꿀 때"
    text *= " 부품의 최대 응력이 많아야 $(round(100 * change; sigdigits=2))% 바뀝니다 (부품 $(result.parts[weakest].name))."
    is_small = all(part -> is_stress_settled(part.check.change, part.check.refinement), result.parts)
    found = [record("name" => "part_stress_convergence", "status" => is_small ? "ok" : "warning",
                    "text" => is_small ? text : "$(text) 응력이 아직 정해지지 않은 부품은 그 변화의 $(UNSETTLED_ERROR_FACTOR)배를 오차로 보고도 견딜 때만 견딘다고 판정합니다.",
                    "parts" => part_stress_record.(result.parts))]
    if !isempty(decided("result.overloaded_contact"))
        push!(found, record("name" => "joints", "status" => "warning", "text" => "크게 흔들릴 때 맞닿은 자리가 떨어지거나 미끄러질 만큼 힘을 받습니다. 볼트를 더 조이거나 흔드는 하중을 줄이십시오."))
    end
    if any(is_warning, decided("result.load_stiffening"))
        text = NuriSolid3D.solved_problem(result.response).loaded_parts === nothing ? "일정한 하중이 진동수를 많이 바꾸는데, 그 효과를 넣지 않고 풀었습니다. 응답이 부정확할 수 있습니다." :
               "일정한 하중이 부품을 눌러 진동수를 많이 낮춥니다. 일정한 하중의 응력이 실제보다 작게 나올 수 있습니다."
        push!(found, record("name" => "load_stiffening", "status" => "warning", "text" => text))
    end
    return found
end

function part_stress_record(part::NuriSolid3D.PartVibration)
    check = part.check
    refinements = check.refinement === nothing ? 0 : length(check.refinement.steps) - 1
    return record("name" => part.name, "total_change" => part.total_change, "fatigue_change" => part.fatigue_change,
                  "refinements" => refinements, "is_settled" => is_stress_settled(check.change, check.refinement),
                  "is_at_excluded_edge" => is_at_excluded_edge(check), judged_entries(check)...)
end

# 부품 하나의 판정이 읽는 응력.
judged_entries(check::NuriSolid3D.VibrationStressCheck) =
    ("max_von_mises_Pa" => check.stress_pa, "frequency_Hz" => check.frequency_hz, "half_damping_stress_Pa" => check.half_damping_stress_pa,
     (check.combined === nothing ? () : combined_entries(check.combined))...)

# 공진에서 흔들리는 크기는 감쇠비에 반비례한다. 가정한 감쇠비면 절반일 때의 응력도 준다.
function damping_check(damping, half_pa, decisions)
    shown = "$(round(100 * damping; sigdigits=3))%"
    if all(decision -> decision.mode != :auto, decisions)
        return record("name" => "damping", "status" => "ok", "text" => "감쇠비는 직접 적은 $(shown)입니다.")
    end
    text = "감쇠비 $(shown)는 재지 않고 가정한 값입니다."
    if half_pa !== nothing
        text *= " 실제 감쇠비가 그 절반이면 최대 응력이 $(megapascal(half_pa)) MPa입니다."
    end
    return record("name" => "damping", "status" => "unknown", "text" => text, "half_damping_stress_Pa" => half_pa)
end

# 판정에 쓰는 응력. `total_pa`는 항복과 견줄 최대 응력, `pairs`는 피로를 볼 (흔들리는 크기, 일정한 응력, 진동수)다.
# `half_`가 붙은 값은 감쇠비가 절반일 때다. 감쇠비를 직접 적었으면 앞의 값과 같다.
function shaking_stresses(stored)
    amount(name) = (position = findfirst(entry -> entry["name"] == name, stored["quantities"]); position === nothing ? nothing : stored["quantities"][position]["value"])
    checks = get(stored, "checks", Any[])
    half_pa = maximum((something(get(check, "half_damping_stress_Pa", nothing), 0.0) for check in checks); init=0.0)
    position = findfirst(check -> haskey(check, "pairs"), checks)
    return stored_stresses(position === nothing ? nothing : checks[position], amount("max_von_mises"), amount("max_von_mises_frequency"), half_pa)
end

# `steady`는 `combined_entries`가 든 기록 (일정한 하중이 없으면 `nothing`), 나머지는 흔들리는 응력의 최대, 진동수, 감쇠비가 절반일 때의 최대 (직접 적었으면 0)다.
function stored_stresses(steady, stress_pa, frequency_hz, half_pa)
    if steady === nothing
        worse_pa = max(stress_pa, half_pa)
        return (total_pa=stress_pa, pairs=[(stress_pa, 0.0, frequency_hz)], half_total_pa=worse_pa, half_pairs=[(worse_pa, 0.0, frequency_hz)], has_steady=false)
    end
    pairs_of(name) = [(pair["amplitude_Pa"], pair["mean_Pa"], pair["frequency_Hz"]) for pair in steady[name]]
    is_assumed = half_pa > 0
    return (total_pa=steady["total_Pa"], pairs=pairs_of("pairs"), half_total_pa=steady[is_assumed ? "half_damping_total_Pa" : "total_Pa"],
            half_pairs=pairs_of(is_assumed ? "half_damping_pairs" : "pairs"), has_steady=true)
end

# 짝마다의 (평균 응력까지 넣어 키운 크기, 진동수). 크기는 일정한 응력이 없을 때 그만큼 나쁜 응력이다 (Pa).
equivalent_stresses(pairs, sensitivity, change) =
    [(NuriSolid3D.equivalent_amplitude(sensitivity, amplitude_pa, mean_pa) * (1 + change), frequency_hz) for (amplitude_pa, mean_pa, frequency_hz) in pairs]

"""
    judge_shaking(params, stored) -> JsonRecord

흔들릴 때의 최대 응력을 항복 강도, 피로 강도와 견준다. 응력의 오차 (요소를 크게 했을 때의 변화)만큼 키워서 본다.
일정한 하중이 함께 있으면 항복은 합친 응력으로 보고, 피로는 일정한 응력이 피로 강도를 줄이는 만큼 흔들리는 응력을 키워서 본다 (FKM 지침).
감쇠비가 가정한 값이면 절반일 때의 응력으로도 기준을 만족해야 `"ok"`다. 피로 강도를 모르면 `"ok"`가 아니라 `"unknown"`이다.
칸의 뜻은 `judge`와 같고, `fatigue` 칸에 `judge_fatigue`의 답이 더 있다. 조립품은 부품마다 판정한다 (`judge_shaken_assembly`).
"""
function judge_shaking(params, stored)
    checks = get(stored, "checks", Any[])
    doubts = isempty(checks) ? ["근거가 없는 옛 결과입니다. 다시 풀면 확인합니다."] :
             [check["text"] for check in checks if check["status"] != "ok" && check["name"] ∉ ("damping", "part_stress_convergence")]
    position = findfirst(check -> check["name"] == "part_stress_convergence", checks)
    if position !== nothing
        return judge_shaken_assembly(params, stored, checks[position]["parts"], doubts)
    end
    change = maximum((something(get(check, "change", nothing), 0.0) for check in checks); init=0.0)
    return judge_shaken_part(params, shaking_stresses(stored), (total=change, fatigue=change), doubts)
end

# 부품 하나의 판정. `changes`는 항복 (`total`)과 피로 (`fatigue`)에 쓰는 응력의 오차다. `judge_life`는 피로를 보는 함수다.
function judge_shaken_part(params, stresses, changes, doubts; judge_life=judge_shaking_fatigue,
                           stress_name=stresses.has_steady ? "일정한 하중과 흔들림을 합친 최대 응력" : "흔들릴 때의 최대 응력")
    required = get(get(params, "criteria", Dict()), "safety_factor", DEFAULT_SAFETY_FACTOR)
    material = get(params, "material", Dict())
    strength_pa = get(material, "yield_strength", nothing)
    change = changes.total
    margin_of(stress_pa) = strength_pa === nothing || stress_pa <= 0 ? nothing : strength_pa / (stress_pa * (1 + change))
    margin = margin_of(stresses.total_pa)
    reasons = [margin === nothing ? "재질의 항복 강도가 없어 판정하지 못합니다. material.yield_strength를 적으십시오." :
               "항복 강도 $(megapascal(strength_pa)) MPa는 $(stress_name) $(megapascal(stresses.total_pa)) MPa의 $(round(margin; sigdigits=3))배입니다 (응력의 오차 $(round(100 * change; sigdigits=2))%를 더해서 잼)."]
    append!(reasons, ["최대 응력을 확인하지 못해 판정하지 않습니다. 이유: $(text)" for text in first(doubts, 1)])
    # 항복이 약하거나 최대 응력을 믿을 수 없으면 시간을 줄여도 안전하지 않다. 그때는 흔들 수 있는 시간을 알리지 않는다.
    can_be_shorter = isempty(doubts) && strength_pa !== nothing && strength_pa >= required * stresses.half_total_pa * (1 + change)
    fatigue, half_fatigue_margin, fatigue_reasons = judge_life(params, stresses, changes.fatigue, required, can_be_shorter)
    append!(reasons, fatigue_reasons)
    known(values) = [value for value in values if value !== nothing]
    margins = known((margin, fatigue["safety_factor"]))
    is_weak = any(<(required), margins)
    is_damping_open = !is_weak && any(<(required), known((margin_of(stresses.half_total_pa), half_fatigue_margin)))
    if is_damping_open && isempty(doubts)
        push!(reasons, "감쇠비가 가정한 값이라 판정하지 않습니다. 실제 감쇠비가 절반이면 기준보다 약합니다. 잰 감쇠비를 자동 설정에 적으십시오 (analysis.damping_ratio).")
    end
    verdict = !isempty(doubts) ? "unknown" : is_weak ? "fail" : length(margins) < 2 || is_damping_open ? "unknown" : "ok"
    return record("verdict" => verdict, "safety_factor" => margin, "required" => required, "fatigue" => fatigue, "reasons" => reasons)
end

# 응력이 아직 정해지지 않았으면 (`is_stress_settled`), 변화의 이 배수를 오차로 본다. 요소 크기에 비례해 줄어드는 오차는 변화의 2배다.
const UNSETTLED_ERROR_FACTOR = 3

# 조립품의 부품 하나에서 판정할 때 보는 응력의 오차. `part`는 `part_stress_record`의 기록, `change`는 그 응력의 변화다.
function assembly_stress_error(part, change)
    # 요소를 나누기 전의 옛 결과에는 뒤의 두 칸이 없다.
    is_refined = get(part, "refinements", 0) > 0
    is_settled = is_refined ? part["is_settled"] : change <= LARGEST_VIBRATION_STRESS_CHANGE
    smallest = is_refined && is_settled ? SMALLEST_REFINED_STRESS_ERROR : SMALLEST_VIBRATION_STRESS_ERROR
    return max(is_settled ? change : UNSETTLED_ERROR_FACTOR * change, smallest)
end

part_stresses(part, is_damping_assumed) = stored_stresses(haskey(part, "pairs") ? part : nothing, part["max_von_mises_Pa"], part["frequency_Hz"],
                                                          is_damping_assumed ? part["half_damping_stress_Pa"] : 0.0)

is_part_settled(part) = get(part, "is_settled", max(part["total_change"], part["fatigue_change"]) <= LARGEST_VIBRATION_STRESS_CHANGE)

"""
    judge_shaken_assembly(params, stored, parts, doubts) -> JsonRecord

흔들리는 조립품의 판정. 부품마다 그 부품의 재질로 항복과 피로를 보고 (`judge_shaken_part`), 가장 나쁜 부품의 답을 준다.
맞닿은 면의 평균 압력도 항복 강도와 견준다. 볼트의 나사는 모형에 없으므로, 볼트의 피로는 견딘다고 판정하지 않는다.

- `part`: 가장 나쁜 부품의 이름. `verdict`, `safety_factor`, `fatigue`, `reasons`는 그 부품의 답이다.
- `parts`: 부품마다의 `name`, `verdict`, `safety_factor`, `fatigue_safety_factor`.

`stresses_of(part, is_damping_assumed)`은 부품의 기록에서 판정할 응력을 읽는다. `options`는 `judge_shaken_part`에 넘긴다.
"""
function judge_shaken_assembly(params, stored, parts, doubts; stresses_of=part_stresses, options...)
    names = [part["name"] for part in parts]
    materials = part_materials(params, names)
    bolts = [get(entry, "part", "") for entry in get(params, "bolt", Any[])]
    is_damping_assumed = any(check -> check["name"] == "damping" && check["status"] != "ok", stored["checks"])
    answers = map(parts) do part
        name = part["name"]
        stresses = stresses_of(part, is_damping_assumed)
        changes = (total=assembly_stress_error(part, part["total_change"]), fatigue=assembly_stress_error(part, part["fatigue_change"]))
        part_doubts = part["is_at_excluded_edge"] ? [doubts; EXCLUDED_EDGE_TEXT] : doubts
        answer = judge_shaken_part(merge(params, Dict("material" => materials[name])), stresses, changes, part_doubts; options...)
        verdict = answer["verdict"]
        if verdict == "fail" && !is_part_settled(part)
            verdict = "unknown"
            push!(answer["reasons"], "요소의 크기를 바꾸면 이 부품의 응력이 많이 바뀌어서 오차를 크게 보았습니다. 요소의 크기를 줄여 다시 푸십시오. 오목한 모서리에 둥글기가 없으면 줄여도 응력이 정해지지 않으니, 형상에 둥글기를 넣으십시오.")
        elseif verdict == "ok" && name in bolts
            verdict = "unknown"
            push!(answer["reasons"], "볼트의 나사는 피로에 가장 약한 자리지만 이 해석에 없습니다. 그래서 볼트가 오래 견디는지는 판정하지 않습니다.")
        end
        return record("name" => name, "verdict" => verdict, "safety_factor" => answer["safety_factor"], "fatigue_safety_factor" => answer["fatigue"]["safety_factor"]), answer
    end
    order = Dict("fail" => 1, "unknown" => 2, "ok" => 3)
    margin_of(part) = minimum(something(part[name], Inf) for name in ("safety_factor", "fatigue_safety_factor"))
    worst = argmin(position -> (order[answers[position][1]["verdict"]], margin_of(answers[position][1])), eachindex(answers))
    found, verdict = answers[worst][2], answers[worst][1]["verdict"]
    pushfirst!(found["reasons"], "판정에서 가장 나쁜 부품은 $(names[worst])입니다.")
    strengths = Dict{String, Any}(name => get(materials[name], "yield_strength", nothing) for name in names)
    if all(name -> strengths[name] !== nothing, names)
        pressure_margin, pressure_text = contact_pressure_margin(stored, strengths, SMALLEST_VIBRATION_STRESS_ERROR)
        if pressure_margin < found["required"]
            push!(found["reasons"], pressure_text)
            verdict = isempty(doubts) ? "fail" : verdict
        end
    end
    return record("verdict" => verdict, "part" => names[worst], [name => found[name] for name in ("safety_factor", "required", "fatigue", "reasons")]..., "parts" => first.(answers))
end

const UNKNOWN_MEAN_STRESS_TEXT = "일정하게 당기는 응력이 피로 강도를 얼마나 줄이는지 몰라 피로를 판정하지 못합니다. 인장 강도 (material.tensile_strength)와 재질 묶음 (material.fatigue_group)을 적으십시오."

# 피로의 판정 (`judge_fatigue`의 답), 감쇠비가 절반일 때의 여유 (모르면 `nothing`), 근거의 글. 답에 가장 나쁜 자리의 응력도 넣는다.
function judge_shaking_fatigue(params, stresses, change, required, can_be_shorter)
    material = get(params, "material", Dict())
    sensitivity = mean_stress_sensitivity(material)
    has_mean = any(pair -> pair[2] > 0, stresses.pairs) || any(pair -> pair[2] > 0, stresses.half_pairs)
    if has_mean && sensitivity === nothing && fatigue_strength(material) !== nothing
        fatigue = record("safety_factor" => nothing, "strength_Pa" => nothing, "shaking_time_s" => get(get(params, "criteria", Dict()), "shaking_time", nothing), "life_s" => nothing)
        return fatigue, nothing, [UNKNOWN_MEAN_STRESS_TEXT]
    end
    known_sensitivity = something(sensitivity, 0.0)
    nominal = equivalent_stresses(stresses.pairs, known_sensitivity, change)
    halved = equivalent_stresses(stresses.half_pairs, known_sensitivity, change)
    strength = fatigue_strength(material)
    # 흔드는 시간이 같아도 진동수가 높으면 횟수가 많아 견디는 응력이 작다. 그래서 짝마다 그 진동수의 강도와 견준다.
    margin_of((stress_pa, frequency_hz)) = stress_pa <= 0 ? Inf : (strength === nothing ? 1.0 : strength_at(strength, shaking_cycles(params, frequency_hz))) / stress_pa
    position = argmin(margin_of.(nominal))
    amplitude_pa, mean_pa, frequency_hz = stresses.pairs[position]
    equivalent_pa = nominal[position][1] / (1 + change)
    life_cases = can_be_shorter ? [[(found..., false) for found in nominal]; [(found..., true) for found in halved]] : []
    fatigue, reasons = judge_fatigue(params, nominal[position]..., required; life_cases=life_cases, stress_name=mean_pa > 0 ? "이렇게 키워서 본 응력" : "최대 응력")
    push!(fatigue, "amplitude_Pa" => amplitude_pa, "mean_Pa" => mean_pa, "equivalent_amplitude_Pa" => equivalent_pa)
    if strength === nothing
        return fatigue, nothing, reasons
    elseif mean_pa > 0
        pushfirst!(reasons, "피로에 가장 나쁜 자리에서 일정한 응력은 $(megapascal(mean_pa)) MPa이고, 흔들리는 응력은 $(megapascal(amplitude_pa)) MPa입니다. " *
                            "일정하게 당기면 피로에 약해지므로 흔들리는 응력을 $(megapascal(equivalent_pa)) MPa로 봅니다 (평균 응력 민감도 $(round(known_sensitivity; sigdigits=2)), FKM 지침).")
    end
    return fatigue, minimum(margin_of, halved), reasons
end

# 칸을 두 배로 키웠을 때 압력 강하나 유량이 이 비율보다 많이 바뀌면 믿기 어렵다고 알린다.
const LARGEST_FLOW_CHANGE = 0.05
# 들어온 유량과 나간 유량의 차이가 가장 큰 포트 유량의 이 비율보다 크면 알린다.
const LARGEST_FLOW_IMBALANCE = 1e-3

function result_checks(result::NuriFlow3D.FlowCaseResult)
    simulation = result.simulation
    if !isa(simulation, NuriFlow3D.AbstractInternalFlow)
        return JsonRecord[]
    elseif result.history !== nothing
        found = [turbulence_check(result), start_check(result)]
        return isempty(simulation.openings) ? found : [found; flow_check(result); flow_balance_check(simulation)]
    end
    found = [turbulence_check(result), steady_check(result.run_status)]
    if result.run_status.steady && !isempty(simulation.openings)
        push!(found, flow_check(result), flow_balance_check(simulation))
    end
    return found
end

function turbulence_check(result)
    reynolds = NuriFlow3D.largest_reynolds(result)
    shown = round(reynolds; sigdigits=3)
    limit = round(Int, NuriFlow3D.PIPE_TRANSITION_REYNOLDS)
    is_laminar = reynolds <= NuriFlow3D.PIPE_TRANSITION_REYNOLDS
    if NuriFlow3D.solves_turbulence(result.simulation)
        is_sudden = NuriFlow3D.has_sudden_expansion(result.simulation)
        is_too_fine = NuriFlow3D.wall_y_plus(result.simulation) < NuriFlow3D.LOG_LAYER_START
        text = "난류 모형을 켜고 풀었습니다 (레이놀즈 수 $(shown)). 급하게 꺾인 관에서는 압력 강하가 실제보다 작게 나올 수 있습니다 (180° 꺾인 관의 비교에서 35%)." *
               (is_too_fine ? " 레이놀즈 수가 낮거나 칸이 너무 가늘어서 벽 법칙이 잘 맞지 않습니다. 압력 강하의 오차가 10%를 넘을 수 있습니다." : "") *
               (is_sudden ? " 단면이 날카롭게 넓어지는 자리가 있어서 압력 강하가 실제보다 약 10% 작을 수 있습니다." : "")
        return record("name" => "laminar_flow", "status" => is_sudden || is_too_fine ? "warning" : "ok", "text" => text)
    end
    text = is_laminar ? "층류입니다 (레이놀즈 수 $(shown), 관에서는 $(limit)보다 크면 난류가 생깁니다)." :
           "난류일 수 있습니다 (레이놀즈 수 $(shown), 관에서는 $(limit)보다 크면 난류가 생깁니다). 층류로 풀어서 실제 압력 강하는 더 큽니다."
    return record("name" => "laminar_flow", "status" => is_laminar ? "ok" : "warning", "text" => text)
end

function steady_check(status)
    text = status.steady ? "흐름이 더 바뀌지 않을 때까지 풀었습니다." : "흐름이 멎지 않고 계속 바뀝니다. 시간에 따라 흔들리는 흐름이거나 time.end_time이 짧습니다."
    return record("name" => "steady_flow", "status" => status.steady ? "ok" : "warning", "text" => text)
end

# 되풀이하는 흐름에서 마지막 두 주기의 압력 강하가 이 비율보다 많이 다르면 처음 상태의 영향이 남아 있다.
const LARGEST_PERIOD_CHANGE = 0.02

# 답이 처음 상태에 달려 있는지. 되풀이하는 흐름은 마지막 두 주기를 견주고, 나머지는 시각 0의 흐름을 본다.
function start_check(result::NuriFlow3D.FlowCaseResult)
    schedule = result.run_status.schedule
    if schedule.period > 0
        change = last_period_change(result)
        if change === nothing
            return record("name" => "flow_start", "status" => "unknown", "text" => "두 주기보다 짧게 풀어서, 처음 상태의 영향이 사라졌는지 모릅니다. time.end_time을 늘리십시오.")
        end
        text = "마지막 두 주기의 압력 강하가 $(round(100 * change; sigdigits=2))% 다릅니다."
        return change <= LARGEST_PERIOD_CHANGE ? record("name" => "flow_start", "status" => "ok", "text" => "$(text) 처음 상태의 영향은 사라졌습니다.") :
               record("name" => "flow_start", "status" => "warning", "text" => "$(text) 처음 상태의 영향이 남아 있습니다. time.end_time을 늘리십시오.")
    elseif !result.run_status.is_start_steady
        return record("name" => "flow_start", "status" => "warning", "text" => "시각 0의 값으로 풀어도 흐름이 멎지 않고 계속 바뀝니다. 시작할 때의 흐름을 정하지 못했습니다.")
    end
    return record("name" => "flow_start", "status" => "ok", "text" => schedule.starts_steady ? "시각 0의 값으로 오래 흐르던 상태에서 시작했습니다." : "멈춘 유체에서 시작했습니다.")
end

# 마지막 주기와 그 앞 주기의 같은 때를 견줘, 압력 강하의 가장 큰 차이를 가장 큰 압력 강하로 나눈다. 두 주기를 풀지 않았으면 `nothing`이다.
function last_period_change(result::NuriFlow3D.FlowCaseResult)
    period_s, times_s = result.run_status.schedule.period, result.history.times
    if times_s[end] < 2 * period_s * (1 - 1e-9)
        return nothing
    elseif length(result.simulation.openings) < 2
        return 0.0
    end
    drops_pa = NuriFlow3D.pressure_drops(NuriFlow3D.port_histories(result.history, length(result.simulation.openings)).pressures)
    function drop_at(time_s)
        upper = clamp(searchsortedfirst(times_s, time_s), 2, length(times_s))
        share = clamp((time_s - times_s[upper - 1]) / (times_s[upper] - times_s[upper - 1]), 0.0, 1.0)
        return (1 - share) * drops_pa[upper - 1] + share * drops_pa[upper]
    end
    rows = findall(>(times_s[end] - period_s), times_s)
    largest_pa = maximum(drops_pa[rows])
    return largest_pa > 0 ? maximum(abs(drops_pa[row] - drop_at(times_s[row] - period_s)) for row in rows) / largest_pa : 0.0
end

function flow_check(result::NuriFlow3D.FlowCaseResult)
    change = NuriFlow3D.coarser_flow_change(result)
    if change === nothing
        return record("name" => "flow_convergence", "status" => "unknown", "text" => "칸의 크기를 두 배로 하면 풀지 못해서 오차를 재지 못했습니다. 자동 설정에서 grid.cell_size를 절반으로 줄여 다시 푸십시오.")
    end
    percent(value) = "$(round(100 * value; sigdigits=2))%"
    changed = result.history === nothing ? "칸의 크기를" : "칸의 크기와 시간 간격을"
    text = "$(changed) 두 배로 해서 다시 풀면 압력 강하가 $(percent(change.pressure)), 유량이 $(percent(change.flow_rate)) 바뀝니다."
    is_small = max(change.pressure, change.flow_rate) <= LARGEST_FLOW_CHANGE
    if !is_small
        text *= " 자동 설정에서 grid.cell_size를 줄여 다시 푸십시오."
    end
    return record("name" => "flow_convergence", "status" => is_small ? "ok" : "warning", "text" => text, "change" => change.pressure)
end

function flow_balance_check(simulation)
    flow_rates = [NuriFlow3D.port_flow_rate(simulation, number) for number in eachindex(simulation.openings)]
    is_balanced = abs(sum(flow_rates)) <= LARGEST_FLOW_IMBALANCE * maximum(abs, flow_rates)
    text = is_balanced ? "들어온 유량과 나간 유량이 같습니다." : "들어온 유량과 나간 유량이 $(round(abs(sum(flow_rates)); sigdigits=2)) m³/s 다릅니다."
    return record("name" => "flow_balance", "status" => is_balanced ? "ok" : "warning", "text" => text)
end

"""
    judge_pressure_drop(params, stored) -> JsonRecord 또는 nothing

내부 유동의 가장 큰 압력 강하를 케이스의 `criteria.max_pressure_drop` (Pa)과 견준다. 칸을 키웠을 때의 변화만큼 압력 강하를 키워서 본다.
포트 사이의 압력 강하가 없는 결과 (외부 유동, 자유 수면)는 `nothing`이다.

- `verdict`: `"ok"`, `"fail"`, `"unknown"` (허용 값이 없거나 압력 강하를 확인하지 못함).
- `limit_Pa`: 허용 압력 강하. `margin_Pa`: 허용 값까지 남은 압력. 없으면 `nothing`이다.
"""
function judge_pressure_drop(params, stored)
    position = findfirst(entry -> entry["name"] == "max_pressure_drop", stored["quantities"])
    if position === nothing
        return nothing
    end
    drop_pa = stored["quantities"][position]["value"]
    limit_pa = get(get(params, "criteria", Dict()), "max_pressure_drop", nothing)
    moment = findfirst(entry -> entry["name"] == "max_pressure_drop_time", stored["quantities"])
    reasons = [moment === nothing ? "압력 강하는 $(round(drop_pa; sigdigits=4)) Pa입니다." :
               "압력 강하는 $(round(stored["quantities"][moment]["value"]; sigdigits=4))초에 가장 크고, $(round(drop_pa; sigdigits=4)) Pa입니다."]
    if limit_pa === nothing
        push!(reasons, "허용 압력 강하를 적으면 판정합니다 (criteria.max_pressure_drop).")
        return record("verdict" => "unknown", "limit_Pa" => nothing, "margin_Pa" => nothing, "reasons" => reasons)
    end
    checks = get(stored, "checks", Any[])
    change = maximum((something(get(check, "change", nothing), 0.0) for check in checks); init=0.0)
    margin_pa = limit_pa - drop_pa * (1 + change)
    push!(reasons, margin_pa >= 0 ? "허용 압력 강하 $(round(limit_pa; sigdigits=4)) Pa까지 $(round(margin_pa; sigdigits=3)) Pa 남습니다 (오차를 더해서 잼)." :
                                    "허용 압력 강하 $(round(limit_pa; sigdigits=4)) Pa을 $(round(-margin_pa; sigdigits=3)) Pa 넘습니다 (오차를 더해서 잼).")
    doubts = isempty(checks) ? ["근거가 없는 옛 결과입니다. 다시 풀면 확인합니다."] : [check["text"] for check in checks if check["status"] != "ok"]
    append!(reasons, ["압력 강하를 확인하지 못해 판정하지 않습니다. 이유: $(text)" for text in first(doubts, 1)])
    verdict = !isempty(doubts) ? "unknown" : margin_pa >= 0 ? "ok" : "fail"
    return record("verdict" => verdict, "limit_Pa" => limit_pa, "margin_Pa" => margin_pa, "reasons" => reasons)
end

celsius_text(value_K) = string(round(value_K - 273.15; digits=1))

"""
    judge_contact(params, stored) -> JsonRecord

접촉 해석의 판정: 부품마다 항복 강도 / 최대 응력을 재고, 가장 작은 부품으로 판정한다. 맞닿은 면의 평균 압력도 항복 강도와 견준다. 열쇠는 `judge`와 같고 `part` (그 부품의 이름)가 더 있다.
영구 변형을 푼 부품이 있으면 `judge_yielding_contact`가 판정한다.
"""
function judge_contact(params, stored)
    required = get(get(params, "criteria", Dict()), "safety_factor", DEFAULT_SAFETY_FACTOR)
    ending = "_max_von_mises"
    stresses = [chopsuffix(entry["name"], ending) => entry["value"] for entry in stored["quantities"] if endswith(entry["name"], ending)]
    checks = get(stored, "checks", Any[])
    strains = [chopsuffix(entry["name"], PLASTIC_STRAIN_ENDING) => entry["value"] for entry in stored["quantities"] if endswith(entry["name"], PLASTIC_STRAIN_ENDING)]
    if !isempty(strains)
        return judge_yielding_contact(params, stored, stresses, strains)
    end
    strengths = part_strengths(params, first.(stresses))
    change = maximum((get(check, "change", 0.0) for check in checks if check["name"] in ("stress_convergence", "displacement_convergence")); init=0.0)
    unknown_parts = [name for (name, _) in stresses if strengths[name] === nothing]
    if isempty(stresses) || !isempty(unknown_parts)
        return record("verdict" => "unknown", "safety_factor" => nothing, "required" => required, "part" => nothing,
                      "reasons" => ["항복 강도가 없어 판정하지 못합니다: $(join(unknown_parts, ", ")). 재질의 yield_strength를 적으십시오."])
    end
    # 오차는 가장 큰 응력에 대한 비율로 쟀다.
    error_pa = change * maximum(last, stresses)
    margins = [stress_pa > 0 ? strengths[name] / (stress_pa + error_pa) : Inf for (name, stress_pa) in stresses]
    margin, weakest = findmin(margins)
    name, stress_pa = stresses[weakest]
    reasons = ["가장 여유가 작은 부품은 $(name)입니다. 항복 강도 $(megapascal(strengths[name])) MPa는 최대 응력 $(megapascal(stress_pa)) MPa의 $(round(margin; sigdigits=3))배입니다" *
               (change > 0 ? " (응력의 오차 $(round(100 * change; sigdigits=2))%를 더해서 잼)." : ".")]
    pressure_margin, pressure_text = contact_pressure_margin(stored, strengths, change)
    if pressure_margin < required
        push!(reasons, pressure_text)
    end
    spot_count = count(entry -> startswith(entry["name"], "excluded_von_mises"), stored["quantities"])
    if spot_count > 0
        push!(reasons, "이론 응력이 무한대인 자리 $(spot_count)곳의 응력은 판정에 넣지 않았습니다. 그 자리는 따로 확인하십시오.")
    end
    doubts = [check["text"] for check in checks if check["status"] != "ok" && !is_small_displacement_change(check)]
    # 근거를 적지 않던 때의 결과는 확인한 것이 없으므로 판정하지 않는다.
    if !any(check -> check["name"] == "stress_convergence", checks)
        push!(doubts, "최대 응력을 확인한 기록이 없습니다. 다시 풀면 나옵니다.")
    end
    append!(reasons, ["결과를 확인하지 못해 판정하지 않습니다. 이유: $(text)" for text in first(doubts, 1)])
    verdict = !isempty(doubts) ? "unknown" : min(margin, pressure_margin) < required ? "fail" : "ok"
    return record("verdict" => verdict, "safety_factor" => isfinite(margin) ? margin : nothing, "required" => required, "part" => name, "reasons" => reasons)
end

const PLASTIC_STRAIN_ENDING = "_max_plastic_strain"

"""
    judge_yielding_contact(params, stored, part_stresses, strains) -> JsonRecord

영구 변형을 푼 부품이 있는 조립품의 판정. `part_stresses`는 조립품의 차례대로 적은 부품마다의 최대 응력, `strains`는 영구 변형을 푼 부품마다의 가장 큰 소성 변형률이다.

1. 영구 변형을 푼 부품: 소성 변형률이 `plastic_limit` (`criteria.plastic_strain`)보다 작아야 한다.
2. 나머지 부품: 항복 강도 / 최대 응력이 `required`보다 커야 한다. 하중을 키워서 풀었으면 키운 배율만큼 이미 여유를 넣었으므로 `required` / 배율과 견준다.
3. 맞닿은 면의 평균 압력도 2번과 같이 견준다.
4. 하중이나 정한 변위가 있으면 `required`배로 키워서 풀었어야 한다 (`analysis.load_factors`). 볼트를 조이거나 억지로 끼우기만 했으면 보지 않는다.

`part`는 판정에서 가장 나쁜 부품이다. `safety_factor`는 언제나 `nothing`이다. 항복한 부품의 응력은 여유를 나타내지 않기 때문이다.
"""
function judge_yielding_contact(params, stored, part_stresses, strains)
    criteria = get(params, "criteria", Dict())
    required = get(criteria, "safety_factor", DEFAULT_SAFETY_FACTOR)
    limit = get(criteria, "plastic_strain", DEFAULT_PLASTIC_LIMIT)
    factors = get(get(params, "analysis", Dict()), "load_factors", [1.0])
    highest = maximum(factors; init=0.0)
    # 고정에 적은 변위에도 하중의 배율을 곱한다.
    is_moved = any(entry -> any(!=(0), get(entry, "displacement", [0.0])), get(params, "fixed", Any[]))
    has_load = is_moved || any(key -> !isempty(get(params, key, Any[])), ("load", "body", "temperature"))
    percent(value) = string(round(100 * value; sigdigits=3), "%")
    # 부품을 번호로 적은 재질은 조립품의 차례로 찾는다.
    names, stresses = first.(part_stresses), Dict(part_stresses)
    strengths = Dict{String, Any}(name => get(material, "yield_strength", get(material, "plastic_stress", [nothing])[1]) for (name, material) in part_materials(params, names))
    strain, position = findmax(last, strains)
    worst = strains[position][1]
    reasons = [strain > 0 ? "영구 변형이 가장 큰 부품은 $(worst)입니다. 하중을 없애도 변형이 남습니다 (영구 변형률 최대 $(percent(strain)), 허용 $(percent(limit)))." :
               "푼 하중에서는 항복하는 부품이 없습니다 ($(join(first.(strains), ", ")))."]
    fails, doubts = strain > limit, String[]
    if fails
        push!(reasons, "영구 변형률이 허용값보다 큽니다. 그 자리가 찢어질 수 있습니다.")
    end
    elastic = [name for name in names if name ∉ first.(strains)]
    unknown_parts = [name for name in names if strengths[name] === nothing]
    needed = has_load ? required / max(last(factors), 1.0) : required
    if !isempty(unknown_parts)
        push!(doubts, "항복 강도가 없는 부품이 있습니다: $(join(sort(unknown_parts), ", ")). 재질의 yield_strength를 적으십시오.")
    elseif has_load && last(factors) < highest
        push!(doubts, "하중을 줄인 뒤의 응력만 있어서, 나머지 부품과 맞닿은 면이 버티는지 모릅니다.")
    else
        checks = get(stored, "checks", Any[])
        change = maximum((get(check, "change", 0.0) for check in checks if check["name"] in ("stress_convergence", "displacement_convergence")); init=0.0)
        error_pa = change * maximum(values(stresses))
        margins = [name => stresses[name] > 0 ? strengths[name] / (stresses[name] + error_pa) : Inf for name in elastic]
        margin, weakest = isempty(margins) ? (Inf, 0) : findmin(last, margins)
        if margin < needed
            name = margins[weakest][1]
            worst = fails ? worst : name
            fails = true
            push!(reasons, "탄성으로 푼 부품 $(name)의 항복 강도 $(megapascal(strengths[name])) MPa는 최대 응력 $(megapascal(stresses[name])) MPa의 $(round(margin; sigdigits=3))배뿐입니다. 이 부품도 영구 변형을 풀 수 있습니다 (plastic_stress).")
        end
        pressure_margin, pressure_text = contact_pressure_margin(stored, strengths, change)
        if pressure_margin < needed
            fails = true
            push!(reasons, pressure_text)
        end
    end
    if has_load && !fails
        push!(reasons, highest < required ? "여유가 있는지는 아직 모릅니다. 하중을 $(required)배로 키워서 풀면 판정합니다 (analysis.load_factors = [$(required)])." : "하중을 $(highest)배로 키워도 버팁니다.")
    end
    append!(doubts, [check["text"] for check in get(stored, "checks", Any[]) if check["status"] != "ok" && !is_small_displacement_change(check)])
    if !isempty(doubts)
        push!(reasons, "만족한다고 판정하지 않습니다. 이유: $(first(doubts))")
    end
    spot_count = count(entry -> startswith(entry["name"], "excluded_von_mises"), stored["quantities"])
    if spot_count > 0
        push!(reasons, "이론 응력이 무한대인 자리 $(spot_count)곳의 값은 판정에 넣지 않았습니다. 그 자리는 따로 확인하십시오.")
    end
    is_unsure = !isempty(doubts) || (has_load && highest < required)
    # 영구 변형률이 허용값을 넘은 것은 확인하지 못한 응력과 무관하게 불합격이다.
    verdict = fails && (strain > limit || isempty(doubts)) ? "fail" : fails || is_unsure ? "unknown" : "ok"
    return record("verdict" => verdict, "safety_factor" => nothing, "required" => required, "part" => worst, "plastic_strain" => strain, "plastic_limit" => limit,
                  "load_factor" => highest, "reasons" => reasons)
end

# 변위의 한도 (기본 2%)는 넘었지만 응력의 한도보다 작은 변화. 강도의 판정에는 이만큼의 오차를 더하면 된다.
is_small_displacement_change(check) =
    check["name"] == "displacement_convergence" && get(check, "change", Inf) <= NuriSolid3D.LARGEST_CONTACT_STRESS_CHANGE

# 맞닿은 면마다 약한 쪽의 항복 강도 / 평균 압력. 가장 작은 값과 그 설명을 돌려준다.
# 접촉이 끝나는 모서리의 응력은 요소를 줄일수록 커져서 판정에 쓸 수 없다. 볼트 머리 밑 같은 자리가 버티는지는 평균 압력으로 본다.
function contact_pressure_margin(stored, strengths, change)
    ending = "_mean_pressure"
    lowest, text = Inf, ""
    for entry in stored["quantities"]
        name, pressure_pa = entry["name"], entry["value"]
        # 부품 이름에도 "-"가 있을 수 있어서, 값의 이름을 나누지 않고 적어 둔 두 부품을 읽는다.
        if !endswith(name, ending) || !haskey(entry, "parts") || pressure_pa <= 0
            continue
        end
        margin = minimum(part -> strengths[part], entry["parts"]) / (pressure_pa * (1 + change))
        if margin < lowest
            lowest = margin
            text = "맞닿은 면 ($(chopsuffix(name, ending)))의 평균 압력이 $(megapascal(pressure_pa)) MPa라서, 항복 강도가 그 $(round(margin; sigdigits=3))배뿐입니다."
        end
    end
    return lowest, text
end

# 부품 이름마다 항복 강도 (없으면 nothing).
part_strengths(params, names) = Dict{String, Any}(name => get(material, "yield_strength", nothing) for (name, material) in part_materials(params, names))

# 피로 강도를 정하는 재질의 칸 (`fatigue_strength`). 이름으로도 재질 표에서 찾는다.
const FATIGUE_KEYS = ("name", "tensile_strength", "fatigue_group", "fatigue_strength")

# 부품 이름마다 재질의 표. 부품에 적은 값이 케이스의 [material]보다 앞선다. `names`는 풀이가 쓴 차례이고, 조립품의 입체가 앞에 온다.
function part_materials(params, names)
    shared = Dict{String, Any}(get(params, "material", Dict{String, Any}()))
    materials = Dict{String, Dict{String, Any}}(name => shared for name in names)
    for entry in get(params, "part", Any[])
        solid = get(entry, "solid", nothing)
        name = get(entry, "name", solid isa Integer && solid in eachindex(names) ? names[solid] : solid)
        if haskey(entry, "material") && haskey(materials, name)
            # 다른 재질을 적은 부품은 케이스의 재질의 피로 강도와 항복 곡선을 물려받지 않는다.
            is_other = any(key -> haskey(entry["material"], key), ("name", "youngs_modulus"))
            materials[name] = merge(is_other ? filter(pair -> pair.first ∉ FATIGUE_KEYS && pair.first ∉ ("plastic_stress", "plastic_strain"), shared) : shared, entry["material"])
        end
    end
    return materials
end

"""
    judge(params, stored) -> JsonRecord 또는 nothing

케이스 `params`와 저장한 결과 `stored` (`result.json`)로 판정한다. 구조 정적 해석, 접촉 해석, 막대로 된 뼈대, 흔들리는 하중의 응답, 불규칙한 진동, 열전도, 고유 진동, 내부 유동이 아니면 `nothing`이다.
흔들리는 하중의 응답은 `judge_shaking`이, 불규칙한 진동은 `judge_random_shaking`이, 열전도는 `judge_temperature`가, 고유 진동은 `judge_vibration`이, 접촉 해석은 `judge_contact`가, 막대로 된 뼈대는 `judge_frame`이, 내부 유동은 `judge_pressure_drop`이 판정한다.

- `verdict`: `"ok"` (여유가 기준보다 큼), `"fail"` (작음), `"unknown"` (항복 강도가 없거나, 최대 응력을 확인하지 못함).
- `safety_factor`: 항복 강도 / 최대 응력. 마지막으로 요소를 줄였을 때의 변화만큼 응력을 키워서 잰다.
- `required`: 케이스의 `criteria.safety_factor` (없으면 $(DEFAULT_SAFETY_FACTOR)).

금속의 영구 변형을 풀었으면 `judge_yielding`이 판정한다.
"""
function judge(params, stored)
    solver = get(get(params, "case", Dict()), "solver", "")
    if solver in ("heat3d_steady", "heat3d_transient")
        return judge_temperature(params, stored)
    elseif solver == "solid3d_modal"
        return judge_vibration(params, stored)
    elseif solver == "solid3d_harmonic"
        return judge_shaking(params, stored)
    elseif solver == "solid3d_random"
        return judge_random_shaking(params, stored)
    elseif solver == "flow3d"
        return judge_pressure_drop(params, stored)
    elseif solver == "solid3d_contact"
        return judge_contact(params, stored)
    elseif solver == "thin3d_static"
        return judge_frame(params, stored)
    elseif solver != "solid3d_static"
        return nothing
    end
    amount(name) = (position = findfirst(entry -> entry["name"] == name, stored["quantities"]); position === nothing ? nothing : stored["quantities"][position]["value"])
    required = get(get(params, "criteria", Dict()), "safety_factor", DEFAULT_SAFETY_FACTOR)
    strength_pa = get(get(params, "material", Dict()), "yield_strength", nothing)
    stress_pa = amount("max_von_mises")
    if amount("max_plastic_strain") !== nothing
        return judge_yielding(params, stored, amount)
    end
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
    # 지운 특징이 좌굴에 주는 영향은 재지 않았다. 그래서 특징을 지우고 풀었으면 좌굴로도 판정하지 않는다.
    is_simplified = any(check -> check["name"] == "removed_features", checks)
    verdict = buckles && !is_simplified ? "fail" : margin === nothing || is_doubtful ? "unknown" : margin < required ? "fail" : "ok"
    return record("verdict" => verdict, "safety_factor" => margin === nothing || isfinite(margin) ? margin : nothing, "required" => required, "reasons" => reasons)
end

"""
    judge_yielding(params, stored, amount) -> JsonRecord

금속의 영구 변형을 푼 결과의 판정. 항복한 뒤에는 응력이 거의 늘지 않으므로 응력으로 재지 않는다. 세 가지를 본다.

1. 하중을 `required`배 (`criteria.safety_factor`)로 키워서 풀었는지 (`analysis.load_factors`의 가장 큰 양수). 그만큼 키워도 버텨야 여유가 있다. 음수는 하중을 반대로 준 것이라 세지 않는다.
2. 가장 큰 소성 변형률이 `plastic_limit` (`criteria.plastic_strain`, 없으면 $(DEFAULT_PLASTIC_LIMIT))보다 작은지.
3. 좌굴하는 하중 배수가 `required`보다 큰지. 곧은 부품은 좌굴하는 하중을 넘겨도 곧은 채로 풀릴 수 있다.

`load_factor`는 풀어 본 가장 큰 하중 배율 (음수만 있으면 0)이다. `amount(이름)`은 결과의 값을 준다.
"""
function judge_yielding(params, stored, amount)
    criteria = get(params, "criteria", Dict())
    required = get(criteria, "safety_factor", DEFAULT_SAFETY_FACTOR)
    limit = get(criteria, "plastic_strain", DEFAULT_PLASTIC_LIMIT)
    factor = maximum(get(get(params, "analysis", Dict()), "load_factors", [1.0]); init=0.0)
    buckling = amount("buckling_load_factor")
    buckles = buckling !== nothing && 0 < buckling < required
    strain = amount("max_plastic_strain")
    checks = get(stored, "checks", Any[])
    doubt = findfirst(check -> check["status"] != "ok", checks)
    percent(value) = string(round(100 * value; sigdigits=3), "%")
    reasons = [strain > 0 ? "재료가 항복해서 하중을 없애도 변형이 남습니다 (영구 변형률 최대 $(percent(strain)), 허용 $(percent(limit)))." : "푼 하중에서는 항복하지 않습니다."]
    if buckling !== nothing
        push!(reasons, "하중을 $(round(buckling; sigdigits=3))배로 키우면 좌굴합니다 (항복하지 않는다고 본 값).")
    end
    if strain > limit
        push!(reasons, "영구 변형률이 허용값보다 큽니다. 그 자리가 찢어질 수 있습니다.")
    elseif factor < required
        push!(reasons, "여유가 있는지는 아직 모릅니다. 하중을 $(required)배로 키워서 풀면 판정합니다 (analysis.load_factors = [$(required)]).")
    else
        push!(reasons, "하중을 $(factor)배로 키워도 버팁니다.")
    end
    if doubt !== nothing
        push!(reasons, "요소가 충분히 작은지 확인하지 못해 만족한다고 판정하지 않습니다. 이유: $(checks[doubt]["text"])")
    end
    spot_count = count(entry -> startswith(entry["name"], "excluded_von_mises"), stored["quantities"])
    if spot_count > 0
        push!(reasons, "이론 응력이 무한대인 자리 $(spot_count)곳의 영구 변형률은 판정에 넣지 않았습니다. 그 자리는 따로 확인하십시오.")
    end
    verdict = strain > limit || buckles ? "fail" : factor < required || doubt !== nothing || isempty(checks) ? "unknown" : "ok"
    return record("verdict" => verdict, "safety_factor" => nothing, "required" => required, "plastic_strain" => strain, "plastic_limit" => limit, "load_factor" => factor, "reasons" => reasons)
end

megapascal(value_pa) = round(value_pa / 1e6; sigdigits=4)
