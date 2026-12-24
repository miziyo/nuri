# 불규칙한 진동 (solid3d_random): 결과의 값, 확인한 것, 항복과 피로의 판정.
# 응력 되풀이의 크기가 저마다 다르므로, 크기마다 피로 손상을 재서 더한다 (Dirlik의 분포와 Miner의 합).

const PEAK_TEXT = "$(round(Int, NuriSolid3D.PEAK_SIGMA_COUNT))σ"

# 부품마다의 (이름, `RandomStressCheck`). 부품이 하나면 이름이 비어 있다.
random_parts(result::NuriSolid3D.RandomCaseResult) = result.stress_check === nothing ? [(part.name, part.check) for part in result.parts] : [("", result.stress_check)]

# 최대 응력이 가장 큰 부품의 `peak`과 1σ 응력이 가장 큰 부품의 `highest`. 부품이 하나면 그 부품의 값이다.
function highest_places(result::NuriSolid3D.RandomCaseResult)
    checks = last.(random_parts(result))
    return argmax(place -> NuriSolid3D.peak_stress(place.stress), [check.peak for check in checks]),
           argmax(place -> NuriSolid3D.rms_stress(place.stress), [check.highest for check in checks])
end

function result_quantities(result::NuriSolid3D.RandomCaseResult)
    response, check = result.response, result.stress_check
    unit, spots = response.unit_response, check === nothing ? part_spots(result.parts) : check.exclusion.spots
    peak, highest = highest_places(result)
    note = isempty(spots) || check === nothing ? "" : ". 요소를 줄이면 끝없이 커지는 자리에서 $(check.exclusion.distance_m) m 안을 뺀 값"
    found = [quantity("max_rms_displacement", result.displacement_rms_m, "m"; location=result.displacement_point, note="바닥에 대한 상대 변위의 1σ"),
             quantity("max_peak_von_mises", NuriSolid3D.peak_stress(peak.stress), "Pa"; location=peak.point, note="일정한 응력 + 흔들리는 응력의 $(PEAK_TEXT)$(note)"),
             quantity("max_rms_von_mises", NuriSolid3D.rms_stress(highest.stress), "Pa"; location=highest.point, note="흔들리는 응력의 1σ$(note)"),
             quantity("peaks_per_second", NuriSolid3D.peak_rate(highest.stress.moments), "1/s"; note="1σ 응력이 가장 큰 자리에서 1초에 나오는 응력의 봉우리 수"),
             quantity("base_rms_acceleration", NuriSolid3D.rms_acceleration(response.spectrum), "m/s²"; note="바닥 가속도의 1σ"),
             quantity("response_change", result.response_change, ""; note="요소를 줄였을 때 응답이 바뀐 비율")]
    if unit.loaded_state !== nothing
        steady_m, steady_point = argmax(first, NuriSolid3D.max_displacement.(NuriSolid3D.part_states(unit)))
        push!(found, quantity("steady_max_displacement", steady_m, "m"; location=steady_point),
              quantity("peak_point_steady_von_mises", peak.stress.steady_pa, "Pa"; location=peak.point, note="max_peak_von_mises의 자리에서 일정한 하중이 만든 응력"))
    end
    if check === nothing
        for part in result.parts
            place, shaken = part.check.peak, part.check.highest
            push!(found, quantity("$(part.name)_max_peak_von_mises", NuriSolid3D.peak_stress(place.stress), "Pa"; location=place.point),
                  quantity("$(part.name)_max_rms_von_mises", NuriSolid3D.rms_stress(shaken.stress), "Pa"; location=shaken.point))
        end
        append!(found, joint_pressure_quantities(unit.loaded_state))
    end
    for point in result.points
        push!(found, quantity("$(point.name)_rms_displacement", norm(point.displacement_rms_m), "m"; location=point.position),
              quantity("$(point.name)_rms_acceleration", norm(point.acceleration_rms_m_s2), "m/s²"; location=point.position))
    end
    append!(found, excluded_quantities(spots))
    first_hz, last_hz = extrema(response.spectrum.frequencies_hz)
    resonances = filter(frequency -> first_hz <= frequency <= last_hz, unit.modal.frequencies_hz)
    append!(found, [quantity("resonance_$(position)", value, "Hz") for (position, value) in enumerate(resonances)])
    return found
end

function result_series(result::NuriSolid3D.RandomCaseResult)
    frequencies_hz = result.response.unit_response.frequencies_hz
    along = (along="frequency", along_unit="Hz", along_values=frequencies_hz)
    found = [one_series("base_acceleration_density", "(m/s²)²/Hz", [NuriSolid3D.density_at(result.response.spectrum, value) for value in frequencies_hz]; along...)]
    if !isempty(result.stress_densities)
        push!(found, one_series("peak_point_von_mises_density", "Pa²/Hz", result.stress_densities; along...))
    end
    append!(found, [one_series("$(point.name)_acceleration_density", "(m/s²)²/Hz", point.acceleration_densities; along...) for point in result.points])
    return found
end

function result_checks(result::NuriSolid3D.RandomCaseResult)
    decided(name) = [decision for decision in result.decisions.decisions if decision.name == name]
    percent(value) = "$(round(100 * value; sigdigits=2))%"
    ratio, check = NuriSolid3D.SIZE_CHECK_RATIO, result.stress_check
    is_far = any(is_warning, decided("mesh.element_size.final"))
    text = "요소를 $(ratio)배 크게 해서 다시 풀면 공진 진동수와 가장 큰 1σ 변위가 많아야 $(percent(result.response_change)) 바뀝니다."
    if is_far
        text *= " 한도 (analysis.response_tolerance)보다 큽니다. 요소 크기를 줄이거나 mesh.max_dofs를 늘려 다시 푸십시오."
    end
    found = [record("name" => "response_convergence", "status" => is_far ? "warning" : "ok", "text" => text)]
    if any(is_warning, decided("analysis.mode_count"))
        push!(found, record("name" => "mode_range", "status" => "warning", "text" => MODE_RANGE_TEXT))
    end
    if check === nothing
        append!(found, assembly_shaking_checks(result, decided))
    else
        push!(found, stress_convergence_check(check))
        if is_at_excluded_edge(check)
            push!(found, record("name" => "excluded_stress", "status" => "warning", "text" => EXCLUDED_EDGE_TEXT))
        end
    end
    half_pa = maximum(NuriSolid3D.peak_stress(one.half_damping_peak.stress) for (_, one) in random_parts(result))
    push!(found, damping_check(result.response.unit_response.damping_ratio, half_pa, decided("analysis.damping_ratio")))
    is_missing = result.has_steady_load && result.response.unit_response.loaded_state === nothing
    text = is_missing ? "일정한 하중의 응력을 넣지 않았습니다. 자동 설정에서 analysis.load_stress를 자동으로 두고 다시 푸십시오." :
           "흔들리는 응력의 최대는 1σ의 $(round(Int, NuriSolid3D.PEAK_SIGMA_COUNT))배로 봅니다. 이보다 큰 순간은 전체 시간의 0.3%입니다." *
           (result.has_steady_load ? " 일정한 하중의 응력은 방향이 같다고 보고 더했습니다. 실제 값은 이보다 크지 않습니다." : "")
    # 부품이 여럿이면 판정할 응력은 부품마다의 기록 (`part_stress_record`)에 있다.
    push!(found, record("name" => "random_stress", "status" => is_missing ? "unknown" : "ok", "text" => text, "has_steady" => result.has_steady_load,
                        (check === nothing ? () : judged_entries(check))...))
    return found
end

judged_entries(check::NuriSolid3D.RandomStressCheck) =
    ("total_Pa" => NuriSolid3D.peak_stress(check.peak.stress), "half_damping_total_Pa" => NuriSolid3D.peak_stress(check.half_damping_peak.stress),
     "places" => stored_place.(check.harmful), "half_damping_places" => stored_place.(check.half_damping_harmful))

function is_at_excluded_edge(check::NuriSolid3D.RandomStressCheck)
    places = [check.highest; check.peak; check.harmful; check.half_damping_peak; check.half_damping_harmful]
    return !isempty(check.exclusion.spots) && any(place -> NuriSolid3D.depends_on_distance(check.exclusion, place.point), places)
end

# 피로를 볼 자리 하나: 흔들리는 응력의 스펙트럼 모멘트 (m0, m1, m2, m4)와 일정한 응력.
function stored_place(place::NuriSolid3D.RandomPlace)
    moments = place.stress.moments
    return record("moments" => [moments.m0, moments.m1, moments.m2, moments.m4], "mean_Pa" => place.stress.mean_pa)
end

# 백만 번을 견디는 응력보다 작은 되풀이도 손상을 준다. 큰 되풀이가 섞이면 작은 되풀이도 균열을 키우기 때문이다 (Haibach의 기울기 2k − 1).
const SMALL_CYCLE_SLOPE = 2 * FATIGUE_SLOPE - 1
# 손상의 합이 1이면 부러진다는 것이 Miner의 규칙이다. 크기가 섞인 시험에서는 1보다 먼저 부러지는 일이 많아 작게 잡는다.
const ALLOWED_DAMAGE = 0.3
# 판정의 여유를 찾는 범위와 정밀도.
const LARGEST_DAMAGE_MARGIN = 1e6
const DAMAGE_MARGIN_STEPS = 60
# 이보다 긴 시간은 "100년이 넘음"으로 알린다.
const LONG_LIFE_S = 100 * 365.25 * 86400

"""
    damage_rate(strength, sensitivity, moments, mean_pa, factor) -> Float64

불규칙한 응력이 1초에 쌓는 피로 손상 (1/s). 응력을 모두 `factor`배로 키워서 잰다.

크기가 S인 되풀이를 견디는 횟수는 N(S) = 10⁶ (σ_D / S)^k다. S가 백만 번의 강도 σ_D보다 크면 k = $(FATIGUE_SLOPE), 작으면 k = $(SMALL_CYCLE_SLOPE)이다.
되풀이마다 평균 응력 `mean_pa`의 몫만큼 S를 키운다 (`NuriSolid3D.equivalent_amplitude`). 되풀이의 분포는 `NuriSolid3D.cycle_spread`다.
"""
function damage_rate(strength::FatigueStrength, sensitivity::Real, moments::NuriSolid3D.SpectralMoments, mean_pa::Real, factor::Real)
    rms_pa = NuriSolid3D.rms_of(moments)
    if rms_pa <= 0
        return 0.0
    end
    per_cycle = NuriSolid3D.mean_over_cycles(NuriSolid3D.cycle_spread(moments)) do ratio
        amplitude_pa = NuriSolid3D.equivalent_amplitude(sensitivity, ratio * rms_pa, mean_pa)
        use = factor * amplitude_pa / strength.limit_pa
        return use^(use > 1 ? FATIGUE_SLOPE : SMALL_CYCLE_SLOPE) / FATIGUE_KNEE_CYCLES
    end
    return NuriSolid3D.peak_rate(moments) * per_cycle
end

"""
    damage_margin(rate_at, time_s) -> Float64

`time_s` 동안의 손상이 $(ALLOWED_DAMAGE)이 될 때까지 응력을 키울 수 있는 배수. `rate_at(배수)`는 그때 1초에 쌓이는 손상이다.
"""
function damage_margin(rate_at, time_s::Real)
    lower, upper = -log(LARGEST_DAMAGE_MARGIN), log(LARGEST_DAMAGE_MARGIN)
    for _ in 1:DAMAGE_MARGIN_STEPS
        middle = (lower + upper) / 2
        if rate_at(exp(middle)) * time_s > ALLOWED_DAMAGE
            upper = middle
        else
            lower = middle
        end
    end
    return exp(lower)
end

"""
    judge_random_shaking(params, stored) -> JsonRecord

불규칙하게 흔들리는 부품의 판정. 항복은 일정한 응력 + $(PEAK_TEXT)를 항복 강도와 견준다. 피로는 `judge_random_fatigue`가 본다.
응력의 오차만큼 키워서 보고, 감쇠비가 가정한 값이면 절반일 때도 기준을 만족해야 `"ok"`다. 칸의 뜻은 `judge_shaking`과 같다. 조립품은 부품마다 판정한다 (`judge_shaken_assembly`).
"""
function judge_random_shaking(params, stored)
    checks = get(stored, "checks", Any[])
    position = findfirst(check -> check["name"] == "random_stress", checks)
    if position === nothing
        return record("verdict" => "unknown", "safety_factor" => nothing, "required" => get(get(params, "criteria", Dict()), "safety_factor", DEFAULT_SAFETY_FACTOR),
                      "reasons" => ["근거가 없는 결과입니다. 다시 풀면 확인합니다."])
    end
    found = checks[position]
    has_steady = found["has_steady"]
    function stresses_of(entry, is_assumed)
        half(name) = entry[is_assumed ? "half_damping_$(name)" : name]
        return (total_pa=entry["total_Pa"], half_total_pa=half("total_Pa"), places=entry["places"], half_places=half("places"), has_steady=has_steady)
    end
    doubts = [check["text"] for check in checks if check["status"] != "ok" && check["name"] ∉ ("damping", "part_stress_convergence")]
    options = (judge_life=judge_random_fatigue, stress_name=has_steady ? "일정한 하중과 흔들림 ($(PEAK_TEXT))을 합친 최대 응력" : "흔들릴 때의 최대 응력 ($(PEAK_TEXT))")
    by_part = findfirst(check -> check["name"] == "part_stress_convergence", checks)
    if by_part !== nothing
        return judge_shaken_assembly(params, stored, checks[by_part]["parts"], doubts; stresses_of=stresses_of, options...)
    end
    is_assumed = any(check -> check["name"] == "damping" && check["status"] != "ok", checks)
    change = maximum((something(get(check, "change", nothing), 0.0) for check in checks); init=0.0)
    return judge_shaken_part(params, stresses_of(found, is_assumed), (total=change, fatigue=change), doubts; options...)
end

"""
    judge_random_fatigue(params, stresses, change, required, can_be_shorter) -> (JsonRecord, 감쇠비가 절반일 때의 여유, reasons)

불규칙한 진동의 피로. 자리마다 손상을 재고 가장 나쁜 자리로 판정한다.

- `safety_factor`: 흔드는 시간 `criteria.shaking_time` 동안의 손상이 $(ALLOWED_DAMAGE)이 될 때까지 응력을 키울 수 있는 배수. 시간을 적지 않으면 `nothing`이다.
- `damage`: 그 시간 동안의 손상 (응력의 오차만큼 키운 값).
- `life_s`: 안전 기준을 지키며 흔들 수 있는 시간. 감쇠비가 가정한 값이면 절반일 때도 본다.
- `strength_Pa`, `rms_Pa`, `mean_Pa`: 백만 번을 견디는 응력, 가장 나쁜 자리의 흔들리는 응력의 1σ, 일정한 응력.
"""
function judge_random_fatigue(params, stresses, change, required, can_be_shorter)
    material, time_s = get(params, "material", Dict()), get(get(params, "criteria", Dict()), "shaking_time", nothing)
    strength, sensitivity = fatigue_strength(material), mean_stress_sensitivity(material)
    unknown(text) = (record("safety_factor" => nothing, "strength_Pa" => nothing, "shaking_time_s" => time_s, "life_s" => nothing), nothing, [text])
    if strength === nothing
        return unknown(UNKNOWN_FATIGUE_TEXT)
    elseif sensitivity === nothing && any(place -> place["mean_Pa"] > 0, [stresses.places; stresses.half_places])
        return unknown(UNKNOWN_MEAN_STRESS_TEXT)
    end
    rate(place, factor) = damage_rate(strength, something(sensitivity, 0.0), NuriSolid3D.SpectralMoments(place["moments"]...), place["mean_Pa"], factor * (1 + change))
    worst(places, factor) = argmax(place -> rate(place, factor), places)
    margin(places) = time_s === nothing ? nothing : damage_margin(factor -> maximum(place -> rate(place, factor), places), time_s)
    place, nominal, halved = worst(stresses.places, 1.0), margin(stresses.places), margin(stresses.half_places)
    rms_pa, mean_pa = sqrt(place["moments"][1]), place["mean_Pa"]
    damage = time_s === nothing ? nothing : rate(place, 1.0) * time_s
    reasons = String["피로에 가장 나쁜 자리에서 흔들리는 응력의 1σ는 $(megapascal(rms_pa)) MPa입니다." *
                     (mean_pa > 0 ? " 일정한 응력은 $(megapascal(mean_pa)) MPa입니다. 이 응력이 피로를 앞당기는 몫도 넣었습니다 (평균 응력 민감도 $(round(sensitivity; sigdigits=2)), FKM 지침)." : "")]
    if time_s === nothing
        push!(reasons, "흔드는 시간을 몰라 피로를 판정하지 못합니다. criteria.shaking_time을 적으십시오.")
    else
        push!(reasons, "$(duration_text(time_s)) 동안의 피로 손상은 $(short_number(damage))입니다. 한도는 $(ALLOWED_DAMAGE)입니다 (툴이 정한 조심스러운 값, 1이면 부러짐). " *
                       "응력이 $(round(nominal; sigdigits=3))배로 커지면 한도에 닿습니다.")
    end
    life_s, life_reasons = can_be_shorter ? random_life(places -> maximum(entry -> rate(entry, required), places), stresses) : (nothing, String[])
    append!(reasons, life_reasons)
    push!(reasons, "백만 번을 견디는 응력은 $(megapascal(strength.limit_pa)) MPa로 보았습니다. 근거: $(strength.reason).", FATIGUE_LIMITS_TEXT)
    fatigue = record("safety_factor" => nominal, "strength_Pa" => strength.limit_pa, "shaking_time_s" => time_s, "life_s" => life_s,
                     "damage" => damage, "rms_Pa" => rms_pa, "mean_Pa" => mean_pa)
    return fatigue, halved, reasons
end

# 안전 기준을 지키며 흔들 수 있는 시간 (s)과 그 글. `rate_of(자리들)`은 응력을 안전 기준만큼 키웠을 때 1초의 손상이다.
function random_life(rate_of, stresses)
    nominal, halved = rate_of(stresses.places), rate_of(stresses.half_places)
    highest = max(nominal, halved)
    if highest <= 0
        return nothing, String[]
    end
    life_s = ALLOWED_DAMAGE / highest
    condition = halved > nominal ? "감쇠비가 가정한 값의 절반이면, " : ""
    return life_s, ["$(condition)안전 기준을 지키며 흔들 수 있는 시간은 " * (life_s > LONG_LIFE_S ? "100년이 넘습니다." : "약 $(duration_text(life_s))입니다.")]
end
