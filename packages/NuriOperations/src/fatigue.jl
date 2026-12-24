# 피로 판정: 재질의 피로 강도 (FKM 지침의 식)와 견딜 수 있는 흔들림의 횟수.

"""
    FatigueGroup(name, text, strength_ratio, roughness_factor, smallest_tensile_mpa, has_late_knee, mean_slope, mean_offset)

피로 강도의 식에 쓰는 재질 묶음 하나. 값은 FKM 지침 (Analytical Strength Assessment)의 표에서 왔다.

- `strength_ratio`: 백만 번을 견디는 응력의 크기 / 인장 강도 (f_W).
- `roughness_factor` (a_R)와 `smallest_tensile_mpa` (R_m,N,min): 표면이 거칠 때 줄이는 식의 상수.
- `has_late_knee`: 백만 번 뒤에도 1억 번까지 강도가 천천히 줄어드는지 (알루미늄과 오스테나이트계 스테인리스강).
- `mean_slope` (a_M)와 `mean_offset` (b_M): 평균 응력 민감도의 식의 상수 (`mean_stress_sensitivity`). 스테인리스강은 지침의 강 값이다.
"""
struct FatigueGroup
    name::String
    text::String
    strength_ratio::Float64
    roughness_factor::Float64
    smallest_tensile_mpa::Float64
    has_late_knee::Bool
    mean_slope::Float64
    mean_offset::Float64
end

const FATIGUE_GROUPS = [
    FatigueGroup("steel", "압연한 강", 0.45, 0.22, 400.0, false, 0.35, -0.1),
    FatigueGroup("stainless_steel", "스테인리스강", 0.40, 0.22, 400.0, true, 0.35, -0.1),
    FatigueGroup("aluminium", "알루미늄 (압연, 압출, 단조)", 0.30, 0.22, 133.0, true, 1.0, -0.04),
]

const FATIGUE_KNEE_CYCLES = 1e6
const LATE_FATIGUE_KNEE_CYCLES = 1e8
const FATIGUE_SLOPE = 5
const LATE_FATIGUE_SLOPE = 15
# 이보다 적은 횟수에서는 항복이 섞여서 이 식을 쓰지 못한다.
const SMALLEST_FATIGUE_CYCLES = 1e4
# 압연하거나 단조한 그대로의 표면 (Rz 200 µm). 표면을 모르면 약한 쪽으로 본다.
const DEFAULT_ROUGHNESS_M = 200e-6

"""
    FatigueStrength(limit_pa, group, reason)

부품 표면의 피로 강도. `limit_pa`는 백만 번을 견디는 응력의 크기 (평균 응력 0)다.
`group`이 `nothing`이면 사용자가 적은 값이고, 횟수가 몇이든 그 값을 쓴다.
"""
struct FatigueStrength
    limit_pa::Float64
    group::Union{Nothing, FatigueGroup}
    reason::String
end

"""
    roughness_reduction(group, tensile_pa, roughness_m) -> Float64

거친 표면이 피로 강도를 줄이는 비율: K_R = 1 − a_R lg(Rz / µm) lg(2 R_m / R_m,N,min). 1 µm보다 매끈하면 1이다.
"""
function roughness_reduction(group::FatigueGroup, tensile_pa::Real, roughness_m::Real)
    roughness_um = max(roughness_m * 1e6, 1.0)
    return min(1.0, 1 - group.roughness_factor * log10(roughness_um) * log10(2 * tensile_pa / 1e6 / group.smallest_tensile_mpa))
end

"""
    mean_stress_sensitivity(material) -> Float64 또는 nothing

평균 응력 민감도 M = a_M · 10⁻³ · R_m / MPa + b_M (FKM 지침). 0보다 작으면 0이다.
일정하게 당기는 응력이 피로 강도를 얼마나 줄이는지 나타낸다. 인장 강도나 재질 묶음을 모르면 `nothing`이다.
"""
function mean_stress_sensitivity(material::AbstractDict)
    tensile_pa, group = tensile_and_group(material)
    if tensile_pa === nothing || group === nothing
        return nothing
    end
    return max(0.0, group.mean_slope * tensile_pa / 1e9 + group.mean_offset)
end

# 케이스에 적은 인장 강도와 재질 묶음. 둘 다 없고 이름과 항복 강도가 재질 표와 같으면 표의 값을 쓴다 (앞에서 만든 케이스).
function tensile_and_group(material::AbstractDict)
    tensile_pa, group_name = get(material, "tensile_strength", nothing), get(material, "fatigue_group", nothing)
    if tensile_pa === nothing && group_name === nothing
        position = findfirst(entry -> entry.name == get(material, "name", "") && entry.yield_strength_pa == get(material, "yield_strength", 0.0), MATERIALS)
        if position !== nothing
            tensile_pa, group_name = MATERIALS[position].tensile_strength_pa, MATERIALS[position].fatigue_group
        end
    end
    position = findfirst(group -> group.name == group_name, FATIGUE_GROUPS)
    return tensile_pa, position === nothing ? nothing : FATIGUE_GROUPS[position]
end

"""
    fatigue_strength(material) -> FatigueStrength 또는 nothing

케이스의 `[material]`에서 피로 강도를 구한다. 구할 값이 없으면 `nothing`이다.

1. `fatigue_strength`가 있으면 그 값을 쓴다.
2. `tensile_strength`와 `fatigue_group`이 있으면 f_W · R_m · K_R이다.
3. 둘 다 없고 이름과 항복 강도가 재질 표와 같으면 표의 값을 쓴다 (앞에서 만든 케이스).
"""
function fatigue_strength(material::AbstractDict)
    given_pa = get(material, "fatigue_strength", nothing)
    if given_pa !== nothing
        return FatigueStrength(given_pa, nothing, "케이스에 적은 값")
    end
    tensile_pa, group = tensile_and_group(material)
    if tensile_pa === nothing || group === nothing
        return nothing
    end
    roughness_m = get(material, "surface_roughness", DEFAULT_ROUGHNESS_M)
    reduction = roughness_reduction(group, tensile_pa, roughness_m)
    if reduction <= 0
        return nothing
    end
    reason = "$(group.text): 인장 강도 $(megapascal(tensile_pa)) MPa × $(group.strength_ratio) × 표면의 영향 $(round(reduction; sigdigits=2)) (Rz $(round(roughness_m * 1e6; sigdigits=3)) µm), FKM 지침"
    return FatigueStrength(group.strength_ratio * tensile_pa * reduction, group, reason)
end

"""
    strength_at(strength, cycles) -> Float64

`cycles`번 흔들려도 견디는 응력의 크기 (Pa). `cycles`가 `Inf`이면 끝없이 흔들릴 때의 값이다. 1만 번보다 적으면 1만 번의 값을 쓴다.
"""
function strength_at(strength::FatigueStrength, cycles::Real)
    if strength.group === nothing
        return strength.limit_pa
    elseif cycles < FATIGUE_KNEE_CYCLES
        return strength.limit_pa * (FATIGUE_KNEE_CYCLES / max(cycles, SMALLEST_FATIGUE_CYCLES))^(1 / FATIGUE_SLOPE)
    elseif strength.group.has_late_knee
        return strength.limit_pa * (FATIGUE_KNEE_CYCLES / min(cycles, LATE_FATIGUE_KNEE_CYCLES))^(1 / LATE_FATIGUE_SLOPE)
    end
    return strength.limit_pa
end

"""
    cycles_to_failure(strength, stress_pa) -> Float64 또는 nothing

크기가 `stress_pa`인 응력을 견디는 횟수. 끝없이 견디면 `Inf`다.
1만 번을 견디지 못하거나, 적은 피로 강도보다 커서 횟수를 알 수 없으면 `nothing`이다.
"""
function cycles_to_failure(strength::FatigueStrength, stress_pa::Real)
    if stress_pa <= strength_at(strength, Inf)
        return Inf
    elseif strength.group === nothing || stress_pa > strength_at(strength, SMALLEST_FATIGUE_CYCLES)
        return nothing
    elseif stress_pa < strength.limit_pa
        return FATIGUE_KNEE_CYCLES * (strength.limit_pa / stress_pa)^LATE_FATIGUE_SLOPE
    end
    return FATIGUE_KNEE_CYCLES * (strength.limit_pa / stress_pa)^FATIGUE_SLOPE
end

const UNKNOWN_FATIGUE_TEXT = "재질의 피로 강도를 몰라 오래 흔들려도 견디는지 판정하지 못합니다. 재질 표에서 고르거나, 인장 강도 (material.tensile_strength)와 재질 묶음 (material.fatigue_group), 또는 시험한 피로 강도 (material.fatigue_strength)를 적으십시오."
const FATIGUE_LIMITS_TEXT = "피로는 용접한 곳, 녹슨 곳, 맞닿아 비비는 곳, 100 °C가 넘는 곳에는 맞지 않습니다. 그런 곳은 따로 확인하십시오."

"""
    judge_fatigue(params, stress_pa, frequency_hz, required; life_cases, stress_name="최대 응력") -> (JsonRecord, reasons)

응력의 크기 `stress_pa`로 `frequency_hz`에서 계속 흔들 때의 피로를 본다. 평균 응력은 0이다.
일정한 응력이 있으면 `NuriSolid3D.equivalent_amplitude`로 바꾼 크기를 준다. `stress_name`은 글에서 이 응력을 부르는 이름이다. `reasons`는 근거의 글이다.

- `safety_factor`: 피로 강도 / 응력. 피로 강도를 모르면 `nothing`이다.
- `strength_Pa`: 흔드는 시간 `criteria.shaking_time` 동안 견디는 응력의 크기. 시간을 적지 않으면 끝없이 견디는 값이다.
- `shaking_time_s`: 케이스의 흔드는 시간. 적지 않으면 `nothing`이다.
- `life_s`: 안전 기준을 지키며 흔들 수 있는 시간. `life_cases` 가운데 가장 짧은 시간이다. 끝이 없거나 모르면 `nothing`이다.

`life_cases`의 원소는 (응력의 크기, 진동수, 감쇠비가 절반일 때인지)다.
시간을 줄여도 안전하지 않으면 (항복이 약하거나 응력을 믿을 수 없음) 빈 목록을 준다.
"""
function judge_fatigue(params, stress_pa::Real, frequency_hz, required::Real; life_cases=[(stress_pa, frequency_hz, false)], stress_name="최대 응력")
    time_s = get(get(params, "criteria", Dict()), "shaking_time", nothing)
    strength = fatigue_strength(get(params, "material", Dict()))
    if strength === nothing
        return record("safety_factor" => nothing, "strength_Pa" => nothing, "shaking_time_s" => time_s, "life_s" => nothing), [UNKNOWN_FATIGUE_TEXT]
    end
    cycles = shaking_cycles(params, frequency_hz)
    strength_pa = strength_at(strength, cycles)
    margin = stress_pa > 0 ? strength_pa / stress_pa : nothing
    span = isfinite(cycles) ? "$(duration_text(time_s)) ($(cycles_text(cycles))) 동안" : "끝없이"
    reasons = ["$(span) 흔들려도 견디는 응력은 $(megapascal(strength_pa)) MPa입니다" * (margin === nothing ? "." : ". $(stress_name)의 $(round(margin; sigdigits=3))배입니다 (피로).") * " 근거: $(strength.reason)."]
    life_s, life_reasons = shaking_life(strength, life_cases, required)
    append!(reasons, life_reasons)
    push!(reasons, FATIGUE_LIMITS_TEXT)
    return record("safety_factor" => margin, "strength_Pa" => strength_pa, "shaking_time_s" => time_s, "life_s" => life_s), reasons
end

# 안전 기준을 지키며 흔들 수 있는 가장 짧은 시간 (s)과 그 글. 끝이 없거나 모르면 시간은 `nothing`이다.
function shaking_life(strength::FatigueStrength, life_cases, required)
    if isempty(life_cases)
        return nothing, String[]
    end
    # 1만 번도 견디지 못하면 0, 끝없이 견디면 `Inf`다.
    function seconds((stress_pa, frequency_hz, _))
        cycles = something(cycles_to_failure(strength, stress_pa * required), 0.0)
        return cycles == 0 ? 0.0 : frequency_hz === nothing ? Inf : cycles / frequency_hz
    end
    worst = argmin(seconds, life_cases)
    life_s = seconds(worst)
    condition = worst[3] ? "감쇠비가 가정한 값의 절반이면, " : ""
    if life_s == 0
        return nothing, strength.group === nothing ? String[] : ["$(condition)안전 기준을 지키며 $(cycles_text(SMALLEST_FATIGUE_CYCLES))도 흔들 수 없습니다."]
    elseif !isfinite(life_s)
        return nothing, String[]
    end
    return life_s, ["$(condition)안전 기준을 지키며 흔들 수 있는 시간은 약 $(duration_text(life_s))입니다 ($(cycles_text(life_s * worst[2])), $(round(worst[2]; sigdigits=3)) Hz로 계속 흔들 때)."]
end

# 케이스의 흔드는 시간 동안의 횟수. 시간을 적지 않으면 `Inf`다.
function shaking_cycles(params, frequency_hz)
    time_s = get(get(params, "criteria", Dict()), "shaking_time", nothing)
    return time_s === nothing || frequency_hz === nothing ? Inf : time_s * frequency_hz
end

# 두 자리로 줄인 수. 10 이상이면 소수점을 쓰지 않는다.
function short_number(value::Real)
    shown = round(value; sigdigits=2)
    return isinteger(shown) ? string(round(BigInt, shown)) : string(shown)
end

function duration_text(seconds::Real)
    for (size, name) in ((365.25 * 86400, "년"), (86400, "일"), (3600, "시간"), (60, "분"))
        if seconds >= size
            return "$(short_number(seconds / size))$(name)"
        end
    end
    return "$(short_number(seconds))초"
end

function cycles_text(cycles::Real)
    return cycles >= 1e8 ? "$(short_number(cycles / 1e8))억 번" : cycles >= 1e4 ? "$(short_number(cycles / 1e4))만 번" : "$(short_number(cycles))번"
end
