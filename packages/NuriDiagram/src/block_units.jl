# 생성자의 키워드 이름 끝에 적힌 단위 (`resistance_Ohm`, `damping_N_m_s_rad`)를 화면에 쓰는 글로 옮긴다.

# 이름 끝 ⇒ 단위. 두 가지로 읽히는 끝 (`_A_m2`, `_1_K`)은 여기 두지 않고 아래 표에 이름으로 적는다.
const UNIT_SUFFIXES = Dict{String, String}(
    "V" => "V", "A" => "A", "Ohm" => "Ω", "F" => "F", "H" => "H", "S" => "S", "Wb" => "Wb", "T" => "T", "C" => "C",
    "Ah" => "A·h", "W" => "W", "VA" => "V·A", "var" => "var", "VAr" => "var", "Hz" => "Hz", "s" => "s", "eV" => "eV",
    "mV" => "mV", "pu" => "pu", "m" => "m", "mm" => "mm", "m2" => "m²", "cm2" => "cm²", "m3" => "m³", "kg" => "kg", "N" => "N", "K" => "K",
    "Pa" => "Pa", "bar" => "bar", "rad" => "rad", "deg" => "°", "rpm" => "rpm", "rev" => "rev", "percent" => "%",
    "m_s" => "m/s", "m_s2" => "m/s²", "rad_s" => "rad/s", "deg_s" => "°/s", "rev_s" => "rev/s", "N_m" => "N·m",
    "N_s_m" => "N·s/m", "N_m_s_rad" => "N·m·s/rad", "N_m_rad" => "N·m/rad", "N_m_s" => "N·m·s", "N_s" => "N·s",
    "N_Pa" => "N/Pa", "N_m_rpm2" => "N·m/rpm²", "kg_m2" => "kg·m²", "kg_m3" => "kg/m³", "g_cm3" => "g/cm³", "kg_s" => "kg/s",
    "m3_s" => "m³/s", "m3_rad" => "m³/rad", "m3_rev" => "m³/rev", "m3_kg" => "m³/kg", "m2_s" => "m²/s",
    "m2_Pa" => "m²/Pa", "m_Pa" => "m/Pa", "m2_N" => "m²/N", "m_V" => "m/V", "Pa_s" => "Pa·s", "Pa_m3" => "Pa/m³",
    "Pa_s_m3" => "Pa·s/m³", "Pa_s_m6" => "Pa·s/m⁶", "Pa_s_kg" => "Pa·s/kg", "J_kg" => "J/kg", "J_mol" => "J/mol",
    "J_K" => "J/K", "J_kgK" => "J/(kg·K)", "J_kg_K" => "J/(kg·K)", "W_K" => "W/K", "kW_K" => "kW/K", "K_W" => "K/W",
    "W_mK" => "W/(m·K)", "W_m_K" => "W/(m·K)", "W_m2_K" => "W/(m²·K)", "W_m2K" => "W/(m²·K)", "W_m2" => "W/m²",
    "W_m2_K4" => "W/(m²·K⁴)", "m2K_W" => "m²·K/W", "V_K" => "V/K", "V_s" => "V/s", "A_s" => "A/s", "V_s_m" => "V·s/m",
    "V_s_rad" => "V·s/rad", "V_per_A" => "V/A", "mV_s_deg" => "mV·s/°", "N_A" => "N/A", "N_m_A" => "N·m/A",
    "W_A" => "W/A", "Hz_V" => "Hz/V", "Hz_s" => "Hz/s", "Wb_rad" => "Wb/rad", "Ohm_m" => "Ω/m", "Ohm_km" => "Ω/km",
    "H_m" => "H/m", "F_m" => "F/m", "S_m" => "S/m", "m2_A_W" => "m²·A/W", "T_m_A" => "T·m/A",
    "mol_m3" => "mol/m³", "m3_mol" => "m³/mol", "g_mol" => "g/mol", "degC2" => "1/°C²", "degC4" => "1/°C⁴",
)

# 끝만 보아서는 알 수 없는 이름. 정규식에 맞으면 이 단위다.
const NAMED_UNITS = [
    r"(stiffness|spring_constant)_N_m$" => "N/m",
    r"(field_strengths?|coupling|coercivity)_A_m$" => "A/m",
    r"plating_exchange_current_A_m2$" => "A/m²",
    r"stress_coefficient_C_m2$" => "C/m²",
    r"^beta_A_V2$" => "A/V²",
    r"voltage_gain_F_V$" => "F/V",
    r"_1_degC$" => "1/°C",
    r"^(alpha[01]|expansion|.*coefficient)_1_K$" => "1/K",
    r"_1_K2$" => "1/K²",
    r"damping_1_s$" => "1/s",
    r"^lambda_1_V$" => "1/V",
    r"reluctance_1_H$" => "1/H",
    r"(soc|state_of_charge)$" => "",
    r"^side_[12]_side_" => "",
]

"""
    keyword_unit(keyword) -> String

키워드 이름에 적힌 단위. 단위가 없으면 빈 글이다. `losses_W_table`처럼 뒤에 `table`이 붙은 이름도 읽는다.
"""
function keyword_unit(keyword::Symbol)
    name = replace(String(keyword), r"_tables?$" => "")
    for (pattern, unit) in NAMED_UNITS
        if occursin(pattern, name)
            return unit
        end
    end
    words = split(name, '_')
    for start in 2:length(words)
        unit = get(UNIT_SUFFIXES, join(words[start:end], '_'), nothing)
        if unit !== nothing
            return unit
        end
    end
    return ""
end
