# Simscape Electrical의 트랜지스터 단자 측정을 Nuri 접합식으로 옮긴다.
const BIPOLAR_LIBRARIES = (
    "ee_lib/Semiconductors & Converters/NPN Bipolar Transistor",
    "ee_lib/Semiconductors & Converters/PNP Bipolar Transistor",
)

"""
    bipolar_equation!(params)

단자 전압 V₁에서 I₁ (R_B + (h_fe + 1) R_E)를 빼서 접합의 I_S/β_F를 구한다.
h 매개변수의 동작점은 U = kT/q, I_h = (I_c − h_oe U) / h_fe로 두고
V_A = I_c/h_oe − V_ce + U ln(1 + I_h/(I_S/β_F))를 사용한다.
순방향 이득은 β_F = h_fe V_A / (I_c/h_oe − U − I_c (R_C + R_E))이다.
단자 저항 자체는 Nuri 합성 부품에 남는다.
"""
function bipolar_equation!(params)
    if get(params, "parameterization", nothing) ∉ (1, "datasheet")
        return nothing
    end
    required = ("Vbe", "Ib", "hfe", "hoe", "Ic", "Vce", "RB", "RC", "RE", "Tm")
    if !all(key -> haskey(params, key), required)
        throw(ArgumentError("트랜지스터의 단자 기준값을 모두 읽지 못했습니다"))
    end
    if !all(key -> params[key] isa Real && isfinite(params[key]), required)
        throw(ArgumentError("트랜지스터의 단자 기준값이 유한하지 않습니다"))
    end
    polarity = params["type"] == "pnp_bipolar_transistor" ? -1.0 : 1.0
    base_A = polarity * params["Ib"]
    base_V = polarity * params["Vbe"]
    collector_A = polarity * params["Ic"]
    collector_V = polarity * params["Vce"]
    gain = params["hfe"]
    admittance_S = params["hoe"]
    temperature_K = params["Tm"]
    if min(base_A, base_V, collector_A, collector_V, gain, admittance_S, temperature_K) <= 0
        throw(ArgumentError("트랜지스터의 순방향 부호와 온도, 이득을 확인하세요"))
    end
    if min(params["RB"], params["RC"], params["RE"]) < 0
        throw(ArgumentError("트랜지스터의 단자 저항은 0 이상이어야 합니다"))
    end
    thermal_V = NuriNetwork.ee_thermal_voltage_V(temperature_K)
    emitter_A = (gain + 1) * base_A
    junction_V = base_V - base_A * params["RB"] - emitter_A * params["RE"]
    offset_V = collector_A / admittance_S - thermal_V
    denominator_V = offset_V - collector_A * (params["RC"] + params["RE"])
    if junction_V <= 0 || denominator_V <= 0
        throw(ArgumentError("트랜지스터의 단자 전압 강하가 기준값을 넘습니다"))
    end
    ratio_A = base_A / expm1(junction_V / thermal_V)
    operating_A = (collector_A - admittance_S * thermal_V) / gain
    operating_V = thermal_V * log1p(operating_A / ratio_A)
    early_V = collector_A / admittance_S - collector_V + operating_V
    beta = gain * early_V / denominator_V
    saturation_A = beta * ratio_A
    if !all(isfinite, (early_V, beta, saturation_A)) || min(early_V, beta, saturation_A) <= 0
        throw(ArgumentError("트랜지스터의 유효한 접합 계수를 구할 수 없습니다"))
    end
    params["parameterization"] = "equation"
    params["BF"] = beta
    params["IS"] = saturation_A
    params["VAF"] = early_V
    return nothing
end

# 접합 용량이 없는 전류 바이어스에서는 처음 기울기가 매우 작다.
# 이때 희소 LU 경로로 피벗을 검사하면 정상 회로를 종속 상태로 오인하지 않는다.
function static_bipolar(params)
    if params["type"] ∉ ("npn_bipolar_transistor", "pnp_bipolar_transistor")
        return false
    end
    return get(params, "CBE", nothing) == 0 && get(params, "CBC", nothing) == 0
end
