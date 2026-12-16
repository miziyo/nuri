# 습공기 (MA) 기본 물성표를 공개 물성식으로 만든다.
# Simscape의 Moist Air Properties 블록이 받는 원자료 9개 (T, p_ws, h_w_vap, h_a, h_w, μ_a, μ_w, k_a, k_w)만 만든다.
# 파생 표 (0 °C 기준 엔탈피, c_p, Pr, ∫dh/T, c_p,d)는 moist_air_properties.jl이 블록 식으로 계산한다.
#
# 출처 (모두 공개 문서다):
# - 포화 수증기압과 증발 잠열: IAPWS SR1-86(1992), 식 (1), (2), (3), (6), (7).
# - 얼음 승화압: IAPWS R14-08(2011), 식 (6).
# - 건공기 이상기체 엔탈피: Lemmon, Jacobsen, Penoncello, Friend, J. Phys. Chem. Ref. Data 29, 331 (2000), 식 (25)와 표 12.
# - 수증기 이상기체 엔탈피: Wagner, Pruß, J. Phys. Chem. Ref. Data 31, 387 (2002) (IAPWS-95), 식 (6.5)와 표 6.1.
# - 건공기 희박 기체 점도와 열전도도: Lemmon, Jacobsen, Int. J. Thermophys. 25, 21 (2004), 식 (2)–(4)와 표 1–2.
# - 수증기 희박 기체 점도와 열전도도: IAPWS R12-08 (2008) 식 (11)과 IAPWS R15-11 (2011) 식 (16).

# 0 °C [K]. 엔탈피 표의 기준점이고 얼음 가지와 물 가지의 경계다.
const MOIST_AIR_ZERO_CELSIUS_K = 273.15

# SR1-86 포화 증기압 식 (1)의 계수 a₁..a₆와 지수.
const WATER_VAPOR_PRESSURE_A = (-7.85951783, 1.84408259, -11.7866497, 22.6807411, -15.9618719, 1.80122502)
const WATER_VAPOR_PRESSURE_EXPONENTS = (1.0, 1.5, 3.0, 3.5, 4.0, 7.5)

# SR1-86 포화 액체 밀도 식 (2)의 계수 b₁..b₆와 지수 (τ의 거듭제곱).
const WATER_SATURATED_LIQUID_B = (1.99274064, 1.09965342, -0.510839303, -1.75493479, -45.5170352, -6.74694450e5)
const WATER_SATURATED_LIQUID_EXPONENTS = (1 / 3, 2 / 3, 5 / 3, 16 / 3, 43 / 3, 110 / 3)

# SR1-86 포화 증기 밀도 식 (3)의 계수 c₁..c₆와 지수.
const WATER_SATURATED_VAPOR_C = (-2.03150240, -2.68302940, -5.38626492, -17.2991605, -44.7586581, -63.9201063)
const WATER_SATURATED_VAPOR_EXPONENTS = (2 / 6, 4 / 6, 8 / 6, 18 / 6, 37 / 6, 71 / 6)

# R14-08 승화압 식 (6)의 계수와 지수. 기준점은 삼중점 (273.16 K, 611.657 Pa)이다.
const WATER_TRIPLE_POINT_TEMPERATURE_K = 273.16
const WATER_TRIPLE_POINT_PRESSURE_PA = 611.657
const ICE_SUBLIMATION_A = (-21.2144006, 27.3203819, -6.10598130)
const ICE_SUBLIMATION_EXPONENTS = (0.333333333e-2, 1.20666667, 1.70333333)

"""
    water_vaporization_curve(temperature_K)

IAPWS SR1-86의 포화 수증기압 p_s [Pa], 기울기 dp_s/dT [Pa/K], 포화 액체와 증기 밀도 ρ′, ρ″ [kg/m³]를 낸다.

    τ = 1 − T/T_c
    ln(p_s/p_c) = (T_c/T) Σ aᵢ τ^eᵢ
    ρ′/ρ_c = 1 + Σ bᵢ τ^fᵢ
    ln(ρ″/ρ_c) = Σ cᵢ τ^gᵢ

T_c = 647.096 K, p_c = 22.064 MPa, ρ_c = 322 kg/m³다. 유효 범위는 273.16–647.096 K다.
"""
function water_vaporization_curve(temperature_K)
    critical_temperature_K = WATER_CRITICAL_TEMPERATURE_K
    theta = temperature_K / critical_temperature_K
    tau = 1 - theta

    # 식 (1): ln(p/p_c) = S/θ, S = Σ aᵢ τ^eᵢ.
    series = 0.0
    series_slope = 0.0
    for i in eachindex(WATER_VAPOR_PRESSURE_A)
        exponent = WATER_VAPOR_PRESSURE_EXPONENTS[i]
        series += WATER_VAPOR_PRESSURE_A[i] * tau^exponent
        series_slope += WATER_VAPOR_PRESSURE_A[i] * exponent * tau^(exponent - 1)
    end
    log_pressure_ratio = series / theta
    pressure_Pa = WATER_CRITICAL_PRESSURE_PA * exp(log_pressure_ratio)
    # d(S/θ)/dθ = (−dS/dτ θ − S)/θ²이고 dθ/dT = 1/T_c다.
    log_pressure_slope = (-series_slope * theta - series) / theta^2 / critical_temperature_K
    pressure_slope_Pa_K = pressure_Pa * log_pressure_slope

    # 식 (2): 포화 액체 밀도.
    liquid_ratio = 1.0
    for i in eachindex(WATER_SATURATED_LIQUID_B)
        liquid_ratio += WATER_SATURATED_LIQUID_B[i] * tau^WATER_SATURATED_LIQUID_EXPONENTS[i]
    end
    liquid_density_kg_m3 = WATER_CRITICAL_DENSITY_KG_M3 * liquid_ratio

    # 식 (3): 포화 증기 밀도.
    log_vapor_ratio = 0.0
    for i in eachindex(WATER_SATURATED_VAPOR_C)
        log_vapor_ratio += WATER_SATURATED_VAPOR_C[i] * tau^WATER_SATURATED_VAPOR_EXPONENTS[i]
    end
    vapor_density_kg_m3 = WATER_CRITICAL_DENSITY_KG_M3 * exp(log_vapor_ratio)

    return (; pressure_Pa, pressure_slope_Pa_K, liquid_density_kg_m3, vapor_density_kg_m3)
end

"""
    water_vaporization_enthalpy(temperature_K)

증발 잠열 h″ − h′ [J/kg]이다. SR1-86 식 (6)과 (7)의 차이에서 α가 지워진다.

    h″ − h′ = T dp_s/dT (1/ρ″ − 1/ρ′)
"""
function water_vaporization_enthalpy(temperature_K)
    curve = water_vaporization_curve(temperature_K)
    volume_change_m3_kg = 1 / curve.vapor_density_kg_m3 - 1 / curve.liquid_density_kg_m3
    return temperature_K * curve.pressure_slope_Pa_K * volume_change_m3_kg
end

"""
    ice_sublimation_pressure(temperature_K)

IAPWS R14-08 식 (6)의 얼음 Ih 승화압 p_subl [Pa]과 ln p_subl의 기울기 [1/K]를 낸다.

    θ = T/T_t,  ln(p_subl/p_t) = θ⁻¹ Σ aᵢ θ^bᵢ

T_t = 273.16 K, p_t = 611.657 Pa다. 유효 범위는 50–273.16 K다.
"""
function ice_sublimation_pressure(temperature_K)
    theta = temperature_K / WATER_TRIPLE_POINT_TEMPERATURE_K
    series = 0.0
    series_slope = 0.0
    for i in eachindex(ICE_SUBLIMATION_A)
        exponent = ICE_SUBLIMATION_EXPONENTS[i]
        series += ICE_SUBLIMATION_A[i] * theta^exponent
        series_slope += ICE_SUBLIMATION_A[i] * exponent * theta^(exponent - 1)
    end
    log_pressure_ratio = series / theta
    pressure_Pa = WATER_TRIPLE_POINT_PRESSURE_PA * exp(log_pressure_ratio)
    # d(S/θ)/dθ = (dS/dθ θ − S)/θ²이고 dθ/dT = 1/T_t다.
    log_pressure_slope_1_K = (series_slope * theta - series) / theta^2 / WATER_TRIPLE_POINT_TEMPERATURE_K
    return (; pressure_Pa, log_pressure_slope_1_K)
end

"""
    ice_sublimation_enthalpy(temperature_K)

얼음의 승화 잠열 [J/kg]이다. 클라우지우스–클라페이롱 식에서 수증기를 이상기체로 보고 얼음 부피를 무시한다.

    Δh_subl = R_w T² d(ln p_subl)/dT

R_w = 461.51805 J/(kg·K)이다. 삼중점에서 이 근사는 정밀식 (약 2834 kJ/kg)과 0.1 % 안에서 맞는다.
"""
function ice_sublimation_enthalpy(temperature_K)
    curve = ice_sublimation_pressure(temperature_K)
    return WATER_TRANSPORT_GAS_CONSTANT_J_KGK * temperature_K^2 * curve.log_pressure_slope_1_K
end

"""
    water_saturation_pressure(temperature_K)

습공기 표의 포화 수증기압 p_ws [Pa]이다. 0 °C 이상은 물 위의 증기압 (SR1-86), 0 °C 아래는 얼음 위의 승화압 (R14-08)이다.
"""
function water_saturation_pressure(temperature_K)
    if temperature_K >= MOIST_AIR_ZERO_CELSIUS_K
        return water_vaporization_curve(temperature_K).pressure_Pa
    end
    return ice_sublimation_pressure(temperature_K).pressure_Pa
end

"""
    water_phase_change_enthalpy(temperature_K)

습공기 표의 상변화 잠열 h_w_vap [J/kg]이다. 0 °C 이상은 증발 잠열, 0 °C 아래는 승화 잠열이다.
두 가지는 0 °C에서 약 333 kJ/kg (융해 잠열) 차이가 난다.
"""
function water_phase_change_enthalpy(temperature_K)
    if temperature_K >= MOIST_AIR_ZERO_CELSIUS_K
        return water_vaporization_enthalpy(temperature_K)
    end
    return ice_sublimation_enthalpy(temperature_K)
end

# Lemmon 외 (2000) 건공기 이상기체 헬름홀츠 에너지의 계수 N₁..N₁₃ (표 12).
const AIR_REDUCING_TEMPERATURE_K = 132.6312
const AIR_MOLAR_MASS_KG_MOL = 0.02896546
const AIR_MOLAR_GAS_CONSTANT_J_MOLK = 8.31451
const AIR_IDEAL_POWER_N = (0.605719400e-7, -0.210274769e-4, -0.158860716e-3, -13.841928076, 17.275266575)
const AIR_IDEAL_TAU15_N = -0.195363420e-3
const AIR_IDEAL_LOG_N = 2.490888032
const AIR_IDEAL_EINSTEIN_N = (0.791309509, 0.212236768)
const AIR_IDEAL_EINSTEIN_THETA = (25.36365, 16.90741)
const AIR_IDEAL_GENERALIZED_N = -0.197938904
const AIR_IDEAL_GENERALIZED_THETA = 87.31279

"""
    dry_air_ideal_enthalpy(temperature_K)

건공기 이상기체 비엔탈피 [J/kg]이다. 상수 기준은 임의다 (표는 0 °C 값을 뺀다).

    α⁰ = ln δ + Σᵢ₌₁⁵ Nᵢ τ^(i−4) + N₆ τ^1.5 + N₇ ln τ + N₈ ln(1 − e^(−N₁₁τ)) + N₉ ln(1 − e^(−N₁₂τ))
         + N₁₀ ln(2/3 + e^(N₁₃τ))
    h = R T (1 + τ ∂α⁰/∂τ),  τ = 132.6312 K / T
"""
function dry_air_ideal_enthalpy(temperature_K)
    gas_constant_J_kgK = AIR_MOLAR_GAS_CONSTANT_J_MOLK / AIR_MOLAR_MASS_KG_MOL
    tau = AIR_REDUCING_TEMPERATURE_K / temperature_K

    # τ ∂α⁰/∂τ를 항마다 더한다.
    tau_slope = 0.0
    for i in eachindex(AIR_IDEAL_POWER_N)
        exponent = i - 4
        tau_slope += AIR_IDEAL_POWER_N[i] * exponent * tau^exponent
    end
    tau_slope += 1.5 * AIR_IDEAL_TAU15_N * tau^1.5
    tau_slope += AIR_IDEAL_LOG_N
    for i in eachindex(AIR_IDEAL_EINSTEIN_N)
        scaled = AIR_IDEAL_EINSTEIN_THETA[i] * tau
        tau_slope += AIR_IDEAL_EINSTEIN_N[i] * scaled / expm1(scaled)
    end
    # N₁₀ ln(2/3 + e^(N₁₃τ))의 τ 미분에 τ를 곱한 값. e^(N₁₃τ)가 크므로 나눈 꼴로 쓴다.
    scaled = AIR_IDEAL_GENERALIZED_THETA * tau
    tau_slope += AIR_IDEAL_GENERALIZED_N * scaled / (2 / 3 * exp(-scaled) + 1)

    return gas_constant_J_kgK * temperature_K * (1 + tau_slope)
end

# IAPWS-95 이상기체 부분의 계수 (Wagner, Pruß 2002 표 6.1). n₁, n₂는 엔탈피 기준만 바꾸므로 n₂만 남긴다.
const WATER_IDEAL_N2 = 6.6832105275932
const WATER_IDEAL_LOG_N = 3.00632
const WATER_IDEAL_EINSTEIN_N = (0.012436, 0.97315, 1.27950, 0.96956, 0.24873)
const WATER_IDEAL_EINSTEIN_GAMMA = (1.28728967, 3.53734222, 7.74073708, 9.24437796, 27.5075105)

"""
    water_vapor_ideal_enthalpy(temperature_K)

수증기 이상기체 비엔탈피 [J/kg]이다. 상수 기준은 임의다 (표는 0 °C 값을 뺀다).

    α⁰ = ln δ + n₁ + n₂ τ + n₃ ln τ + Σᵢ₌₄⁸ nᵢ ln(1 − e^(−γᵢ τ))
    h = R T (1 + τ ∂α⁰/∂τ),  τ = 647.096 K / T,  R = 461.51805 J/(kg·K)
"""
function water_vapor_ideal_enthalpy(temperature_K)
    tau = WATER_CRITICAL_TEMPERATURE_K / temperature_K
    tau_slope = WATER_IDEAL_N2 * tau + WATER_IDEAL_LOG_N
    for i in eachindex(WATER_IDEAL_EINSTEIN_N)
        scaled = WATER_IDEAL_EINSTEIN_GAMMA[i] * tau
        tau_slope += WATER_IDEAL_EINSTEIN_N[i] * scaled / expm1(scaled)
    end
    return WATER_TRANSPORT_GAS_CONSTANT_J_KGK * temperature_K * (1 + tau_slope)
end

# Lemmon, Jacobsen (2004) 건공기 희박 기체 점도 (표 1)와 열전도도 (표 2)의 상수.
const AIR_TRANSPORT_MOLAR_MASS_G_MOL = 28.9586
const AIR_COLLISION_DIAMETER_NM = 0.360
const AIR_ENERGY_PARAMETER_K = 103.3
const AIR_COLLISION_B = (0.431, -0.4623, 0.08406, 0.005341, -0.00331)
const AIR_CONDUCTIVITY_N = (1.308, 1.405, -1.036)
const AIR_CONDUCTIVITY_EXPONENTS = (-1.1, -0.3)

"""
    dry_air_dilute_viscosity(temperature_K)

건공기 희박 기체 점도 [Pa·s]이다.

    η⁰ [µPa·s] = 0.0266958 √(M T) / (σ² Ω(T*)),  Ω = exp(Σᵢ₌₀⁴ bᵢ (ln T*)ⁱ),  T* = T/(ε/k)

M = 28.9586 g/mol, σ = 0.360 nm, ε/k = 103.3 K다.
"""
function dry_air_dilute_viscosity(temperature_K)
    log_reduced_temperature = log(temperature_K / AIR_ENERGY_PARAMETER_K)
    collision_exponent = 0.0
    for i in eachindex(AIR_COLLISION_B)
        collision_exponent += AIR_COLLISION_B[i] * log_reduced_temperature^(i - 1)
    end
    collision_integral = exp(collision_exponent)
    viscosity_uPa_s = 0.0266958 * sqrt(AIR_TRANSPORT_MOLAR_MASS_G_MOL * temperature_K) /
        (AIR_COLLISION_DIAMETER_NM^2 * collision_integral)
    return 1e-6 * viscosity_uPa_s
end

"""
    dry_air_dilute_conductivity(temperature_K)

건공기 희박 기체 열전도도 [W/(m·K)]이다.

    λ⁰ [mW/(m·K)] = N₁ η⁰/(1 µPa·s) + N₂ τ^t₂ + N₃ τ^t₃,  τ = 132.6312 K / T
"""
function dry_air_dilute_conductivity(temperature_K)
    tau = AIR_REDUCING_TEMPERATURE_K / temperature_K
    viscosity_uPa_s = dry_air_dilute_viscosity(temperature_K) / 1e-6
    conductivity_mW_mK = AIR_CONDUCTIVITY_N[1] * viscosity_uPa_s
    conductivity_mW_mK += AIR_CONDUCTIVITY_N[2] * tau^AIR_CONDUCTIVITY_EXPONENTS[1]
    conductivity_mW_mK += AIR_CONDUCTIVITY_N[3] * tau^AIR_CONDUCTIVITY_EXPONENTS[2]
    return 1e-3 * conductivity_mW_mK
end

"""
    water_vapor_dilute_viscosity(temperature_K)

수증기 희박 기체 점도 [Pa·s]이다 (IAPWS 2008의 μ̄₀).

    μ [µPa·s] = 100 √T̄ / Σᵢ Hᵢ/T̄ⁱ,  T̄ = T/647.096 K
"""
function water_vapor_dilute_viscosity(temperature_K)
    T_reduced = temperature_K / WATER_CRITICAL_TEMPERATURE_K
    dilute_sum = 0.0
    for i in eachindex(WATER_VISCOSITY_DILUTE)
        dilute_sum += WATER_VISCOSITY_DILUTE[i] / T_reduced^(i - 1)
    end
    return 1e-6 * 100 * sqrt(T_reduced) / dilute_sum
end

"""
    water_vapor_dilute_conductivity(temperature_K)

수증기 희박 기체 열전도도 [W/(m·K)]이다 (IAPWS 2011의 λ̄₀).

    λ [mW/(m·K)] = √T̄ / Σₖ Lₖ/T̄ᵏ,  T̄ = T/647.096 K
"""
function water_vapor_dilute_conductivity(temperature_K)
    T_reduced = temperature_K / WATER_CRITICAL_TEMPERATURE_K
    dilute_sum = 0.0
    for k in eachindex(WATER_CONDUCTIVITY_DILUTE)
        dilute_sum += WATER_CONDUCTIVITY_DILUTE[k] / T_reduced^(k - 1)
    end
    return 1e-3 * sqrt(T_reduced) / dilute_sum
end

"""
    moist_air_default_temperatures()

기본 습공기 표의 온도 격자 [K]이다. −60 °C부터 350 °C까지 5 K 간격이고, 얼음 가지 끝에 −1 °C 절점을 더한다.
0 °C 절점은 물 가지에 속한다. 따라서 h_w_vap의 융해 잠열 계단은 −1 °C와 0 °C 사이 1 K 구간에 있다.
"""
function moist_air_default_temperatures()
    temperatures_K = collect(213.15:5.0:268.15)
    push!(temperatures_K, 272.15)
    append!(temperatures_K, collect(273.15:5.0:623.15))
    return temperatures_K
end

"""
    moist_air_raw_tables(temperatures_K = moist_air_default_temperatures())

Moist Air Properties 블록에 넣는 원자료 9개를 공개 물성식으로 만든다.
열 이름은 temperature_K, saturation_pressure_Pa, phase_change_enthalpy_J_kg, air_enthalpy_J_kg,
vapor_enthalpy_J_kg, air_viscosity_Pa_s, vapor_viscosity_Pa_s, air_conductivity_W_mK, vapor_conductivity_W_mK다.
엔탈피는 임의 기준의 절대값이다. 점도와 열전도도는 희박 기체 (밀도 0) 값이다.
"""
function moist_air_raw_tables(temperatures_K=moist_air_default_temperatures())
    return (;
        temperature_K=collect(Float64, temperatures_K),
        saturation_pressure_Pa=water_saturation_pressure.(temperatures_K),
        phase_change_enthalpy_J_kg=water_phase_change_enthalpy.(temperatures_K),
        air_enthalpy_J_kg=dry_air_ideal_enthalpy.(temperatures_K),
        vapor_enthalpy_J_kg=water_vapor_ideal_enthalpy.(temperatures_K),
        air_viscosity_Pa_s=dry_air_dilute_viscosity.(temperatures_K),
        vapor_viscosity_Pa_s=water_vapor_dilute_viscosity.(temperatures_K),
        air_conductivity_W_mK=dry_air_dilute_conductivity.(temperatures_K),
        vapor_conductivity_W_mK=water_vapor_dilute_conductivity.(temperatures_K),
    )
end
