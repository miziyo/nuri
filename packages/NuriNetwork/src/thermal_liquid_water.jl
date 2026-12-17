# 열액체 분야의 기본 유체 (물) 물성표를 공개 표준식으로 계산한다.
# 열역학 물성: IAPWS-IF97 영역 1 (IAPWS R7-97(2012)).
# 점도: IAPWS 2008 점도식 (R12-08), 임계 증가 μ₂ = 1 (산업용 권고).
# 열전도도: IAPWS 2011 열전도도식 (R15-11), 산업용 권고 (IF97 물성, 식 (25)의 ζ_R).

# IF97 영역 1의 기체 상수 [J/(kg·K)]와 기준값.
const IF97_GAS_CONSTANT_J_KGK = 461.526
const IF97_REGION1_PRESSURE_PA = 16.53e6
const IF97_REGION1_TEMPERATURE_K = 1386.0

# IF97 표 2: 영역 1 깁스 자유 에너지 γ(π, τ) = Σ nᵢ (7.1 − π)^Iᵢ (τ − 1.222)^Jᵢ의 지수와 계수.
const IF97_REGION1_I = (0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 1, 1, 2, 2, 2, 2, 2, 3, 3, 3, 4, 4, 4, 5, 8, 8,
    21, 23, 29, 30, 31, 32)
const IF97_REGION1_J = (-2, -1, 0, 1, 2, 3, 4, 5, -9, -7, -1, 0, 1, 3, -3, 0, 1, 3, 17, -4, 0, 6, -5, -2, 10,
    -8, -11, -6, -29, -31, -38, -39, -40, -41)
const IF97_REGION1_N = (
    0.14632971213167, -0.84548187169114, -3.7563603672040, 3.3855169168385,
    -0.95791963387872, 0.15772038513228, -0.016616417199501, 0.00081214629983568,
    0.00028319080123804, -0.00060706301565874, -0.018990068218419, -0.032529748770505,
    -0.021841717175414, -0.00005283835796993, -0.00047184321073267, -0.00030001780793026,
    0.000047661393906987, -0.0000044141845330846, -7.2694996297594e-16, -0.000031679644845054,
    -0.0000028270797985312, -8.5205128120103e-10, -0.0000022425281908, -6.5171222895601e-7,
    -1.4341729937924e-13, -4.0516996860117e-7, -1.2734301741641e-9, -1.7424871230634e-10,
    -6.8762131295531e-19, 1.4478307828521e-20, 2.6335781662795e-23, -1.1947622640071e-23,
    1.8228094581404e-24, -9.3537087292458e-26,
)

"""
    if97_region1(temperature_K, pressure_Pa)

IAPWS-IF97 영역 1 (액체)의 물성을 NamedTuple로 반환한다. π = p/16.53 MPa, τ = 1386 K/T일 때
v = π γ_π RT/p, u = RT(τγ_τ − πγ_π), s = R(τγ_τ − γ), c_p = −R τ² γ_ττ,
c_v = R(−τ² γ_ττ + (γ_π − τγ_πτ)²/γ_ππ), α_v = (1 − τγ_πτ/γ_π)/T, κ_T = −π γ_ππ/(p γ_π)다.
필드: density_kg_m3, internal_energy_J_kg, entropy_J_kgK, specific_heat_J_kgK, isochoric_heat_J_kgK, expansion_1_K,
compressibility_1_Pa. 포화압력 아래 (준안정 액체)에서도 같은 식을 연장해 계산한다.
"""
function if97_region1(temperature_K, pressure_Pa)
    pi_reduced = pressure_Pa / IF97_REGION1_PRESSURE_PA
    tau = IF97_REGION1_TEMPERATURE_K / temperature_K
    pressure_term = 7.1 - pi_reduced
    temperature_term = tau - 1.222
    gamma = 0.0
    gamma_pi = 0.0
    gamma_pipi = 0.0
    gamma_tau = 0.0
    gamma_tautau = 0.0
    gamma_pitau = 0.0
    for k in eachindex(IF97_REGION1_N)
        coefficient = IF97_REGION1_N[k]
        pressure_power = IF97_REGION1_I[k]
        temperature_power = IF97_REGION1_J[k]
        # 표 4의 도함수: ∂/∂π는 −I (7.1 − π)^(I−1), ∂/∂τ는 J (τ − 1.222)^(J−1)을 곱한다.
        # 곱셈 순서는 n·I·(7.1 − π)^(I−1)·(τ − 1.222)^J처럼 왼쪽부터다 (CSV 표와 비트까지 같게 유지한다).
        pressure_power_0 = pressure_term^pressure_power
        pressure_power_1 = pressure_term^(pressure_power - 1)
        pressure_power_2 = pressure_term^(pressure_power - 2)
        temperature_power_0 = temperature_term^temperature_power
        temperature_power_1 = temperature_term^(temperature_power - 1)
        temperature_power_2 = temperature_term^(temperature_power - 2)
        gamma += coefficient * pressure_power_0 * temperature_power_0
        gamma_pi -= coefficient * pressure_power * pressure_power_1 * temperature_power_0
        gamma_pipi += coefficient * pressure_power * (pressure_power - 1) * pressure_power_2 * temperature_power_0
        gamma_tau += coefficient * pressure_power_0 * temperature_power * temperature_power_1
        gamma_tautau += coefficient * pressure_power_0 * temperature_power * (temperature_power - 1) * temperature_power_2
        gamma_pitau -= coefficient * pressure_power * pressure_power_1 * temperature_power * temperature_power_1
    end
    gas_constant = IF97_GAS_CONSTANT_J_KGK
    specific_volume_m3_kg = pi_reduced * gamma_pi * gas_constant * temperature_K / pressure_Pa
    internal_energy_J_kg = gas_constant * temperature_K * (tau * gamma_tau - pi_reduced * gamma_pi)
    entropy_J_kgK = gas_constant * (tau * gamma_tau - gamma)
    specific_heat_J_kgK = -gas_constant * tau^2 * gamma_tautau
    isochoric_heat_J_kgK = gas_constant * (-tau^2 * gamma_tautau + (gamma_pi - tau * gamma_pitau)^2 / gamma_pipi)
    expansion_1_K = (1 - tau * gamma_pitau / gamma_pi) / temperature_K
    compressibility_1_Pa = -pi_reduced * gamma_pipi / (pressure_Pa * gamma_pi)
    return (density_kg_m3=1 / specific_volume_m3_kg, internal_energy_J_kg, entropy_J_kgK, specific_heat_J_kgK,
        isochoric_heat_J_kgK, expansion_1_K, compressibility_1_Pa)
end

# IAPWS 2008 점도식과 2011 열전도도식의 기준값.
const WATER_CRITICAL_TEMPERATURE_K = 647.096
const WATER_CRITICAL_DENSITY_KG_M3 = 322.0
const WATER_CRITICAL_PRESSURE_PA = 22.064e6
const WATER_TRANSPORT_GAS_CONSTANT_J_KGK = 461.51805

# 점도식 표 1 (H_i)과 표 2 (H_ij, 행 i = 0..5, 열 j = 0..6, 빠진 값은 0).
const WATER_VISCOSITY_DILUTE = (1.67752, 2.20462, 0.6366564, -0.241605)
const WATER_VISCOSITY_DENSE = [
    5.20094e-1 2.22531e-1 -2.81378e-1 1.61913e-1 -3.25372e-2 0.0 0.0
    8.50895e-2 9.99115e-1 -9.06851e-1 2.57399e-1 0.0 0.0 0.0
    -1.08374 1.88797 -7.72479e-1 0.0 0.0 0.0 0.0
    -2.89555e-1 1.26613 -4.89837e-1 0.0 6.98452e-2 0.0 -4.35673e-3
    0.0 0.0 -2.57040e-1 0.0 0.0 8.72102e-3 0.0
    0.0 1.20573e-1 0.0 0.0 0.0 0.0 -5.93264e-4
]

"""
    water_viscosity(temperature_K, density_kg_m3)

IAPWS 2008 점도 μ [Pa·s] = μ*·μ̄₀(T̄)·μ̄₁(T̄, ρ̄)이다. μ* = 1e-6 Pa·s, T̄ = T/647.096 K, ρ̄ = ρ/322 kg/m³,
μ̄₀ = 100√T̄ / Σᵢ Hᵢ/T̄ⁱ, μ̄₁ = exp(ρ̄ Σᵢ (1/T̄ − 1)ⁱ Σⱼ Hᵢⱼ (ρ̄ − 1)ʲ)다. 임계 증가는 1로 둔다.
"""
function water_viscosity(temperature_K, density_kg_m3)
    T_reduced = temperature_K / WATER_CRITICAL_TEMPERATURE_K
    rho_reduced = density_kg_m3 / WATER_CRITICAL_DENSITY_KG_M3
    dilute_sum = 0.0
    for i in eachindex(WATER_VISCOSITY_DILUTE)
        dilute_sum += WATER_VISCOSITY_DILUTE[i] / T_reduced^(i - 1)
    end
    dilute = 100 * sqrt(T_reduced) / dilute_sum
    dense_sum = 0.0
    for i in 0:5
        inner_sum = 0.0
        for j in 0:6
            inner_sum += WATER_VISCOSITY_DENSE[i + 1, j + 1] * (rho_reduced - 1)^j
        end
        dense_sum += (1 / T_reduced - 1)^i * inner_sum
    end
    dense = exp(rho_reduced * dense_sum)
    return 1e-6 * dilute * dense
end

# 열전도도식 표 1 (L_k), 표 2 (L_ij, 행 i = 0..4, 열 j = 0..5), 표 3 (임계 영역 상수), 표 6 (A_ij).
const WATER_CONDUCTIVITY_DILUTE = (2.443221e-3, 1.323095e-2, 6.770357e-3, -3.454586e-3, 4.096266e-4)
const WATER_CONDUCTIVITY_DENSE = [
    1.60397357 -0.646013523 0.111443906 0.102997357 -0.0504123634 0.00609859258
    2.33771842 -2.78843778 1.53616167 -0.463045512 0.0832827019 -0.00719201245
    2.19650529 -4.54580785 3.55777244 -1.40944978 0.275418278 -0.0205938816
    -1.21051378 1.60812989 -0.621178141 0.0716373224 0.0 0.0
    -2.7203370 4.57586331 -3.18369245 1.1168348 -0.19268305 0.012913842
]
const WATER_CONDUCTIVITY_LAMBDA = 177.8514
const WATER_CONDUCTIVITY_WAVE_LENGTH_M = 0.40e-9
const WATER_CONDUCTIVITY_NU = 0.630
const WATER_CONDUCTIVITY_GAMMA = 1.239
const WATER_CONDUCTIVITY_XI0_M = 0.13e-9
const WATER_CONDUCTIVITY_GAMMA0 = 0.06
const WATER_CONDUCTIVITY_REFERENCE_RATIO = 1.5
# 열 j는 ρ̄ 구간 (≤ 0.310559006, ≤ 0.776397516, ≤ 1.242236025, ≤ 1.863354037, 그 위)이다.
const WATER_CONDUCTIVITY_ZETA = [
    6.53786807199516 6.52717759281799 5.35500529896124 1.55225959906681 1.11999926419994
    -5.61149954923348 -6.30816983387575 -3.96415689925446 0.464621290821181 0.595748562571649
    3.39624167361325 8.08379285492595 8.91990208918795 8.93237374861479 9.88952565078920
    -2.27492629730878 -9.82240510197603 -12.0338729505790 -11.0321960061126 -10.3255051147040
    10.2631854662709 12.1358413791395 9.19494865194302 6.16780999933360 4.66861294457414
    1.97815050331519 -5.54349664571295 -2.16866274479712 -0.965458722086812 -0.503243546373828
]
const WATER_CONDUCTIVITY_ZETA_LIMITS = (0.310559006, 0.776397516, 1.242236025, 1.863354037)

"""
    water_conductivity(temperature_K, pressure_Pa)

IAPWS 2011 열전도도 λ [W/(m·K)] = λ*(λ̄₀ λ̄₁ + λ̄₂)의 산업용 형태다. λ* = 1e-3 W/(m·K),
λ̄₀ = √T̄ / Σₖ Lₖ/T̄ᵏ, λ̄₁ = exp(ρ̄ Σᵢ (1/T̄ − 1)ⁱ Σⱼ Lᵢⱼ (ρ̄ − 1)ʲ),
λ̄₂ = Λ ρ̄ c̄_p T̄/μ̄ · Z(y)다 (임계 증가). Z(y) = 2/(πy) [(1 − 1/κ) arctan y + y/κ
− 1 + exp(−1/(1/y + y²/(3ρ̄²)))], y = q_D ξ, ξ = ξ₀ (Δχ̄/Γ₀)^(ν/γ),
Δχ̄ = ρ̄ (ζ(T̄, ρ̄) − ζ_R(ρ̄) T̄_R/T̄), ζ = (∂ρ̄/∂p̄)_T다. 물성은 IF97 영역 1에서 얻는다.
"""
function water_conductivity(temperature_K, pressure_Pa)
    state = if97_region1(temperature_K, pressure_Pa)
    return water_conductivity_from_state(temperature_K, state)
end

"""
    water_conductivity_from_state(temperature_K, state)

`water_conductivity`와 같은 IAPWS 2011 열전도도식 [W/(m·K)]이다. 물성은 IF97 영역 함수가 돌려준
`state` (필드 density_kg_m3, specific_heat_J_kgK, isochoric_heat_J_kgK, compressibility_1_Pa)에서 얻는다.
액체 (영역 1)와 증기 (영역 2)에 같이 쓴다.
"""
function water_conductivity_from_state(temperature_K, state)
    density_kg_m3 = state.density_kg_m3
    T_reduced = temperature_K / WATER_CRITICAL_TEMPERATURE_K
    rho_reduced = density_kg_m3 / WATER_CRITICAL_DENSITY_KG_M3

    dilute_sum = 0.0
    for k in eachindex(WATER_CONDUCTIVITY_DILUTE)
        dilute_sum += WATER_CONDUCTIVITY_DILUTE[k] / T_reduced^(k - 1)
    end
    dilute = sqrt(T_reduced) / dilute_sum
    dense_sum = 0.0
    for i in 0:4
        inner_sum = 0.0
        for j in 0:5
            inner_sum += WATER_CONDUCTIVITY_DENSE[i + 1, j + 1] * (rho_reduced - 1)^j
        end
        dense_sum += (1 / T_reduced - 1)^i * inner_sum
    end
    dense = exp(rho_reduced * dense_sum)

    # 임계 증가 λ̄₂.
    # ζ = (∂ρ̄/∂p̄)_T = (p*/ρ*) ρ κ_T.
    zeta = WATER_CRITICAL_PRESSURE_PA / WATER_CRITICAL_DENSITY_KG_M3 * density_kg_m3 * state.compressibility_1_Pa
    column = length(WATER_CONDUCTIVITY_ZETA_LIMITS) + 1
    for (j, limit) in enumerate(WATER_CONDUCTIVITY_ZETA_LIMITS)
        if rho_reduced <= limit
            column = j
            break
        end
    end
    reference_sum = 0.0
    for i in 0:5
        reference_sum += WATER_CONDUCTIVITY_ZETA[i + 1, column] * rho_reduced^i
    end
    reference_zeta = 1 / reference_sum
    chi = rho_reduced * (zeta - reference_zeta * WATER_CONDUCTIVITY_REFERENCE_RATIO / T_reduced)
    enhancement = 0.0
    if chi > 0
        xi_m = WATER_CONDUCTIVITY_XI0_M *
            (chi / WATER_CONDUCTIVITY_GAMMA0)^(WATER_CONDUCTIVITY_NU / WATER_CONDUCTIVITY_GAMMA)
        y = xi_m / WATER_CONDUCTIVITY_WAVE_LENGTH_M
        if y >= 1.2e-7
            heat_ratio = state.specific_heat_J_kgK / state.isochoric_heat_J_kgK
            crossover = 2 / (π * y) * ((1 - 1 / heat_ratio) * atan(y) + y / heat_ratio -
                (1 - exp(-1 / (1 / y + y^2 / (3 * rho_reduced^2)))))
            heat_reduced = state.specific_heat_J_kgK / WATER_TRANSPORT_GAS_CONSTANT_J_KGK
            viscosity_reduced = water_viscosity(temperature_K, density_kg_m3) / 1e-6
            enhancement = WATER_CONDUCTIVITY_LAMBDA * rho_reduced * heat_reduced * T_reduced / viscosity_reduced *
                crossover
        end
    end
    return 1e-3 * (dilute * dense + enhancement)
end

"""
    water_thermal_liquid()

기본 유체 물을 IF97 영역 1과 IAPWS 수송 물성식으로 계산한 ThermalLiquidFluid를 만든다.
격자: T = 273.16, 283.16, …, 373.16 K (11개), p = 0.01, 0.1, 5, 10, …, 50 MPa (12개).
β = 1/κ_T, ν = μ/ρ이다. 공기 비율은 ThermalLiquidFluid의 기본값을 쓴다.
"""
function water_thermal_liquid()
    temperatures_K = collect(273.16:10:373.16)
    pressures_Pa = [0.01e6; 0.1e6; collect(5e6:5e6:50e6)]
    rows = length(temperatures_K)
    columns = length(pressures_Pa)
    density = zeros(rows, columns)
    bulk_modulus = zeros(rows, columns)
    expansion = zeros(rows, columns)
    internal_energy = zeros(rows, columns)
    specific_heat = zeros(rows, columns)
    kinematic_viscosity = zeros(rows, columns)
    conductivity = zeros(rows, columns)
    for j in 1:columns
        for i in 1:rows
            state = if97_region1(temperatures_K[i], pressures_Pa[j])
            density[i, j] = state.density_kg_m3
            bulk_modulus[i, j] = 1 / state.compressibility_1_Pa
            expansion[i, j] = state.expansion_1_K
            internal_energy[i, j] = state.internal_energy_J_kg
            specific_heat[i, j] = state.specific_heat_J_kgK
            kinematic_viscosity[i, j] = water_viscosity(temperatures_K[i], state.density_kg_m3) / state.density_kg_m3
            conductivity[i, j] = water_conductivity(temperatures_K[i], pressures_Pa[j])
        end
    end
    return ThermalLiquidFluid(; temperatures_K, pressures_Pa, density_kg_m3=density, bulk_modulus_Pa=bulk_modulus,
        expansion_1_K=expansion, internal_energy_J_kg=internal_energy, specific_heat_J_kgK=specific_heat,
        kinematic_viscosity_m2_s=kinematic_viscosity, conductivity_W_mK=conductivity)
end

const DEFAULT_THERMAL_LIQUID = water_thermal_liquid()
