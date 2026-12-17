# 2상 유체 분야의 기본 유체 (물) 물성표를 공개 표준식으로 계산한다.
# 액체: IAPWS-IF97 영역 1 (thermal_liquid_water.jl). 증기: IF97 영역 2. 포화선: IF97 영역 4.
# 점도: IAPWS 2008 (R12-08), 열전도도: IAPWS 2011 (R15-11) 산업용 형태.
# 표는 임계압력 (22.064 MPa) 아래만 다룬다. 영역 1과 2의 경계 (16.53 MPa) 아래에 머문다.

# IF97 영역 2의 기준값: π = p/1 MPa, τ = 540 K/T.
const IF97_REGION2_PRESSURE_PA = 1.0e6
const IF97_REGION2_TEMPERATURE_K = 540.0

# IF97 표 10: 이상 기체 부분 γ° = ln π + Σ n°ᵢ τ^J°ᵢ의 지수와 계수.
const IF97_REGION2_IDEAL_J = (0, 1, -5, -4, -3, -2, -1, 2, 3)
const IF97_REGION2_IDEAL_N = (
    -0.96927686500217e1, 0.10086655968018e2, -0.56087911283020e-2,
    0.71452738081455e-1, -0.40710498223928, 0.14240819171444e1,
    -0.43839511319450e1, -0.28408632460772, 0.21268463753307e-1,
)

# IF97 표 11: 잔여 부분 γʳ = Σ nᵢ π^Iᵢ (τ − 0.5)^Jᵢ의 지수와 계수.
const IF97_REGION2_I = (1, 1, 1, 1, 1, 2, 2, 2, 2, 2, 3, 3, 3, 3, 3, 4, 4, 4, 5, 6, 6, 6, 7, 7, 7, 8, 8, 9, 10,
    10, 10, 16, 16, 18, 20, 20, 20, 21, 22, 23, 24, 24, 24)
const IF97_REGION2_J = (0, 1, 2, 3, 6, 1, 2, 4, 7, 36, 0, 1, 3, 6, 35, 1, 2, 3, 7, 3, 16, 35, 0, 11, 25, 8, 36,
    13, 4, 10, 14, 29, 50, 57, 20, 35, 48, 21, 53, 39, 26, 40, 58)
const IF97_REGION2_N = (
    -0.17731742473213e-2, -0.17834862292358e-1, -0.45996013696365e-1, -0.57581259083432e-1,
    -0.50325278727930e-1, -0.33032641670203e-4, -0.18948987516315e-3, -0.39392777243355e-2,
    -0.43797295650573e-1, -0.26674547914087e-4, 0.20481737692309e-7, 0.43870667284435e-6,
    -0.32277677238570e-4, -0.15033924542148e-2, -0.40668253562649e-1, -0.78847309559367e-9,
    0.12790717852285e-7, 0.48225372718507e-6, 0.22922076337661e-5, -0.16714766451061e-10,
    -0.21171472321355e-2, -0.23895741934104e2, -0.59059564324270e-17, -0.12621808899101e-5,
    -0.38946842435739e-1, 0.11256211360459e-10, -0.82311340897998e1, 0.19809712802088e-7,
    0.10406965210174e-18, -0.10234747095929e-12, -0.10018179379511e-8, -0.80882908646985e-10,
    0.10693031879409, -0.33662250574171, 0.89185845355421e-24, 0.30629316876232e-12,
    -0.42002467698208e-5, -0.59056029685639e-25, 0.37826947613457e-5, -0.12768608934681e-14,
    0.73087610595061e-28, 0.55414715350778e-16, -0.94369707241210e-6,
)

# IF97 표 34: 포화선 식 (29)~(31)의 계수 n₁…n₁₀.
const IF97_SATURATION_N = (
    0.11670521452767e4, -0.72421316703206e6, -0.17073846940092e2, 0.12020824702470e5,
    -0.32325550322333e7, 0.14915108613530e2, -0.48232657361591e4, 0.40511340542057e6,
    -0.23855557567849, 0.65017534844798e3,
)

"""
    if97_region2(temperature_K, pressure_Pa)

IAPWS-IF97 영역 2 (증기)의 물성을 NamedTuple로 반환한다. γ = γ° + γʳ, π = p/1 MPa, τ = 540 K/T일 때
v = π (γ°_π + γʳ_π) RT/p, u = RT(τγ_τ − πγ_π), s = R(τγ_τ − γ), c_p = −R τ² γ_ττ,
c_v = R(−τ² γ_ττ − (1 + πγʳ_π − τπγʳ_πτ)²/(1 − π²γʳ_ππ)),
α_v = (1 + πγʳ_π − τπγʳ_πτ)/((1 + πγʳ_π) T), κ_T = (1 − π²γʳ_ππ)/((1 + πγʳ_π) p)다.
필드는 `if97_region1`과 같다.
"""
function if97_region2(temperature_K, pressure_Pa)
    pi_reduced = pressure_Pa / IF97_REGION2_PRESSURE_PA
    tau = IF97_REGION2_TEMPERATURE_K / temperature_K

    # 이상 기체 부분 γ° (식 16)과 τ 도함수.
    ideal = log(pi_reduced)
    ideal_tau = 0.0
    ideal_tautau = 0.0
    for k in eachindex(IF97_REGION2_IDEAL_N)
        coefficient = IF97_REGION2_IDEAL_N[k]
        power = IF97_REGION2_IDEAL_J[k]
        ideal += coefficient * tau^power
        ideal_tau += coefficient * power * tau^(power - 1)
        ideal_tautau += coefficient * power * (power - 1) * tau^(power - 2)
    end

    # 잔여 부분 γʳ (식 17)과 도함수.
    temperature_term = tau - 0.5
    residual = 0.0
    residual_pi = 0.0
    residual_pipi = 0.0
    residual_tau = 0.0
    residual_tautau = 0.0
    residual_pitau = 0.0
    for k in eachindex(IF97_REGION2_N)
        coefficient = IF97_REGION2_N[k]
        pressure_power = IF97_REGION2_I[k]
        temperature_power = IF97_REGION2_J[k]
        pressure_power_0 = pi_reduced^pressure_power
        pressure_power_1 = pi_reduced^(pressure_power - 1)
        pressure_power_2 = pi_reduced^(pressure_power - 2)
        temperature_power_0 = temperature_term^temperature_power
        temperature_power_1 = temperature_term^(temperature_power - 1)
        temperature_power_2 = temperature_term^(temperature_power - 2)
        residual += coefficient * pressure_power_0 * temperature_power_0
        residual_pi += coefficient * pressure_power * pressure_power_1 * temperature_power_0
        residual_pipi += coefficient * pressure_power * (pressure_power - 1) * pressure_power_2 * temperature_power_0
        residual_tau += coefficient * pressure_power_0 * temperature_power * temperature_power_1
        residual_tautau += coefficient * pressure_power_0 * temperature_power * (temperature_power - 1) *
            temperature_power_2
        residual_pitau += coefficient * pressure_power * pressure_power_1 * temperature_power * temperature_power_1
    end

    gas_constant = IF97_GAS_CONSTANT_J_KGK
    gamma = ideal + residual
    gamma_pi = 1 / pi_reduced + residual_pi
    gamma_tau = ideal_tau + residual_tau
    gamma_tautau = ideal_tautau + residual_tautau
    specific_volume_m3_kg = pi_reduced * gamma_pi * gas_constant * temperature_K / pressure_Pa
    internal_energy_J_kg = gas_constant * temperature_K * (tau * gamma_tau - pi_reduced * gamma_pi)
    entropy_J_kgK = gas_constant * (tau * gamma_tau - gamma)
    specific_heat_J_kgK = -gas_constant * tau^2 * gamma_tautau
    # 압력 도함수 묶음: 1 + πγʳ_π − τπγʳ_πτ.
    mixed_term = 1 + pi_reduced * residual_pi - tau * pi_reduced * residual_pitau
    curvature_term = 1 - pi_reduced^2 * residual_pipi
    isochoric_heat_J_kgK = gas_constant * (-tau^2 * gamma_tautau - mixed_term^2 / curvature_term)
    expansion_1_K = mixed_term / ((1 + pi_reduced * residual_pi) * temperature_K)
    compressibility_1_Pa = curvature_term / ((1 + pi_reduced * residual_pi) * pressure_Pa)
    return (density_kg_m3=1 / specific_volume_m3_kg, internal_energy_J_kg, entropy_J_kgK, specific_heat_J_kgK,
        isochoric_heat_J_kgK, expansion_1_K, compressibility_1_Pa)
end

"""
    if97_saturation_pressure(temperature_K)

IF97 영역 4의 포화압력 [Pa] (식 30)이다. ϑ = T + n₉/(T − n₁₀),
A = ϑ² + n₁ϑ + n₂, B = n₃ϑ² + n₄ϑ + n₅, C = n₆ϑ² + n₇ϑ + n₈일 때
p_sat = 1 MPa · (2C/(−B + √(B² − 4AC)))⁴다.
"""
function if97_saturation_pressure(temperature_K)
    n = IF97_SATURATION_N
    theta = temperature_K + n[9] / (temperature_K - n[10])
    coefficient_a = theta^2 + n[1] * theta + n[2]
    coefficient_b = n[3] * theta^2 + n[4] * theta + n[5]
    coefficient_c = n[6] * theta^2 + n[7] * theta + n[8]
    ratio = 2 * coefficient_c / (-coefficient_b + sqrt(coefficient_b^2 - 4 * coefficient_a * coefficient_c))
    return 1.0e6 * ratio^4
end

"""
    if97_saturation_temperature(pressure_Pa)

IF97 영역 4의 포화온도 [K] (식 31)이다. β = (p/1 MPa)^(1/4),
E = β² + n₃β + n₆, F = n₁β² + n₄β + n₇, G = n₂β² + n₅β + n₈, D = 2G/(−F − √(F² − 4EG))일 때
T_sat = (n₁₀ + D − √((n₁₀ + D)² − 4(n₉ + n₁₀D)))/2다.
"""
function if97_saturation_temperature(pressure_Pa)
    n = IF97_SATURATION_N
    beta = (pressure_Pa / 1.0e6)^0.25
    coefficient_e = beta^2 + n[3] * beta + n[6]
    coefficient_f = n[1] * beta^2 + n[4] * beta + n[7]
    coefficient_g = n[2] * beta^2 + n[5] * beta + n[8]
    coefficient_d = 2 * coefficient_g / (-coefficient_f - sqrt(coefficient_f^2 - 4 * coefficient_e * coefficient_g))
    sum_term = n[10] + coefficient_d
    return (sum_term - sqrt(sum_term^2 - 4 * (n[9] + n[10] * coefficient_d))) / 2
end

"""
    if97_temperature_from_internal_energy(region_function, internal_energy_J_kg, pressure_Pa, guess_K)

압력 p에서 u(T, p) = u를 만족하는 온도 [K]를 뉴턴법으로 찾는다. `region_function`은 `if97_region1` 또는
`if97_region2`다. 정압 기울기는 (∂u/∂T)_p = c_p − p v α_v다.
"""
function if97_temperature_from_internal_energy(region_function, internal_energy_J_kg, pressure_Pa, guess_K)
    temperature_K = guess_K
    for iteration in 1:100
        state = region_function(temperature_K, pressure_Pa)
        residual_J_kg = state.internal_energy_J_kg - internal_energy_J_kg
        slope_J_kgK = state.specific_heat_J_kgK - pressure_Pa / state.density_kg_m3 * state.expansion_1_K
        step_K = residual_J_kg / slope_J_kgK
        temperature_K -= step_K
        if abs(step_K) <= 1e-12 * temperature_K
            return temperature_K
        end
    end
    throw(ArgumentError("내부 에너지 $(internal_energy_J_kg) J/kg, 압력 $(pressure_Pa) Pa에서 온도 반복이 수렴하지 않았다"))
end

"""
    two_phase_water_point(region_function, internal_energy_J_kg, pressure_Pa, guess_K)

물성표 격자점 (u, p) 하나의 물성을 NamedTuple로 반환한다: 비체적 v [m³/kg], 비엔트로피 s [J/(kg·K)], 온도 T [K],
동점도 ν [m²/s], 열전도도 k [W/(m·K)], 프란틀 수 Pr = μ c_p / k.
"""
function two_phase_water_point(region_function, internal_energy_J_kg, pressure_Pa, guess_K)
    temperature_K = if97_temperature_from_internal_energy(region_function, internal_energy_J_kg, pressure_Pa, guess_K)
    state = region_function(temperature_K, pressure_Pa)
    density_kg_m3 = state.density_kg_m3
    viscosity_Pa_s = water_viscosity(temperature_K, density_kg_m3)
    conductivity_W_mK = water_conductivity_from_state(temperature_K, state)
    prandtl = viscosity_Pa_s * state.specific_heat_J_kgK / conductivity_W_mK
    return (specific_volume_m3_kg=1 / density_kg_m3, entropy_J_kgK=state.entropy_J_kgK, temperature_K,
        kinematic_viscosity_m2_s=viscosity_Pa_s / density_kg_m3, conductivity_W_mK, prandtl)
end

"""
    water_two_phase_raw_tables(; pressures_Pa, liquid_points=25, vapor_points=25,
        minimum_internal_energy_J_kg=0.0, maximum_internal_energy_J_kg=3.6e6)

기본 유체 물의 2상 유체 물성표를 만든다. 열은 압력 p_j, 행은 정규화 내부 에너지 ũ다.
액체 표: ũ = −1…0 (`liquid_points`개, 등간격), u = (ũ + 1)(u_sat,l − u_min) + u_min.
증기 표: ũ = 1…2 (`vapor_points`개, 등간격), u = (ũ − 2)(u_max − u_sat,v) + u_max.
포화 내부 에너지는 u_sat,l = u₁(T_sat(p), p), u_sat,v = u₂(T_sat(p), p)다 (영역 1, 2, 4).
기본 압력 격자는 1 kPa~15 MPa의 로그 등간격 60개다. u_max = 3600 kJ/kg에서 증기 온도는
15 MPa까지 1073.15 K (영역 2의 위 한계) 아래다.
반환 필드: unorm_liquid, unorm_vapor, pressures_Pa, 표 (행 × 열) specific_volume_liquid_m3_kg,
specific_volume_vapor_m3_kg, entropy_*_J_kgK, temperature_*_K, kinematic_viscosity_*_m2_s,
conductivity_*_W_mK, prandtl_*, 벡터 saturated_liquid_energy_J_kg, saturated_vapor_energy_J_kg,
minimum_internal_energy_J_kg, maximum_internal_energy_J_kg.
"""
function water_two_phase_raw_tables(; pressures_Pa=exp.(range(log(1.0e3), log(15.0e6); length=60)),
        liquid_points=25, vapor_points=25, minimum_internal_energy_J_kg=0.0, maximum_internal_energy_J_kg=3.6e6)
    if maximum(pressures_Pa) >= IF97_REGION1_PRESSURE_PA
        throw(ArgumentError("물 2상 물성표의 압력은 16.53 MPa (IF97 영역 1과 2의 경계) 아래여야 한다"))
    end
    unorm_liquid = collect(range(-1.0, 0.0; length=liquid_points))
    unorm_vapor = collect(range(1.0, 2.0; length=vapor_points))
    columns = length(pressures_Pa)
    u_min = minimum_internal_energy_J_kg
    u_max = maximum_internal_energy_J_kg
    saturated_liquid_energy = zeros(columns)
    saturated_vapor_energy = zeros(columns)
    liquid = [Matrix{Float64}(undef, liquid_points, columns) for k in 1:6]
    vapor = [Matrix{Float64}(undef, vapor_points, columns) for k in 1:6]
    for j in 1:columns
        pressure_Pa = pressures_Pa[j]
        saturation_temperature_K = if97_saturation_temperature(pressure_Pa)
        saturated_liquid_energy[j] = if97_region1(saturation_temperature_K, pressure_Pa).internal_energy_J_kg
        saturated_vapor_energy[j] = if97_region2(saturation_temperature_K, pressure_Pa).internal_energy_J_kg
        # 액체: 포화선 (ũ = 0)에서 시작해 낮은 에너지 쪽으로 간다. 앞 점의 온도를 다음 추정값으로 쓴다.
        guess_K = saturation_temperature_K
        for i in liquid_points:-1:1
            internal_energy = (unorm_liquid[i] + 1) * (saturated_liquid_energy[j] - u_min) + u_min
            point = two_phase_water_point(if97_region1, internal_energy, pressure_Pa, guess_K)
            store_two_phase_point!(liquid, i, j, point)
            guess_K = point.temperature_K
        end
        # 증기: 포화선 (ũ = 1)에서 시작해 높은 에너지 쪽으로 간다.
        guess_K = saturation_temperature_K
        for i in 1:vapor_points
            internal_energy = (unorm_vapor[i] - 2) * (u_max - saturated_vapor_energy[j]) + u_max
            point = two_phase_water_point(if97_region2, internal_energy, pressure_Pa, guess_K)
            store_two_phase_point!(vapor, i, j, point)
            guess_K = point.temperature_K
        end
    end
    return (unorm_liquid, unorm_vapor, pressures_Pa=collect(Float64, pressures_Pa),
        specific_volume_liquid_m3_kg=liquid[1], specific_volume_vapor_m3_kg=vapor[1],
        entropy_liquid_J_kgK=liquid[2], entropy_vapor_J_kgK=vapor[2],
        temperature_liquid_K=liquid[3], temperature_vapor_K=vapor[3],
        kinematic_viscosity_liquid_m2_s=liquid[4], kinematic_viscosity_vapor_m2_s=vapor[4],
        conductivity_liquid_W_mK=liquid[5], conductivity_vapor_W_mK=vapor[5],
        prandtl_liquid=liquid[6], prandtl_vapor=vapor[6],
        saturated_liquid_energy_J_kg=saturated_liquid_energy, saturated_vapor_energy_J_kg=saturated_vapor_energy,
        minimum_internal_energy_J_kg=u_min, maximum_internal_energy_J_kg=u_max)
end

# 격자점 물성 하나를 여섯 표의 (i, j) 칸에 넣는다. 표 순서: v, s, T, ν, k, Pr.
function store_two_phase_point!(tables, i, j, point)
    tables[1][i, j] = point.specific_volume_m3_kg
    tables[2][i, j] = point.entropy_J_kgK
    tables[3][i, j] = point.temperature_K
    tables[4][i, j] = point.kinematic_viscosity_m2_s
    tables[5][i, j] = point.conductivity_W_mK
    tables[6][i, j] = point.prandtl
    return nothing
end
