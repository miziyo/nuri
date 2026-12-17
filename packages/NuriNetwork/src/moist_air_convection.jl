# 습공기 포트의 대류 (풍상 전엔탈피와 풍상 비습도, 작은 유량의 열전도와 확산)와 습공기 부품의 공통 조립 도우미를 정의한다.
# 포트로 들어가는 질량 유량 ṁ [kg/s], 에너지 유량 Φ [W], 수증기 유량 ṁ_w [kg/s]는 절점에서 부품 안으로 들어가는 방향이 양이다.
# 포트 하나는 절점 셋 (압력, 온도 "#T", 비습도 "#W")을 쓴다. 두 포트 부품의 포트 순서는 (A 셋, B 셋)이다.

const MOIST_AIR_PORT = (MoistAir, MoistAirEnergy, MoistAirWater)
const MOIST_AIR_PORT_SUFFIXES = ("", THERMAL_LIQUID_ENERGY_SUFFIX, MOIST_AIR_WATER_SUFFIX)
const MOIST_AIR_TWO_PORTS = (MOIST_AIR_PORT..., MOIST_AIR_PORT...)
const MOIST_AIR_TWO_PORT_SUFFIXES = (MOIST_AIR_PORT_SUFFIXES..., MOIST_AIR_PORT_SUFFIXES...)

# 비습도 Newton 보정량 한도 [-]. 해는 바뀌지 않는다.
const MOIST_AIR_NEWTON_HUMIDITY_STEP = 0.02

"""
    moist_air_kinetic_term(air, p, T, x_w, mass_flow, area_m2)

포트 운동 에너지 항 (R T/p)|R T/p|(ṁ/S)²/2 [J/kg]이다 (Simscape 꼴, 역류에서 부호가 바뀐다).
"""
@inline function moist_air_kinetic_term(air, p, T, x_w, mass_flow, area_m2)
    specific_volume = moist_air_gas_constant(air, x_w) * T / p
    return specific_volume * abs(specific_volume) * (mass_flow / area_m2)^2 / 2
end

"""
    moist_air_inner_total_enthalpy(air, p, T, x_w, mass_flow, area_m2)

부품 안의 전엔탈피 ht_I = h(T, x_w) + (R T/p)|R T/p|(ṁ/S)²/2 [J/kg]이다.
"""
@inline function moist_air_inner_total_enthalpy(air, p, T, x_w, mass_flow, area_m2)
    return moist_air_enthalpy(air, T, x_w) + moist_air_kinetic_term(air, p, T, x_w, mass_flow, area_m2)
end

"""
    moist_air_port_convection(air, area_m2, p, T, x_w, mass_flow, energy_flow, vapor_flow, inner_total_enthalpy,
        inner_humidity; length_scale_m=√(4S/π)) -> (energy_residual, vapor_residual)

포트 하나의 대류 식 두 개의 잔차를 반환한다 (Simscape `port_convection`과 같은 식).
L = `length_scale_m` (기본 √(4S/π), 관은 min(관 길이, 3√(4S/π))), G_th = k_a,atm/c_p,a,atm · S/L, G_w = D_w ρ_a,atm S/L, M_th = √(ṁ² + 4G_th²), M_w = √(ṁ² + 4G_w²),
ht_in = h(T, x_w) + (R T/p)|R T/p|(ṁ/S)²/2 (절점 상태)일 때
- 에너지 식 [W]: Φ − (M_th + ṁ)/2 · ht_in + (M_th − ṁ)/2 · ht_I = 0,
- 수증기 식 [kg/s]: ṁ_w − (M_w + ṁ)/2 · x_w + (M_w − ṁ)/2 · x_w,I = 0다.
ṁ = 0에서는 Φ = G_th (ht_in − ht_I), ṁ_w = G_w (x_w − x_w,I)로 열전도와 확산처럼 남는다. 인수는 실수 또는 이중수다.
"""
@inline function moist_air_port_convection(air, area_m2, p, T, x_w, mass_flow, energy_flow, vapor_flow,
        inner_total_enthalpy, inner_humidity; length_scale_m=sqrt(4 * area_m2 / π))
    # 들어오는 습공기의 전엔탈피 (절점 상태).
    inflow_total_enthalpy = moist_air_inner_total_enthalpy(air, p, T, x_w, mass_flow, area_m2)

    # 열전도와 확산의 컨덕턴스 [kg/s].
    thermal_conductance = air.atmospheric_air_conductivity_W_mK / air.atmospheric_air_specific_heat_J_kgK *
        area_m2 / length_scale_m
    diffusion_conductance = air.vapor_diffusivity_m2_s * air.atmospheric_air_density_kg_m3 * area_m2 / length_scale_m

    # 매끈한 풍상 가중치.
    thermal_magnitude = sqrt(mass_flow^2 + 4 * thermal_conductance^2)
    diffusion_magnitude = sqrt(mass_flow^2 + 4 * diffusion_conductance^2)
    energy_residual = energy_flow - (thermal_magnitude + mass_flow) / 2 * inflow_total_enthalpy +
        (thermal_magnitude - mass_flow) / 2 * inner_total_enthalpy
    vapor_residual = vapor_flow - (diffusion_magnitude + mass_flow) / 2 * x_w +
        (diffusion_magnitude - mass_flow) / 2 * inner_humidity
    return energy_residual, vapor_residual
end

"""
    add_moist_air_two_port_flows!(residual, jacobian, view, point)

두 포트 부품의 절점 보존식에 (ṁ, Φ, ṁ_w)를 A에, (−ṁ, −Φ, −ṁ_w)를 B에 더한다.
내부 미지수 (1) ṁ, (2) Φ, (3) ṁ_w를 쓴다.
"""
@inline function add_moist_air_two_port_flows!(residual, jacobian, view, point)
    columns = view.internals
    for k in 1:3
        flow = internal(point, view, k)
        add_flow!(residual, view, k, flow)
        add_flow!(residual, view, k + 3, -flow)
        add_jacobian!(jacobian, port_node(view, k), columns[k], 1.0)
        add_jacobian!(jacobian, port_node(view, k + 3), columns[k], -1.0)
    end
    return nothing
end

"""
    moist_air_two_port_convection(air, area_m2, variables)

두 포트 부품의 대류 식 네 개 (A 에너지, A 수증기, B 에너지, B 수증기)를 반환한다.
variables는 (p_A, T_A, x_A, p_B, T_B, x_B, ṁ, Φ, ṁ_w, ht_I, x_w,I, …) 순서의 이중수다.
B로 들어가는 유량은 (−ṁ, −Φ, −ṁ_w)이고 두 포트가 ht_I와 x_w,I를 함께 쓴다.
"""
@inline function moist_air_two_port_convection(air, area_m2, variables)
    mass_flow = variables[7]
    energy_flow = variables[8]
    vapor_flow = variables[9]
    inner_total_enthalpy = variables[10]
    inner_humidity = variables[11]
    energy_a, vapor_a = moist_air_port_convection(air, area_m2, variables[1], variables[2], variables[3],
        mass_flow, energy_flow, vapor_flow, inner_total_enthalpy, inner_humidity)
    energy_b, vapor_b = moist_air_port_convection(air, area_m2, variables[4], variables[5], variables[6],
        -mass_flow, -energy_flow, -vapor_flow, inner_total_enthalpy, inner_humidity)
    return energy_a, vapor_a, energy_b, vapor_b
end

# 두 포트 부품 내부 미지수의 시작값: ṁ = 0, Φ = 0, ṁ_w = 0, ht_I = h(T_atm, 0.005), x_w,I = 0.005.
function moist_air_two_port_start(air::MoistAirProperties)
    humidity = nominal_across(MoistAirWater)
    enthalpy = moist_air_enthalpy(air, air.atmospheric_temperature_K, humidity)
    return [0.0, 0.0, 0.0, enthalpy, humidity]
end

# 엔탈피 꼴 식의 행 크기 [J/(kg·K)]: 대기 건공기 c_p로 나누어 행 단위를 K로 둔다.
moist_air_enthalpy_scale(air::MoistAirProperties) = air.atmospheric_air_specific_heat_J_kgK

# 포트 port_count개의 온도 (3k − 1)와 비습도 (3k) 절점 보정량을 자른다.
@inline function clip_moist_air_port_steps!(step, view, port_count)
    for k in 1:port_count
        clip_newton_step!(step, port_node(view, 3k - 1), TL_NEWTON_TEMPERATURE_STEP_K)
        clip_newton_step!(step, port_node(view, 3k), MOIST_AIR_NEWTON_HUMIDITY_STEP)
    end
    return nothing
end

# 두 포트 부품 (내부 미지수 [ṁ, Φ, ṁ_w, ht_I, x_w,I, …])의 Newton 보정량 한도.
@inline function limit_moist_air_two_port_step!(step, air, view)
    clip_moist_air_port_steps!(step, view, 2)
    clip_newton_step!(step, view.internals[4], TL_NEWTON_TEMPERATURE_STEP_K * moist_air_enthalpy_scale(air))
    clip_newton_step!(step, view.internals[5], MOIST_AIR_NEWTON_HUMIDITY_STEP)
    return nothing
end
