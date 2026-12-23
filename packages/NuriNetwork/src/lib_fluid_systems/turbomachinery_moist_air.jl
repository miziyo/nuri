# 작업 506b: 습공기 터보 기계 (Simscape Fluids Compressor, Turbine, Fan, Positive-Displacement Compressor (MA)).
# 원본은 암호화 `.sscp`라 기체 블록 (506)의 식에 PC 탐침 (2026-12-23)으로 찾은 습도 보정을 더한다.
# 기체 블록과 다른 점:
# - 보정 온도와 일의 입구 상태는 포트 A 절점 (p_A, T_A, x_A)이다 (기체 블록은 블록 안 입구 정압 상태).
# - 보정 θ = (T_A / T_ref) (R_m / R_a) (γ_a(T_ref) / γ_m(T_A)), γ = c_p / (c_p − R), 혼합 물성은 x_A로 섞는다.
# - 등엔트로피 출구 T_2s는 혼합 엔트로피 적분 φ_m(T_2s) = φ_m(T_1) + R_m ln(p_B / p_A)로 푼다.
# - 수증기는 응결 없이 그대로 지난다 (ṁ_w,A = −ṁ_w,B). 응결 (model_cond)은 없다.

"""
    CompressorMA(; keywords...), TurbineMA(; keywords...), FanMA(; keywords...),
    PositiveDisplacementCompressorMA(; keywords...)

습공기 터보 기계다. 키워드는 같은 이름의 기체 블록 (`CompressorG` 등)과 같다.
포트는 (A 셋, B 셋, R, C)다 (A, B는 습공기 포트 (p, T, x_w)).
내부 미지수: (1) ṁ, (2) Φ_A, (3) Φ_B, (4) ṁ_w (A로 들어가는 수증기), (5) ht_in, (6) x_w,I, (7) T_2 (B 쪽 출구 정압 온도).
블록 안 전엔탈피 ht_I = ht_in + w를 두 포트 대류가 같이 쓴다. 에너지 Φ_A + Φ_B + ṁ w = 0.
T_2: h_m(T_2, x_w,I) + (ṁ / (S_B ρ(p_B, T_2)))² / 2 = ht_I (등엔트로피 용적형의 부피비에 쓴다).
"""
struct MoistAirTurbomachine{M} <: Component
    machine::M
    air::MoistAirProperties
    # 등엔트로피 용적형의 C를 정하는 공칭 입구 (상대 습도, 압력 [Pa], 온도 [K], 부피 효율). 다른 기계는 쓰지 않는다.
    nominal_inlet::NTuple{4,Float64}
end

MoistAirTurbomachine(machine, air) = MoistAirTurbomachine(machine, air, (0.5, 101325.0, 293.15, 0.95))

const CompressorMA = MoistAirTurbomachine{CompressorG}
const TurbineMA = MoistAirTurbomachine{TurbineG}
const FanMA = MoistAirTurbomachine{FanG}
const PositiveDisplacementCompressorMA = MoistAirTurbomachine{PositiveDisplacementCompressorG}

"""
    CompressorMA(; keywords...)

습공기 압축기. 키워드는 `CompressorG`와 같다. 보정 온도비 θ와 등엔트로피 일은 습공기 혼합 물성으로 계산한다.
"""
CompressorMA(; keywords...) = MoistAirTurbomachine(CompressorG(; keywords...), DEFAULT_MOIST_AIR)

"""
    TurbineMA(; keywords...)

습공기 터빈 (응결 없음). 키워드는 `TurbineG`와 같다. 보정 값과 등엔트로피 일은 습공기 혼합 물성으로 계산한다.
"""
TurbineMA(; keywords...) = MoistAirTurbomachine(TurbineG(; keywords...), DEFAULT_MOIST_AIR)

"""
    FanMA(; keywords...)

습공기 팬. 키워드는 `FanG`와 같다. 밀도는 포트 A 절점의 p_A / (R_m T_A)다.
"""
FanMA(; keywords...) = MoistAirTurbomachine(FanG(; keywords...), DEFAULT_MOIST_AIR)

"""
    PositiveDisplacementCompressorMA(; nominal_inlet_relative_humidity=0.5, nominal_inlet_pressure_Pa=101325,
        keywords...)

습공기 용적형 압축기다. 나머지 키워드는 `PositiveDisplacementCompressorG`와 같다.
등엔트로피 모델의 부피 효율 계수 C는 공칭 입구 습공기 (RH, p_n, T_n → x_w,n)로 정한다 (PC 탐침, C 6자리 일치):
φ_m(T_s) = φ_m(T_n) + R_m ln pr_n, h_m(T_out) = h_m(T_n) + (h_m(T_s) − h_m(T_n)) / η_s,
vr_n = pr_n T_n / T_out, C = (1 − η_v,n) / (vr_n − 1).
"""
function PositiveDisplacementCompressorMA(; nominal_inlet_relative_humidity=0.5, nominal_inlet_pressure_Pa=101325,
        keywords...)
    relative_humidity = Float64(nominal_inlet_relative_humidity)
    if !isfinite(relative_humidity) || relative_humidity < 0 || relative_humidity > 1
        throw(ArgumentError("nominal_inlet_relative_humidity must be in [0, 1]"))
    end
    nominal_pressure = positive_liquid_parameter(nominal_inlet_pressure_Pa, :nominal_inlet_pressure_Pa)
    machine = PositiveDisplacementCompressorG(; keywords...)
    nominal_temperature = Float64(get(keywords, :nominal_inlet_temperature_K, 293.15))
    nominal_efficiency = Float64(get(keywords, :nominal_volumetric_efficiency, 0.95))
    nominal_inlet = (relative_humidity, nominal_pressure, nominal_temperature, nominal_efficiency)
    return MoistAirTurbomachine(moist_air_displacement_calibration(machine, DEFAULT_MOIST_AIR, nominal_inlet),
        DEFAULT_MOIST_AIR, nominal_inlet)
end

# 등엔트로피 용적형의 C를 주어진 습공기 물성과 공칭 입구로 다시 정한다 (폴리트로픽은 그대로).
function moist_air_displacement_calibration(machine::PositiveDisplacementCompressorG, air, nominal_inlet)
    if !machine.isentropic
        return machine
    end
    relative_humidity, nominal_pressure, nominal_temperature, nominal_efficiency = nominal_inlet
    humidity = moist_air_specific_humidity(air, nominal_pressure, nominal_temperature, :relative_humidity,
        relative_humidity)
    entropy_rise = moist_air_gas_constant(air, humidity) * log(machine.nominal_pressure_ratio)
    isentropic_temperature = moist_air_isentropic_temperature(air, nominal_temperature, humidity, entropy_rise)
    inlet_enthalpy = moist_air_enthalpy(air, nominal_temperature, humidity)
    outlet_enthalpy = inlet_enthalpy +
        (moist_air_enthalpy(air, isentropic_temperature, humidity) - inlet_enthalpy) / machine.isentropic_efficiency
    outlet_temperature = moist_air_temperature_from_enthalpy(air, outlet_enthalpy, humidity)
    volume_ratio = machine.nominal_pressure_ratio * nominal_temperature / outlet_temperature
    fields = [getfield(machine, name) for name in fieldnames(PositiveDisplacementCompressorG)]
    fields[5] = (1 - nominal_efficiency) / (volume_ratio - 1)
    return PositiveDisplacementCompressorG(fields...)
end

# h_m(T, x_w) = h를 T에 대해 푼다 (표의 선형 보간이므로 칸을 찾아 직접 푼다).
function moist_air_temperature_from_enthalpy(air, enthalpy, humidity)
    grid = air.temperatures_K
    node_value(i) = moist_air_enthalpy(air, grid[i], humidity)
    segment = 1
    while segment < length(grid) - 1 && node_value(segment + 1) <= enthalpy
        segment += 1
    end
    low = node_value(segment)
    high = node_value(segment + 1)
    return grid[segment] + (enthalpy - low) * (grid[segment + 1] - grid[segment]) / (high - low)
end

with_domain_parameters(component::MoistAirTurbomachine, port_parameters) =
    MoistAirTurbomachine(component.machine, port_parameters[1], component.nominal_inlet)

# 등엔트로피 용적형은 연결된 습공기 물성으로 C를 다시 정한다.
function with_domain_parameters(component::MoistAirTurbomachine{PositiveDisplacementCompressorG}, port_parameters)
    air = port_parameters[1]
    machine = moist_air_displacement_calibration(component.machine, air, component.nominal_inlet)
    return MoistAirTurbomachine(machine, air, component.nominal_inlet)
end

port_domains(::MoistAirTurbomachine) = (MOIST_AIR_TWO_PORTS..., MechanicalRotational, MechanicalRotational)
port_node_suffixes(::MoistAirTurbomachine) = (MOIST_AIR_TWO_PORT_SUFFIXES..., "", "")
component_internals(::MoistAirTurbomachine) = 7
is_linear(::MoistAirTurbomachine) = false

function initial_internals(component::MoistAirTurbomachine)
    air = component.air
    humidity = nominal_across(MoistAirWater)
    temperature = air.atmospheric_temperature_K
    enthalpy = moist_air_enthalpy(air, temperature, humidity)
    mass_flow = turbomachine_start_flow(component.machine)
    return [mass_flow, mass_flow * enthalpy, -mass_flow * enthalpy, mass_flow * humidity, enthalpy, humidity,
        temperature]
end

function limit_newton_step!(component::MoistAirTurbomachine, view, point, step)
    air = component.air
    clip_moist_air_port_steps!(step, view, 2)
    clip_newton_step!(step, view.internals[5], TL_NEWTON_TEMPERATURE_STEP_K * moist_air_enthalpy_scale(air))
    clip_newton_step!(step, view.internals[6], MOIST_AIR_NEWTON_HUMIDITY_STEP)
    # ṁ 걸음은 시작 유량 (설계·공칭 유량)의 두 배까지 (첫 걸음에서 지도 식이 ṁ를 크게 튀게 한다).
    clip_newton_step!(step, view.internals[1], 2 * turbomachine_start_flow(component.machine))
    clip_newton_step!(step, view.internals[7], COMPRESSOR_INLET_TEMPERATURE_STEP_K)
    limit_positive_ratio_step!(step, view.internals[7], point.z)
    for port in (1, 2, 4, 5)
        limit_positive_ratio_step!(step, port_node(view, port), point.z)
    end
    return nothing
end

# 혼합 밀도 ρ = p / (R_m T).
@inline moist_air_machine_density(air, pressure, temperature, humidity) =
    pressure / (moist_air_gas_constant(air, humidity) * temperature)

# 혼합 비열비 γ_m = c_p,m / (c_p,m − R_m).
@inline function moist_air_heat_ratio(air, temperature, humidity)
    specific_heat = moist_air_specific_heat(air, temperature, humidity)
    return specific_heat / (specific_heat - moist_air_gas_constant(air, humidity))
end

"""
    moist_air_corrected_temperature_ratio(air, T_A, x_A, T_ref)

습공기 보정 θ = (T_A / T_ref) (R_m / R_a) (γ_a(T_ref) / γ_m(T_A))다 (PC 탐침, 26점 1e-6 안).
"""
@inline function moist_air_corrected_temperature_ratio(air, temperature, humidity, reference_temperature)
    gas_ratio = moist_air_gas_constant(air, humidity) / air.dry_air_gas_constant_J_kgK
    heat_ratio = moist_air_heat_ratio(air, reference_temperature, 0.0) / moist_air_heat_ratio(air, temperature, humidity)
    return temperature / reference_temperature * gas_ratio * heat_ratio
end

"""
    moist_air_isentropic_temperature(air, T_1, x_w, entropy_rise)

φ_m(T_2) = φ_m(T_1) + Δφ를 푼다. φ_m = (1 − x̂) ∫dh_a/T + x̂ ∫dh_w/T는 표 마디 사이에서 선형이므로 칸을 찾아 직접 푼다
(격자 밖은 끝 칸으로 외삽). 인수는 실수 또는 이중수다.
"""
@inline function moist_air_isentropic_temperature(air, temperature, humidity, entropy_rise)
    grid = air.temperatures_K
    target = moist_air_entropy_integral(air, temperature, humidity) + entropy_rise
    fraction = moist_air_fraction(humidity)
    node_value(i) = (1 - fraction) * air.air_entropy_integral_J_kgK[i] + fraction * air.vapor_entropy_integral_J_kgK[i]
    last_segment = length(grid) - 1
    segment = 1
    while segment < last_segment && dual_value(node_value(segment + 1)) <= dual_value(target)
        segment += 1
    end
    low = node_value(segment)
    high = node_value(segment + 1)
    return grid[segment] + (target - low) * (grid[segment + 1] - grid[segment]) / (high - low)
end

"""
    moist_air_isentropic_total_work(air, area_a_m2, area_b_m2, p_A, T_A, x_A, p_B, mass_flow)

등엔트로피 전엔탈피 변화 Δh_t,s = h_m(T_2s) − h_m(T_A) + v_2s² / 2 − v_A² / 2 [J/kg]다.
T_2s는 혼합 엔트로피 적분으로 푼다. v_A = ṁ / (ρ(p_A, T_A) S_A), v_2s = ṁ / (ρ(p_B, T_2s) S_B).
"""
@inline function moist_air_isentropic_total_work(air, area_a_m2, area_b_m2, pressure_a, temperature_a, humidity,
        pressure_b, mass_flow)
    entropy_rise = moist_air_gas_constant(air, humidity) * log(pressure_b / pressure_a)
    outlet_temperature = moist_air_isentropic_temperature(air, temperature_a, humidity, entropy_rise)
    inlet_velocity = mass_flow / (area_a_m2 * moist_air_machine_density(air, pressure_a, temperature_a, humidity))
    outlet_velocity = mass_flow / (area_b_m2 * moist_air_machine_density(air, pressure_b, outlet_temperature, humidity))
    static_work = moist_air_enthalpy(air, outlet_temperature, humidity) - moist_air_enthalpy(air, temperature_a, humidity)
    return static_work + outlet_velocity^2 / 2 - inlet_velocity^2 / 2
end

# variables: (p_A, T_A, x_A, p_B, T_B, x_B, ω_R, ω_C, ṁ, Φ_A, Φ_B, ṁ_w, ht_in, x_w,I, T_2).
@inline moist_air_machine_work(component, variables) =
    moist_air_isentropic_total_work(component.air, component.machine.area_a_m2, component.machine.area_b_m2,
        variables[1], variables[2], variables[3], variables[4], variables[9])

# 압축기·터빈의 θ.
@inline moist_air_machine_theta(component, variables) =
    moist_air_corrected_temperature_ratio(component.air, variables[2], variables[3],
        component.machine.reference_temperature_K)

"""
    moist_air_flow_and_work(component, variables)

(유량 법칙 잔차, 기체 일 w [J/kg])다. 기체 블록의 지도 식에 습공기 보정을 쓴다.
"""
@inline function moist_air_flow_and_work(component::CompressorMA, variables)
    compressor = component.machine
    normalized_speed, normalized_flow, normalized_pressure = moist_air_compressor_corrected(component, variables)
    flow_equation = normalized_pressure - compressor_map_pressure(compressor, normalized_speed, normalized_flow)
    efficiency = compressor_efficiency(compressor, normalized_flow, normalized_pressure)
    return flow_equation, moist_air_machine_work(component, variables) / efficiency
end

# 압축기 (Ñ, m̃, p̃).
@inline function moist_air_compressor_corrected(component::CompressorMA, variables)
    compressor = component.machine
    root_theta = sqrt(moist_air_machine_theta(component, variables))
    normalized_speed = (variables[7] - variables[8]) / root_theta / compressor.design_speed_rad_s
    corrected_flow = variables[9] * root_theta * compressor.reference_pressure_Pa / variables[1]
    normalized_pressure = (variables[4] / variables[1] - 1) / (compressor.design_pressure_ratio - 1)
    return normalized_speed, corrected_flow / compressor.design_mass_flow_kg_s, normalized_pressure
end

@inline function moist_air_load_torque(component::CompressorMA, variables, gas_power)
    normalized_speed, _, _ = moist_air_compressor_corrected(component, variables)
    if dual_value(normalized_speed) < COMPRESSOR_SPEED_THRESHOLD
        return zero(gas_power)
    end
    return gas_power / component.machine.mechanical_efficiency / (variables[7] - variables[8])
end

@inline function moist_air_flow_and_work(component::TurbineMA, variables)
    turbine = component.machine
    pressure_ratio = variables[1] / variables[4]
    corrected_flow = variables[9] * sqrt(moist_air_machine_theta(component, variables)) *
                     turbine.reference_pressure_Pa / variables[1]
    flow_equation = (corrected_flow - turbine_corrected_flow(turbine, pressure_ratio)) / turbine.nominal_mass_flow_kg_s
    return flow_equation, turbine.efficiency * moist_air_machine_work(component, variables)
end

@inline function moist_air_load_torque(component::TurbineMA, variables, gas_power)
    speed = variables[7] - variables[8]
    shaft_power = -component.machine.mechanical_efficiency * gas_power
    return -2 * shaft_power / (speed + sqrt(speed^2 + 4 * TURBINE_TORQUE_SPEED_RAD_S^2))
end

# 팬 상사: (x, D, q_r, ω, ρ_A), ρ_A는 절점 혼합 밀도.
@inline function moist_air_fan_similarity(component::FanMA, variables)
    fan = component.machine
    speed = fan.orientation * (variables[7] - variables[8])
    effective_speed = (speed + sqrt(speed^2 + fan.speed_threshold_rad_s^2)) / 2
    speed_ratio = effective_speed / fan.reference_speed_rad_s
    density_a = moist_air_machine_density(component.air, variables[1], variables[2], variables[3])
    diameter = fan.diameter_ratio
    reference_flow = variables[9] / density_a / (speed_ratio * diameter^3)
    return speed_ratio, diameter, reference_flow, speed, density_a
end

@inline function moist_air_flow_and_work(component::FanMA, variables)
    fan = component.machine
    speed_ratio, diameter, reference_flow, _, density_a = moist_air_fan_similarity(component, variables)
    pressure_rise = variables[4] - variables[1]
    curve = speed_ratio^2 * diameter^2 * fan_reference_pressure(fan, reference_flow)
    return (pressure_rise - curve) / fan.maximum_pressure_Pa, pressure_rise / density_a
end

@inline function moist_air_load_torque(component::FanMA, variables, gas_power)
    fan = component.machine
    _, diameter, reference_flow, speed, _ = moist_air_fan_similarity(component, variables)
    smoothing = FAN_TORQUE_SMOOTHING_FACTOR * fan.speed_threshold_rad_s
    torque = diameter^5 * fan_reference_power(fan, reference_flow) * speed * sqrt(speed^2 + smoothing^2) /
             fan.reference_speed_rad_s^3
    return fan.orientation * torque
end

# 용적형: (η_v, ρ_A, pr, w). 입구는 절점 (p_A, T_A, x_A).
@inline function moist_air_displacement_state(component::PositiveDisplacementCompressorMA, variables)
    machine = component.machine
    air = component.air
    pressure_a = variables[1]
    temperature_a = variables[2]
    humidity = variables[3]
    pressure_ratio = variables[4] / pressure_a
    density_a = moist_air_machine_density(air, pressure_a, temperature_a, humidity)
    coefficient = machine.volumetric_coefficient
    if machine.isentropic
        volumetric_efficiency = 1 + coefficient - coefficient * pressure_ratio * temperature_a / variables[15]
        work = moist_air_machine_work(component, variables) / machine.isentropic_efficiency
        return volumetric_efficiency, density_a, pressure_ratio, work
    end
    exponent = machine.polytropic_exponent
    volumetric_efficiency = 1 + coefficient - coefficient * pressure_ratio^(1 / exponent)
    mass_flow = variables[9]
    outlet_temperature = temperature_a * pressure_ratio^((exponent - 1) / exponent)
    inlet_velocity = mass_flow / (machine.area_a_m2 * density_a)
    outlet_velocity = mass_flow /
                      (machine.area_b_m2 * moist_air_machine_density(air, variables[4], outlet_temperature, humidity))
    work = moist_air_enthalpy(air, outlet_temperature, humidity) - moist_air_enthalpy(air, temperature_a, humidity) +
           (outlet_velocity^2 - inlet_velocity^2) / 2
    return volumetric_efficiency, density_a, pressure_ratio, work
end

@inline function moist_air_flow_and_work(component::PositiveDisplacementCompressorMA, variables)
    volumetric_efficiency, density_a, _, work = moist_air_displacement_state(component, variables)
    speed = variables[7] - variables[8]
    swept_flow = density_a * component.machine.displacement_m3_rev
    flow_equation = (variables[9] - swept_flow * volumetric_efficiency * speed / (2pi)) / swept_flow
    return flow_equation, work
end

@inline function moist_air_load_torque(component::PositiveDisplacementCompressorMA, variables, gas_power)
    machine = component.machine
    volumetric_efficiency, density_a, pressure_ratio, work = moist_air_displacement_state(component, variables)
    displacement = machine.displacement_m3_rev
    if machine.isentropic
        return density_a * volumetric_efficiency * displacement * work / (2pi * machine.mechanical_efficiency)
    end
    exponent = machine.polytropic_exponent
    shaft_work = exponent / (exponent - 1) * volumetric_efficiency * variables[1] * displacement *
                 (pressure_ratio^((exponent - 1) / exponent) - 1)
    return shaft_work / (2pi * machine.mechanical_efficiency)
end

@inline function evaluate!(residual, jacobian, component::MoistAirTurbomachine, view, point, mode)
    air = component.air
    machine = component.machine
    add_moist_air_source_flows!(residual, jacobian, view, point)
    columns = gas_local_columns(view, Val(8), Val(7))
    variables = seed_duals(gas_local_values(point, view, Val(8), Val(7)))
    flow_equation, work = moist_air_flow_and_work(component, variables)
    mass_flow = variables[9]
    vapor_flow = variables[12]
    inner_humidity = variables[14]
    gas_power = mass_flow * work
    balance_equation = variables[10] + variables[11] + gas_power
    inner_total_enthalpy = variables[13] + work
    energy_a, vapor_a = moist_air_port_convection(air, machine.area_a_m2, variables[1], variables[2], variables[3],
        mass_flow, variables[10], vapor_flow, inner_total_enthalpy, inner_humidity)
    energy_b, vapor_b = moist_air_port_convection(air, machine.area_b_m2, variables[4], variables[5], variables[6],
        -mass_flow, variables[11], -vapor_flow, inner_total_enthalpy, inner_humidity)
    # B 쪽 출구 정압 온도 T_2 [K].
    outlet_temperature = variables[15]
    outlet_velocity = mass_flow /
                      (machine.area_b_m2 * moist_air_machine_density(air, variables[4], outlet_temperature, inner_humidity))
    outlet_equation = (moist_air_enthalpy(air, outlet_temperature, inner_humidity) + outlet_velocity^2 / 2 -
                       inner_total_enthalpy) / moist_air_enthalpy_scale(air)
    stamp_dual_rows!(residual, jacobian, view.internals, columns,
        (flow_equation, balance_equation, energy_a, energy_b, vapor_a, vapor_b, outlet_equation))
    torque = moist_air_load_torque(component, variables, gas_power)
    add_dual_port_flow!(residual, jacobian, view, 7, columns, torque)
    add_dual_port_flow!(residual, jacobian, view, 8, columns, -torque)
    return nothing
end

"""
    EjectorMA(; keywords...)

습공기 이젝터 (Simscape Ejector (MA))다. 키워드는 `EjectorG`와 같다. 포트는 (A 1차, B 출구, S 2차) 습공기 포트다.
기체 이젝터의 식에서 밀도와 속도는 흐름마다 자기 R_m(x_w)을 쓰고, γ는 두 입구 흐름을 섞은 상태 하나로 정한다
(T_mix = ṁ⁺ 가중 평균 온도, x_mix = x_w,I, γ = c_p,m / (c_p,m − R_m)).
혼합 흐름의 R, c_p는 질량 가중 평균이다. 수증기는 응결 없이 섞인다.
내부 미지수: (1) ṁ_A, (2) ṁ_S, (3) p_m, (4) Φ_A, (5) Φ_B, (6) Φ_S, (7) ht_I, (8) ṁ_w,A, (9) ṁ_w,S, (10) x_w,I.
"""
struct EjectorMA <: Component
    ejector::EjectorG
    air::MoistAirProperties
end

EjectorMA(; keywords...) = EjectorMA(EjectorG(; keywords...), DEFAULT_MOIST_AIR)

with_domain_parameters(component::EjectorMA, port_parameters) = EjectorMA(component.ejector, port_parameters[1])

port_domains(::EjectorMA) = (MOIST_AIR_TWO_PORTS..., MOIST_AIR_PORT...)
port_node_suffixes(::EjectorMA) = (MOIST_AIR_TWO_PORT_SUFFIXES..., MOIST_AIR_PORT_SUFFIXES...)
component_internals(::EjectorMA) = 10
is_linear(::EjectorMA) = false

function initial_internals(component::EjectorMA)
    air = component.air
    humidity = nominal_across(MoistAirWater)
    temperature = air.atmospheric_temperature_K
    pressure = air.atmospheric_pressure_Pa
    enthalpy = moist_air_enthalpy(air, temperature, humidity)
    stream = moist_air_ejector_stream(air, temperature, humidity)
    density = moist_air_machine_density(air, pressure, temperature, humidity)
    flow = component.ejector.throat_area_m2 * sqrt(pressure * density)
    return [flow, flow, ejector_critical_ratio(stream) * pressure, flow * enthalpy, -2 * flow * enthalpy,
        flow * enthalpy, enthalpy, flow * humidity, flow * humidity, humidity]
end

function limit_newton_step!(component::EjectorMA, view, point, step)
    air = component.air
    clip_moist_air_port_steps!(step, view, 3)
    clip_newton_step!(step, view.internals[7], TL_NEWTON_TEMPERATURE_STEP_K * moist_air_enthalpy_scale(air))
    clip_newton_step!(step, view.internals[10], MOIST_AIR_NEWTON_HUMIDITY_STEP)
    limit_positive_ratio_step!(step, view.internals[3], point.z)
    for port in (1, 2, 4, 5, 7, 8)
        limit_positive_ratio_step!(step, port_node(view, port), point.z)
    end
    return nothing
end

# 습공기 이젝터 흐름의 물성 (PC 탐침 2026-12-23). γ는 두 입구 흐름을 섞은 상태 하나로 정한다:
# T_mix = (ṁ_A⁺ T_A + ṁ_S⁺ T_S) / (ṁ_A⁺ + ṁ_S⁺), x_mix = 안쪽 습도 x_w,I (순방향에서 섞인 습도),
# γ = c_p,m(T_mix, x_mix) / (c_p,m − R_m(x_mix)). 밀도와 속도는 흐름마다 자기 R_m(x_w)을 쓴다.
# 그래서 흐름 물성은 (R = R_m(x_w), c_p = γ R / (γ − 1))로 두어 γ가 모든 식에서 같게 한다.
@inline function moist_air_ejector_streams(air, temperature_a, humidity_a, temperature_s, humidity_s, primary_flow,
        secondary_flow, inner_humidity)
    primary_weight = dual_value(primary_flow) > 0 ? primary_flow : zero(primary_flow)
    secondary_weight = dual_value(secondary_flow) > 0 ? secondary_flow : zero(secondary_flow)
    total_weight = primary_weight + secondary_weight
    if dual_value(total_weight) > 0
        mixed_temperature = (primary_weight * temperature_a + secondary_weight * temperature_s) / total_weight
    else
        mixed_temperature = (temperature_a + temperature_s) / 2
    end
    mixed_heat = moist_air_specific_heat(air, mixed_temperature, inner_humidity)
    mixed_gas_constant = moist_air_gas_constant(air, inner_humidity)
    gamma = mixed_heat / (mixed_heat - mixed_gas_constant)
    stream(humidity) = (gas_constant=moist_air_gas_constant(air, humidity),
        specific_heat=gamma * moist_air_gas_constant(air, humidity) / (gamma - 1))
    return stream(humidity_a), stream(humidity_s)
end

# 시작값용: 한 흐름의 (R_m, c_p,m) (절점 T, x_w).
@inline moist_air_ejector_stream(air, temperature, humidity) = (gas_constant=moist_air_gas_constant(air, humidity),
    specific_heat=moist_air_specific_heat(air, temperature, humidity))

@inline function evaluate!(residual, jacobian, component::EjectorMA, view, point, mode)
    air = component.air
    ejector = component.ejector
    columns = gas_local_columns(view, Val(9), Val(10))
    variables = seed_duals(gas_local_values(point, view, Val(9), Val(10)))
    pressure_a = variables[1]
    temperature_a = variables[2]
    humidity_a = variables[3]
    pressure_b = variables[4]
    pressure_s = variables[7]
    temperature_s = variables[8]
    humidity_s = variables[9]
    primary_flow = variables[10]
    secondary_flow = variables[11]
    mixing_pressure = variables[12]
    inner_total_enthalpy = variables[16]
    primary_vapor = variables[17]
    secondary_vapor = variables[18]
    inner_humidity = variables[19]
    # 포트 보존식: A, S로 들어오고 B로 나간다 (ṁ, Φ, ṁ_w).
    add_dual_port_flow!(residual, jacobian, view, 1, columns, primary_flow)
    add_dual_port_flow!(residual, jacobian, view, 2, columns, variables[13])
    add_dual_port_flow!(residual, jacobian, view, 3, columns, primary_vapor)
    add_dual_port_flow!(residual, jacobian, view, 4, columns, -(primary_flow + secondary_flow))
    add_dual_port_flow!(residual, jacobian, view, 5, columns, variables[14])
    add_dual_port_flow!(residual, jacobian, view, 6, columns, -(primary_vapor + secondary_vapor))
    add_dual_port_flow!(residual, jacobian, view, 7, columns, secondary_flow)
    add_dual_port_flow!(residual, jacobian, view, 8, columns, variables[15])
    add_dual_port_flow!(residual, jacobian, view, 9, columns, secondary_vapor)
    # 유량 식과 모드 식 (기체 이젝터와 같은 꼴).
    stream_a, stream_s = moist_air_ejector_streams(air, temperature_a, humidity_a, temperature_s, humidity_s,
        primary_flow, secondary_flow, inner_humidity)
    pressure_scale = air.atmospheric_pressure_Pa
    atmospheric_density = moist_air_machine_density(air, pressure_scale, air.atmospheric_temperature_K, 0.0)
    flow_scale = ejector.throat_area_m2 * sqrt(pressure_scale * atmospheric_density)
    model_primary, model_secondary, _ = ejector_stream_flows(ejector, stream_a, stream_s, pressure_a, temperature_a,
        pressure_s, temperature_s, mixing_pressure)
    solved_mixing = ejector_mixing_pressure(ejector, stream_a, stream_s, pressure_a, temperature_a, pressure_s,
        temperature_s, pressure_b)
    mode_equation = (mixing_pressure - solved_mixing) / pressure_scale
    primary_equation = (primary_flow - model_primary) / flow_scale
    secondary_equation = (secondary_flow - model_secondary) / flow_scale
    # 에너지와 수증기: 세 포트가 ht_I, x_w,I를 같이 쓴다.
    balance_equation = variables[13] + variables[14] + variables[15]
    energy_a, vapor_a = moist_air_port_convection(air, ejector.area_a_m2, pressure_a, temperature_a, humidity_a,
        primary_flow, variables[13], primary_vapor, inner_total_enthalpy, inner_humidity)
    energy_b, vapor_b = moist_air_port_convection(air, ejector.area_b_m2, pressure_b, variables[5], variables[6],
        -(primary_flow + secondary_flow), variables[14], -(primary_vapor + secondary_vapor), inner_total_enthalpy,
        inner_humidity)
    energy_s, vapor_s = moist_air_port_convection(air, ejector.area_s_m2, pressure_s, temperature_s, humidity_s,
        secondary_flow, variables[15], secondary_vapor, inner_total_enthalpy, inner_humidity)
    stamp_dual_rows!(residual, jacobian, view.internals, columns,
        (primary_equation, secondary_equation, mode_equation, energy_a, energy_b, energy_s, balance_equation,
            vapor_a, vapor_s, vapor_b))
    return nothing
end
