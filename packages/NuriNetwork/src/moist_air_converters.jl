# 습공기와 기계 운동 사이의 변환기: 습공기 체적이 기계 변위에 따라 바뀌고, 열 포트로 열을 주고받는다.
#
# 두 변환기는 같은 식을 쓴다. 기계 포트 (R, C) 사이의 변위 d는 dd/dt = e_R − e_C다.
# 체적 V = V_dead + G d, 체적 변화율 dV/dt = G (e_R − e_C), R에서 C로 흐르는 힘 (토크)은 G (p_env − p_I)다.
# 이득 G는 병진 S s [m²], 회전 D s [m³/rad]다 (s = ±1은 방향). 습공기 체적은 체적실과 같은 응결과 습기 원천을 가진다.

"""
    MechanicalConverterMA

`TranslationalMechanicalConverterMA` (D = MechanicalTranslational)와 `RotationalMechanicalConverterMA`
(D = MechanicalRotational)의 공통 타입이다. 포트 순서는 (A 셋, R, C, 열 포트 H)이고, 습기 원천이 `:controlled`이면
S 포트 (절점 `s`, `s#W`)가 뒤에 온다. 상태는 p_I, T_I, x_w,I이고, 변위가 계산이면 변위 d가 뒤에 온다.
응결 ṁ_cond (`moist_air_condensation_rate`, V는 지금 체적)와 원천 (ṁ_w,S, Φ_S)을 더한 합
ṁ_tot = ṁ_A + ṁ_w,S − ṁ_cond, ṁ_w,tot = ṁ_w,A + ṁ_w,S − ṁ_cond, Φ_tot = Φ_A + Q_H + Φ_S − ṁ_cond h_d로
`moist_air_volume_rates`(…; dV/dt)를 푼다 (질량 식에 ρ dV/dt, 에너지 식에 p dV/dt).
p_A = p_I, T_H = T_I. 포트 A의 대류는 체적실과 같다 (ht_I = h + (R T/p)|R T/p|(ṁ_A/S_A)²/2, x_w,I = clamp(x_w, 0, 1)).
출력: W = ṁ_cond, F 9개 (`moist_air_volume_outputs`).
내부 미지수: [ṁ_A, Φ_A, ṁ_w,A, Q_H], `:controlled`이면 [Φ_S, ṁ_w,S]가 뒤에 온다.
"""
struct MechanicalConverterMA{D} <: Component
    gain::Float64
    dead_volume_m3::Float64
    port_area_m2::Float64
    displacement_input::Bool
    initial_displacement::Float64
    environment_spec::Symbol
    environment_pressure_Pa::Float64
    used_environment_pressure_Pa::Float64
    saturation_humidity::Float64
    condensation_time_constant_s::Float64
    initial_pressure_Pa::Float64
    initial_temperature_K::Float64
    humidity_spec::Symbol
    initial_humidity::Float64
    moisture_source::ChamberMoistureSource
    air::MoistAirProperties
end

"""
    TranslationalMechanicalConverterMA(; interface_area_m2=0.01, dead_volume_m3=1e-5, area_A_m2=0.01,
        orientation=:positive, displacement_spec=:calculate, initial_displacement_m=0, environment_spec=:atmospheric,
        environment_pressure_Pa=101325, saturation_humidity=1, condensation_time_constant_s=1e-3,
        initial_pressure_Pa=101325, initial_temperature_K=293.15, humidity_spec=:relative_humidity,
        initial_humidity=0.5, moisture_trace_gas_source=:none, …)

포트 순서는 (A 셋, R, C, H [, S])다. 접면 변위 x [m]는 `:calculate`이면 dx/dt = v_R − v_C (상태),
`:input_signal`이면 입력 신호다. 환경 압력 p_env는 `:atmospheric` (습공기 물성의 p_atm) 또는 `:specified`다.
체적 V = V_dead + S s x, s는 방향 (+1, −1)이다. R에서 C로 흐르는 힘은 f = S s (p_env − p_I) [N]다.
습기 원천 키워드 (moisture_source_spec, vapor_from_liquid, moisture_mass_flow_kg_s, moisture_temperature_spec,
moisture_temperature_K, trace_gas_*)는 `ConstantVolumeChamberMA`와 같다. 식은 `MechanicalConverterMA`에 있다.
검사: S, V_dead, S_A, RH_ws, τ_cond > 0, 상태 변위이면 s x(0) ≥ 0, 지정 환경 압력 ≥ 0, 시작 압력과 온도 > 0,
망에서 p0 ≥ p_min.
"""
const TranslationalMechanicalConverterMA = MechanicalConverterMA{MechanicalTranslational}

"""
    RotationalMechanicalConverterMA(; volume_displacement_m3_rad=0.01, dead_volume_m3=1e-5, area_A_m2=0.01,
        orientation=:positive, rotation_spec=:calculate, initial_angle_rad=0, environment_spec=:atmospheric, …)

포트 순서는 (A 셋, R, C, H [, S])다. 접면 각도 θ [rad]는 `:calculate`이면 dθ/dt = ω_R − ω_C (상태),
`:input_signal`이면 입력 신호다. 체적 V = V_dead + D s θ, D [m³/rad]는 체적 변위다.
R에서 C로 흐르는 토크는 τ = D s (p_env − p_I) [N·m]다. 나머지 키워드와 검사는 병진 변환기와 같다.
"""
const RotationalMechanicalConverterMA = MechanicalConverterMA{MechanicalRotational}

function mechanical_converter_ma(domain, displacement_factor, factor_name, dead_volume_m3, port_area_m2, orientation,
        displacement_input, initial_displacement, environment_spec, environment_pressure_Pa, volume_settings)
    displacement_factor = positive_liquid_parameter(displacement_factor, factor_name)
    dead_volume_m3 = positive_liquid_parameter(dead_volume_m3, :dead_volume_m3)
    port_area_m2 = positive_liquid_parameter(port_area_m2, :area_A_m2)
    orientation = liquid_choice(orientation, :orientation, (:positive, :negative))
    orientation_sign = orientation === :positive ? 1.0 : -1.0
    initial_displacement = liquid_parameter(initial_displacement, :initial_displacement)
    if !displacement_input && orientation_sign * initial_displacement < 0
        throw(ArgumentError("initial_displacement must have the sign of the mechanical orientation"))
    end
    environment_spec, environment_pressure_Pa = converter_environment_spec(environment_spec, environment_pressure_Pa)
    saturation_humidity = positive_liquid_parameter(volume_settings.saturation_humidity, :saturation_humidity)
    condensation_time_constant_s = positive_liquid_parameter(volume_settings.condensation_time_constant_s,
        :condensation_time_constant_s)
    initial_pressure_Pa = positive_liquid_parameter(volume_settings.initial_pressure_Pa, :initial_pressure_Pa)
    initial_temperature_K = positive_liquid_parameter(volume_settings.initial_temperature_K, :initial_temperature_K)
    humidity_spec = liquid_choice(volume_settings.humidity_spec, :humidity_spec, MOIST_AIR_HUMIDITY_SPECS)
    initial_humidity = moist_air_humidity_value(volume_settings.initial_humidity, humidity_spec)
    moisture_source = ChamberMoistureSource(; mode=volume_settings.moisture_trace_gas_source,
        volume_settings.moisture_source_spec, volume_settings.vapor_from_liquid,
        volume_settings.moisture_mass_flow_kg_s, volume_settings.moisture_temperature_spec,
        volume_settings.moisture_temperature_K, volume_settings.trace_gas_mass_flow_kg_s,
        volume_settings.trace_gas_temperature_spec, volume_settings.trace_gas_temperature_K)
    component = MechanicalConverterMA{domain}(displacement_factor * orientation_sign, dead_volume_m3, port_area_m2,
        displacement_input, initial_displacement, environment_spec, environment_pressure_Pa, 0.0, saturation_humidity,
        condensation_time_constant_s, initial_pressure_Pa, initial_temperature_K, humidity_spec, initial_humidity,
        moisture_source, DEFAULT_MOIST_AIR)
    return with_domain_parameters(component, (DEFAULT_MOIST_AIR,))
end

function MechanicalConverterMA{MechanicalTranslational}(; interface_area_m2=0.01, dead_volume_m3=1e-5,
        area_A_m2=0.01, orientation=:positive, displacement_spec=:calculate, initial_displacement_m=0,
        environment_spec=:atmospheric, environment_pressure_Pa=101325, saturation_humidity=1,
        condensation_time_constant_s=1e-3, initial_pressure_Pa=101325, initial_temperature_K=293.15,
        humidity_spec=:relative_humidity, initial_humidity=0.5, moisture_trace_gas_source=:none,
        moisture_source_spec=:water_vapor, vapor_from_liquid=false, moisture_mass_flow_kg_s=0,
        moisture_temperature_spec=:atmospheric, moisture_temperature_K=293.15, trace_gas_mass_flow_kg_s=0,
        trace_gas_temperature_spec=:atmospheric, trace_gas_temperature_K=293.15)
    displacement_spec = liquid_choice(displacement_spec, :displacement_spec, (:calculate, :input_signal))
    volume_settings = (; saturation_humidity, condensation_time_constant_s, initial_pressure_Pa,
        initial_temperature_K, humidity_spec, initial_humidity, moisture_trace_gas_source, moisture_source_spec,
        vapor_from_liquid, moisture_mass_flow_kg_s, moisture_temperature_spec, moisture_temperature_K,
        trace_gas_mass_flow_kg_s, trace_gas_temperature_spec, trace_gas_temperature_K)
    return mechanical_converter_ma(MechanicalTranslational, interface_area_m2, :interface_area_m2, dead_volume_m3,
        area_A_m2, orientation, displacement_spec === :input_signal, initial_displacement_m, environment_spec,
        environment_pressure_Pa, volume_settings)
end

function MechanicalConverterMA{MechanicalRotational}(; volume_displacement_m3_rad=0.01, dead_volume_m3=1e-5,
        area_A_m2=0.01, orientation=:positive, rotation_spec=:calculate, initial_angle_rad=0,
        environment_spec=:atmospheric, environment_pressure_Pa=101325, saturation_humidity=1,
        condensation_time_constant_s=1e-3, initial_pressure_Pa=101325, initial_temperature_K=293.15,
        humidity_spec=:relative_humidity, initial_humidity=0.5, moisture_trace_gas_source=:none,
        moisture_source_spec=:water_vapor, vapor_from_liquid=false, moisture_mass_flow_kg_s=0,
        moisture_temperature_spec=:atmospheric, moisture_temperature_K=293.15, trace_gas_mass_flow_kg_s=0,
        trace_gas_temperature_spec=:atmospheric, trace_gas_temperature_K=293.15)
    rotation_spec = liquid_choice(rotation_spec, :rotation_spec, (:calculate, :input_signal))
    volume_settings = (; saturation_humidity, condensation_time_constant_s, initial_pressure_Pa,
        initial_temperature_K, humidity_spec, initial_humidity, moisture_trace_gas_source, moisture_source_spec,
        vapor_from_liquid, moisture_mass_flow_kg_s, moisture_temperature_spec, moisture_temperature_K,
        trace_gas_mass_flow_kg_s, trace_gas_temperature_spec, trace_gas_temperature_K)
    return mechanical_converter_ma(MechanicalRotational, volume_displacement_m3_rad, :volume_displacement_m3_rad,
        dead_volume_m3, area_A_m2, orientation, rotation_spec === :input_signal, initial_angle_rad, environment_spec,
        environment_pressure_Pa, volume_settings)
end

function with_domain_parameters(component::MechanicalConverterMA{D}, port_parameters) where {D}
    air = port_parameters[1]
    # 시작 압력 검사와 환경 압력 (대기압이면 습공기 물성의 p_atm)은 기체 변환기와 같은 규칙이다.
    used_environment_pressure_Pa = converter_environment_pressure(air, component.environment_spec,
        component.environment_pressure_Pa, true, component.initial_pressure_Pa)
    return MechanicalConverterMA{D}(component.gain, component.dead_volume_m3, component.port_area_m2,
        component.displacement_input, component.initial_displacement, component.environment_spec,
        component.environment_pressure_Pa, used_environment_pressure_Pa, component.saturation_humidity,
        component.condensation_time_constant_s, component.initial_pressure_Pa, component.initial_temperature_K,
        component.humidity_spec, component.initial_humidity, component.moisture_source, air)
end

# `:controlled` 습기 원천이면 열 포트 뒤에 S 포트가 있다.
converter_has_source_port(component::MechanicalConverterMA) = component.moisture_source.mode === :controlled

function port_domains(component::MechanicalConverterMA{D}) where {D}
    if converter_has_source_port(component)
        return (MOIST_AIR_PORT..., D, D, Thermal, MOIST_AIR_SOURCE_PORT...)
    end
    return (MOIST_AIR_PORT..., D, D, Thermal)
end

function port_node_suffixes(component::MechanicalConverterMA)
    if converter_has_source_port(component)
        return (MOIST_AIR_PORT_SUFFIXES..., "", "", "", MOIST_AIR_SOURCE_PORT_SUFFIXES...)
    end
    return (MOIST_AIR_PORT_SUFFIXES..., "", "", "")
end

component_internals(component::MechanicalConverterMA) = converter_has_source_port(component) ? 6 : 4
component_inputs(component::MechanicalConverterMA) = component.displacement_input ? 1 : 0
component_states(component::MechanicalConverterMA) = component.displacement_input ? 3 : 4
component_outputs(::MechanicalConverterMA) = 10
has_state_dependent_coefficients(::MechanicalConverterMA) = true
is_linear(::MechanicalConverterMA) = false

function initial_states(component::MechanicalConverterMA)
    humidity = moist_air_specific_humidity(component.air, component.initial_pressure_Pa,
        component.initial_temperature_K, component.humidity_spec, component.initial_humidity;
        saturation_humidity=component.saturation_humidity)
    states = [component.initial_pressure_Pa, component.initial_temperature_K, humidity]
    if !component.displacement_input
        push!(states, component.initial_displacement)
    end
    return states
end

initial_internals(component::MechanicalConverterMA) = zeros(component_internals(component))

function limit_newton_step!(::MechanicalConverterMA, view, p, step)
    clip_moist_air_port_steps!(step, view, 1)
    return nothing
end

# 지금 변위 [m 또는 rad]: 입력 신호 또는 상태 4.
function converter_ma_displacement(component::MechanicalConverterMA, view, point)
    if component.displacement_input
        return input(point, view, 1)
    end
    return state(point, view, 4)
end

# 지금 습공기 체적 V = V_dead + G d [m³].
converter_ma_volume(component::MechanicalConverterMA, view, point) =
    component.dead_volume_m3 + component.gain * converter_ma_displacement(component, view, point)

@inline function evaluate!(residual, jacobian, component::MechanicalConverterMA, view, point, mode)
    air = component.air
    pressure_Pa = state(point, view, 1)
    temperature_K = state(point, view, 2)
    humidity = state(point, view, 3)
    internals = view.internals
    flow_column = internals[1]
    energy_column = internals[2]
    vapor_column = internals[3]
    heat_column = internals[4]

    columns = (port_node(view, 1), port_node(view, 2), port_node(view, 3), flow_column, energy_column, vapor_column)
    values = (across(point, view, 1), across(point, view, 2), across(point, view, 3), point.z[flow_column],
        point.z[energy_column], point.z[vapor_column])
    node_pressure, node_temperature, node_humidity, mass_flow, energy_flow, vapor_flow = seed_duals(values)

    add_flow!(residual, view, 1, mass_flow.value)
    add_flow!(residual, view, 2, energy_flow.value)
    add_flow!(residual, view, 3, vapor_flow.value)
    add_jacobian!(jacobian, port_node(view, 1), flow_column, 1.0)
    add_jacobian!(jacobian, port_node(view, 2), energy_column, 1.0)
    add_jacobian!(jacobian, port_node(view, 3), vapor_column, 1.0)

    # 포트 압력 = 체적 압력.
    pressure_equation = node_pressure - pressure_Pa
    # 포트 대류: 체적 쪽 전엔탈피는 포트 유량의 운동 에너지 항을 더한다.
    area_m2 = component.port_area_m2
    inner_total_enthalpy = moist_air_inner_total_enthalpy(air, pressure_Pa, temperature_K, humidity, mass_flow,
        area_m2)
    energy_equation, vapor_equation = moist_air_port_convection(air, area_m2, node_pressure, node_temperature,
        node_humidity, mass_flow, energy_flow, vapor_flow, inner_total_enthalpy, moist_air_fraction(humidity))
    stamp_dual_rows!(residual, jacobian, (flow_column, energy_column, vapor_column), columns,
        (pressure_equation, energy_equation, vapor_equation))

    # R에서 C로 흐르는 힘 (토크) G (p_env − p_I). p_I는 상태라서 Jacobian 항이 없다.
    force = component.gain * (component.used_environment_pressure_Pa - pressure_Pa)
    add_flow!(residual, view, 4, force)
    add_flow!(residual, view, 5, -force)

    # 열 포트: T_H = T_I, H에서 들어오는 열유량 Q_H.
    add_flow!(residual, view, 6, point.z[heat_column])
    add_jacobian!(jacobian, port_node(view, 6), heat_column, 1.0)
    residual[heat_column] += across(point, view, 6) - temperature_K
    add_jacobian!(jacobian, heat_column, port_node(view, 6), 1.0)
    if !converter_has_source_port(component)
        return nothing
    end
    # S 포트: T_S = T_I, x_w,S = x_w,I.
    stamp_moist_air_source_port!(residual, jacobian, view, point, 7, internals[5], internals[6], temperature_K,
        humidity)
    return nothing
end

@inline function state_derivatives!(dx, component::MechanicalConverterMA, view, point, mode)
    air = component.air
    pressure_Pa = state(point, view, 1)
    temperature_K = state(point, view, 2)
    humidity = state(point, view, 3)
    velocity = across(point, view, 4) - across(point, view, 5)
    if !component.displacement_input
        dx[view.states[4]] = velocity
    end
    volume_m3 = converter_ma_volume(component, view, point)
    volume_rate_m3_s = component.gain * velocity

    # 포트, 열 포트, 습기 원천의 합.
    internals = view.internals
    source_vapor, source_energy = moist_air_source_inflow(component.moisture_source, air, temperature_K, point,
        internals[end - 1], internals[end])
    mass_inflow = point.z[internals[1]] + source_vapor
    energy_inflow = point.z[internals[2]] + point.z[internals[4]] + source_energy
    vapor_inflow = point.z[internals[3]] + source_vapor

    # 응결을 빼고 체적 변화와 함께 푼다.
    condensation = moist_air_condensation_rate(air, volume_m3, component.saturation_humidity,
        component.condensation_time_constant_s, pressure_Pa, temperature_K, humidity)
    condensed_enthalpy = condensed_water_enthalpy(air, temperature_K)
    pressure_rate, temperature_rate, humidity_rate = moist_air_volume_rates(air, volume_m3, pressure_Pa,
        temperature_K, humidity, mass_inflow - condensation, energy_inflow - condensation * condensed_enthalpy,
        vapor_inflow - condensation; volume_rate_m3_s)
    dx[view.states[1]] = pressure_rate
    dx[view.states[2]] = temperature_rate
    dx[view.states[3]] = humidity_rate
    return nothing
end

@inline function component_outputs!(y, component::MechanicalConverterMA, view, point, mode)
    p = state(point, view, 1)
    T = state(point, view, 2)
    x_w = state(point, view, 3)
    volume_m3 = converter_ma_volume(component, view, point)
    condensation = moist_air_condensation_rate(component.air, volume_m3, component.saturation_humidity,
        component.condensation_time_constant_s, p, T, x_w)
    values = moist_air_volume_outputs(component.air, condensation, p, T, x_w)
    for k in eachindex(values)
        y[view.outputs[k]] = values[k]
    end
    return nothing
end
