# 기체와 기계 운동 사이의 변환기: 기체 체적이 기계 변위에 따라 바뀌고, 열 포트로 열을 주고받는다.
#
# 두 변환기는 같은 식을 쓴다. 기계 포트 (R, C) 사이의 변위 d는 dd/dt = e_R − e_C다.
# 기체 체적 V = V_dead + G d, 체적 변화율 dV/dt = G (e_R − e_C), R에서 C로 흐르는 힘 (토크)은 G (p_env − p_I)다.
# 이득 G는 병진 S s [m²], 회전 D s [m³/rad]다 (s = ±1은 방향).

"""
    MechanicalConverterG

`TranslationalMechanicalConverterG` (D = MechanicalTranslational)와 `RotationalMechanicalConverterG`
(D = MechanicalRotational)의 공통 타입이다. 포트 순서는 (A, A 에너지, R, C, 열 포트 H)다.
상태는 기체 압력 p_I, 온도 T_I이고, 변위가 계산이면 변위 d가 뒤에 온다.
ρ = ρ(T_I, p_I), h = h(T_I) (완전 기체)일 때
- 질량: ṗ_I V ρ/p_I − Ṫ_I V ρ/T_I + ρ dV/dt = ṁ_A,
- 에너지: ṗ_I V (h/(Z R T_I) − 1) + Ṫ_I V ρ (c_p − h/T_I) + ρ h dV/dt = Φ_A + Q_H,
- p_A = p_I, T_H = T_I.
포트 A의 대류는 전엔탈피 ht_I = h + (ṁ_A/(S_A ρ))²/2와 포트 면적 S_A를 쓴다.
내부 미지수: [ṁ_A, Φ_A, T_out, Q_H].
"""
struct MechanicalConverterG{D} <: Component
    gain::Float64
    dead_volume_m3::Float64
    port_area_m2::Float64
    displacement_input::Bool
    initial_displacement::Float64
    environment_spec::Symbol
    environment_pressure_Pa::Float64
    used_environment_pressure_Pa::Float64
    initial_pressure_Pa::Float64
    initial_temperature_K::Float64
    gas::GasProperties
end

"""
    TranslationalMechanicalConverterG(; interface_area_m2=0.01, dead_volume_m3=1e-5, area_A_m2=0.01,
        orientation=:positive, displacement_spec=:calculate, initial_displacement_m=0, environment_spec=:atmospheric,
        environment_pressure_Pa=101325, initial_pressure_Pa=101325, initial_temperature_K=293.15)

포트 순서는 (A, A 에너지, R, C, H)다. 접면 변위 x [m]는 `:calculate`이면 dx/dt = v_R − v_C (상태),
`:input_signal`이면 입력 신호다. 환경 압력 p_env는 `:atmospheric` (기체 물성의 p_atm) 또는 `:specified`다.
기체 체적 V = V_dead + S s x, s는 방향 (+1, −1)이다. R에서 C로 흐르는 힘은 f = S s (p_env − p_I) [N]다.
포트 A의 대류 면적은 S_A다. 질량·에너지 식은 `MechanicalConverterG`에 있다.
검사: S, V_dead, S_A > 0, 상태 변위이면 s x(0) ≥ 0, 지정 환경 압력 ≥ 0, 시작 압력과 온도 > 0, 망에서 p0 ≥ p_min.
"""
const TranslationalMechanicalConverterG = MechanicalConverterG{MechanicalTranslational}

"""
    RotationalMechanicalConverterG(; volume_displacement_m3_rad=0.01, dead_volume_m3=1e-5, area_A_m2=0.01,
        orientation=:positive, rotation_spec=:calculate, initial_angle_rad=0, environment_spec=:atmospheric,
        environment_pressure_Pa=101325, initial_pressure_Pa=101325, initial_temperature_K=293.15)

포트 순서는 (A, A 에너지, R, C, H)다. 접면 각도 θ [rad]는 `:calculate`이면 dθ/dt = ω_R − ω_C (상태),
`:input_signal`이면 입력 신호다. 기체 체적 V = V_dead + D s θ, D [m³/rad]는 체적 변위다.
R에서 C로 흐르는 토크는 τ = D s (p_env − p_I) [N·m]다. 검사는 병진 변환기와 같다.
"""
const RotationalMechanicalConverterG = MechanicalConverterG{MechanicalRotational}

function mechanical_converter_g(domain, displacement_factor, factor_name, dead_volume_m3, port_area_m2, orientation,
        displacement_input, initial_displacement, environment_spec, environment_pressure_Pa, initial_pressure_Pa,
        initial_temperature_K)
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
    initial_pressure_Pa = positive_liquid_parameter(initial_pressure_Pa, :initial_pressure_Pa)
    initial_temperature_K = positive_liquid_parameter(initial_temperature_K, :initial_temperature_K)
    component = MechanicalConverterG{domain}(displacement_factor * orientation_sign, dead_volume_m3, port_area_m2,
        displacement_input, initial_displacement, environment_spec, environment_pressure_Pa, 0.0, initial_pressure_Pa,
        initial_temperature_K, DEFAULT_GAS)
    return with_domain_parameters(component, (DEFAULT_GAS, nothing, nothing, nothing, nothing))
end

function MechanicalConverterG{MechanicalTranslational}(; interface_area_m2=0.01, dead_volume_m3=1e-5, area_A_m2=0.01,
        orientation=:positive, displacement_spec=:calculate, initial_displacement_m=0, environment_spec=:atmospheric,
        environment_pressure_Pa=101325, initial_pressure_Pa=101325, initial_temperature_K=293.15)
    displacement_spec = liquid_choice(displacement_spec, :displacement_spec, (:calculate, :input_signal))
    return mechanical_converter_g(MechanicalTranslational, interface_area_m2, :interface_area_m2, dead_volume_m3,
        area_A_m2, orientation, displacement_spec === :input_signal, initial_displacement_m, environment_spec,
        environment_pressure_Pa, initial_pressure_Pa, initial_temperature_K)
end

function MechanicalConverterG{MechanicalRotational}(; volume_displacement_m3_rad=0.01, dead_volume_m3=1e-5,
        area_A_m2=0.01, orientation=:positive, rotation_spec=:calculate, initial_angle_rad=0,
        environment_spec=:atmospheric, environment_pressure_Pa=101325, initial_pressure_Pa=101325,
        initial_temperature_K=293.15)
    rotation_spec = liquid_choice(rotation_spec, :rotation_spec, (:calculate, :input_signal))
    return mechanical_converter_g(MechanicalRotational, volume_displacement_m3_rad, :volume_displacement_m3_rad,
        dead_volume_m3, area_A_m2, orientation, rotation_spec === :input_signal, initial_angle_rad, environment_spec,
        environment_pressure_Pa, initial_pressure_Pa, initial_temperature_K)
end

function with_domain_parameters(component::MechanicalConverterG{D}, port_parameters) where {D}
    gas = port_parameters[1]
    # 시작 압력 검사와 환경 압력 (대기압이면 기체 물성의 p_atm)은 액체 변환기와 같은 규칙이다.
    used_environment_pressure_Pa = converter_environment_pressure(gas, component.environment_spec,
        component.environment_pressure_Pa, true, component.initial_pressure_Pa)
    return MechanicalConverterG{D}(component.gain, component.dead_volume_m3, component.port_area_m2,
        component.displacement_input, component.initial_displacement, component.environment_spec,
        component.environment_pressure_Pa, used_environment_pressure_Pa, component.initial_pressure_Pa,
        component.initial_temperature_K, gas)
end

port_domains(::MechanicalConverterG{D}) where {D} = (GAS_PORT..., D, D, Thermal)
port_node_suffixes(::MechanicalConverterG) = (GAS_PORT_SUFFIXES..., "", "", "")
component_internals(::MechanicalConverterG) = 4
component_inputs(component::MechanicalConverterG) = component.displacement_input ? 1 : 0
component_states(component::MechanicalConverterG) = component.displacement_input ? 2 : 3
has_state_dependent_coefficients(::MechanicalConverterG) = true
is_linear(::MechanicalConverterG) = false

function initial_states(component::MechanicalConverterG)
    if component.displacement_input
        return [component.initial_pressure_Pa, component.initial_temperature_K]
    end
    return [component.initial_pressure_Pa, component.initial_temperature_K, component.initial_displacement]
end

initial_internals(component::MechanicalConverterG) = [0.0, 0.0, component.initial_temperature_K, 0.0]

function limit_newton_step!(::MechanicalConverterG, view, p, step)
    clip_port_temperature_steps!(step, view, 1)
    clip_newton_step!(step, view.internals[3], TL_NEWTON_TEMPERATURE_STEP_K)
    return nothing
end

@inline function evaluate!(residual, jacobian, component::MechanicalConverterG, view, point, mode)
    gas = component.gas
    pressure_Pa = state(point, view, 1)
    temperature_K = state(point, view, 2)
    density_kg_m3 = gas_density(gas, temperature_K, pressure_Pa)
    enthalpy_J_kg = gas_enthalpy(gas, temperature_K, pressure_Pa)
    internals = view.internals
    flow_column = internals[1]
    energy_column = internals[2]
    outlet_column = internals[3]
    heat_column = internals[4]

    columns = (port_node(view, 1), port_node(view, 2), flow_column, energy_column, outlet_column)
    values = (across(point, view, 1), across(point, view, 2), point.z[flow_column], point.z[energy_column],
        point.z[outlet_column])
    node_pressure, node_temperature, mass_flow, energy_flow, outlet_temperature = seed_duals(values)

    add_flow!(residual, view, 1, mass_flow.value)
    add_flow!(residual, view, 2, energy_flow.value)
    add_jacobian!(jacobian, port_node(view, 1), flow_column, 1.0)
    add_jacobian!(jacobian, port_node(view, 2), energy_column, 1.0)

    # 포트 압력 = 기체 압력.
    pressure_equation = node_pressure - pressure_Pa
    # 포트 대류: 체적 쪽 전엔탈피는 포트 유량의 운동 에너지를 더한다.
    area_m2 = component.port_area_m2
    inner_total_enthalpy = enthalpy_J_kg + (mass_flow / (area_m2 * density_kg_m3))^2 / 2
    energy_equation, outlet_equation = gas_port_convection(gas, area_m2, node_pressure, node_temperature, mass_flow,
        energy_flow, outlet_temperature, inner_total_enthalpy)
    stamp_dual_rows!(residual, jacobian, (flow_column, energy_column, outlet_column), columns,
        (pressure_equation, energy_equation, outlet_equation))

    # R에서 C로 흐르는 힘 (토크) G (p_env − p_I). p_I는 상태라서 Jacobian 항이 없다.
    force = component.gain * (component.used_environment_pressure_Pa - pressure_Pa)
    add_flow!(residual, view, 3, force)
    add_flow!(residual, view, 4, -force)

    # 열 포트: T_H = T_I, H에서 들어오는 열유량 Q_H.
    add_flow!(residual, view, 5, point.z[heat_column])
    add_jacobian!(jacobian, port_node(view, 5), heat_column, 1.0)
    residual[heat_column] += across(point, view, 5) - temperature_K
    add_jacobian!(jacobian, heat_column, port_node(view, 5), 1.0)
    return nothing
end

@inline function state_derivatives!(dx, component::MechanicalConverterG, view, point, mode)
    gas = component.gas
    pressure_Pa = state(point, view, 1)
    temperature_K = state(point, view, 2)
    velocity = across(point, view, 3) - across(point, view, 4)
    if component.displacement_input
        displacement = input(point, view, 1)
    else
        displacement = state(point, view, 3)
        dx[view.states[3]] = velocity
    end
    volume_m3 = component.dead_volume_m3 + component.gain * displacement
    volume_rate_m3_s = component.gain * velocity
    density_kg_m3 = gas_density(gas, temperature_K, pressure_Pa)
    enthalpy_J_kg = gas_enthalpy(gas, temperature_K, pressure_Pa)
    # 체적 변화로 들고 나는 질량 ρ dV/dt와 엔탈피 ρ h dV/dt를 오른쪽으로 옮긴다.
    mass_inflow_kg_s = point.z[view.internals[1]] - density_kg_m3 * volume_rate_m3_s
    energy_inflow_W = point.z[view.internals[2]] + point.z[view.internals[4]] -
        density_kg_m3 * enthalpy_J_kg * volume_rate_m3_s
    pressure_rate, temperature_rate = gas_chamber_rates(gas, volume_m3, pressure_Pa, temperature_K, mass_inflow_kg_s,
        energy_inflow_W)
    dx[view.states[1]] = pressure_rate
    dx[view.states[2]] = temperature_rate
    return nothing
end
