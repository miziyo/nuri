# 열액체와 기계 운동 사이의 변환기: 액체 체적이 기계 변위에 따라 바뀌고, 열 포트로 열을 주고받는다.
#
# 두 변환기는 같은 식을 쓴다. 기계 포트 (R, C) 사이의 변위 d는 dd/dt = e_R − e_C다.
# 액체 체적 V = V_dead + G d, 체적 변화율 dV/dt = G (e_R − e_C), R에서 C로 흐르는 힘 (토크)은 G (p_env − p_I)다.
# 이득 G는 병진 S s [m²], 회전 D s [m³/rad]다 (s = ±1은 방향).

"""
    MechanicalConverterTL

`TranslationalMechanicalConverterTL` (D = MechanicalTranslational)와 `RotationalMechanicalConverterTL`
(D = MechanicalRotational)의 공통 타입이다. 포트 순서는 (A, A 에너지, R, C, 열 포트 H)다.
상태는 액체 압력 p_I, 온도 T_I이고, 변위가 계산이면 변위 d가 뒤에 온다.
ρ, u, β, α, c_p는 (T_I, p_I)의 표 값, h = u + p_I/ρ다.
- 질량: (ṗ_I/β − Ṫ_I α) ρ V + ρ dV/dt = ṁ_A,
- 에너지: ṗ_I (ρ h/β − T α) V + Ṫ_I (c_p − h α) ρ V + ρ h dV/dt = Φ_A + Q_H,
- p_A = p_I, T_H = T_I.
포트 A의 대류는 u_I와 포트 면적 S_A, 길이 척도 √(4 S_A/π)를 쓴다.
내부 미지수: [ṁ_A, Φ_A, T_c, Q_H]. 압축성을 끄면 `IncompressibleMechanicalConverterTL`을 만든다.
"""
struct MechanicalConverterTL{D} <: Component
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
    fluid::ThermalLiquidFluid
end

"""
    TranslationalMechanicalConverterTL(; interface_area_m2=0.01, dead_volume_m3=1e-5, orientation=:positive,
        displacement_spec=:calculate, initial_displacement_m=0, environment_spec=:atmospheric,
        environment_pressure_Pa=101325, dynamic_compressibility=true, initial_pressure_Pa=101325,
        initial_temperature_K=293.15, nominal_pressure_Pa=101325, nominal_temperature_K=293.15)

포트 순서는 (A, A 에너지, R, C, H)다. 접면 변위 x [m]는 `:calculate`이면 dx/dt = v_R − v_C (상태),
`:input_signal`이면 입력 신호다. 환경 압력 p_env는 `:atmospheric` (p_atm) 또는 `:specified`다.
액체 체적 V = V_dead + S s x, s는 방향 (+1, −1)이다. R에서 C로 흐르는 힘은 f = S s (p_env − p_I) [N]다.
포트 A의 면적은 S다. 질량·에너지 식은 `MechanicalConverterTL`에 있다.
검사: S, V_dead > 0, 상태 변위이면 s x(0) ≥ 0, 지정 환경 압력 ≥ 0, 시작 압력과 온도 > 0, 망에서 p0 ≥ p_min.
"""
const TranslationalMechanicalConverterTL = MechanicalConverterTL{MechanicalTranslational}

"""
    RotationalMechanicalConverterTL(; volume_displacement_m3_rad=1.2e-4, dead_volume_m3=1e-5, area_m2=0.01,
        orientation=:positive, rotation_spec=:calculate, initial_angle_rad=0, environment_spec=:atmospheric,
        environment_pressure_Pa=101325, dynamic_compressibility=true, initial_pressure_Pa=101325,
        initial_temperature_K=293.15, nominal_pressure_Pa=101325, nominal_temperature_K=293.15)

포트 순서는 (A, A 에너지, R, C, H)다. 접면 각도 θ [rad]는 `:calculate`이면 dθ/dt = ω_R − ω_C (상태),
`:input_signal`이면 입력 신호다. 액체 체적 V = V_dead + D s θ, D [m³/rad]는 체적 변위다.
R에서 C로 흐르는 토크는 τ = D s (p_env − p_I) [N·m]다. 포트 A의 면적은 area_m2다.
검사는 병진 변환기와 같고 포트 면적 > 0을 더한다.
"""
const RotationalMechanicalConverterTL = MechanicalConverterTL{MechanicalRotational}

function mechanical_converter_tl(domain, displacement_factor, factor_name, dead_volume_m3, port_area_m2, orientation,
        displacement_input, initial_displacement, environment_spec, environment_pressure_Pa,
        dynamic_compressibility, initial_pressure_Pa, initial_temperature_K, nominal_pressure_Pa,
        nominal_temperature_K)
    displacement_factor = positive_liquid_parameter(displacement_factor, factor_name)
    dead_volume_m3 = positive_liquid_parameter(dead_volume_m3, :dead_volume_m3)
    port_area_m2 = positive_liquid_parameter(port_area_m2, :area_m2)
    orientation = liquid_choice(orientation, :orientation, (:positive, :negative))
    orientation_sign = orientation === :positive ? 1.0 : -1.0
    initial_displacement = liquid_parameter(initial_displacement, :initial_displacement)
    if !displacement_input && orientation_sign * initial_displacement < 0
        throw(ArgumentError("initial_displacement must have the sign of the mechanical orientation"))
    end
    environment_spec, environment_pressure_Pa = converter_environment_spec(environment_spec, environment_pressure_Pa)
    dynamic_compressibility = liquid_flag(dynamic_compressibility, :dynamic_compressibility)
    nominal_pressure_Pa = positive_liquid_parameter(nominal_pressure_Pa, :nominal_pressure_Pa)
    nominal_temperature_K = positive_liquid_parameter(nominal_temperature_K, :nominal_temperature_K)
    initial_pressure_Pa = positive_liquid_parameter(initial_pressure_Pa, :initial_pressure_Pa)
    initial_temperature_K = positive_liquid_parameter(initial_temperature_K, :initial_temperature_K)
    used_pressure_Pa = dynamic_compressibility ? initial_pressure_Pa : nominal_pressure_Pa
    component = MechanicalConverterTL{domain}(displacement_factor * orientation_sign, dead_volume_m3, port_area_m2,
        displacement_input, initial_displacement, environment_spec, environment_pressure_Pa, 0.0, used_pressure_Pa,
        initial_temperature_K, DEFAULT_THERMAL_LIQUID)
    if !dynamic_compressibility
        component = IncompressibleMechanicalConverterTL{domain}(component, nominal_pressure_Pa, nominal_temperature_K,
            0.0)
    end
    return with_domain_parameters(component, (DEFAULT_THERMAL_LIQUID, nothing, nothing, nothing, nothing))
end

function MechanicalConverterTL{MechanicalTranslational}(; interface_area_m2=0.01, dead_volume_m3=1e-5,
        orientation=:positive, displacement_spec=:calculate, initial_displacement_m=0, environment_spec=:atmospheric,
        environment_pressure_Pa=101325, dynamic_compressibility=true, initial_pressure_Pa=101325,
        initial_temperature_K=293.15, nominal_pressure_Pa=101325, nominal_temperature_K=293.15)
    displacement_spec = liquid_choice(displacement_spec, :displacement_spec, (:calculate, :input_signal))
    return mechanical_converter_tl(MechanicalTranslational, interface_area_m2, :interface_area_m2, dead_volume_m3,
        interface_area_m2, orientation, displacement_spec === :input_signal, initial_displacement_m, environment_spec,
        environment_pressure_Pa, dynamic_compressibility, initial_pressure_Pa, initial_temperature_K,
        nominal_pressure_Pa, nominal_temperature_K)
end

function MechanicalConverterTL{MechanicalRotational}(; volume_displacement_m3_rad=1.2e-4, dead_volume_m3=1e-5,
        area_m2=0.01, orientation=:positive, rotation_spec=:calculate, initial_angle_rad=0,
        environment_spec=:atmospheric, environment_pressure_Pa=101325, dynamic_compressibility=true,
        initial_pressure_Pa=101325, initial_temperature_K=293.15, nominal_pressure_Pa=101325,
        nominal_temperature_K=293.15)
    rotation_spec = liquid_choice(rotation_spec, :rotation_spec, (:calculate, :input_signal))
    return mechanical_converter_tl(MechanicalRotational, volume_displacement_m3_rad, :volume_displacement_m3_rad,
        dead_volume_m3, area_m2, orientation, rotation_spec === :input_signal, initial_angle_rad, environment_spec,
        environment_pressure_Pa, dynamic_compressibility, initial_pressure_Pa, initial_temperature_K,
        nominal_pressure_Pa, nominal_temperature_K)
end

function with_domain_parameters(component::MechanicalConverterTL{D}, port_parameters) where {D}
    fluid = port_parameters[1]
    # 시작 압력 검사와 환경 압력 (대기압이면 물성의 p_atm)은 등온 액체 변환기와 같다.
    used_environment_pressure_Pa = converter_environment_pressure(fluid, component.environment_spec,
        component.environment_pressure_Pa, true, component.initial_pressure_Pa)
    return MechanicalConverterTL{D}(component.gain, component.dead_volume_m3, component.port_area_m2,
        component.displacement_input, component.initial_displacement, component.environment_spec,
        component.environment_pressure_Pa, used_environment_pressure_Pa, component.initial_pressure_Pa,
        component.initial_temperature_K, fluid)
end

port_domains(::MechanicalConverterTL{D}) where {D} = (TL_PORT..., D, D, Thermal)
port_node_suffixes(::MechanicalConverterTL) = (TL_PORT_SUFFIXES..., "", "", "")
component_internals(::MechanicalConverterTL) = 4
component_inputs(component::MechanicalConverterTL) = component.displacement_input ? 1 : 0
component_states(component::MechanicalConverterTL) = component.displacement_input ? 2 : 3
has_state_dependent_coefficients(::MechanicalConverterTL) = true
is_linear(::MechanicalConverterTL) = false

function initial_states(component::MechanicalConverterTL)
    if component.displacement_input
        return [component.initial_pressure_Pa, component.initial_temperature_K]
    end
    return [component.initial_pressure_Pa, component.initial_temperature_K, component.initial_displacement]
end

initial_internals(component::MechanicalConverterTL) = [0.0, 0.0, component.initial_temperature_K, 0.0]

function limit_newton_step!(::MechanicalConverterTL, view, p, step)
    clip_port_temperature_steps!(step, view, 1)
    clip_newton_step!(step, view.internals[3], TL_NEWTON_TEMPERATURE_STEP_K)
    return nothing
end

@inline function evaluate!(residual, jacobian, component::MechanicalConverterTL, view, point, mode)
    fluid = component.fluid
    pressure_Pa = state(point, view, 1)
    temperature_K = state(point, view, 2)
    inner_energy_J_kg = tl_internal_energy(fluid, temperature_K, pressure_Pa).value
    columns = view.internals
    flow_column = columns[1]
    energy_column = columns[2]
    temperature_column = columns[3]
    heat_column = columns[4]
    mass_flow_kg_s = point.z[flow_column]
    energy_flow_W = point.z[energy_column]

    add_flow!(residual, view, 1, mass_flow_kg_s)
    add_flow!(residual, view, 2, energy_flow_W)
    add_jacobian!(jacobian, port_node(view, 1), flow_column, 1.0)
    add_jacobian!(jacobian, port_node(view, 2), energy_column, 1.0)

    # 포트 압력 = 액체 압력.
    residual[flow_column] += across(point, view, 1) - pressure_Pa
    add_jacobian!(jacobian, flow_column, port_node(view, 1), 1.0)

    convection = ConvectionColumns(flow_column, energy_column, temperature_column, 0)
    evaluate_port_convection!(residual, jacobian, fluid, port_conductance(fluid, component.port_area_m2), view,
        point, convection, 1.0, mass_flow_kg_s, energy_flow_W, point.z[temperature_column], inner_energy_J_kg,
        energy_column, temperature_column, 1, 2)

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

@inline function state_derivatives!(dx, component::MechanicalConverterTL, view, point, mode)
    fluid = component.fluid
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
    density_kg_m3 = tl_density(fluid, temperature_K, pressure_Pa).value
    inner_energy_J_kg = tl_internal_energy(fluid, temperature_K, pressure_Pa).value
    enthalpy_J_kg = inner_energy_J_kg + pressure_Pa / density_kg_m3
    # 체적 변화로 들고 나는 질량 ρ dV/dt와 엔탈피 ρ h dV/dt를 오른쪽으로 옮긴다.
    mass_inflow_kg_s = point.z[view.internals[1]] - density_kg_m3 * volume_rate_m3_s
    energy_inflow_W = point.z[view.internals[2]] + point.z[view.internals[4]] -
        density_kg_m3 * enthalpy_J_kg * volume_rate_m3_s
    pressure_rate, temperature_rate = chamber_rates(fluid, volume_m3, pressure_Pa, temperature_K, mass_inflow_kg_s,
        energy_inflow_W)
    dx[view.states[1]] = pressure_rate
    dx[view.states[2]] = temperature_rate
    return nothing
end
