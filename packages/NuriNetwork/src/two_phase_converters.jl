# 2상 유체와 기계 운동 사이의 변환기: 유체 체적이 기계 변위에 따라 바뀌고, 열 포트로 열을 주고받는다.
#
# 두 변환기는 같은 식을 쓴다. 기계 포트 (R, C) 사이의 변위 d는 dd/dt = e_R − e_C다.
# 유체 체적 V = V_dead + G d, 체적 변화율 dV/dt = G (e_R − e_C), R에서 C로 흐르는 힘 (토크)은 G (p_env − p_I)다.
# 이득 G는 병진 S s [m²], 회전 D s [m³/rad]다 (s = ±1은 방향).

"""
    MechanicalConverter2P

`TranslationalMechanicalConverter2P` (D = MechanicalTranslational)와 `RotationalMechanicalConverter2P`
(D = MechanicalRotational)의 공통 타입이다. 포트 순서는 (A, A 에너지, R, C, 열 포트 H)다.
상태는 압력 p_I, 내부 에너지 u_I, 연속 밀도 ρ_c이고, 변위가 계산이면 변위 d가 뒤에 온다.
질량은 m = ρ_c V_ref, V_ref = V_dead + G d₀ (d₀는 시작 변위)다. v_I = v(ũ_I, p_I), τ는 상변화 시간 상수일 때
- 질량: dρ_c/dt = ṁ_A/V_ref,
- 압력: ((∂ρ/∂p) dp_I/dt + (∂ρ/∂u) du_I/dt) V + (dV/dt)/v_I = ṁ_A + (m − V/v_I)/τ,
- 에너지: m du_I/dt + ṁ_A u_I = Φ_A + Q_H − p_I dV/dt,
- p_A = p_I, T_H = T(ũ_I, p_I).
포트 A의 대류는 ht_I = u_I + p_I V/m + (ṁ_A V/(m S_A))²/2와 면적 S_A를 쓴다.
시작 ρ_c = 1/v(ũ(u₀), p₀)다. 변위 입력이면 Simscape는 시작 질량을 V(0)/v₀ (V(0)은 t = 0의 입력으로 정한 체적)로
둔다. Nuri는 V(0) = V_dead + G d₀를 쓰므로 d₀를 t = 0의 입력값과 같게 준다.
내부 미지수: [ṁ_A, Φ_A, Q_H].
"""
struct MechanicalConverter2P{D} <: Component
    gain::Float64
    dead_volume_m3::Float64
    port_area_m2::Float64
    displacement_input::Bool
    initial_displacement::Float64
    environment_spec::Symbol
    environment_pressure_Pa::Float64
    used_environment_pressure_Pa::Float64
    energy_spec::Symbol
    initial_pressure_Pa::Float64
    initial_energy_value::Float64
    time_constant_s::Float64
    fluid::TwoPhaseFluid
end

"""
    TranslationalMechanicalConverter2P(; interface_area_m2=0.01, dead_volume_m3=1e-5, area_A_m2=0.01,
        orientation=:positive, displacement_spec=:calculate, initial_displacement_m=0, environment_spec=:atmospheric,
        environment_pressure_Pa=101325, energy_spec=:temperature, initial_pressure_Pa=101325,
        initial_temperature_K=293.15, initial_quality=0.5, initial_void_fraction=0.5, initial_enthalpy_J_kg=1.5e6,
        initial_internal_energy_J_kg=1.5e6, time_constant_s=0.1)

포트 순서는 (A, A 에너지, R, C, H)다. 접면 변위 x [m]는 `:calculate`이면 dx/dt = v_R − v_C (상태),
`:input_signal`이면 입력 신호다 (initial_displacement_m은 t = 0의 입력값). 환경 압력 p_env는 `:atmospheric`
(유체 물성의 p_atm) 또는 `:specified`다. 유체 체적 V = V_dead + S s x, s는 방향 (+1, −1)이다.
R에서 C로 흐르는 힘은 f = S s (p_env − p_I) [N]다. 질량·에너지 식은 `MechanicalConverter2P`에 있다.
검사: S, V_dead, S_A, τ, 시작 압력 > 0, 상태 변위이면 s x(0) ≥ 0, V_dead + S s x(0) > 0, 지정 환경 압력 ≥ 0,
건도와 기공률은 [0, 1], 망에서 p₀ ≥ p_min.
"""
const TranslationalMechanicalConverter2P = MechanicalConverter2P{MechanicalTranslational}

"""
    RotationalMechanicalConverter2P(; volume_displacement_m3_rad=0.01, dead_volume_m3=1e-5, area_A_m2=0.01,
        orientation=:positive, rotation_spec=:calculate, initial_angle_rad=0, environment_spec=:atmospheric,
        environment_pressure_Pa=101325, energy_spec=:temperature, initial_pressure_Pa=101325,
        initial_temperature_K=293.15, initial_quality=0.5, initial_void_fraction=0.5, initial_enthalpy_J_kg=1.5e6,
        initial_internal_energy_J_kg=1.5e6, time_constant_s=0.1)

포트 순서는 (A, A 에너지, R, C, H)다. 접면 각도 θ [rad]는 `:calculate`이면 dθ/dt = ω_R − ω_C (상태),
`:input_signal`이면 입력 신호다 (initial_angle_rad는 t = 0의 입력값). 유체 체적 V = V_dead + D s θ,
D [m³/rad]는 체적 변위다. R에서 C로 흐르는 토크는 τ = D s (p_env − p_I) [N·m]다. 검사는 병진 변환기와 같다.
"""
const RotationalMechanicalConverter2P = MechanicalConverter2P{MechanicalRotational}

function mechanical_converter_2p(domain, displacement_factor, factor_name, dead_volume_m3, port_area_m2, orientation,
        displacement_input, initial_displacement, environment_spec, environment_pressure_Pa, energy_spec,
        initial_pressure_Pa, initial_temperature_K, initial_quality, initial_void_fraction, initial_enthalpy_J_kg,
        initial_internal_energy_J_kg, time_constant_s)
    displacement_factor = positive_liquid_parameter(displacement_factor, factor_name)
    dead_volume_m3 = positive_liquid_parameter(dead_volume_m3, :dead_volume_m3)
    port_area_m2 = positive_liquid_parameter(port_area_m2, :area_A_m2)
    orientation = liquid_choice(orientation, :orientation, (:positive, :negative))
    orientation_sign = orientation === :positive ? 1.0 : -1.0
    initial_displacement = liquid_parameter(initial_displacement, :initial_displacement)
    if !displacement_input && orientation_sign * initial_displacement < 0
        throw(ArgumentError("initial_displacement must have the sign of the mechanical orientation"))
    end
    gain = displacement_factor * orientation_sign
    if dead_volume_m3 + gain * initial_displacement <= 0
        throw(ArgumentError("the initial fluid volume must be positive"))
    end
    environment_spec, environment_pressure_Pa = converter_environment_spec(environment_spec, environment_pressure_Pa)
    energy_spec, energy_value = two_phase_initial_energy_parameter(energy_spec, initial_temperature_K,
        initial_quality, initial_void_fraction, initial_enthalpy_J_kg, initial_internal_energy_J_kg)
    initial_pressure_Pa = positive_liquid_parameter(initial_pressure_Pa, :initial_pressure_Pa)
    time_constant_s = positive_liquid_parameter(time_constant_s, :time_constant_s)
    component = MechanicalConverter2P{domain}(gain, dead_volume_m3, port_area_m2, displacement_input,
        initial_displacement, environment_spec, environment_pressure_Pa, 0.0, energy_spec, initial_pressure_Pa,
        energy_value, time_constant_s, DEFAULT_TWO_PHASE_FLUID)
    return with_domain_parameters(component, (DEFAULT_TWO_PHASE_FLUID, nothing, nothing, nothing, nothing))
end

function MechanicalConverter2P{MechanicalTranslational}(; interface_area_m2=0.01, dead_volume_m3=1e-5,
        area_A_m2=0.01, orientation=:positive, displacement_spec=:calculate, initial_displacement_m=0,
        environment_spec=:atmospheric, environment_pressure_Pa=101325, energy_spec=:temperature,
        initial_pressure_Pa=101325, initial_temperature_K=293.15, initial_quality=0.5, initial_void_fraction=0.5,
        initial_enthalpy_J_kg=1.5e6, initial_internal_energy_J_kg=1.5e6, time_constant_s=0.1)
    displacement_spec = liquid_choice(displacement_spec, :displacement_spec, (:calculate, :input_signal))
    return mechanical_converter_2p(MechanicalTranslational, interface_area_m2, :interface_area_m2, dead_volume_m3,
        area_A_m2, orientation, displacement_spec === :input_signal, initial_displacement_m, environment_spec,
        environment_pressure_Pa, energy_spec, initial_pressure_Pa, initial_temperature_K, initial_quality,
        initial_void_fraction, initial_enthalpy_J_kg, initial_internal_energy_J_kg, time_constant_s)
end

function MechanicalConverter2P{MechanicalRotational}(; volume_displacement_m3_rad=0.01, dead_volume_m3=1e-5,
        area_A_m2=0.01, orientation=:positive, rotation_spec=:calculate, initial_angle_rad=0,
        environment_spec=:atmospheric, environment_pressure_Pa=101325, energy_spec=:temperature,
        initial_pressure_Pa=101325, initial_temperature_K=293.15, initial_quality=0.5, initial_void_fraction=0.5,
        initial_enthalpy_J_kg=1.5e6, initial_internal_energy_J_kg=1.5e6, time_constant_s=0.1)
    rotation_spec = liquid_choice(rotation_spec, :rotation_spec, (:calculate, :input_signal))
    return mechanical_converter_2p(MechanicalRotational, volume_displacement_m3_rad, :volume_displacement_m3_rad,
        dead_volume_m3, area_A_m2, orientation, rotation_spec === :input_signal, initial_angle_rad, environment_spec,
        environment_pressure_Pa, energy_spec, initial_pressure_Pa, initial_temperature_K, initial_quality,
        initial_void_fraction, initial_enthalpy_J_kg, initial_internal_energy_J_kg, time_constant_s)
end

function with_domain_parameters(component::MechanicalConverter2P{D}, port_parameters) where {D}
    fluid = port_parameters[1]
    # 시작 압력 검사와 환경 압력 (대기압이면 유체 물성의 p_atm)은 액체 변환기와 같은 규칙이다.
    used_environment_pressure_Pa = converter_environment_pressure(fluid, component.environment_spec,
        component.environment_pressure_Pa, true, component.initial_pressure_Pa)
    return MechanicalConverter2P{D}(component.gain, component.dead_volume_m3, component.port_area_m2,
        component.displacement_input, component.initial_displacement, component.environment_spec,
        component.environment_pressure_Pa, used_environment_pressure_Pa, component.energy_spec,
        component.initial_pressure_Pa, component.initial_energy_value, component.time_constant_s, fluid)
end

port_domains(::MechanicalConverter2P{D}) where {D} = (TWO_PHASE_PORT..., D, D, Thermal)
port_node_suffixes(::MechanicalConverter2P) = (TWO_PHASE_PORT_SUFFIXES..., "", "", "")
component_internals(::MechanicalConverter2P) = 3
component_inputs(component::MechanicalConverter2P) = component.displacement_input ? 1 : 0
component_states(component::MechanicalConverter2P) = component.displacement_input ? 3 : 4
has_state_dependent_coefficients(::MechanicalConverter2P) = true
is_linear(::MechanicalConverter2P) = false

function initial_states(component::MechanicalConverter2P)
    states = two_phase_initial_volume_states(component.fluid, component.initial_pressure_Pa, component.energy_spec,
        component.initial_energy_value)
    if !component.displacement_input
        push!(states, component.initial_displacement)
    end
    return states
end

initial_internals(::MechanicalConverter2P) = [0.0, 0.0, 0.0]

limit_newton_step!(::MechanicalConverter2P, view, p, step) = clip_two_phase_energy_steps!(step, view, 1)

# 질량 기준 체적 V_ref = V_dead + G d₀ [m³] (m = ρ_c V_ref).
converter_2p_reference_volume(component::MechanicalConverter2P) =
    component.dead_volume_m3 + component.gain * component.initial_displacement

# 지금 변위 d (상태 또는 입력)로 정한 유체 체적 V = V_dead + G d [m³].
function converter_2p_volume(component::MechanicalConverter2P, view, point)
    if component.displacement_input
        displacement = input(point, view, 1)
    else
        displacement = state(point, view, 4)
    end
    return component.dead_volume_m3 + component.gain * displacement
end

@inline function evaluate!(residual, jacobian, component::MechanicalConverter2P, view, point, mode)
    fluid = component.fluid
    pressure_Pa = state(point, view, 1)
    energy_J_kg = state(point, view, 2)
    mass_kg = state(point, view, 3) * converter_2p_reference_volume(component)
    volume_per_mass = converter_2p_volume(component, view, point) / mass_kg
    internals = view.internals
    flow_column = internals[1]
    energy_column = internals[2]
    heat_column = internals[3]

    columns = (port_node(view, 1), port_node(view, 2), flow_column, energy_column)
    values = (across(point, view, 1), across(point, view, 2), point.z[flow_column], point.z[energy_column])
    node_pressure, node_energy, mass_flow, energy_flow = seed_duals(values)

    add_flow!(residual, view, 1, mass_flow.value)
    add_flow!(residual, view, 2, energy_flow.value)
    add_jacobian!(jacobian, port_node(view, 1), flow_column, 1.0)
    add_jacobian!(jacobian, port_node(view, 2), energy_column, 1.0)

    # 포트 압력 = 유체 압력.
    pressure_equation = node_pressure - pressure_Pa
    # 포트 대류: ht_I = u_I + p_I V/m + (ṁ V/(m S_A))²/2.
    area_m2 = component.port_area_m2
    inner_total_enthalpy = energy_J_kg + pressure_Pa * volume_per_mass + (mass_flow * volume_per_mass / area_m2)^2 / 2
    energy_equation = two_phase_port_convection(fluid, area_m2, node_pressure, node_energy, mass_flow, energy_flow,
        inner_total_enthalpy)
    stamp_dual_rows!(residual, jacobian, (flow_column, energy_column), columns, (pressure_equation, energy_equation))

    # R에서 C로 흐르는 힘 (토크) G (p_env − p_I). p_I는 상태라서 Jacobian 항이 없다.
    force = component.gain * (component.used_environment_pressure_Pa - pressure_Pa)
    add_flow!(residual, view, 3, force)
    add_flow!(residual, view, 4, -force)

    # 열 포트: T_H = T_I, H에서 들어오는 열유량 Q_H.
    unorm, _, _ = two_phase_normalized_energy(fluid, energy_J_kg, pressure_Pa)
    temperature_K = two_phase_temperature(fluid, unorm, pressure_Pa)
    add_flow!(residual, view, 5, point.z[heat_column])
    add_jacobian!(jacobian, port_node(view, 5), heat_column, 1.0)
    residual[heat_column] += across(point, view, 5) - temperature_K
    add_jacobian!(jacobian, heat_column, port_node(view, 5), 1.0)
    return nothing
end

"""
    two_phase_variable_volume_rates(fluid, volume_m3, volume_rate_m3_s, mass_kg, time_constant_s, p, u,
        mass_inflow_kg_s, energy_inflow_W) -> (dp/dt [Pa/s], du/dt [J/(kg·s)])

체적이 바뀌는 2상 유체 체적의 압력·에너지 변화율이다 (`MechanicalConverter2P` 설명의 식).
du/dt = (ΣΦ − p dV/dt − Σṁ u)/m, dp/dt = ((Σṁ + (m − V/v)/τ − (dV/dt)/v)/V − (∂ρ/∂u) du/dt)/(∂ρ/∂p).
"""
function two_phase_variable_volume_rates(fluid::TwoPhaseFluid, volume_m3, volume_rate_m3_s, mass_kg,
        time_constant_s, p, u, mass_inflow_kg_s, energy_inflow_W)
    energy_rate = (energy_inflow_W - p * volume_rate_m3_s - mass_inflow_kg_s * u) / mass_kg
    unorm, _, _ = two_phase_normalized_energy(fluid, u, p)
    specific_volume = two_phase_specific_volume(fluid, unorm, p)
    correction_kg_s = (mass_kg - volume_m3 / specific_volume) / time_constant_s
    pressure_slope, energy_slope = two_phase_density_slopes(fluid, unorm, p)
    density_inflow = (mass_inflow_kg_s + correction_kg_s - volume_rate_m3_s / specific_volume) / volume_m3
    pressure_rate = (density_inflow - energy_slope * energy_rate) / pressure_slope
    return pressure_rate, energy_rate
end

@inline function state_derivatives!(dx, component::MechanicalConverter2P, view, point, mode)
    velocity = across(point, view, 3) - across(point, view, 4)
    if !component.displacement_input
        dx[view.states[4]] = velocity
    end
    reference_volume_m3 = converter_2p_reference_volume(component)
    mass_kg = state(point, view, 3) * reference_volume_m3
    mass_inflow_kg_s = point.z[view.internals[1]]
    energy_inflow_W = point.z[view.internals[2]] + point.z[view.internals[3]]
    pressure_rate, energy_rate = two_phase_variable_volume_rates(component.fluid,
        converter_2p_volume(component, view, point), component.gain * velocity, mass_kg, component.time_constant_s,
        state(point, view, 1), state(point, view, 2), mass_inflow_kg_s, energy_inflow_W)
    dx[view.states[1]] = pressure_rate
    dx[view.states[2]] = energy_rate
    dx[view.states[3]] = mass_inflow_kg_s / reference_volume_m3
    return nothing
end
