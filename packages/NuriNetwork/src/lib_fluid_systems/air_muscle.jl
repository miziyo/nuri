# 작업 502i (lib_fluid_systems): Air Muscle Actuator (G). 엮은 망 (braid) 안의 고무관에 기체를 넣으면 지름이 커지고 길이가 줄며 당기는 힘을 낸다.
# 식은 PC가 Simscape 블록에 압력과 길이를 강제로 준 기록 30점으로 확인했다 (힘 차이 3e-13 N, 2026-12-23):
#   D = √(l*² − L²)/(nπ), V = π D² L/4, s = √(1 − L²/l*²), D0 = l*/(nπ),
#   F = (p − p_env) {l*²/(4πn²)(3L²/l*² − 1) + π [D0 t (2s − 1/s) − t²]} (당기는 쪽이 양).
# L < l*/√3이거나 p < p_env이면 F = 0이다. 길이 끝 (l*/√3, l* cos 20°) 밖에서는 정지 장치가 1e6 N/m로 민다.
# 기체 쪽 질량·에너지 식은 Foundation Translational Mechanical Converter (G)와 같다.

"""
    check_air_muscle_state(component, pressure_Pa, temperature_K, length_m)

식은 p > 0, T > 0, 0 < L < l*에서만 뜻이 있다. 받아들인 걸음은 정지 장치 (l*/√3, l* cos 20°) 덕분에 이 범위 안에 있다.
양함수 적분기의 시험 단계 (예: 딱딱한 정지 장치에 너무 큰 걸음으로 들어감)가 범위를 벗어나면 `ConvergenceError`를 던져
적분기가 걸음을 거부하고 줄이게 한다 (공통 풀이기는 이 오류만 걸음 거부로 받는다).
"""
function check_air_muscle_state(component, pressure_Pa, temperature_K, length_m)
    if pressure_Pa <= 0
        throw(NuriCore.ConvergenceError("air muscle pressure left the physical range"))
    end
    if temperature_K <= 0
        throw(NuriCore.ConvergenceError("air muscle temperature left the physical range"))
    end
    if length_m <= 0
        throw(NuriCore.ConvergenceError("air muscle length left the physical range"))
    end
    if length_m >= component.braid_length_m
        throw(NuriCore.ConvergenceError("air muscle length left the physical range"))
    end
    return nothing
end

"""
    air_muscle_geometry(braid_length_m, turn_count, length_m)

망 길이 l*, 감은 수 n, 근육 길이 L [m]에서 부피 V [m³]와 dV/dL [m²]을 반환한다.
V = π D² L/4 = (l*² − L²) L/(4πn²), dV/dL = (l*² − 3L²)/(4πn²).
"""
function air_muscle_geometry(braid_length_m, turn_count, length_m)
    factor = 4 * π * turn_count^2
    volume_m3 = (braid_length_m^2 - length_m^2) * length_m / factor
    volume_slope_m2 = (braid_length_m^2 - 3 * length_m^2) / factor
    return volume_m3, volume_slope_m2
end

"""
    air_muscle_force_factor(braid_length_m, turn_count, thickness_m, length_m)

힘 F = (p − p_env) g(L)의 g(L) [m²]다. L < l*/√3이면 0이다.

    g(L) = l*²/(4πn²)(3L²/l*² − 1) + π [D0 t (2s − 1/s) − t²],  s = √(1 − L²/l*²),  D0 = l*/(nπ)
"""
function air_muscle_force_factor(braid_length_m, turn_count, thickness_m, length_m)
    if length_m < braid_length_m / sqrt(3)
        return 0.0
    end
    ratio_squared = (length_m / braid_length_m)^2
    sine = sqrt(1 - ratio_squared)
    initial_diameter = braid_length_m / (turn_count * π)
    braid_term = braid_length_m^2 / (4 * π * turn_count^2) * (3 * ratio_squared - 1)
    wall_term = π * (initial_diameter * thickness_m * (2 * sine - 1 / sine) - thickness_m^2)
    return braid_term + wall_term
end

"""
    AirMuscleActuatorG(; braid_length_m=0.65, turn_count=4.7, thickness_m=7.5e-4, initial_length_m=0.575,
        area_A_m2=0.01, environment_spec=:atmospheric, environment_pressure_Pa=101325, stop_stiffness_N_m=1e6,
        stop_damping_N_s_m=1e4, initial_pressure_Pa=101325, initial_temperature_K=293.15)

Simscape Air Muscle Actuator (G)이다 (망 신축은 Inelastic만). 포트 순서 (A, A 에너지, R, C, H).
길이 L = L0 + ∫(v_R − v_C) dt (상태), 부피 V(L)은 `air_muscle_geometry`다.
R에서 C로 흐르는 힘은 F = max(p − p_env, 0) g(L) (당김)에 정지 장치 힘을 더한 것이다.
정지 장치: L < l*/√3이면 −(k δ + c v) (δ = l*/√3 − L), L > l* cos 20°이면 k δ + c v (δ = L − l* cos 20°), v = dL/dt.
기체 식은 `MechanicalConverterG`와 같다 (질량 ṗ V ρ/p − Ṫ V ρ/T + ρ dV/dt = ṁ_A, 에너지 같은 꼴, p_A = p, T_H = T).
검사: l*, n, t, S_A > 0, l*/√3 < L0 < l*, 시작 압력과 온도 > 0.
"""
struct AirMuscleActuatorG <: Component
    braid_length_m::Float64
    turn_count::Float64
    thickness_m::Float64
    initial_length_m::Float64
    port_area_m2::Float64
    environment_spec::Symbol
    environment_pressure_Pa::Float64
    used_environment_pressure_Pa::Float64
    stop_stiffness_N_m::Float64
    stop_damping_N_s_m::Float64
    initial_pressure_Pa::Float64
    initial_temperature_K::Float64
    gas::GasProperties{PerfectGas}
end

function AirMuscleActuatorG(; braid_length_m=0.65, turn_count=4.7, thickness_m=7.5e-4, initial_length_m=0.575,
        area_A_m2=0.01, environment_spec=:atmospheric, environment_pressure_Pa=101325, stop_stiffness_N_m=1e6,
        stop_damping_N_s_m=1e4, initial_pressure_Pa=101325, initial_temperature_K=293.15)
    braid_length_m = positive_liquid_parameter(braid_length_m, :braid_length_m)
    turn_count = positive_liquid_parameter(turn_count, :turn_count)
    thickness_m = positive_liquid_parameter(thickness_m, :thickness_m)
    initial_length_m = positive_liquid_parameter(initial_length_m, :initial_length_m)
    if initial_length_m <= braid_length_m / sqrt(3)
        throw(ArgumentError("initial_length_m must be greater than braid_length_m/sqrt(3)"))
    end
    if initial_length_m >= braid_length_m
        throw(ArgumentError("initial_length_m must be less than braid_length_m"))
    end
    area_A_m2 = positive_liquid_parameter(area_A_m2, :area_A_m2)
    environment_spec, environment_pressure_Pa = converter_environment_spec(environment_spec, environment_pressure_Pa)
    stop_stiffness_N_m = finite_mechanical_parameter(stop_stiffness_N_m, :stop_stiffness_N_m)
    stop_damping_N_s_m = finite_mechanical_parameter(stop_damping_N_s_m, :stop_damping_N_s_m)
    initial_pressure_Pa = positive_liquid_parameter(initial_pressure_Pa, :initial_pressure_Pa)
    initial_temperature_K = positive_liquid_parameter(initial_temperature_K, :initial_temperature_K)
    component = AirMuscleActuatorG(braid_length_m, turn_count, thickness_m, initial_length_m, area_A_m2,
        environment_spec, environment_pressure_Pa, 0.0, stop_stiffness_N_m, stop_damping_N_s_m, initial_pressure_Pa,
        initial_temperature_K, DEFAULT_GAS)
    return with_domain_parameters(component, (DEFAULT_GAS, nothing, nothing, nothing, nothing))
end

function with_domain_parameters(component::AirMuscleActuatorG, port_parameters)
    gas = port_parameters[1]
    used_environment_pressure_Pa = converter_environment_pressure(gas, component.environment_spec,
        component.environment_pressure_Pa, true, component.initial_pressure_Pa)
    return AirMuscleActuatorG(component.braid_length_m, component.turn_count, component.thickness_m,
        component.initial_length_m, component.port_area_m2, component.environment_spec,
        component.environment_pressure_Pa, used_environment_pressure_Pa, component.stop_stiffness_N_m,
        component.stop_damping_N_s_m, component.initial_pressure_Pa, component.initial_temperature_K, gas)
end

port_domains(::AirMuscleActuatorG) = (GAS_PORT..., MechanicalTranslational, MechanicalTranslational, Thermal)
port_node_suffixes(::AirMuscleActuatorG) = (GAS_PORT_SUFFIXES..., "", "", "")
component_internals(::AirMuscleActuatorG) = 4
component_states(::AirMuscleActuatorG) = 3
has_state_dependent_coefficients(::AirMuscleActuatorG) = true
is_linear(::AirMuscleActuatorG) = false
initial_states(component::AirMuscleActuatorG) =
    [component.initial_pressure_Pa, component.initial_temperature_K, component.initial_length_m]
initial_internals(component::AirMuscleActuatorG) = [0.0, 0.0, component.initial_temperature_K, 0.0]

function limit_newton_step!(::AirMuscleActuatorG, view, p, step)
    clip_port_temperature_steps!(step, view, 1)
    clip_newton_step!(step, view.internals[3], TL_NEWTON_TEMPERATURE_STEP_K)
    return nothing
end

"""
    air_muscle_stop_force(component, length_m, velocity_m_s)

정지 장치가 R에서 C로 흐르게 하는 힘 [N]과 v에 대한 기울기를 반환한다. 짧은 끝 l*/√3 아래에서는 밀어내고 (음),
긴 끝 l* cos 20° 위에서는 당긴다 (양).
"""
function air_muscle_stop_force(component::AirMuscleActuatorG, length_m, velocity_m_s)
    shortest = component.braid_length_m / sqrt(3)
    longest = component.braid_length_m * cosd(20)
    if length_m < shortest
        force = component.stop_stiffness_N_m * (length_m - shortest) + component.stop_damping_N_s_m * velocity_m_s
        return force, component.stop_damping_N_s_m
    elseif length_m > longest
        force = component.stop_stiffness_N_m * (length_m - longest) + component.stop_damping_N_s_m * velocity_m_s
        return force, component.stop_damping_N_s_m
    end
    return 0.0, 0.0
end

@inline function evaluate!(residual, jacobian, component::AirMuscleActuatorG, view, point, mode)
    gas = component.gas
    pressure_Pa = state(point, view, 1)
    temperature_K = state(point, view, 2)
    length_m = state(point, view, 3)
    check_air_muscle_state(component, pressure_Pa, temperature_K, length_m)
    density_kg_m3 = gas_density(gas, temperature_K, pressure_Pa)
    enthalpy_J_kg = gas_enthalpy(gas, temperature_K)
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

    # 포트 압력 = 기체 압력, 포트 대류는 체적 쪽 전엔탈피를 쓴다.
    pressure_equation = node_pressure - pressure_Pa
    area_m2 = component.port_area_m2
    inner_total_enthalpy = enthalpy_J_kg + (mass_flow / (area_m2 * density_kg_m3))^2 / 2
    energy_equation, outlet_equation = gas_port_convection(gas, area_m2, node_pressure, node_temperature, mass_flow,
        energy_flow, outlet_temperature, inner_total_enthalpy)
    stamp_dual_rows!(residual, jacobian, (flow_column, energy_column, outlet_column), columns,
        (pressure_equation, energy_equation, outlet_equation))

    # 당기는 힘 F와 정지 장치 힘이 R에서 C로 흐른다. p, L은 상태라서 Jacobian 항이 없고, 정지 장치 감쇠만 v에 달린다.
    gauge_Pa = max(pressure_Pa - component.used_environment_pressure_Pa, 0.0)
    pulling_N = gauge_Pa * air_muscle_force_factor(component.braid_length_m, component.turn_count,
        component.thickness_m, length_m)
    velocity_m_s = across(point, view, 3) - across(point, view, 4)
    stop_N, stop_slope = air_muscle_stop_force(component, length_m, velocity_m_s)
    force = pulling_N + stop_N
    add_flow!(residual, view, 3, force)
    add_flow!(residual, view, 4, -force)
    node_r = port_node(view, 3)
    node_c = port_node(view, 4)
    add_jacobian!(jacobian, node_r, node_r, stop_slope)
    add_jacobian!(jacobian, node_r, node_c, -stop_slope)
    add_jacobian!(jacobian, node_c, node_r, -stop_slope)
    add_jacobian!(jacobian, node_c, node_c, stop_slope)

    # 열 포트: T_H = T_I, H에서 들어오는 열유량 Q_H.
    add_flow!(residual, view, 5, point.z[heat_column])
    add_jacobian!(jacobian, port_node(view, 5), heat_column, 1.0)
    residual[heat_column] += across(point, view, 5) - temperature_K
    add_jacobian!(jacobian, heat_column, port_node(view, 5), 1.0)
    return nothing
end

@inline function state_derivatives!(dx, component::AirMuscleActuatorG, view, point, mode)
    gas = component.gas
    pressure_Pa = state(point, view, 1)
    temperature_K = state(point, view, 2)
    length_m = state(point, view, 3)
    check_air_muscle_state(component, pressure_Pa, temperature_K, length_m)
    velocity_m_s = across(point, view, 3) - across(point, view, 4)
    dx[view.states[3]] = velocity_m_s
    volume_m3, volume_slope_m2 = air_muscle_geometry(component.braid_length_m, component.turn_count, length_m)
    volume_rate_m3_s = volume_slope_m2 * velocity_m_s
    density_kg_m3 = gas_density(gas, temperature_K, pressure_Pa)
    enthalpy_J_kg = gas_enthalpy(gas, temperature_K)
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
