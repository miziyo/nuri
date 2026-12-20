# 502d 회전 작동기. 유체 챔버와 축 끝단의 접촉을 기존 보존 포트 부품으로 조립한다.
# 내부 센서는 변위 또는 회전각 출력 하나만 제공하며 축에 하중을 가하지 않는다.
struct ActuatorTravel{D} <: Component
    initial::Float64
end

port_domains(::ActuatorTravel{D}) where {D} = (D, D)
component_states(::ActuatorTravel) = 1
initial_states(sensor::ActuatorTravel) = [sensor.initial]
component_outputs(::ActuatorTravel) = 1
evaluate!(residual, jacobian, ::ActuatorTravel, view, point, mode) = nothing

@inline function state_derivatives!(dx, ::ActuatorTravel, view, point, mode)
    dx[view.states[1]] = across_difference(point, view)
    return nothing
end

@inline function component_outputs!(y, ::ActuatorTravel, view, point, mode)
    y[view.outputs[1]] = state(point, view, 1)
    return nothing
end

# 정방향에서 허용 변위는 [0, L], 역방향에서는 [−L, 0]이다. 반대쪽 챔버 원점은 다른 끝단이다.
function actuator_travel_bounds(orientation, stroke, initial)
    direction = liquid_choice(orientation, :orientation, (:positive, :negative))
    length = positive_liquid_parameter(stroke, :stroke)
    start = liquid_parameter(initial, :initial)
    endpoint = direction === :positive ? length : -length
    lower, upper = minmax(0.0, endpoint)
    if start < lower || start > upper
        throw(ArgumentError("initial displacement is outside the oriented stroke"))
    end
    return (; direction, lower, upper, start, endpoint)
end

struct RotaryActuatorIL{N} <: CompositeComponent
    chambers::NTuple{N,RotationalMechanicalConverterIL}
    stop::RotationalHardStop
    same_fluid::Bool
end

"""
    SingleActingRotaryActuatorIL(; volume_displacement_m3_rad=1e-4, stroke_rad=5, ...)

단동 회전 작동기의 포트는 (A, R, C), 출력은 θ [rad]다. 각속도 차 ω_R − ω_C를 적분한다.
챔버 체적 V_A = V_dead + ε D θ, 압력에 의한 축 구동 토크 τ = ε D(p_A − p_env)다.
기계적 한계에서는 회전 하드 스톱의 접촉 토크도 작용한다.
"""
const SingleActingRotaryActuatorIL = RotaryActuatorIL{1}

"""
    DoubleActingRotaryActuatorIL(; displacement_a_m3_rad=1e-4, displacement_b_m3_rad=1e-4, ...)

복동 회전 작동기의 포트는 (A, B, R, C), 출력은 θ [rad]다. ε는 회전 방향의 부호다.
V_A = V₀A + D_A ε θ, V_B = V₀B + D_B (θ_max − ε θ)다.
유체 구동 토크는 ε[D_A(p_A − p_env) − D_B(p_B − p_env)]이다.
"""
const DoubleActingRotaryActuatorIL = RotaryActuatorIL{2}

function rotary_actuator_stop(bounds; stop_model=:smooth, stiffness_N_m_rad=1e6, damping_N_m_s_rad=150,
        transition_rad=1e-3, restitution=0.7, velocity_tolerance_rad_s=0.1, torque_tolerance_N_m=0.001)
    return RotationalHardStop(; upper_bound_rad=bounds.upper, lower_bound_rad=bounds.lower, model=stop_model,
        upper_stiffness_N_m_rad=stiffness_N_m_rad, lower_stiffness_N_m_rad=stiffness_N_m_rad,
        upper_damping_N_m_s_rad=damping_N_m_s_rad, lower_damping_N_m_s_rad=damping_N_m_s_rad,
        transition_rad, initial_angle_rad=bounds.start, restitution, velocity_tolerance_rad_s, torque_tolerance_N_m)
end

function RotaryActuatorIL{1}(; volume_displacement_m3_rad=1e-4, dead_volume_m3=1e-5, orientation=:positive,
        stroke_rad=5, initial_angle_rad=0, dynamic_compressibility=true, initial_pressure_Pa=101325,
        nominal_pressure_Pa=101325, environment_spec=:atmospheric, environment_pressure_Pa=101325, stop...)
    bounds = actuator_travel_bounds(orientation, stroke_rad, initial_angle_rad)
    chamber = RotationalMechanicalConverterIL(; volume_displacement_m3_rad, dead_volume_m3, orientation,
        initial_angle_rad, dynamic_compressibility, initial_pressure_Pa, nominal_pressure_Pa, environment_spec,
        environment_pressure_Pa)
    return SingleActingRotaryActuatorIL((chamber,), rotary_actuator_stop(bounds; stop...), true)
end

function RotaryActuatorIL{2}(; displacement_a_m3_rad=1e-4, displacement_b_m3_rad=1e-4, dead_volume_a_m3=1e-5,
        dead_volume_b_m3=1e-5, orientation=:positive, stroke_rad=5, initial_angle_rad=0,
        dynamic_compressibility=true, initial_pressure_a_Pa=101325, initial_pressure_b_Pa=101325,
        nominal_pressure_a_Pa=101325, nominal_pressure_b_Pa=101325, environment_spec=:atmospheric,
        environment_pressure_Pa=101325, same_fluid=true, stop...)
    bounds = actuator_travel_bounds(orientation, stroke_rad, initial_angle_rad)
    other = bounds.direction === :positive ? :negative : :positive
    chamber_a = RotationalMechanicalConverterIL(; volume_displacement_m3_rad=displacement_a_m3_rad,
        dead_volume_m3=dead_volume_a_m3, orientation, initial_angle_rad, dynamic_compressibility,
        initial_pressure_Pa=initial_pressure_a_Pa, nominal_pressure_Pa=nominal_pressure_a_Pa,
        environment_spec, environment_pressure_Pa)
    chamber_b = RotationalMechanicalConverterIL(; volume_displacement_m3_rad=displacement_b_m3_rad,
        dead_volume_m3=dead_volume_b_m3, orientation=other, initial_angle_rad=bounds.start - bounds.endpoint,
        dynamic_compressibility, initial_pressure_Pa=initial_pressure_b_Pa, nominal_pressure_Pa=nominal_pressure_b_Pa,
        environment_spec, environment_pressure_Pa)
    return DoubleActingRotaryActuatorIL((chamber_a, chamber_b), rotary_actuator_stop(bounds; stop...),
        liquid_flag(same_fluid, :same_fluid))
end

composite_port_domains(::SingleActingRotaryActuatorIL) = (IsothermalLiquid, MechanicalRotational, MechanicalRotational)
composite_port_domains(::DoubleActingRotaryActuatorIL) =
    (IsothermalLiquid, IsothermalLiquid, MechanicalRotational, MechanicalRotational)

function composite_parts(component::RotaryActuatorIL{N}) where {N}
    rod = N + 1
    housing = N + 2
    parts = Tuple{String,Component,Tuple}[]
    push!(parts, ("chamber_a", component.chambers[1], (1, rod, housing)))
    if N == 2
        push!(parts, ("chamber_b", component.chambers[2], (2, rod, housing)))
        if component.same_fluid
            push!(parts, ("properties", InfiniteFlowResistanceIL(), (1, 2)))
        end
    end
    push!(parts, ("stop", component.stop, (rod, housing)))
    sensor = ActuatorTravel{MechanicalRotational}(component.stop.initial_position)
    push!(parts, ("angle", sensor, (rod, housing)))
    return parts
end

const ROTARY_ACTUATOR_KEYS = (mech_orientation=:orientation, stroke=:stroke_rad, theta0=:initial_angle_rad,
    dynamic_compressibility=:dynamic_compressibility, pressure_spec=:environment_spec,
    environment_pressure=:environment_pressure_Pa, hardstop_model=:stop_model, stiff_coeff=:stiffness_N_m_rad,
    damping_coeff=:damping_N_m_s_rad, transition=:transition_rad, coeff_rest=:restitution,
    w_tol=:velocity_tolerance_rad_s, trq_tol=:torque_tolerance_N_m)

register_network_component!("single_acting_rotary_actuator_il", SingleActingRotaryActuatorIL,
    merge(ROTARY_ACTUATOR_KEYS, (volume_displacement=:volume_displacement_m3_rad, dead_volume=:dead_volume_m3,
        p0=:initial_pressure_Pa, p_nominal=:nominal_pressure_Pa));
    symbol_keywords=(:orientation, :environment_spec, :stop_model))
register_network_component!("double_acting_rotary_actuator_il", DoubleActingRotaryActuatorIL,
    merge(ROTARY_ACTUATOR_KEYS, (single_fluid=:same_fluid, volume_displacement_A=:displacement_a_m3_rad,
        volume_displacement_B=:displacement_b_m3_rad, dead_volume_A=:dead_volume_a_m3,
        dead_volume_B=:dead_volume_b_m3, p0_A=:initial_pressure_a_Pa, p0_B=:initial_pressure_b_Pa,
        p_nominal_A=:nominal_pressure_a_Pa, p_nominal_B=:nominal_pressure_b_Pa));
    symbol_keywords=(:orientation, :environment_spec, :stop_model))
