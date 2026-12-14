# 각도 기반 회전 부품의 원천과 센서를 신호에 연결한다.

"""
    TorqueActuatorAB()

입력 S [N·m]로 B에서 F로 흐르는 토크 τ = S를 정한다.
상태나 시작 상대각 θ_rel = θ_F − θ_B [rad]의 연결을 두지 않는다.
"""
struct TorqueActuatorAB <: Component end

port_domains(::TorqueActuatorAB) = (MechanicalRotationalAB, MechanicalRotationalAB)
component_inputs(::TorqueActuatorAB) = 1

@inline function evaluate!(residual, jacobian, ::TorqueActuatorAB, view, point, mode)
    return evaluate_through_source!(residual, view, input(point, view, 1))
end

"""
    ExternalTorqueSourceAB()

포트 R의 절점이 외부에서 입력 토크 τ = S [N·m]를 받는다. 상태와 시작 변위 연결은 없다.
"""
struct ExternalTorqueSourceAB <: Component end

port_domains(::ExternalTorqueSourceAB) = (MechanicalRotationalAB,)
component_inputs(::ExternalTorqueSourceAB) = 1

@inline function evaluate!(residual, jacobian, ::ExternalTorqueSourceAB, view, point, mode)
    return add_flow!(residual, view, 1, -input(point, view, 1))
end

"""
    AngularVelocityActuatorAB()

입력 S [rad/s]로 ω_rel = ω_F − ω_B = S를 정하고, B에서 F로 흐르는 토크 τ [N·m]는 망에서 구한다.
상태나 시작 상대각 θ_rel = θ_F − θ_B [rad]의 연결을 두지 않는다.
"""
struct AngularVelocityActuatorAB <: Component end

port_domains(::AngularVelocityActuatorAB) = (MechanicalRotationalAB, MechanicalRotationalAB)
component_internals(::AngularVelocityActuatorAB) = 1
component_inputs(::AngularVelocityActuatorAB) = 1

@inline function evaluate!(residual, jacobian, ::AngularVelocityActuatorAB, view, point, mode)
    return evaluate_across_source!(residual, jacobian, view, point, -input(point, view, 1))
end

"""
    ExternalAngularVelocitySourceAB()

포트 R의 각속도를 ω_R = S [rad/s]로 정한다. 필요한 토크 τ [N·m]는 회로망에서 구한다.
상태와 시작 변위 연결은 없다.
"""
struct ExternalAngularVelocitySourceAB <: Component end

port_domains(::ExternalAngularVelocitySourceAB) = (MechanicalRotationalAB,)
component_internals(::ExternalAngularVelocitySourceAB) = 1
component_inputs(::ExternalAngularVelocitySourceAB) = 1

@inline function evaluate!(residual, jacobian, ::ExternalAngularVelocitySourceAB, view, point, mode)
    torque_N_m = internal(point, view, 1)
    node = port_node(view, 1)
    add_flow!(residual, view, 1, torque_N_m)
    add_jacobian!(jacobian, node, view.internals[1], 1.0)
    add_equation!(residual, view, 1, across(point, view, 1) - input(point, view, 1))
    add_jacobian!(jacobian, view.internals[1], node, 1.0)
    return nothing
end

"""
    RotationalMotionSensorAB(; reference=:difference, velocity=true, angle=true, wrap_angle=false, wrap_lower_rad=0)

B에서 F로 흐르는 토크는 τ = 0 [N·m]다. 상태 θ_rel = θ_F − θ_B [rad]는 s_F − s_B에서 시작해
dθ_rel/dt = ω_F − ω_B [rad/s]로 적분한다. :absolute이면 F 포트만 두고 B는 기준 절점으로 본다.
활성화한 출력은 상대 각속도, 상대각 순이다. wrap_angle이면 각도 출력만 mod(θ_rel − X, 2π) + X로
감싼다. X = wrap_lower_rad [rad]이며 이때도 상태를 바꾸는 사건은 없다.
"""
struct RotationalMotionSensorAB <: Component
    reference::Symbol
    velocity::Bool
    angle::Bool
    wrap_angle::Bool
    wrap_lower_rad::Float64

    function RotationalMotionSensorAB(; reference=:difference, velocity=true, angle=true,
            wrap_angle=false, wrap_lower_rad=0)
        if reference !== :difference && reference !== :absolute
            throw(ArgumentError("reference must be :difference or :absolute"))
        end
        if !isa(velocity, Bool) || !isa(angle, Bool) || !isa(wrap_angle, Bool)
            throw(ArgumentError("velocity, angle and wrap_angle must be booleans"))
        end
        wrap_lower_rad = ab_rotational_parameter(wrap_lower_rad, :wrap_lower_rad)
        return new(reference, velocity, angle, wrap_angle, wrap_lower_rad)
    end
end

function port_domains(component::RotationalMotionSensorAB)
    if component.reference === :absolute
        return (MechanicalRotationalAB,)
    end
    return (MechanicalRotationalAB, MechanicalRotationalAB)
end

component_states(::RotationalMotionSensorAB) = 1
component_outputs(component::RotationalMotionSensorAB) = Int(component.velocity) + Int(component.angle)
evaluate!(residual, jacobian, ::RotationalMotionSensorAB, view, point, mode) = nothing

function initial_states(component::RotationalMotionSensorAB, port_displacements)
    if component.reference === :absolute
        return [port_displacements[1]]
    end
    return [port_displacements[2] - port_displacements[1]]
end

@inline function ab_sensor_velocity(component::RotationalMotionSensorAB, view, point)
    if component.reference === :absolute
        return across(point, view, 1)
    end
    return ab_relative_velocity(point, view)
end

@inline function state_derivatives!(dx, component::RotationalMotionSensorAB, view, point, mode)
    dx[view.states[1]] = ab_sensor_velocity(component, view, point)
    return nothing
end

@inline function component_outputs!(y, component::RotationalMotionSensorAB, view, point, mode)
    if component.velocity
        y[first(view.outputs)] = ab_sensor_velocity(component, view, point)
    end
    if component.angle
        angle_rad = state(point, view, 1)
        if component.wrap_angle
            lower_rad = component.wrap_lower_rad
            angle_rad = mod(angle_rad - lower_rad, 2π) + lower_rad
        end
        y[last(view.outputs)] = angle_rad
    end
    return nothing
end

"""
    TorqueSensorAB()

ω_F − ω_B = 0 [rad/s]을 유지하며 B에서 F로 흐르는 토크 τ [N·m]를 출력한다.
상태는 없으며 시작 상대각 θ_rel = θ_F − θ_B = 0 [rad]인 연결을 만든다.
"""
struct TorqueSensorAB <: Component end

port_domains(::TorqueSensorAB) = (MechanicalRotationalAB, MechanicalRotationalAB)
component_internals(::TorqueSensorAB) = 1
component_outputs(::TorqueSensorAB) = 1
initial_displacement_links(::TorqueSensorAB) = ((1, 2, 0.0),)

@inline function evaluate!(residual, jacobian, ::TorqueSensorAB, view, point, mode)
    return evaluate_across_source!(residual, jacobian, view, point, 0.0)
end

@inline function component_outputs!(y, ::TorqueSensorAB, view, point, mode)
    y[first(view.outputs)] = internal(point, view, 1)
    return nothing
end
