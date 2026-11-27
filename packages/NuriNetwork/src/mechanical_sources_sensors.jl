# 기계 원천과 센서를 회로망의 입력과 출력에 연결한다.

"""
    ControlledForceSource()

힘 입력 u [N]을 받아 R에서 C로 흐르는 힘 q = −u [N]를 만든다.
양의 입력은 R 쪽 절점을 민다.
"""
struct ControlledForceSource <: Component end

port_domains(::ControlledForceSource) = (MechanicalTranslational, MechanicalTranslational)
component_inputs(::ControlledForceSource) = 1

@inline function evaluate!(residual, jacobian, ::ControlledForceSource, view, point, mode)
    return evaluate_through_source!(residual, view, -input(point, view, 1))
end

"""
    ControlledTorqueSource()

토크 입력 u [N·m]을 받아 R에서 C로 흐르는 토크 q = −u [N·m]를 만든다.
양의 입력은 R 쪽 절점에 양의 토크를 가한다.
"""
struct ControlledTorqueSource <: Component end

port_domains(::ControlledTorqueSource) = (MechanicalRotational, MechanicalRotational)
component_inputs(::ControlledTorqueSource) = 1

@inline function evaluate!(residual, jacobian, ::ControlledTorqueSource, view, point, mode)
    return evaluate_through_source!(residual, view, -input(point, view, 1))
end

"""
    ControlledVelocitySource()

속도 입력 u [m/s]로 두 포트의 상대 속도 v_R − v_C = u를 정한다.
두 포트 사이의 힘 q [N]는 회로망에서 구한다.
"""
struct ControlledVelocitySource <: Component end

port_domains(::ControlledVelocitySource) = (MechanicalTranslational, MechanicalTranslational)
component_internals(::ControlledVelocitySource) = 1
component_inputs(::ControlledVelocitySource) = 1

@inline function evaluate!(residual, jacobian, ::ControlledVelocitySource, view, point, mode)
    return evaluate_across_source!(residual, jacobian, view, point, input(point, view, 1))
end

"""
    ControlledAngularVelocitySource()

각속도 입력 u [rad/s]로 두 포트의 상대 각속도 ω_R − ω_C = u를 정한다.
두 포트 사이의 토크 q [N·m]는 회로망에서 구한다.
"""
struct ControlledAngularVelocitySource <: Component end

port_domains(::ControlledAngularVelocitySource) = (MechanicalRotational, MechanicalRotational)
component_internals(::ControlledAngularVelocitySource) = 1
component_inputs(::ControlledAngularVelocitySource) = 1

@inline function evaluate!(residual, jacobian, ::ControlledAngularVelocitySource, view, point, mode)
    return evaluate_across_source!(residual, jacobian, view, point, input(point, view, 1))
end

"""
    TranslationalMotionSensor(; initial_position_m=0)

힘 q = 0 [N]이며 상대 위치 p [m]를 dp/dt = v_R − v_C로 적분한다.
출력은 상대 속도 [m/s], 상대 위치 [m] 순서다.
"""
struct TranslationalMotionSensor <: Component
    initial_position_m::Float64

    function TranslationalMotionSensor(; initial_position_m=0)
        return new(finite_mechanical_parameter(initial_position_m, :initial_position_m))
    end
end

port_domains(::TranslationalMotionSensor) = (MechanicalTranslational, MechanicalTranslational)
component_states(::TranslationalMotionSensor) = 1
component_outputs(::TranslationalMotionSensor) = 2
initial_states(component::TranslationalMotionSensor) = [component.initial_position_m]
evaluate!(residual, jacobian, ::TranslationalMotionSensor, view, point, mode) = nothing

@inline function state_derivatives!(dx, ::TranslationalMotionSensor, view, point, mode)
    dx[view.states[1]] = across_difference(point, view)
    return nothing
end

@inline function component_outputs!(y, ::TranslationalMotionSensor, view, point, mode)
    y[view.outputs[1]] = across_difference(point, view)
    y[view.outputs[2]] = state(point, view, 1)
    return nothing
end

"""
    RotationalMotionSensor(; initial_angle_rad=0)

토크 q = 0 [N·m]이며 상대 각 θ [rad]를 dθ/dt = ω_R − ω_C로 적분한다.
출력은 상대 각속도 [rad/s], 감싸지 않은 상대 각 [rad] 순서다.
"""
struct RotationalMotionSensor <: Component
    initial_angle_rad::Float64

    function RotationalMotionSensor(; initial_angle_rad=0)
        return new(finite_mechanical_parameter(initial_angle_rad, :initial_angle_rad))
    end
end

port_domains(::RotationalMotionSensor) = (MechanicalRotational, MechanicalRotational)
component_states(::RotationalMotionSensor) = 1
component_outputs(::RotationalMotionSensor) = 2
initial_states(component::RotationalMotionSensor) = [component.initial_angle_rad]
evaluate!(residual, jacobian, ::RotationalMotionSensor, view, point, mode) = nothing

@inline function state_derivatives!(dx, ::RotationalMotionSensor, view, point, mode)
    dx[view.states[1]] = across_difference(point, view)
    return nothing
end

@inline function component_outputs!(y, ::RotationalMotionSensor, view, point, mode)
    y[view.outputs[1]] = across_difference(point, view)
    y[view.outputs[2]] = state(point, view, 1)
    return nothing
end

"""
    ForceSensor()

두 포트의 속도가 v_R = v_C [m/s]이고 R에서 C로 흐르는 힘 q [N]를 출력한다.
"""
struct ForceSensor <: Component end

port_domains(::ForceSensor) = (MechanicalTranslational, MechanicalTranslational)
component_internals(::ForceSensor) = 1
component_outputs(::ForceSensor) = 1

@inline function evaluate!(residual, jacobian, ::ForceSensor, view, point, mode)
    return evaluate_across_source!(residual, jacobian, view, point, 0.0)
end

@inline function component_outputs!(y, ::ForceSensor, view, point, mode)
    y[view.outputs[1]] = internal(point, view, 1)
    return nothing
end

"""
    TorqueSensor()

두 포트의 각속도가 ω_R = ω_C [rad/s]이고 R에서 C로 흐르는 토크 q [N·m]를 출력한다.
"""
struct TorqueSensor <: Component end

port_domains(::TorqueSensor) = (MechanicalRotational, MechanicalRotational)
component_internals(::TorqueSensor) = 1
component_outputs(::TorqueSensor) = 1

@inline function evaluate!(residual, jacobian, ::TorqueSensor, view, point, mode)
    return evaluate_across_source!(residual, jacobian, view, point, 0.0)
end

@inline function component_outputs!(y, ::TorqueSensor, view, point, mode)
    y[view.outputs[1]] = internal(point, view, 1)
    return nothing
end
