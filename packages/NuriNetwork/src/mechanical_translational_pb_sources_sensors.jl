# 위치 기반 병진 부품의 원천과 센서를 신호에 연결한다.

"""
    ForceActuatorPB()

B에서 F로 흐르는 힘을 입력 f = S [N]로 정한다.
상태와 시작 길이 L = x_F − x_B [m]의 연결을 두지 않는다.
"""
struct ForceActuatorPB <: Component end

port_domains(::ForceActuatorPB) = (MechanicalTranslationalPB, MechanicalTranslationalPB)
component_inputs(::ForceActuatorPB) = 1

@inline function evaluate!(residual, jacobian, ::ForceActuatorPB, view, point, mode)
    return evaluate_through_source!(residual, view, input(point, view, 1))
end

"""
    ExternalForceSourcePB()

포트 R의 절점이 외부에서 힘 f = S [N]를 받는다. 상태와 시작 변위 연결은 없다.
"""
struct ExternalForceSourcePB <: Component end

port_domains(::ExternalForceSourcePB) = (MechanicalTranslationalPB,)
component_inputs(::ExternalForceSourcePB) = 1

@inline function evaluate!(residual, jacobian, ::ExternalForceSourcePB, view, point, mode)
    return add_flow!(residual, view, 1, -input(point, view, 1))
end

"""
    TranslationalVelocityActuatorPB()

입력 S [m/s]로 v_F − v_B = S를 정하고 B에서 F로 흐르는 힘 f [N]는 망에서 구한다.
상태와 시작 길이 L = x_F − x_B [m]의 연결을 두지 않는다.
"""
struct TranslationalVelocityActuatorPB <: Component end

port_domains(::TranslationalVelocityActuatorPB) = (MechanicalTranslationalPB, MechanicalTranslationalPB)
component_internals(::TranslationalVelocityActuatorPB) = 1
component_inputs(::TranslationalVelocityActuatorPB) = 1

@inline function evaluate!(residual, jacobian, ::TranslationalVelocityActuatorPB, view, point, mode)
    relative_velocity_m_s = input(point, view, 1)
    return evaluate_across_source!(residual, jacobian, view, point, -relative_velocity_m_s)
end

"""
    ExternalTranslationalVelocitySourcePB()

포트 R의 속도를 v_R = S [m/s]로 정하고 필요한 힘 f [N]는 망에서 구한다.
상태와 시작 변위 연결은 없다.
"""
struct ExternalTranslationalVelocitySourcePB <: Component end

port_domains(::ExternalTranslationalVelocitySourcePB) = (MechanicalTranslationalPB,)
component_internals(::ExternalTranslationalVelocitySourcePB) = 1
component_inputs(::ExternalTranslationalVelocitySourcePB) = 1

@inline function evaluate!(residual, jacobian, ::ExternalTranslationalVelocitySourcePB, view, point, mode)
    force_N = internal(point, view, 1)
    node = port_node(view, 1)
    add_flow!(residual, view, 1, force_N)
    add_jacobian!(jacobian, node, view.internals[1], 1.0)
    add_equation!(residual, view, 1, across(point, view, 1) - input(point, view, 1))
    add_jacobian!(jacobian, view.internals[1], node, 1.0)
    return nothing
end

"""
    TranslationalMotionSensorPB(; reference=:difference, velocity=true, position=true)

B에서 F로 흐르는 힘은 f = 0 N이다. 상태 x_rel = x_F − x_B [m]는 s_F − s_B에서
시작해 dx_rel/dt = v_F − v_B [m/s]로 적분한다. :absolute이면 F만 연결하고 B의
속도와 시작 위치는 0으로 둔다. 활성화한 출력은 상대 속도, 상대 위치 순이다.
"""
struct TranslationalMotionSensorPB <: Component
    reference::Symbol
    velocity::Bool
    position::Bool

    function TranslationalMotionSensorPB(; reference=:difference, velocity=true, position=true)
        if reference !== :difference && reference !== :absolute
            throw(ArgumentError("reference must be :difference or :absolute"))
        end
        if !isa(velocity, Bool) || !isa(position, Bool)
            throw(ArgumentError("velocity and position must be booleans"))
        end
        return new(reference, velocity, position)
    end
end

function port_domains(component::TranslationalMotionSensorPB)
    if component.reference === :absolute
        return (MechanicalTranslationalPB,)
    end
    return (MechanicalTranslationalPB, MechanicalTranslationalPB)
end

component_states(::TranslationalMotionSensorPB) = 1
component_outputs(component::TranslationalMotionSensorPB) = Int(component.velocity) + Int(component.position)
evaluate!(residual, jacobian, ::TranslationalMotionSensorPB, view, point, mode) = nothing

function initial_states(component::TranslationalMotionSensorPB, port_displacements)
    if component.reference === :absolute
        return [port_displacements[1]]
    end
    return [port_displacements[2] - port_displacements[1]]
end

@inline function pb_sensor_velocity(component::TranslationalMotionSensorPB, view, point)
    if component.reference === :absolute
        return across(point, view, 1)
    end
    return pb_relative_velocity(point, view)
end

@inline function state_derivatives!(dx, component::TranslationalMotionSensorPB, view, point, mode)
    dx[view.states[1]] = pb_sensor_velocity(component, view, point)
    return nothing
end

@inline function component_outputs!(y, component::TranslationalMotionSensorPB, view, point, mode)
    if component.velocity
        y[first(view.outputs)] = pb_sensor_velocity(component, view, point)
    end
    if component.position
        y[last(view.outputs)] = state(point, view, 1)
    end
    return nothing
end

"""
    ForceSensorPB()

v_F − v_B = 0 [m/s]을 유지하며 B에서 F로 흐르는 힘 f [N]를 출력한다.
상태는 없으며 시작 변위 연결은 L = x_F − x_B = 0 m다.
"""
struct ForceSensorPB <: Component end

port_domains(::ForceSensorPB) = (MechanicalTranslationalPB, MechanicalTranslationalPB)
component_internals(::ForceSensorPB) = 1
component_outputs(::ForceSensorPB) = 1
initial_displacement_links(::ForceSensorPB) = ((1, 2, 0.0),)

@inline function evaluate!(residual, jacobian, ::ForceSensorPB, view, point, mode)
    return evaluate_across_source!(residual, jacobian, view, point, 0.0)
end

@inline function component_outputs!(y, ::ForceSensorPB, view, point, mode)
    y[first(view.outputs)] = internal(point, view, 1)
    return nothing
end
