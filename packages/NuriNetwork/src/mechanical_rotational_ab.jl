# 각도 기반 회전 부품의 토크는 B에서 F로 흐르고 상대량은 F − B다.

function ab_rotational_parameter(value, name)
    if !isa(value, Real)
        throw(ArgumentError("$name must be a real number"))
    end
    return finite_mechanical_parameter(value, name)
end

function ab_initial_angle(value)
    if value === nothing
        return nothing
    end
    return ab_rotational_parameter(value, :initial_relative_angle_rad)
end

function ab_angle_link(relative_angle_rad)
    if relative_angle_rad === nothing
        return ()
    end
    return ((1, 2, relative_angle_rad),)
end

@inline ab_relative_velocity(point, view) = across(point, view, 2) - across(point, view, 1)

"""
    InertiaAB(; inertia_kg_m2=0.01, initial_velocity_rad_s=0)

ω_B = ω_F [rad/s]인 강체에 작용하는 순토크는 J dω/dt [N·m]다. 연결 토크는 B에서 F로 흐른다.
J [kg·m²]는 양수이고, 상태 ω의 시작값은 initial_velocity_rad_s다. θ_rel = θ_F − θ_B의 시작값은 0이다.
"""
struct InertiaAB <: Component
    inertia_kg_m2::Float64
    initial_velocity_rad_s::Float64

    function InertiaAB(; inertia_kg_m2=0.01, initial_velocity_rad_s=0)
        inertia_kg_m2 = ab_rotational_parameter(inertia_kg_m2, :inertia_kg_m2)
        if inertia_kg_m2 <= 0
            throw(ArgumentError("inertia_kg_m2 must be positive"))
        end
        initial_velocity_rad_s = ab_rotational_parameter(initial_velocity_rad_s, :initial_velocity_rad_s)
        return new(inertia_kg_m2, initial_velocity_rad_s)
    end
end

port_domains(::InertiaAB) = (MechanicalRotationalAB, MechanicalRotationalAB)
component_states(::InertiaAB) = 1
momentum_states(::InertiaAB) = (1,)
component_internals(::InertiaAB) = 2
initial_states(component::InertiaAB) = [component.initial_velocity_rad_s]
initial_displacement_links(::InertiaAB) = ((1, 2, 0.0),)

@inline function evaluate_ab_inertia!(residual, jacobian, view, point)
    # B의 토크 보존식에서 관성으로 들어가는 토크를 센다.
    inertia_torque_N_m = internal(point, view, 1)
    base_node = port_node(view, 1)
    add_flow!(residual, view, 1, inertia_torque_N_m)
    add_jacobian!(jacobian, base_node, view.internals[1], 1.0)
    add_equation!(residual, view, 1, across(point, view, 1) - state(point, view, 1))
    add_jacobian!(jacobian, view.internals[1], base_node, 1.0)

    # 연결 토크는 B에서 나가 F로 들어가고 두 포트의 각속도는 같다.
    link_torque_N_m = internal(point, view, 2)
    evaluate_through_source!(residual, view, link_torque_N_m)
    stamp_internal_flow!(jacobian, view, 1, 2, 2, 1.0)
    add_equation!(residual, view, 2, across_difference(point, view))
    stamp_across_difference!(jacobian, view, 2, 1, 2)
    return nothing
end

@inline function evaluate!(residual, jacobian, ::InertiaAB, view, point, mode)
    return evaluate_ab_inertia!(residual, jacobian, view, point)
end

@inline function state_derivatives!(dx, component::InertiaAB, view, point, mode)
    inertia_torque_N_m = internal(point, view, 1)
    dx[view.states[1]] = inertia_torque_N_m / component.inertia_kg_m2
    return nothing
end

"""
    RotationalSpringAB(; stiffness_N_m_rad=10, unloaded_relative_angle_rad=0, initial_relative_angle_rad=nothing)

B에서 F로 흐르는 토크는 τ = −k (θ_rel − θ_u) [N·m]다. k [N·m/rad]는 양수다.
상태 θ_rel = θ_F − θ_B [rad]는 dθ_rel/dt = ω_F − ω_B [rad/s]로 적분하며,
시작 상태는 s_F − s_B다. initial_relative_angle_rad를 주면 그 시작 각도 차이를 연결로 지정한다.
"""
struct RotationalSpringAB <: Component
    stiffness_N_m_rad::Float64
    unloaded_relative_angle_rad::Float64
    initial_relative_angle_rad::Union{Nothing, Float64}

    function RotationalSpringAB(; stiffness_N_m_rad=10, unloaded_relative_angle_rad=0,
            initial_relative_angle_rad=nothing)
        stiffness_N_m_rad = ab_rotational_parameter(stiffness_N_m_rad, :stiffness_N_m_rad)
        if stiffness_N_m_rad <= 0
            throw(ArgumentError("stiffness_N_m_rad must be positive"))
        end
        unloaded_relative_angle_rad = ab_rotational_parameter(unloaded_relative_angle_rad, :unloaded_relative_angle_rad)
        initial_relative_angle_rad = ab_initial_angle(initial_relative_angle_rad)
        return new(stiffness_N_m_rad, unloaded_relative_angle_rad, initial_relative_angle_rad)
    end
end

port_domains(::RotationalSpringAB) = (MechanicalRotationalAB, MechanicalRotationalAB)
component_states(::RotationalSpringAB) = 1
initial_displacement_links(component::RotationalSpringAB) = ab_angle_link(component.initial_relative_angle_rad)
initial_states(::RotationalSpringAB, port_displacements) = [port_displacements[2] - port_displacements[1]]

@inline function evaluate!(residual, jacobian, component::RotationalSpringAB, view, point, mode)
    deflection_rad = state(point, view, 1) - component.unloaded_relative_angle_rad
    torque_N_m = -component.stiffness_N_m_rad * deflection_rad
    return evaluate_through_source!(residual, view, torque_N_m)
end

@inline function state_derivatives!(dx, ::RotationalSpringAB, view, point, mode)
    dx[view.states[1]] = ab_relative_velocity(point, view)
    return nothing
end

"""
    RotationalDamperAB(; damping_N_m_s_rad=0.1, initial_relative_angle_rad=nothing)

B에서 F로 흐르는 토크는 τ = −b (ω_F − ω_B) [N·m]다. b [N·m·s/rad]는 0 이상이다.
상태는 없으며 initial_relative_angle_rad를 주면 시작 상대각 θ_rel = θ_F − θ_B [rad]를 지정한다.
"""
struct RotationalDamperAB <: Component
    damping_N_m_s_rad::Float64
    initial_relative_angle_rad::Union{Nothing, Float64}

    function RotationalDamperAB(; damping_N_m_s_rad=0.1, initial_relative_angle_rad=nothing)
        damping_N_m_s_rad = ab_rotational_parameter(damping_N_m_s_rad, :damping_N_m_s_rad)
        if damping_N_m_s_rad < 0
            throw(ArgumentError("damping_N_m_s_rad must be nonnegative"))
        end
        initial_relative_angle_rad = ab_initial_angle(initial_relative_angle_rad)
        return new(damping_N_m_s_rad, initial_relative_angle_rad)
    end
end

port_domains(::RotationalDamperAB) = (MechanicalRotationalAB, MechanicalRotationalAB)
initial_displacement_links(component::RotationalDamperAB) = ab_angle_link(component.initial_relative_angle_rad)

@inline function evaluate!(residual, jacobian, component::RotationalDamperAB, view, point, mode)
    return evaluate_dissipator!(residual, jacobian, view, point, component.damping_N_m_s_rad)
end

"""
    RotationalInerterAB(; inertance_kg_m2=1, initial_relative_velocity_rad_s=0)

B에서 F로 흐르는 토크는 τ = −B dω_rel/dt [N·m]다. 관성 계수 B [kg·m²]는 양수다.
상태 ω_rel = ω_F − ω_B [rad/s]는 initial_relative_velocity_rad_s에서 시작한다.
θ_rel = θ_F − θ_B [rad]의 시작값을 정하는 연결은 만들지 않는다.
"""
struct RotationalInerterAB <: Component
    inertance_kg_m2::Float64
    initial_relative_velocity_rad_s::Float64

    function RotationalInerterAB(; inertance_kg_m2=1, initial_relative_velocity_rad_s=0)
        inertance_kg_m2 = ab_rotational_parameter(inertance_kg_m2, :inertance_kg_m2)
        if inertance_kg_m2 <= 0
            throw(ArgumentError("inertance_kg_m2 must be positive"))
        end
        initial_relative_velocity_rad_s =
            ab_rotational_parameter(initial_relative_velocity_rad_s, :initial_relative_velocity_rad_s)
        return new(inertance_kg_m2, initial_relative_velocity_rad_s)
    end
end

port_domains(::RotationalInerterAB) = (MechanicalRotationalAB, MechanicalRotationalAB)
component_states(::RotationalInerterAB) = 1
momentum_states(::RotationalInerterAB) = (1,)
component_internals(::RotationalInerterAB) = 1
initial_states(component::RotationalInerterAB) = [component.initial_relative_velocity_rad_s]

@inline function evaluate!(residual, jacobian, ::RotationalInerterAB, view, point, mode)
    relative_velocity_rad_s = state(point, view, 1)
    return evaluate_across_source!(residual, jacobian, view, point, -relative_velocity_rad_s)
end

@inline function state_derivatives!(dx, component::RotationalInerterAB, view, point, mode)
    torque_N_m = internal(point, view, 1)
    dx[view.states[1]] = -torque_N_m / component.inertance_kg_m2
    return nothing
end

"""
    RotationalSpacerAB(; relative_angle_rad=0)

ω_F − ω_B = 0 [rad/s]이며 B에서 F로 흐르는 토크 τ [N·m]는 회로망에서 구한다.
상태는 없으며 시작 변위 연결로 θ_rel = θ_F − θ_B = relative_angle_rad [rad]를 지정한다.
"""
struct RotationalSpacerAB <: Component
    relative_angle_rad::Float64

    function RotationalSpacerAB(; relative_angle_rad=0)
        return new(ab_rotational_parameter(relative_angle_rad, :relative_angle_rad))
    end
end

port_domains(::RotationalSpacerAB) = (MechanicalRotationalAB, MechanicalRotationalAB)
component_internals(::RotationalSpacerAB) = 1
initial_displacement_links(component::RotationalSpacerAB) = ((1, 2, component.relative_angle_rad),)

@inline function evaluate!(residual, jacobian, ::RotationalSpacerAB, view, point, mode)
    return evaluate_across_source!(residual, jacobian, view, point, 0.0)
end

"""
    InitialRelativeAngleAB(; relative_angle_rad=0)

시작 변위 연결로 θ_rel = θ_F − θ_B = relative_angle_rad [rad]를 지정한다.
상태는 없으며 B에서 F로 흐르는 토크는 τ = 0 [N·m]이다.
"""
struct InitialRelativeAngleAB <: Component
    relative_angle_rad::Float64

    function InitialRelativeAngleAB(; relative_angle_rad=0)
        return new(ab_rotational_parameter(relative_angle_rad, :relative_angle_rad))
    end
end

port_domains(::InitialRelativeAngleAB) = (MechanicalRotationalAB, MechanicalRotationalAB)
initial_displacement_links(component::InitialRelativeAngleAB) = ((1, 2, component.relative_angle_rad),)
evaluate!(residual, jacobian, ::InitialRelativeAngleAB, view, point, mode) = nothing
