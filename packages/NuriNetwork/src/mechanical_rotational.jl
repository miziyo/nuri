# 회전 운동의 관성, 스프링, 감쇠기와 관성기 방정식을 조립한다.

"""
    Inertia(; inertia_kg_m2=0.01, initial_velocity_rad_s=0)

한 포트의 각속도 ω [rad/s]를 상태로 저장하며 토크는 q = J dω/dt [N·m]이다.
기준 절점의 각속도는 0이고 관성 모멘트 J [kg·m²]는 양수다.
"""
struct Inertia <: Component
    inertia_kg_m2::Float64
    initial_velocity_rad_s::Float64

    function Inertia(; inertia_kg_m2=0.01, initial_velocity_rad_s=0)
        inertia_kg_m2 = finite_mechanical_parameter(inertia_kg_m2, :inertia_kg_m2)
        if inertia_kg_m2 <= 0
            throw(ArgumentError("inertia_kg_m2 must be positive"))
        end
        initial_velocity_rad_s = finite_mechanical_parameter(initial_velocity_rad_s, :initial_velocity_rad_s)
        return new(inertia_kg_m2, initial_velocity_rad_s)
    end
end

port_domains(::Inertia) = (MechanicalRotational,)
component_states(::Inertia) = 1
momentum_states(::Inertia) = (1,)
component_internals(::Inertia) = 1
initial_states(component::Inertia) = [component.initial_velocity_rad_s]

@inline function evaluate!(residual, jacobian, ::Inertia, view, point, mode)
    return evaluate_across_store!(residual, jacobian, view, point, 0.0)
end

@inline function state_derivatives!(dx, component::Inertia, view, point, mode)
    torque_N_m = internal(point, view, 1)
    dx[view.states[1]] = torque_N_m / component.inertia_kg_m2
    return nothing
end

"""
    RotationalSpring(; stiffness_N_m_rad=10, initial_deformation_rad=0)

비틀림 각 φ [rad]를 상태로 저장하고 dφ/dt = ω_R − ω_C [rad/s], q = k φ [N·m]를 만족한다.
스프링 강성 k [N·m/rad]은 양수다.
"""
struct RotationalSpring <: Component
    stiffness_N_m_rad::Float64
    initial_deformation_rad::Float64

    function RotationalSpring(; stiffness_N_m_rad=10, initial_deformation_rad=0)
        stiffness_N_m_rad = finite_mechanical_parameter(stiffness_N_m_rad, :stiffness_N_m_rad)
        if stiffness_N_m_rad <= 0
            throw(ArgumentError("stiffness_N_m_rad must be positive"))
        end
        initial_deformation_rad = finite_mechanical_parameter(initial_deformation_rad, :initial_deformation_rad)
        return new(stiffness_N_m_rad, initial_deformation_rad)
    end
end

port_domains(::RotationalSpring) = (MechanicalRotational, MechanicalRotational)
component_states(::RotationalSpring) = 1
initial_states(component::RotationalSpring) = [component.initial_deformation_rad]

@inline function evaluate!(residual, jacobian, component::RotationalSpring, view, point, mode)
    torque_N_m = component.stiffness_N_m_rad * state(point, view, 1)
    return evaluate_dissipator!(residual, jacobian, view, point, 0.0, torque_N_m)
end

@inline function state_derivatives!(dx, ::RotationalSpring, view, point, mode)
    dx[view.states[1]] = across_difference(point, view)
    return nothing
end

"""
    RotationalDamper(; damping_N_m_s_rad=0.001)

상대 각속도 ω_R − ω_C [rad/s]에 비례하는 토크 q = D (ω_R − ω_C) [N·m]를 전달한다.
감쇠 계수 D [N·m·s/rad]는 0 이상이다.
"""
struct RotationalDamper <: Component
    damping_N_m_s_rad::Float64

    function RotationalDamper(; damping_N_m_s_rad=0.001)
        damping_N_m_s_rad = finite_mechanical_parameter(damping_N_m_s_rad, :damping_N_m_s_rad)
        if damping_N_m_s_rad < 0
            throw(ArgumentError("damping_N_m_s_rad must be nonnegative"))
        end
        return new(damping_N_m_s_rad)
    end
end

port_domains(::RotationalDamper) = (MechanicalRotational, MechanicalRotational)

@inline function evaluate!(residual, jacobian, component::RotationalDamper, view, point, mode)
    return evaluate_dissipator!(residual, jacobian, view, point, component.damping_N_m_s_rad)
end

"""
    RotationalInerter(; inertance_kg_m2=1, initial_velocity_rad_s=0)

두 포트의 상대 각속도 w = ω_R − ω_C [rad/s]를 상태로 저장하며 토크는 q = B dw/dt [N·m]이다.
관성 계수 B [kg·m²]는 양수다.
"""
struct RotationalInerter <: Component
    inertance_kg_m2::Float64
    initial_velocity_rad_s::Float64

    function RotationalInerter(; inertance_kg_m2=1, initial_velocity_rad_s=0)
        inertance_kg_m2 = finite_mechanical_parameter(inertance_kg_m2, :inertance_kg_m2)
        if inertance_kg_m2 <= 0
            throw(ArgumentError("inertance_kg_m2 must be positive"))
        end
        initial_velocity_rad_s = finite_mechanical_parameter(initial_velocity_rad_s, :initial_velocity_rad_s)
        return new(inertance_kg_m2, initial_velocity_rad_s)
    end
end

port_domains(::RotationalInerter) = (MechanicalRotational, MechanicalRotational)
component_states(::RotationalInerter) = 1
momentum_states(::RotationalInerter) = (1,)
component_internals(::RotationalInerter) = 1
initial_states(component::RotationalInerter) = [component.initial_velocity_rad_s]

@inline function evaluate!(residual, jacobian, ::RotationalInerter, view, point, mode)
    return evaluate_across_store!(residual, jacobian, view, point, 0.0)
end

@inline function state_derivatives!(dx, component::RotationalInerter, view, point, mode)
    torque_N_m = internal(point, view, 1)
    dx[view.states[1]] = torque_N_m / component.inertance_kg_m2
    return nothing
end
