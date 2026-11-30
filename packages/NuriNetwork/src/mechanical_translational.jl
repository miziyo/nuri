# 직선 운동의 질량, 스프링, 감쇠기와 관성기 방정식을 조립한다.

# 계산에 쓰는 Float64로 바꾼 뒤 유한한지 확인한다.
function finite_mechanical_parameter(value, name)
    parameter = Float64(value)
    if !isfinite(parameter)
        throw(ArgumentError("$name must be finite"))
    end
    return parameter
end

"""
    Mass(; mass_kg=1, initial_velocity_m_s=0)

한 포트의 속도 v [m/s]를 상태로 저장하며 힘은 q = m dv/dt [N]이다.
기준 절점의 속도는 0이고 질량 m [kg]은 양수다.
"""
struct Mass <: Component
    mass_kg::Float64
    initial_velocity_m_s::Float64

    function Mass(; mass_kg=1, initial_velocity_m_s=0)
        mass_kg = finite_mechanical_parameter(mass_kg, :mass_kg)
        if mass_kg <= 0
            throw(ArgumentError("mass_kg must be positive"))
        end
        initial_velocity_m_s = finite_mechanical_parameter(initial_velocity_m_s, :initial_velocity_m_s)
        return new(mass_kg, initial_velocity_m_s)
    end
end

port_domains(::Mass) = (MechanicalTranslational,)
component_states(::Mass) = 1
momentum_states(::Mass) = (1,)
component_internals(::Mass) = 1
initial_states(component::Mass) = [component.initial_velocity_m_s]

@inline function evaluate!(residual, jacobian, ::Mass, view, point, mode)
    return evaluate_across_store!(residual, jacobian, view, point, 0.0)
end

@inline function state_derivatives!(dx, component::Mass, view, point, mode)
    force_N = internal(point, view, 1)
    dx[view.states[1]] = force_N / component.mass_kg
    return nothing
end

"""
    TranslationalSpring(; stiffness_N_m=1000, initial_deformation_m=0)

변형 x [m]을 상태로 저장하고 dx/dt = v_R − v_C [m/s], q = k x [N]를 만족한다.
스프링 강성 k [N/m]는 양수다.
"""
struct TranslationalSpring <: Component
    stiffness_N_m::Float64
    initial_deformation_m::Float64

    function TranslationalSpring(; stiffness_N_m=1000, initial_deformation_m=0)
        stiffness_N_m = finite_mechanical_parameter(stiffness_N_m, :stiffness_N_m)
        if stiffness_N_m <= 0
            throw(ArgumentError("stiffness_N_m must be positive"))
        end
        initial_deformation_m = finite_mechanical_parameter(initial_deformation_m, :initial_deformation_m)
        return new(stiffness_N_m, initial_deformation_m)
    end
end

port_domains(::TranslationalSpring) = (MechanicalTranslational, MechanicalTranslational)
component_states(::TranslationalSpring) = 1
initial_states(component::TranslationalSpring) = [component.initial_deformation_m]

@inline function evaluate!(residual, jacobian, component::TranslationalSpring, view, point, mode)
    force_N = component.stiffness_N_m * state(point, view, 1)
    return evaluate_dissipator!(residual, jacobian, view, point, 0.0, force_N)
end

@inline function state_derivatives!(dx, ::TranslationalSpring, view, point, mode)
    dx[view.states[1]] = across_difference(point, view)
    return nothing
end

"""
    TranslationalDamper(; damping_N_s_m=100)

상대 속도 v_R − v_C [m/s]에 비례하는 힘 q = D (v_R − v_C) [N]를 전달한다.
감쇠 계수 D [N·s/m]는 0 이상이다.
"""
struct TranslationalDamper <: Component
    damping_N_s_m::Float64

    function TranslationalDamper(; damping_N_s_m=100)
        damping_N_s_m = finite_mechanical_parameter(damping_N_s_m, :damping_N_s_m)
        if damping_N_s_m < 0
            throw(ArgumentError("damping_N_s_m must be nonnegative"))
        end
        return new(damping_N_s_m)
    end
end

port_domains(::TranslationalDamper) = (MechanicalTranslational, MechanicalTranslational)

@inline function evaluate!(residual, jacobian, component::TranslationalDamper, view, point, mode)
    return evaluate_dissipator!(residual, jacobian, view, point, component.damping_N_s_m)
end

"""
    TranslationalInerter(; inertance_kg=1, initial_velocity_m_s=0)

두 포트의 상대 속도 w = v_R − v_C [m/s]를 상태로 저장하며 힘은 q = B dw/dt [N]이다.
관성 계수 B [kg]는 양수다.
"""
struct TranslationalInerter <: Component
    inertance_kg::Float64
    initial_velocity_m_s::Float64

    function TranslationalInerter(; inertance_kg=1, initial_velocity_m_s=0)
        inertance_kg = finite_mechanical_parameter(inertance_kg, :inertance_kg)
        if inertance_kg <= 0
            throw(ArgumentError("inertance_kg must be positive"))
        end
        initial_velocity_m_s = finite_mechanical_parameter(initial_velocity_m_s, :initial_velocity_m_s)
        return new(inertance_kg, initial_velocity_m_s)
    end
end

port_domains(::TranslationalInerter) = (MechanicalTranslational, MechanicalTranslational)
component_states(::TranslationalInerter) = 1
momentum_states(::TranslationalInerter) = (1,)
component_internals(::TranslationalInerter) = 1
initial_states(component::TranslationalInerter) = [component.initial_velocity_m_s]

@inline function evaluate!(residual, jacobian, ::TranslationalInerter, view, point, mode)
    return evaluate_across_store!(residual, jacobian, view, point, 0.0)
end

@inline function state_derivatives!(dx, component::TranslationalInerter, view, point, mode)
    force_N = internal(point, view, 1)
    dx[view.states[1]] = force_N / component.inertance_kg
    return nothing
end
