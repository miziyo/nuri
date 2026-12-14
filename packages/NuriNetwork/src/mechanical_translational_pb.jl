# 위치 기반 병진 부품에서 힘은 B에서 F로 흐르고 길이는 F − B다.

function pb_parameter(value, name)
    if !isa(value, Real)
        throw(ArgumentError("$name must be a real number"))
    end
    return finite_mechanical_parameter(value, name)
end

function pb_initial_length(value)
    if value === nothing
        return nothing
    end
    return pb_parameter(value, :initial_length_m)
end

function pb_length_link(length_m)
    if length_m === nothing
        return ()
    end
    return ((1, 2, length_m),)
end

@inline pb_relative_velocity(point, view) = across(point, view, 2) - across(point, view, 1)

"""
    MassPB(; mass_kg=1, initial_velocity_m_s=0)

포트 R에서 질량으로 들어가는 힘은 f = f_acc + m g sin β [N]이다.
속도 상태 v [m/s]는 initial_velocity_m_s에서 시작하며 dv/dt = f_acc/m이다.
양의 질량 m [kg]에 대해 연결 묶음의 g [m/s²]와 β [rad]로 중력 항을 정한다.
기본 β = 0이므로 중력 항은 0이다.
"""
struct MassPB <: Component
    mass_kg::Float64
    initial_velocity_m_s::Float64
    gravity_force_N::Float64

    function MassPB(mass_kg, initial_velocity_m_s, gravity_force_N)
        mass_kg = pb_parameter(mass_kg, :mass_kg)
        if mass_kg <= 0
            throw(ArgumentError("mass_kg must be positive"))
        end
        initial_velocity_m_s = pb_parameter(initial_velocity_m_s, :initial_velocity_m_s)
        gravity_force_N = pb_parameter(gravity_force_N, :gravity_force_N)
        return new(mass_kg, initial_velocity_m_s, gravity_force_N)
    end
end

MassPB(; mass_kg=1, initial_velocity_m_s=0) = MassPB(mass_kg, initial_velocity_m_s, 0.0)

port_domains(::MassPB) = (MechanicalTranslationalPB,)
component_states(::MassPB) = 1
momentum_states(::MassPB) = (1,)
component_internals(::MassPB) = 1
initial_states(component::MassPB) = [component.initial_velocity_m_s]

function with_domain_parameters(component::MassPB, port_parameters)
    parameters = first(port_parameters)
    gravity_force_N = component.mass_kg * (parameters.gravity_m_s2 * sin(parameters.incline_rad))
    return MassPB(component.mass_kg, component.initial_velocity_m_s, gravity_force_N)
end

# 두 질량 부품 모두 첫 포트에서 관성 힘과 상수 중력 항을 받는다.
@inline function evaluate_pb_mass!(residual, jacobian, component, view, point)
    inertia_force_N = internal(point, view, 1)
    node = port_node(view, 1)
    add_flow!(residual, view, 1, inertia_force_N + component.gravity_force_N)
    add_jacobian!(jacobian, node, view.internals[1], 1.0)

    # 절점 속도와 속도 상태를 맞춘다.
    add_equation!(residual, view, 1, across(point, view, 1) - state(point, view, 1))
    add_jacobian!(jacobian, view.internals[1], node, 1.0)
    return nothing
end

@inline function evaluate!(residual, jacobian, component::MassPB, view, point, mode)
    return evaluate_pb_mass!(residual, jacobian, component, view, point)
end

"""
    MassWithLengthPB(; mass_kg=1, length_m=0, initial_velocity_m_s=0)

질량 m [kg]은 B에서 힘 f_acc + m g sin β [N]를 받는다. g [m/s²]와 β [rad]는
B의 연결 묶음에서 정해지며 기본 β = 0이다. dv/dt = f_acc/m이며 v [m/s]는
initial_velocity_m_s에서 시작한다. 강체 연결은 v_B = v_F를 유지하고 연결 힘은 B에서
F로 흐른다. 시작 변위 연결은 L = x_F − x_B = length_m [m]다. m은 양수, L은 0 이상이다.
"""
struct MassWithLengthPB <: Component
    mass_kg::Float64
    length_m::Float64
    initial_velocity_m_s::Float64
    gravity_force_N::Float64

    function MassWithLengthPB(mass_kg, length_m, initial_velocity_m_s, gravity_force_N)
        mass_kg = pb_parameter(mass_kg, :mass_kg)
        if mass_kg <= 0
            throw(ArgumentError("mass_kg must be positive"))
        end
        length_m = pb_parameter(length_m, :length_m)
        if length_m < 0
            throw(ArgumentError("length_m must be nonnegative"))
        end
        initial_velocity_m_s = pb_parameter(initial_velocity_m_s, :initial_velocity_m_s)
        gravity_force_N = pb_parameter(gravity_force_N, :gravity_force_N)
        return new(mass_kg, length_m, initial_velocity_m_s, gravity_force_N)
    end
end

function MassWithLengthPB(; mass_kg=1, length_m=0, initial_velocity_m_s=0)
    return MassWithLengthPB(mass_kg, length_m, initial_velocity_m_s, 0.0)
end

port_domains(::MassWithLengthPB) = (MechanicalTranslationalPB, MechanicalTranslationalPB)
component_states(::MassWithLengthPB) = 1
momentum_states(::MassWithLengthPB) = (1,)
component_internals(::MassWithLengthPB) = 2
initial_states(component::MassWithLengthPB) = [component.initial_velocity_m_s]
initial_displacement_links(component::MassWithLengthPB) = ((1, 2, component.length_m),)

function with_domain_parameters(component::MassWithLengthPB, port_parameters)
    parameters = first(port_parameters)
    gravity_force_N = component.mass_kg * (parameters.gravity_m_s2 * sin(parameters.incline_rad))
    return MassWithLengthPB(component.mass_kg, component.length_m, component.initial_velocity_m_s, gravity_force_N)
end

@inline function evaluate_pb_mass_length_link!(residual, jacobian, view, point)
    # 강체 연결의 힘을 양쪽 절점에 넣고 속도 차를 0으로 둔다.
    link_force_N = internal(point, view, 2)
    evaluate_through_source!(residual, view, link_force_N)
    stamp_internal_flow!(jacobian, view, 1, 2, 2, 1.0)
    add_equation!(residual, view, 2, across_difference(point, view))
    stamp_across_difference!(jacobian, view, 2, 1, 2)
    return nothing
end

@inline function evaluate!(residual, jacobian, component::MassWithLengthPB, view, point, mode)
    evaluate_pb_mass!(residual, jacobian, component, view, point)
    return evaluate_pb_mass_length_link!(residual, jacobian, view, point)
end

@inline function state_derivatives!(dx, component::Union{MassPB, MassWithLengthPB}, view, point, mode)
    inertia_force_N = internal(point, view, 1)
    dx[view.states[1]] = inertia_force_N / component.mass_kg
    return nothing
end

"""
    TranslationalSpringPB(; stiffness_N_m=1000, rest_length_m=0.1, initial_length_m=nothing)

B에서 F로 흐르는 힘은 f = −k (L − L_rest) [N]이며 강성 k [N/m]는 양수다.
상태 L = x_F − x_B [m]는 dL/dt = v_F − v_B [m/s]로 적분하고 s_F − s_B에서
시작한다. initial_length_m을 주면 시작 길이 연결을 만든다. L_rest [m]는 일정하다.
"""
struct TranslationalSpringPB <: Component
    stiffness_N_m::Float64
    rest_length_m::Float64
    initial_length_m::Union{Nothing, Float64}

    function TranslationalSpringPB(; stiffness_N_m=1000, rest_length_m=0.1, initial_length_m=nothing)
        stiffness_N_m = pb_parameter(stiffness_N_m, :stiffness_N_m)
        if stiffness_N_m <= 0
            throw(ArgumentError("stiffness_N_m must be positive"))
        end
        rest_length_m = pb_parameter(rest_length_m, :rest_length_m)
        initial_length_m = pb_initial_length(initial_length_m)
        return new(stiffness_N_m, rest_length_m, initial_length_m)
    end
end

port_domains(::TranslationalSpringPB) = (MechanicalTranslationalPB, MechanicalTranslationalPB)
component_states(::TranslationalSpringPB) = 1
initial_displacement_links(component::TranslationalSpringPB) = pb_length_link(component.initial_length_m)
initial_states(::TranslationalSpringPB, port_displacements) = [port_displacements[2] - port_displacements[1]]

@inline function evaluate!(residual, jacobian, component::TranslationalSpringPB, view, point, mode)
    extension_m = state(point, view, 1) - component.rest_length_m
    force_N = -component.stiffness_N_m * extension_m
    return evaluate_through_source!(residual, view, force_N)
end

@inline function state_derivatives!(dx, ::TranslationalSpringPB, view, point, mode)
    dx[view.states[1]] = pb_relative_velocity(point, view)
    return nothing
end

"""
    TranslationalDamperPB(; damping_N_s_m=10, initial_length_m=nothing)

B에서 F로 흐르는 힘은 f = −b (v_F − v_B) [N]이며 감쇠 계수 b [N·s/m]는 0 이상이다.
상태는 없으며 initial_length_m을 주면 L = x_F − x_B [m]의 시작 변위 연결을 만든다.
"""
struct TranslationalDamperPB <: Component
    damping_N_s_m::Float64
    initial_length_m::Union{Nothing, Float64}

    function TranslationalDamperPB(; damping_N_s_m=10, initial_length_m=nothing)
        damping_N_s_m = pb_parameter(damping_N_s_m, :damping_N_s_m)
        if damping_N_s_m < 0
            throw(ArgumentError("damping_N_s_m must be nonnegative"))
        end
        initial_length_m = pb_initial_length(initial_length_m)
        return new(damping_N_s_m, initial_length_m)
    end
end

port_domains(::TranslationalDamperPB) = (MechanicalTranslationalPB, MechanicalTranslationalPB)
initial_displacement_links(component::TranslationalDamperPB) = pb_length_link(component.initial_length_m)

@inline function evaluate!(residual, jacobian, component::TranslationalDamperPB, view, point, mode)
    return evaluate_dissipator!(residual, jacobian, view, point, component.damping_N_s_m)
end

"""
    TranslationalSpacerPB(; length_m=0)

v_F − v_B = 0 [m/s]이고 B에서 F로 흐르는 힘 f [N]는 망에서 구한다.
상태는 없으며 시작 변위 연결은 L = x_F − x_B = length_m [m]다.
"""
struct TranslationalSpacerPB <: Component
    length_m::Float64

    function TranslationalSpacerPB(; length_m=0)
        return new(pb_parameter(length_m, :length_m))
    end
end

port_domains(::TranslationalSpacerPB) = (MechanicalTranslationalPB, MechanicalTranslationalPB)
component_internals(::TranslationalSpacerPB) = 1
initial_displacement_links(component::TranslationalSpacerPB) = ((1, 2, component.length_m),)

@inline function evaluate!(residual, jacobian, ::TranslationalSpacerPB, view, point, mode)
    return evaluate_across_source!(residual, jacobian, view, point, 0.0)
end

"""
    InitialLengthPB(; length_m=0)

상태 없이 시작 변위 연결로 L = x_F − x_B = length_m [m]를 지정한다.
B에서 F로 흐르는 힘은 f = 0 N이다.
"""
struct InitialLengthPB <: Component
    length_m::Float64

    function InitialLengthPB(; length_m=0)
        return new(pb_parameter(length_m, :length_m))
    end
end

port_domains(::InitialLengthPB) = (MechanicalTranslationalPB, MechanicalTranslationalPB)
initial_displacement_links(component::InitialLengthPB) = ((1, 2, component.length_m),)
evaluate!(residual, jacobian, ::InitialLengthPB, view, point, mode) = nothing
