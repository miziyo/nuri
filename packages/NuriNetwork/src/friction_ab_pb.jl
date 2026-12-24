# 각도·위치 기반 포트의 마찰과 World에 대한 마찰을 가진 관성을 정의한다.

function friction_ab_pb_parameters(breakaway_coefficient, breakaway_velocity, coulomb_coefficient, viscous_coefficient)
    breakaway_coefficient = pb_parameter(breakaway_coefficient, :breakaway_coefficient)
    coulomb_coefficient = pb_parameter(coulomb_coefficient, :coulomb_coefficient)
    if breakaway_coefficient < 0
        throw(ArgumentError("breakaway_coefficient must be nonnegative"))
    end
    if coulomb_coefficient < 0 || coulomb_coefficient > breakaway_coefficient
        throw(ArgumentError("coulomb_coefficient must be between zero and breakaway_coefficient"))
    end
    if breakaway_velocity <= 0
        throw(ArgumentError("breakaway velocity must be positive"))
    end
    if viscous_coefficient < 0
        throw(ArgumentError("viscous coefficient must be nonnegative"))
    end
    return (breakaway_coefficient, breakaway_velocity, coulomb_coefficient, viscous_coefficient)
end

function friction_normal_force(value, name)
    normal_force_N = pb_parameter(value, name)
    if normal_force_N < 0
        throw(ArgumentError("$name must be nonnegative"))
    end
    return normal_force_N
end

# normal_force_spec이 "variable"이면 법선력을 입력 신호로 받는다.
function variable_normal_force(normal_force_spec)
    if string(normal_force_spec) ∉ ("constant", "variable")
        throw(ArgumentError("normal_force_spec must be one of constant, variable"))
    end
    return string(normal_force_spec) == "variable"
end

function rotational_friction_ab_parameters(normal_force_N, radius_m, breakaway_coefficient,
        breakaway_velocity_rad_s, coulomb_coefficient, viscous_coefficient_N_m_s_rad)
    normal_force_N = friction_normal_force(normal_force_N, :normal_force_N)
    radius_m = ab_rotational_parameter(radius_m, :radius_m)
    if radius_m <= 0
        throw(ArgumentError("radius_m must be positive"))
    end
    breakaway_velocity_rad_s = ab_rotational_parameter(breakaway_velocity_rad_s, :breakaway_velocity_rad_s)
    viscous_coefficient_N_m_s_rad = ab_rotational_parameter(viscous_coefficient_N_m_s_rad, :viscous_coefficient_N_m_s_rad)
    law_parameters = friction_ab_pb_parameters(breakaway_coefficient, breakaway_velocity_rad_s,
        coulomb_coefficient, viscous_coefficient_N_m_s_rad)
    return (normal_force_N, radius_m, law_parameters...)
end

function translational_friction_pb_parameters(breakaway_coefficient, breakaway_velocity_m_s,
        coulomb_coefficient, viscous_coefficient_N_s_m)
    breakaway_velocity_m_s = pb_parameter(breakaway_velocity_m_s, :breakaway_velocity_m_s)
    viscous_coefficient_N_s_m = pb_parameter(viscous_coefficient_N_s_m, :viscous_coefficient_N_s_m)
    return friction_ab_pb_parameters(breakaway_coefficient, breakaway_velocity_m_s,
        coulomb_coefficient, viscous_coefficient_N_s_m)
end

"""
    RotationalFrictionAB(; normal_force_N=10, radius_m=0.1, breakaway_coefficient=0.5,
                         breakaway_velocity_rad_s=0.1, coulomb_coefficient=0.25,
                         viscous_coefficient_N_m_s_rad=0, normal_force_spec="constant")

B에서 F로 흐르는 토크 [N·m]는 v = ω_F − ω_B [rad/s]에 대해
f = −(c_v v + s r exp(−r²) + F_C tanh(v/v_C))이다.
r = v/(√2 v_brk), v_C = v_brk/10, s = √(2e)(F_brk − F_C)이다.
F_brk = r_eff μ_brk N, F_C = r_eff μ_C N이고 N은 법선력 [N], r_eff는 반경 [m],
v_brk는 정지 각속도 [rad/s], c_v는 점성 계수 [N·m·s/rad]다.
상태와 시작 변위 연결은 없다.
normal_force_spec이 "variable"이면 N은 입력 신호 [N]이고 normal_force_N은 쓰지 않는다. 음수 입력은 0으로 본다.
"""
struct RotationalFrictionAB <: Component
    normal_force_N::Float64
    radius_m::Float64
    breakaway_coefficient::Float64
    breakaway_velocity_rad_s::Float64
    coulomb_coefficient::Float64
    viscous_coefficient_N_m_s_rad::Float64
    variable_normal_force::Bool

    function RotationalFrictionAB(; normal_force_N=10, radius_m=0.1, breakaway_coefficient=0.5,
            breakaway_velocity_rad_s=0.1, coulomb_coefficient=0.25, viscous_coefficient_N_m_s_rad=0,
            normal_force_spec="constant")
        parameters = rotational_friction_ab_parameters(normal_force_N, radius_m, breakaway_coefficient,
            breakaway_velocity_rad_s, coulomb_coefficient, viscous_coefficient_N_m_s_rad)
        return new(parameters..., variable_normal_force(normal_force_spec))
    end
end

"""
    InertiaWithFrictionAB(; inertia_kg_m2=0.01, initial_velocity_rad_s=0, normal_force_N=10,
                          radius_m=0.1, breakaway_coefficient=0.5, breakaway_velocity_rad_s=0.1,
                          coulomb_coefficient=0.25, viscous_coefficient_N_m_s_rad=0)

강체 연결은 ω_B = ω_F를 유지하며 연결 토크 [N·m]는 B에서 F로 흐른다.
J dω/dt = 외부 순토크 + f이고 J는 관성 [kg·m²]이다. 마찰 토크 f는 World에서
관성 절점 B로 흐르며, 상대 속도 v = ω_B − ω_World [rad/s]로 RotationalFrictionAB의
f = −(c_v v + s r exp(−r²) + F_C tanh(v/v_C))를 계산한다.
F_brk = r_eff μ_brk N, F_C = r_eff μ_C N이며 N은 법선력 [N], r_eff는 반경 [m]이다.
정지 각속도는 rad/s, 점성 계수는 N·m·s/rad다. ω는 initial_velocity_rad_s에서
시작하고 시작 상대 각 θ_F − θ_B는 0 rad이다.
"""
struct InertiaWithFrictionAB <: Component
    inertia_kg_m2::Float64
    initial_velocity_rad_s::Float64
    normal_force_N::Float64
    radius_m::Float64
    breakaway_coefficient::Float64
    breakaway_velocity_rad_s::Float64
    coulomb_coefficient::Float64
    viscous_coefficient_N_m_s_rad::Float64

    function InertiaWithFrictionAB(; inertia_kg_m2=0.01, initial_velocity_rad_s=0, normal_force_N=10,
            radius_m=0.1, breakaway_coefficient=0.5, breakaway_velocity_rad_s=0.1,
            coulomb_coefficient=0.25, viscous_coefficient_N_m_s_rad=0)
        inertia = InertiaAB(; inertia_kg_m2, initial_velocity_rad_s)
        parameters = rotational_friction_ab_parameters(normal_force_N, radius_m, breakaway_coefficient,
            breakaway_velocity_rad_s, coulomb_coefficient, viscous_coefficient_N_m_s_rad)
        return new(inertia.inertia_kg_m2, inertia.initial_velocity_rad_s, parameters...)
    end
end

"""
    TranslationalFrictionPB(; normal_force_N=10, breakaway_coefficient=0.5, breakaway_velocity_m_s=0.1,
                            coulomb_coefficient=0.25, viscous_coefficient_N_s_m=0, normal_force_spec="constant")

B에서 F로 흐르는 힘 [N]은 v = v_F − v_B [m/s]에 대해
f = −(c_v v + s r exp(−r²) + F_C tanh(v/v_C))이다.
r = v/(√2 v_brk), v_C = v_brk/10, s = √(2e)(F_brk − F_C)이다.
F_brk = μ_brk N과 F_C = μ_C N에는 지정한 법선력 N [N]을 쓴다.
정지 속도는 m/s, 점성 계수는 N·s/m다. 상태와 시작 변위 연결은 없다.
normal_force_spec이 "variable"이면 N은 입력 신호 [N]이고 normal_force_N은 쓰지 않는다. 음수 입력은 0으로 본다.
"""
struct TranslationalFrictionPB <: Component
    normal_force_N::Float64
    breakaway_coefficient::Float64
    breakaway_velocity_m_s::Float64
    coulomb_coefficient::Float64
    viscous_coefficient_N_s_m::Float64
    variable_normal_force::Bool

    function TranslationalFrictionPB(; normal_force_N=10, breakaway_coefficient=0.5,
            breakaway_velocity_m_s=0.1, coulomb_coefficient=0.25, viscous_coefficient_N_s_m=0,
            normal_force_spec="constant")
        normal_force_N = friction_normal_force(normal_force_N, :normal_force_N)
        parameters = translational_friction_pb_parameters(breakaway_coefficient, breakaway_velocity_m_s,
            coulomb_coefficient, viscous_coefficient_N_s_m)
        return new(normal_force_N, parameters..., variable_normal_force(normal_force_spec))
    end
end

# PB 질량의 경사 방향 중력과 접촉면의 법선력을 구한다.
function pb_mass_contact_forces(mass_kg, external_normal_force_N, domain_parameters)
    gravity_m_s2 = domain_parameters.gravity_m_s2
    incline_rad = domain_parameters.incline_rad
    gravity_force_N = mass_kg * (gravity_m_s2 * sin(incline_rad))
    normal_force_N = external_normal_force_N + mass_kg * gravity_m_s2 * abs(cos(incline_rad))
    return gravity_force_N, normal_force_N
end

"""
    MassWithFrictionPB(; mass_kg=1, initial_velocity_m_s=0, external_normal_force_N=0,
                      breakaway_coefficient=0.5, breakaway_velocity_m_s=0.1,
                      coulomb_coefficient=0.25, viscous_coefficient_N_s_m=0)

포트 R의 질량 m [kg]은 m dv/dt = 외력 − m g sin β + f [N]를 따른다.
마찰 f는 World에서 R로 흐르고 상대 속도 v = v_R − v_World [m/s]로
TranslationalFrictionPB의 f = −(c_v v + s r exp(−r²) + F_C tanh(v/v_C))를 계산한다.
F_brk = μ_brk N, F_C = μ_C N, N = N_ext + m g |cos β| [N]이다.
g [m/s²]와 β [rad]는 R의 연결 묶음에서 정하며 기본값은 9.81과 0이다.
정지 속도는 m/s, 점성 계수는 N·s/m다. v는 initial_velocity_m_s에서 시작한다.
시작 변위 연결은 없다.
"""
struct MassWithFrictionPB <: Component
    mass_kg::Float64
    initial_velocity_m_s::Float64
    external_normal_force_N::Float64
    breakaway_coefficient::Float64
    breakaway_velocity_m_s::Float64
    coulomb_coefficient::Float64
    viscous_coefficient_N_s_m::Float64
    gravity_force_N::Float64
    normal_force_N::Float64
end

function MassWithFrictionPB(; mass_kg=1, initial_velocity_m_s=0, external_normal_force_N=0,
        breakaway_coefficient=0.5, breakaway_velocity_m_s=0.1, coulomb_coefficient=0.25,
        viscous_coefficient_N_s_m=0)
    mass = MassPB(; mass_kg, initial_velocity_m_s)
    external_normal_force_N = friction_normal_force(external_normal_force_N, :external_normal_force_N)
    parameters = translational_friction_pb_parameters(breakaway_coefficient, breakaway_velocity_m_s,
        coulomb_coefficient, viscous_coefficient_N_s_m)
    forces = pb_mass_contact_forces(mass.mass_kg, external_normal_force_N,
        default_domain_parameters(MechanicalTranslationalPB))
    return MassWithFrictionPB(mass.mass_kg, mass.initial_velocity_m_s, external_normal_force_N, parameters..., forces...)
end

"""
    MassWithLengthFrictionPB(; mass_kg=1, length_m=0, initial_velocity_m_s=0, external_normal_force_N=0,
                            breakaway_coefficient=0.5, breakaway_velocity_m_s=0.1,
                            coulomb_coefficient=0.25, viscous_coefficient_N_s_m=0)

B의 질량 m [kg]은 m dv/dt = 외부 순힘 − m g sin β + f [N]를 따른다. 강체 연결 힘은
B에서 F로 흐르고 v_B = v_F [m/s]를 유지한다.
마찰 f는 World에서 B로 흐르며 v = v_B − v_World로
TranslationalFrictionPB의 f = −(c_v v + s r exp(−r²) + F_C tanh(v/v_C))를 계산한다.
F_brk = μ_brk N, F_C = μ_C N, N = N_ext + m g |cos β| [N]이다.
B의 연결 묶음이 g [m/s²]와 β [rad]를 정하며 기본값은 9.81과 0이다.
정지 속도는 m/s, 점성 계수는 N·s/m다. v는 initial_velocity_m_s에서 시작하고
시작 변위 연결은 x_F − x_B = length_m [m]이다.
"""
struct MassWithLengthFrictionPB <: Component
    mass_kg::Float64
    length_m::Float64
    initial_velocity_m_s::Float64
    external_normal_force_N::Float64
    breakaway_coefficient::Float64
    breakaway_velocity_m_s::Float64
    coulomb_coefficient::Float64
    viscous_coefficient_N_s_m::Float64
    gravity_force_N::Float64
    normal_force_N::Float64
end

function MassWithLengthFrictionPB(; mass_kg=1, length_m=0, initial_velocity_m_s=0,
        external_normal_force_N=0, breakaway_coefficient=0.5, breakaway_velocity_m_s=0.1,
        coulomb_coefficient=0.25, viscous_coefficient_N_s_m=0)
    length_m = pb_parameter(length_m, :length_m)
    if length_m < 0
        throw(ArgumentError("length_m must be nonnegative"))
    end
    mass = MassWithFrictionPB(; mass_kg, initial_velocity_m_s, external_normal_force_N,
        breakaway_coefficient, breakaway_velocity_m_s, coulomb_coefficient, viscous_coefficient_N_s_m)
    return MassWithLengthFrictionPB(mass.mass_kg, length_m, mass.initial_velocity_m_s, mass.external_normal_force_N,
        mass.breakaway_coefficient, mass.breakaway_velocity_m_s, mass.coulomb_coefficient,
        mass.viscous_coefficient_N_s_m, mass.gravity_force_N, mass.normal_force_N)
end

const ABRotationalFriction = Union{RotationalFrictionAB, InertiaWithFrictionAB}
const PBMassFriction = Union{MassWithFrictionPB, MassWithLengthFrictionPB}
const PBTranslationalFriction = Union{TranslationalFrictionPB, PBMassFriction}
const ABPBFrictionPair = Union{RotationalFrictionAB, TranslationalFrictionPB}
const ABPBFrictionInertia = Union{InertiaWithFrictionAB, PBMassFriction}

port_domains(::ABRotationalFriction) = (MechanicalRotationalAB, MechanicalRotationalAB)
port_domains(::Union{TranslationalFrictionPB, MassWithLengthFrictionPB}) = (MechanicalTranslationalPB, MechanicalTranslationalPB)
port_domains(::MassWithFrictionPB) = (MechanicalTranslationalPB,)
is_linear(::Union{ABRotationalFriction, PBTranslationalFriction}) = false
component_states(::ABPBFrictionInertia) = 1
momentum_states(::ABPBFrictionInertia) = (1,)
component_internals(::Union{InertiaWithFrictionAB, MassWithLengthFrictionPB}) = 2
component_internals(::MassWithFrictionPB) = 1
initial_states(component::InertiaWithFrictionAB) = [component.initial_velocity_rad_s]
initial_states(component::PBMassFriction) = [component.initial_velocity_m_s]
initial_displacement_links(::InertiaWithFrictionAB) = ((1, 2, 0.0),)
initial_displacement_links(component::MassWithLengthFrictionPB) = ((1, 2, component.length_m),)

function with_domain_parameters(component::MassWithFrictionPB, port_parameters)
    forces = pb_mass_contact_forces(component.mass_kg, component.external_normal_force_N, first(port_parameters))
    return MassWithFrictionPB(component.mass_kg, component.initial_velocity_m_s, component.external_normal_force_N,
        component.breakaway_coefficient, component.breakaway_velocity_m_s, component.coulomb_coefficient,
        component.viscous_coefficient_N_s_m, forces...)
end

function with_domain_parameters(component::MassWithLengthFrictionPB, port_parameters)
    forces = pb_mass_contact_forces(component.mass_kg, component.external_normal_force_N, first(port_parameters))
    return MassWithLengthFrictionPB(component.mass_kg, component.length_m, component.initial_velocity_m_s,
        component.external_normal_force_N, component.breakaway_coefficient, component.breakaway_velocity_m_s,
        component.coulomb_coefficient, component.viscous_coefficient_N_s_m, forces...)
end

@inline function friction_ab_pb_law(component::ABRotationalFriction, velocity_rad_s, normal_force_N=component.normal_force_N)
    breakaway_torque_N_m = component.radius_m * component.breakaway_coefficient * normal_force_N
    coulomb_torque_N_m = component.radius_m * component.coulomb_coefficient * normal_force_N
    return stribeck_flow_and_slope(velocity_rad_s, breakaway_torque_N_m, component.breakaway_velocity_rad_s,
        coulomb_torque_N_m, component.viscous_coefficient_N_m_s_rad)
end

@inline function friction_ab_pb_law(component::PBTranslationalFriction, velocity_m_s, normal_force_N=component.normal_force_N)
    breakaway_force_N = component.breakaway_coefficient * normal_force_N
    coulomb_force_N = component.coulomb_coefficient * normal_force_N
    return stribeck_flow_and_slope(velocity_m_s, breakaway_force_N, component.breakaway_velocity_m_s,
        coulomb_force_N, component.viscous_coefficient_N_s_m)
end

component_inputs(component::ABPBFrictionPair) = Int(component.variable_normal_force)

@inline function evaluate!(residual, jacobian, component::ABPBFrictionPair, view, point, mode)
    relative_velocity = across(point, view, 2) - across(point, view, 1)
    normal_force_N = component.variable_normal_force ? max(input(point, view, 1), 0.0) : component.normal_force_N
    flow, slope = friction_ab_pb_law(component, relative_velocity, normal_force_N)
    evaluate_through_source!(residual, view, -flow)
    stamp_conductance!(jacobian, view, 1, 2, slope)
    return nothing
end

@inline function evaluate_ground_friction!(residual, jacobian, component, view, point)
    # World에서 들어오는 마찰은 −law(v)다. 절점의 나가는 흐름 잔차에는 law(v)를 더한다.
    flow, slope = friction_ab_pb_law(component, across(point, view, 1))
    node = port_node(view, 1)
    add_flow!(residual, view, 1, flow)
    add_jacobian!(jacobian, node, node, slope)
    return nothing
end

@inline function evaluate!(residual, jacobian, component::InertiaWithFrictionAB, view, point, mode)
    evaluate_ab_inertia!(residual, jacobian, view, point)
    return evaluate_ground_friction!(residual, jacobian, component, view, point)
end

@inline function evaluate!(residual, jacobian, component::MassWithFrictionPB, view, point, mode)
    evaluate_pb_mass!(residual, jacobian, component, view, point)
    return evaluate_ground_friction!(residual, jacobian, component, view, point)
end

@inline function evaluate!(residual, jacobian, component::MassWithLengthFrictionPB, view, point, mode)
    evaluate_pb_mass!(residual, jacobian, component, view, point)
    evaluate_pb_mass_length_link!(residual, jacobian, view, point)
    return evaluate_ground_friction!(residual, jacobian, component, view, point)
end

@inline function state_derivatives!(dx, component::InertiaWithFrictionAB, view, point, mode)
    inertia_torque_N_m = internal(point, view, 1)
    dx[view.states[1]] = inertia_torque_N_m / component.inertia_kg_m2
    return nothing
end

@inline function state_derivatives!(dx, component::PBMassFriction, view, point, mode)
    inertia_force_N = internal(point, view, 1)
    dx[view.states[1]] = inertia_force_N / component.mass_kg
    return nothing
end
