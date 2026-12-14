# 직선·회전 마찰의 힘과 속도 편미분을 조립한다.

function validate_friction_parameters(breakaway, breakaway_velocity, coulomb, viscous)
    if breakaway <= 0
        throw(ArgumentError("breakaway force or torque must be positive"))
    end
    if breakaway_velocity <= 0
        throw(ArgumentError("breakaway velocity must be positive"))
    end
    if coulomb <= 0
        throw(ArgumentError("Coulomb force or torque must be positive"))
    end
    if coulomb > breakaway
        throw(ArgumentError("Coulomb force or torque must not exceed the breakaway value"))
    end
    if viscous < 0
        throw(ArgumentError("viscous coefficient must be nonnegative"))
    end
    return nothing
end

"""
    TranslationalFriction(; breakaway_force_N=25, breakaway_velocity_m_s=0.1,
                          coulomb_force_N=20, viscous_coefficient_N_s_m=100)

직선 포트 순서는 (R, C)이고 상대 속도는 v = v_R − v_C [m/s]이다.
R에서 C로 전달하는 힘 [N]은 f = c_v v + s r exp(−r²) + F_C tanh(v/v_C)이다.
r = v/v_s, v_s = √2 v_brk, v_C = v_brk/10, s = √(2e)(F_brk − F_C)이다.
정지 힘 F_brk과 쿨롱 힘 F_C의 단위는 N, 정지 속도 v_brk는 m/s, 점성 c_v는 N·s/m이다.
"""
struct TranslationalFriction <: Component
    breakaway::Float64
    breakaway_velocity::Float64
    coulomb::Float64
    viscous::Float64

    function TranslationalFriction(; breakaway_force_N=25, breakaway_velocity_m_s=0.1,
            coulomb_force_N=20, viscous_coefficient_N_s_m=100)
        breakaway = finite_mechanical_parameter(breakaway_force_N, :breakaway_force_N)
        breakaway_velocity = finite_mechanical_parameter(breakaway_velocity_m_s, :breakaway_velocity_m_s)
        coulomb = finite_mechanical_parameter(coulomb_force_N, :coulomb_force_N)
        viscous = finite_mechanical_parameter(viscous_coefficient_N_s_m, :viscous_coefficient_N_s_m)
        validate_friction_parameters(breakaway, breakaway_velocity, coulomb, viscous)
        return new(breakaway, breakaway_velocity, coulomb, viscous)
    end
end

"""
    RotationalFriction(; breakaway_torque_N_m=25, breakaway_velocity_rad_s=0.1,
                       coulomb_torque_N_m=20, viscous_coefficient_N_m_s_rad=0.001)

회전 포트 순서는 (R, C)이고 상대 각속도는 v = ω_R − ω_C [rad/s]이다.
R에서 C로 전달하는 토크 [N·m]는 f = c_v v + s r exp(−r²) + F_C tanh(v/v_C)이다.
r = v/v_s, v_s = √2 v_brk, v_C = v_brk/10, s = √(2e)(F_brk − F_C)이다.
정지 토크 F_brk과 쿨롱 토크 F_C의 단위는 N·m, 정지 각속도 v_brk는 rad/s,
점성 c_v는 N·m·s/rad이다.
"""
struct RotationalFriction <: Component
    breakaway::Float64
    breakaway_velocity::Float64
    coulomb::Float64
    viscous::Float64

    function RotationalFriction(; breakaway_torque_N_m=25, breakaway_velocity_rad_s=0.1,
            coulomb_torque_N_m=20, viscous_coefficient_N_m_s_rad=0.001)
        breakaway = finite_mechanical_parameter(breakaway_torque_N_m, :breakaway_torque_N_m)
        breakaway_velocity = finite_mechanical_parameter(breakaway_velocity_rad_s, :breakaway_velocity_rad_s)
        coulomb = finite_mechanical_parameter(coulomb_torque_N_m, :coulomb_torque_N_m)
        viscous = finite_mechanical_parameter(viscous_coefficient_N_m_s_rad, :viscous_coefficient_N_m_s_rad)
        validate_friction_parameters(breakaway, breakaway_velocity, coulomb, viscous)
        return new(breakaway, breakaway_velocity, coulomb, viscous)
    end
end

const MechanicalFriction = Union{TranslationalFriction, RotationalFriction}

port_domains(::TranslationalFriction) = (MechanicalTranslational, MechanicalTranslational)
port_domains(::RotationalFriction) = (MechanicalRotational, MechanicalRotational)
is_linear(::MechanicalFriction) = false

@inline function stribeck_flow_and_slope(relative_velocity, breakaway, breakaway_velocity, coulomb, viscous)
    # v, v_s, v_C의 단위는 직선에서 m/s, 회전에서 rad/s다.
    stribeck_scale = sqrt(2 * exp(1)) * (breakaway - coulomb)
    stribeck_velocity = sqrt(2) * breakaway_velocity
    coulomb_velocity = breakaway_velocity / 10
    ratio = relative_velocity / stribeck_velocity
    gaussian = exp(-ratio^2)
    coulomb_factor = tanh(relative_velocity / coulomb_velocity)

    # 흐름량은 직선에서 힘 [N], 회전에서 토크 [N·m]다.
    flow = viscous * relative_velocity + stribeck_scale * ratio * gaussian + coulomb * coulomb_factor
    slope = viscous + (stribeck_scale / stribeck_velocity) * (1 - 2 * ratio^2) * gaussian +
        (coulomb / coulomb_velocity) * (1 - coulomb_factor^2)
    return flow, slope
end

@inline function evaluate!(residual, jacobian, component::MechanicalFriction, view, point, mode)
    relative_velocity = across_difference(point, view)
    flow, slope = stribeck_flow_and_slope(relative_velocity, component.breakaway,
        component.breakaway_velocity, component.coulomb, component.viscous)
    evaluate_through_source!(residual, view, flow)
    stamp_conductance!(jacobian, view, 1, 2, slope)
    return nothing
end
