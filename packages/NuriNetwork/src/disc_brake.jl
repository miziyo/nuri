# Simscape Driveline Disc Brake를 한 포트 회로망 부품으로 정의한다.
# 소스가 암호화되어 있어 법칙은 검은 상자 시험으로 정했다 (작업 036). Rotational Friction과 같은 Stribeck 식에
# 실린더 압력 P [Pa]에 비례하는 정지·쿨롱 토크를 쓴다. 모드, 감시 함수, 내부 미지수가 없다.
# P = 0에서 토크의 기울기가 꺾이지만 토크 값은 연속이므로 감시 함수를 두지 않는다 (밴드 브레이크와 같다).
# friction.jl의 RotationalFriction은 바꾸지 않고 이 파일에서 Stribeck 식을 따로 계산한다.

"""
    DiscBrake(; mean_radius_m=0.15, bore_diameter_m=0.01, pad_count=2, static_coefficient=0.9,
              kinetic_coefficient=0.7, breakaway_velocity_rad_s=0.1, viscous_N_m_s_rad=0)

회전 포트 S 하나와 실린더 압력 입력 P [Pa]를 가진 Simscape Disc Brake다 (열 포트와 고장은 없다).
S에서 부품으로 들어가는 토크 τ [N·m]는 다음과 같다 (축에는 −τ가 작용한다).

    τ = k_v ω + √(2e) (T_brk − T_C) r exp(−r²) + T_C tanh(ω/ω_C)
    r = ω/ω_St,   ω_St = √2 ω_brk,   ω_C = ω_brk/10
    T_brk = μ_s P⁺ A R_m N,   T_C = μ_k P⁺ A R_m N,   A = π D_b²/4,   P⁺ = P (P > 0), 0 (P ≤ 0)

ω [rad/s]는 S의 각속도, R_m [m]은 평균 패드 반지름(`mean_radius_m`), D_b [m]는 실린더 지름(`bore_diameter_m`),
N은 패드 수(`pad_count`), μ_s와 μ_k는 정지·운동 마찰 계수, ω_brk [rad/s]는 정지 이탈 각속도,
k_v [N·m·s/rad]는 점성 계수다. 점성 항 k_v ω는 P와 관계없이 있다.
Jacobian은 다음과 같다.

    ∂τ/∂ω = k_v + (√(2e)(T_brk − T_C)/ω_St)(1 − 2r²) exp(−r²) + (T_C/ω_C)(1 − tanh²(ω/ω_C))

R_m > 0, D_b > 0, N은 1 이상의 정수, μ_k > 0, μ_s > μ_k, ω_brk > 0, k_v ≥ 0이며 모두 유한해야 한다.
"""
struct DiscBrake <: Component
    pressure_torque_m3::Float64
    static_coefficient::Float64
    kinetic_coefficient::Float64
    breakaway_velocity_rad_s::Float64
    viscous_N_m_s_rad::Float64

    function DiscBrake(; mean_radius_m=0.15, bore_diameter_m=0.01, pad_count=2, static_coefficient=0.9,
            kinetic_coefficient=0.7, breakaway_velocity_rad_s=0.1, viscous_N_m_s_rad=0)
        mean_radius = finite_mechanical_parameter(mean_radius_m, :mean_radius_m)
        bore_diameter = finite_mechanical_parameter(bore_diameter_m, :bore_diameter_m)
        pads = finite_mechanical_parameter(pad_count, :pad_count)
        static_mu = finite_mechanical_parameter(static_coefficient, :static_coefficient)
        kinetic_mu = finite_mechanical_parameter(kinetic_coefficient, :kinetic_coefficient)
        breakaway_velocity = finite_mechanical_parameter(breakaway_velocity_rad_s, :breakaway_velocity_rad_s)
        viscous = finite_mechanical_parameter(viscous_N_m_s_rad, :viscous_N_m_s_rad)
        if mean_radius <= 0
            throw(ArgumentError("mean_radius_m must be positive"))
        end
        if bore_diameter <= 0
            throw(ArgumentError("bore_diameter_m must be positive"))
        end
        if pads < 1 || !isinteger(pads)
            throw(ArgumentError("pad_count must be an integer of at least 1"))
        end
        if kinetic_mu <= 0
            throw(ArgumentError("kinetic_coefficient must be positive"))
        end
        if static_mu < kinetic_mu
            throw(ArgumentError("static_coefficient must be at least kinetic_coefficient"))
        end
        if breakaway_velocity <= 0
            throw(ArgumentError("breakaway_velocity_rad_s must be positive"))
        end
        if viscous < 0
            throw(ArgumentError("viscous_N_m_s_rad must be nonnegative"))
        end
        # 압력 1 Pa당 토크의 계수 A R_m N [m³]. A = π D_b²/4는 실린더 단면적 [m²]이다.
        pressure_torque = pi * bore_diameter^2 / 4 * mean_radius * pads
        return new(pressure_torque, static_mu, kinetic_mu, breakaway_velocity, viscous)
    end
end

port_domains(::DiscBrake) = (MechanicalRotational,)
component_inputs(::DiscBrake) = 1
is_linear(::DiscBrake) = false

# 각속도 ω [rad/s]와 압력 P [Pa]에서 토크 τ [N·m]와 기울기 ∂τ/∂ω [N·m·s/rad]를 `(τ, ∂τ/∂ω)`로 반환한다.
# 식은 DiscBrake의 docstring과 같다. 정지 토크와 쿨롱 토크는 T = μ P⁺ A R_m N으로 만든다.
@inline function disc_brake_torque_and_slope(component::DiscBrake, angular_velocity_rad_s, pressure_Pa)
    # 압력이 양일 때만 마찰 토크가 생긴다.
    if pressure_Pa > 0
        engaged_pressure_Pa = pressure_Pa
    else
        engaged_pressure_Pa = 0.0
    end
    scale_N_m_per_mu = engaged_pressure_Pa * component.pressure_torque_m3
    stribeck_velocity_rad_s = sqrt(2) * component.breakaway_velocity_rad_s
    coulomb_velocity_rad_s = component.breakaway_velocity_rad_s / 10
    ratio = angular_velocity_rad_s / stribeck_velocity_rad_s
    gaussian = exp(-ratio^2)
    coulomb_factor = tanh(angular_velocity_rad_s / coulomb_velocity_rad_s)
    # √(2e)(T_brk − T_C) = √(2e)(μ_s − μ_k) P⁺ A R_m N, T_C = μ_k P⁺ A R_m N.
    stribeck_scale_N_m = sqrt(2 * exp(1)) * (component.static_coefficient - component.kinetic_coefficient) *
        scale_N_m_per_mu
    coulomb_torque_N_m = component.kinetic_coefficient * scale_N_m_per_mu
    torque_N_m = component.viscous_N_m_s_rad * angular_velocity_rad_s + stribeck_scale_N_m * ratio * gaussian +
        coulomb_torque_N_m * coulomb_factor
    # d/dω [r exp(−r²)] = (1 − 2r²) exp(−r²)/ω_St, d/dω tanh(ω/ω_C) = (1 − tanh²)/ω_C.
    slope_N_m_s_rad = component.viscous_N_m_s_rad +
        (stribeck_scale_N_m / stribeck_velocity_rad_s) * (1 - 2 * ratio^2) * gaussian +
        (coulomb_torque_N_m / coulomb_velocity_rad_s) * (1 - coulomb_factor^2)
    return torque_N_m, slope_N_m_s_rad
end

# 토크 τ를 S 절점의 보존식에 더하고, 편미분 ∂τ/∂ω를 Jacobian 대각에 더한다.
@inline function evaluate!(residual, jacobian, component::DiscBrake, view, point, mode)
    angular_velocity_rad_s = across(point, view, 1)
    pressure_Pa = input(point, view, 1)
    torque_N_m, slope_N_m_s_rad = disc_brake_torque_and_slope(component, angular_velocity_rad_s, pressure_Pa)
    add_flow!(residual, view, 1, torque_N_m)
    node = port_node(view, 1)
    add_jacobian!(jacobian, node, node, slope_N_m_s_rad)
    return nothing
end
