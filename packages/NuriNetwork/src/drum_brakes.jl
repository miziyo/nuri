# Simscape Driveline Band Brake와 Double-Shoe Brake를 한 포트 회로망 부품으로 정의한다.
# 두 블록은 같은 매끄러운 마찰 법칙 τ_b = F⁺ L tanh(4 ω / ω_thr) + b ω를 쓰고 팔 L [m]만 다르다.
# 모드, 감시 함수, 내부 미지수가 없다. F = 0에서 토크의 기울기가 꺾이지만 토크 값은 연속이다.

"""
    DrumBrake

Band Brake와 Double-Shoe Brake의 공통 상위 타입이다. 회전 포트 S 하나와 작동 힘 입력 F [N]을 가진다.
S에서 부품으로 들어가는 토크 τ_b [N·m]는 다음과 같다 (축에는 −τ_b가 작용한다).

    τ_b = F⁺ L tanh(4 ω / ω_thr) + b ω,   F⁺ = F (F > 0), 0 (F ≤ 0)

ω [rad/s]는 S의 각속도, L [m]은 팔, b [N·m·s/rad]는 점성 계수, ω_thr [rad/s]는 문턱 각속도다.
하위 타입은 필드 `lever_arm_m`, `viscous_N_m_s_rad`, `threshold_velocity_rad_s`를 가져야 한다.
"""
abstract type DrumBrake <: Component end

port_domains(::DrumBrake) = (MechanicalRotational,)
component_inputs(::DrumBrake) = 1
is_linear(::DrumBrake) = false

# 토크 τ_b = F⁺ L tanh(4 ω / ω_thr) + b ω를 S 절점의 보존식에 더하고, 편미분
# ∂τ_b/∂ω = F⁺ L (4 / ω_thr) (1 − tanh²(4 ω / ω_thr)) + b를 Jacobian 대각에 더한다.
@inline function evaluate!(residual, jacobian, component::DrumBrake, view, point, mode)
    angular_velocity_rad_s = across(point, view, 1)
    actuation_force_N = input(point, view, 1)
    # 작동 힘이 양일 때만 마찰 토크가 생긴다.
    if actuation_force_N > 0
        engaged_force_N = actuation_force_N
    else
        engaged_force_N = 0.0
    end
    # tanh(4 ω / ω_thr)는 정지 근처에서 부호를 매끄럽게 바꾸는 쿨롱 마찰이다.
    tanh_factor = tanh(4 * angular_velocity_rad_s / component.threshold_velocity_rad_s)
    friction_torque_N_m = engaged_force_N * component.lever_arm_m * tanh_factor
    torque_N_m = friction_torque_N_m + component.viscous_N_m_s_rad * angular_velocity_rad_s
    # d tanh(a x)/dx = a (1 − tanh²(a x)), a = 4 / ω_thr.
    friction_slope = engaged_force_N * component.lever_arm_m * (4 / component.threshold_velocity_rad_s) *
        (1 - tanh_factor^2)
    slope_N_m_s_rad = friction_slope + component.viscous_N_m_s_rad
    add_flow!(residual, view, 1, torque_N_m)
    node = port_node(view, 1)
    add_jacobian!(jacobian, node, node, slope_N_m_s_rad)
    return nothing
end

"""
    BandBrake(; drum_radius_m=0.15, wrap_angle_rad=3π/2, friction_coefficient=0.3,
              viscous_N_m_s_rad=0.01, threshold_velocity_rad_s=0.01)

회전 포트 S 하나와 띠 장력 입력 F [N]을 가진 Simscape Band Brake다. 토크는 `DrumBrake`의 식을 따르고
팔은 L = (exp(μ φ) − 1) r_drum [m]이다 (r_drum은 드럼 반지름, φ는 감김 각, μ는 마찰 계수).
r_drum > 0, φ > 0, μ > 0, b ≥ 0, ω_thr > 0이며 모두 유한해야 한다.
"""
struct BandBrake <: DrumBrake
    lever_arm_m::Float64
    viscous_N_m_s_rad::Float64
    threshold_velocity_rad_s::Float64

    function BandBrake(; drum_radius_m=0.15, wrap_angle_rad=3 * pi / 2, friction_coefficient=0.3,
            viscous_N_m_s_rad=0.01, threshold_velocity_rad_s=0.01)
        drum_radius = finite_mechanical_parameter(drum_radius_m, :drum_radius_m)
        wrap_angle = finite_mechanical_parameter(wrap_angle_rad, :wrap_angle_rad)
        friction = finite_mechanical_parameter(friction_coefficient, :friction_coefficient)
        viscous = finite_mechanical_parameter(viscous_N_m_s_rad, :viscous_N_m_s_rad)
        threshold = finite_mechanical_parameter(threshold_velocity_rad_s, :threshold_velocity_rad_s)
        if drum_radius <= 0
            throw(ArgumentError("drum_radius_m must be positive"))
        end
        if wrap_angle <= 0
            throw(ArgumentError("wrap_angle_rad must be positive"))
        end
        if friction <= 0
            throw(ArgumentError("friction_coefficient must be positive"))
        end
        validate_brake_viscous_and_threshold(viscous, threshold)
        # 띠 마찰의 장력비 exp(μ φ) (Euler–Eytelwein 식)에서 팔을 구한다.
        lever_arm = (exp(friction * wrap_angle) - 1) * drum_radius
        return new(lever_arm, viscous, threshold)
    end
end

# 두 브레이크가 공유하는 점성 계수와 문턱 각속도의 검사다.
function validate_brake_viscous_and_threshold(viscous, threshold)
    if viscous < 0
        throw(ArgumentError("viscous_N_m_s_rad must be nonnegative"))
    end
    if threshold <= 0
        throw(ArgumentError("threshold_velocity_rad_s must be positive"))
    end
    return nothing
end

"""
    double_shoe_geometry(drum_radius_m, actuator_radius_m, pin_radius_m, pin_angle_rad,
                         shoe_start_angle_rad, shoe_end_angle_rad, friction_coefficient)

Simscape `double_shoe_brake.ssc`의 기하식으로 팔 L [m]과 자기 잠김 수준 λ를 `(L, λ)`로 반환한다.
θ_max = min(θ_s, π)로 두면 다음과 같다 (θ_s는 슈의 끝 각, θ_0은 시작 각).

    M_N = r_drum r_pin / sin θ_max (Δθ/2 − (sin 2θ_s − sin 2θ_0)/4),   Δθ = θ_s − θ_0
    a_T = r_drum² (cos θ_0 − cos θ_s) / sin θ_max
    c   = r_act + r_pin cos θ_pin
    M_F = μ r_drum / sin θ_max ((cos θ_0 − cos θ_s) r_drum + (cos 2θ_s − cos 2θ_0) r_pin / 4)
    λ   = μ (4 r_drum / r_pin (cos θ_0 − cos θ_s) + cos 2θ_s − cos 2θ_0) / (2Δθ − sin 2θ_s + sin 2θ_0)
    L   = μ a_T c (1 / (M_N − M_F) + 1 / (M_N + M_F))
"""
function double_shoe_geometry(drum_radius_m, actuator_radius_m, pin_radius_m, pin_angle_rad,
        shoe_start_angle_rad, shoe_end_angle_rad, friction_coefficient)
    drum_radius = drum_radius_m
    pin_radius = pin_radius_m
    friction = friction_coefficient
    start_angle = shoe_start_angle_rad
    end_angle = shoe_end_angle_rad
    maximum_angle = min(end_angle, pi)
    sine_maximum = sin(maximum_angle)
    cosine_span = cos(start_angle) - cos(end_angle)
    double_cosine_span = cos(2 * end_angle) - cos(2 * start_angle)
    double_sine_span = sin(2 * end_angle) - sin(2 * start_angle)
    angle_span = end_angle - start_angle
    # 슈 압력의 수직 모멘트 M_N, 마찰 모멘트 M_F [N·m 단위의 계수].
    normal_moment = drum_radius * pin_radius / sine_maximum * (angle_span / 2 - double_sine_span / 4)
    friction_moment = friction * drum_radius / sine_maximum *
        (cosine_span * drum_radius + double_cosine_span * pin_radius / 4)
    # a_T는 마찰력의 팔, c는 작동기에서 핀까지의 팔이다.
    tangential_arm = drum_radius^2 * cosine_span / sine_maximum
    cylinder_arm = actuator_radius_m + pin_radius * cos(pin_angle_rad)
    locking_level = friction * (4 * drum_radius / pin_radius * cosine_span + double_cosine_span) /
        (2 * angle_span - double_sine_span)
    lever_arm = friction * tangential_arm * cylinder_arm *
        (1 / (normal_moment - friction_moment) + 1 / (normal_moment + friction_moment))
    return lever_arm, locking_level
end

"""
    DoubleShoeBrake(; drum_radius_m=0.15, actuator_radius_m=0.1, pin_radius_m=0.125,
                    pin_angle_rad=π/12, shoe_start_angle_rad=π/36, shoe_end_angle_rad=2π/3,
                    friction_coefficient=0.3, viscous_N_m_s_rad=0.01, threshold_velocity_rad_s=0.01)

회전 포트 S 하나와 작동 힘 입력 F [N]을 가진 Simscape Double-Shoe Brake다. 토크는 `DrumBrake`의 식을 따르고
팔 L은 `double_shoe_geometry`의 식으로 구한다. 필드 `locking_level`은 자기 잠김 수준 λ다.
검사는 Simscape의 assert와 같다: r_drum, r_act, r_pin > 0, 0 ≤ θ_pin < π, 0 ≤ θ_0 < π − θ_pin,
0 < θ_s < π − θ_pin − θ_0, μ > 0, b ≥ 0, ω_thr > 0, λ < 1.
"""
struct DoubleShoeBrake <: DrumBrake
    lever_arm_m::Float64
    locking_level::Float64
    viscous_N_m_s_rad::Float64
    threshold_velocity_rad_s::Float64

    function DoubleShoeBrake(; drum_radius_m=0.15, actuator_radius_m=0.1, pin_radius_m=0.125,
            pin_angle_rad=pi / 12, shoe_start_angle_rad=pi / 36, shoe_end_angle_rad=2 * pi / 3,
            friction_coefficient=0.3, viscous_N_m_s_rad=0.01, threshold_velocity_rad_s=0.01)
        drum_radius = finite_mechanical_parameter(drum_radius_m, :drum_radius_m)
        actuator_radius = finite_mechanical_parameter(actuator_radius_m, :actuator_radius_m)
        pin_radius = finite_mechanical_parameter(pin_radius_m, :pin_radius_m)
        pin_angle = finite_mechanical_parameter(pin_angle_rad, :pin_angle_rad)
        start_angle = finite_mechanical_parameter(shoe_start_angle_rad, :shoe_start_angle_rad)
        end_angle = finite_mechanical_parameter(shoe_end_angle_rad, :shoe_end_angle_rad)
        friction = finite_mechanical_parameter(friction_coefficient, :friction_coefficient)
        viscous = finite_mechanical_parameter(viscous_N_m_s_rad, :viscous_N_m_s_rad)
        threshold = finite_mechanical_parameter(threshold_velocity_rad_s, :threshold_velocity_rad_s)
        if drum_radius <= 0
            throw(ArgumentError("drum_radius_m must be positive"))
        end
        if actuator_radius <= 0
            throw(ArgumentError("actuator_radius_m must be positive"))
        end
        if pin_radius <= 0
            throw(ArgumentError("pin_radius_m must be positive"))
        end
        if pin_angle < 0 || pin_angle >= pi
            throw(ArgumentError("pin_angle_rad must be in [0, π)"))
        end
        if start_angle < 0 || start_angle >= pi - pin_angle
            throw(ArgumentError("shoe_start_angle_rad must be in [0, π − pin_angle_rad)"))
        end
        if end_angle <= 0 || end_angle >= pi - pin_angle - start_angle
            throw(ArgumentError("shoe_end_angle_rad must be in (0, π − pin_angle_rad − shoe_start_angle_rad)"))
        end
        if friction <= 0
            throw(ArgumentError("friction_coefficient must be positive"))
        end
        validate_brake_viscous_and_threshold(viscous, threshold)
        lever_arm, locking_level = double_shoe_geometry(drum_radius, actuator_radius, pin_radius, pin_angle,
            start_angle, end_angle, friction)
        if locking_level >= 1
            throw(ArgumentError("double-shoe brake is self-locking (locking level must be below 1)"))
        end
        return new(lever_arm, locking_level, viscous, threshold)
    end
end
