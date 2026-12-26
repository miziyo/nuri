# Driveline의 비가 바뀌는 연결 2종 (Variable Ratio Transmission, Universal Joint)을 조립한다.
#
# 두 블록 모두 순간 속도비 r로 B와 F를 잇는다. 이상 구속 ω_B = r ω_F는 r이 시간이나 각도에 따라 바뀔 때
# 종속 상태의 시간 미분을 요구한다. 그래서 연결부에 비틀림 유연성 (강성 k, 감쇠 c)을 두고
# 미끄럼 w = ω_B − r ω_F를 적분한다 (Simscape의 유연성 선택지와 같은 꼴).
#
#   dδ/dt = ω_B − r ω_F,  τ = k δ + c (ω_B − r ω_F)
#   B로 들어가는 토크 q_B = τ,  F로 들어가는 토크 q_F = −r τ
#
# 일률 τ ω_B − r τ ω_F = τ w는 유연부에 저장되거나 감쇠로 사라진다. 이상 전달에는 손실이 없다.

# 미끄럼 w = ω_B − r ω_F와 토크 τ로 두 포트의 흐름량과 편미분을 조립한다.
@inline function evaluate_ratio_coupling!(residual, jacobian, view, point, ratio, stiffness, damping, deflection)
    base_node = port_node(view, 1)
    follower_node = port_node(view, 2)
    slip_rad_s = across(point, view, 1) - ratio * across(point, view, 2)
    torque_N_m = stiffness * deflection + damping * slip_rad_s
    add_flow!(residual, view, 1, torque_N_m)
    add_flow!(residual, view, 2, -ratio * torque_N_m)
    # ∂τ/∂ω_B = c, ∂τ/∂ω_F = −c r.
    add_jacobian!(jacobian, base_node, base_node, damping)
    add_jacobian!(jacobian, base_node, follower_node, -damping * ratio)
    add_jacobian!(jacobian, follower_node, base_node, -ratio * damping)
    add_jacobian!(jacobian, follower_node, follower_node, ratio^2 * damping)
    return nothing
end

# 유연성 매개변수를 검사한다. 강성은 양수, 감쇠는 0 이상이다.
function checked_compliance(stiffness_N_m_rad, damping_N_m_s_rad)
    stiffness_N_m_rad = finite_mechanical_parameter(stiffness_N_m_rad, :stiffness_N_m_rad)
    if stiffness_N_m_rad <= 0
        throw(ArgumentError("stiffness_N_m_rad must be positive"))
    end
    damping_N_m_s_rad = finite_mechanical_parameter(damping_N_m_s_rad, :damping_N_m_s_rad)
    if damping_N_m_s_rad < 0
        throw(ArgumentError("damping_N_m_s_rad must be nonnegative"))
    end
    return stiffness_N_m_rad, damping_N_m_s_rad
end

"""
    VariableRatioTransmission(; ratio_threshold=0.01, stiffness_N_m_rad=5e5, damping_N_m_s_rad=5e3,
                              initial_deflection_rad=0, efficiency=1, power_threshold_W=0.001,
                              viscous_N_m_s_rad=[0, 0])

Simscape Driveline Variable Ratio Transmission. 포트는 (B, F), 입력 u₁은 기어비 g = ω_B / ω_F [무차원]다.
연결부 유연성 (`.ssc` 기본 k 5e5, c 5e3)으로 미끄럼 w = ω_B − g ω_F를 적분한다.
|g|이 문턱 g_th보다 작으면 연결을 끊는 가중 α로 g = 0 근처를 부드럽게 넘긴다 (`.ssc`와 같다):

    u = min(|g| / g_th, 1),  α = 3u² − 2u³
    dδ/dt = α w − (k / c) δ (1 − α)
    τ = α (k δ + c w),  q_B = τ,  q_F = −g τ [N·m]

α = 0이면 토크가 없고 δ는 시간 상수 c / k로 0에 돌아간다. `.ssc`의 상태 φ는 −δ다.

효율 η가 1보다 작으면 맞물림 손실을 F 쪽 토크에 준다. 일률 τ ω_B가 문턱 p_th보다 충분히 크면 F는 η배,
거꾸로 구동하면 1/η배의 토크를 받는다. 그 사이는 두 토크가 평균에서 같은 비율로 벌어진다 (Simscape 결과에서 찾은 식):

    q_F = −g τ (1 − λ s) / (1 + λ s),  λ = (1 − η) / (1 + η),  s = tanh(4 τ ω_B / p_th)

`viscous_N_m_s_rad`는 기준에 대한 B와 F의 점성 마찰 계수다.
"""
struct VariableRatioTransmission <: Component
    ratio_threshold::Float64
    stiffness_N_m_rad::Float64
    damping_N_m_s_rad::Float64
    initial_deflection_rad::Float64
    efficiency::Float64
    power_threshold_W::Float64
    viscous_N_m_s_rad::NTuple{2, Float64}

    function VariableRatioTransmission(; ratio_threshold=0.01, stiffness_N_m_rad=5e5, damping_N_m_s_rad=5e3,
                                       initial_deflection_rad=0, efficiency=1, power_threshold_W=0.001,
                                       viscous_N_m_s_rad=[0, 0])
        ratio_threshold = finite_mechanical_parameter(ratio_threshold, :ratio_threshold)
        if ratio_threshold <= 0
            throw(ArgumentError("ratio_threshold must be positive"))
        end
        stiffness_N_m_rad, damping_N_m_s_rad = checked_compliance(stiffness_N_m_rad, damping_N_m_s_rad)
        if damping_N_m_s_rad <= 0
            throw(ArgumentError("damping_N_m_s_rad must be positive"))
        end
        initial_deflection_rad = finite_mechanical_parameter(initial_deflection_rad, :initial_deflection_rad)
        efficiency = finite_mechanical_parameter(efficiency, :efficiency)
        if efficiency <= 0 || efficiency > 1
            throw(ArgumentError("efficiency must be in (0, 1]"))
        end
        power_threshold_W = finite_mechanical_parameter(power_threshold_W, :power_threshold_W)
        if power_threshold_W <= 0
            throw(ArgumentError("power_threshold_W must be positive"))
        end
        viscous = finite_mechanical_parameter.(Tuple(vec(collect(viscous_N_m_s_rad))), :viscous_N_m_s_rad)
        if length(viscous) != 2 || any(<(0), viscous)
            throw(ArgumentError("viscous_N_m_s_rad must be two nonnegative coefficients (B, F)"))
        end
        return new(ratio_threshold, stiffness_N_m_rad, damping_N_m_s_rad, initial_deflection_rad, efficiency,
            power_threshold_W, viscous)
    end
end

port_domains(::VariableRatioTransmission) = (MechanicalRotational, MechanicalRotational)
component_states(::VariableRatioTransmission) = 1
component_inputs(::VariableRatioTransmission) = 1
is_linear(::VariableRatioTransmission) = false
# 상태 미분 dδ/dt의 ∂/∂ω_F = −α g가 입력에 따라 바뀐다.
has_state_dependent_coefficients(::VariableRatioTransmission) = true
initial_states(component::VariableRatioTransmission) = [component.initial_deflection_rad]

"""
    transmission_engagement(component, ratio)

기어비 g의 연결 가중 α = 3u² − 2u³ (u = min(|g| / g_th, 1))를 반환한다.
"""
@inline function transmission_engagement(component::VariableRatioTransmission, ratio)
    fraction = min(abs(ratio) / component.ratio_threshold, 1.0)
    return fraction^2 * (3 - 2 * fraction)
end

@inline function evaluate!(residual, jacobian, component::VariableRatioTransmission, view, point, mode)
    ratio = input(point, view, 1)
    engagement = transmission_engagement(component, ratio)
    for index in 1:2
        viscous = component.viscous_N_m_s_rad[index]
        add_flow!(residual, view, index, viscous * across(point, view, index))
        add_jacobian!(jacobian, port_node(view, index), port_node(view, index), viscous)
    end
    stiffness = engagement * component.stiffness_N_m_rad
    damping = engagement * component.damping_N_m_s_rad
    if component.efficiency < 1
        stamp_ratio_mesh_loss!(residual, jacobian, component, view, point, ratio, stiffness, damping)
    end
    return evaluate_ratio_coupling!(residual, jacobian, view, point, ratio, stiffness, damping, state(point, view, 1))
end

# 이상 전달의 q_F = −g τ에 손실 몫 g τ (1 − f)를 더한다. f = (1 − λ s) / (1 + λ s)다.
@inline function stamp_ratio_mesh_loss!(residual, jacobian, component, view, point, ratio, stiffness, damping)
    base_node = port_node(view, 1)
    follower_node = port_node(view, 2)
    base_speed_rad_s = across(point, view, 1)
    torque_N_m = stiffness * state(point, view, 1) + damping * (base_speed_rad_s - ratio * across(point, view, 2))
    loss_ratio = (1 - component.efficiency) / (1 + component.efficiency)
    sharpness = 4 / component.power_threshold_W
    transition = tanh(sharpness * torque_N_m * base_speed_rad_s)
    factor = 2 * loss_ratio * transition / (1 + loss_ratio * transition)
    # d(1 − f)/dx, x = 4 τ ω_B / p_th.
    slope = 2 * loss_ratio * (1 - transition^2) / (1 + loss_ratio * transition)^2
    per_torque = ratio * (factor + torque_N_m * slope * sharpness * base_speed_rad_s)
    per_speed = ratio * torque_N_m^2 * slope * sharpness
    add_flow!(residual, view, 2, ratio * torque_N_m * factor)
    add_jacobian!(jacobian, follower_node, base_node, per_torque * damping + per_speed)
    add_jacobian!(jacobian, follower_node, follower_node, -per_torque * damping * ratio)
    return nothing
end

@inline function state_derivatives!(dx, component::VariableRatioTransmission, view, point, mode)
    ratio = input(point, view, 1)
    engagement = transmission_engagement(component, ratio)
    slip_rad_s = across(point, view, 1) - ratio * across(point, view, 2)
    relaxation_per_s = component.stiffness_N_m_rad / component.damping_N_m_s_rad
    dx[view.states[1]] = engagement * slip_rad_s - relaxation_per_s * state(point, view, 1) * (1 - engagement)
    return nothing
end

"""
    UniversalJoint(; maximum_bend_angle_rad=π/4, initial_angle_rad=0, stiffness_N_m_rad=1e6,
                   damping_N_m_s_rad=1e3, initial_torque_N_m=0)

Simscape Driveline Universal Joint (카르단 조인트). 포트는 (B, F), 입력 u₁은 굽힘각 A [rad]다.
A는 ±A_max로 자른다 (0 < A_max < π/2). B축 회전각 θ_B로 속도비는

    r = ω_F / ω_B = cos A / (1 − sin²A cos²θ_B)

이다 (`.ssc`와 같다). `.ssc`의 기본값은 강체 연결이지만 이 구속은 상태 θ_B에 비선형이라 회로망 풀이기가
다루지 못한다. 그래서 `.ssc`의 유연성 선택지 (k 1e6, b 1e3)를 항상 쓴다:

    dθ_B/dt = ω_B,  dδ/dt = ω_F − r ω_B,  τ = k δ + b (ω_F − r ω_B)
    F로 들어가는 토크 q_F = τ,  B로 들어가는 토크 q_B = −r τ

상태는 (θ_B, δ)이고 처음 δ = τ₀ / k다.
"""
struct UniversalJoint <: Component
    maximum_bend_angle_rad::Float64
    initial_angle_rad::Float64
    stiffness_N_m_rad::Float64
    damping_N_m_s_rad::Float64
    initial_torque_N_m::Float64

    function UniversalJoint(; maximum_bend_angle_rad=pi / 4, initial_angle_rad=0, stiffness_N_m_rad=1e6,
                            damping_N_m_s_rad=1e3, initial_torque_N_m=0)
        maximum_bend_angle_rad = finite_mechanical_parameter(maximum_bend_angle_rad, :maximum_bend_angle_rad)
        if maximum_bend_angle_rad <= 0 || maximum_bend_angle_rad >= pi / 2
            throw(ArgumentError("maximum_bend_angle_rad must be in (0, π/2)"))
        end
        initial_angle_rad = finite_mechanical_parameter(initial_angle_rad, :initial_angle_rad)
        stiffness_N_m_rad, damping_N_m_s_rad = checked_compliance(stiffness_N_m_rad, damping_N_m_s_rad)
        initial_torque_N_m = finite_mechanical_parameter(initial_torque_N_m, :initial_torque_N_m)
        return new(maximum_bend_angle_rad, initial_angle_rad, stiffness_N_m_rad, damping_N_m_s_rad,
            initial_torque_N_m)
    end
end

port_domains(::UniversalJoint) = (MechanicalRotational, MechanicalRotational)
component_states(::UniversalJoint) = 2
component_inputs(::UniversalJoint) = 1
is_linear(::UniversalJoint) = false
has_state_dependent_coefficients(::UniversalJoint) = true
function initial_states(component::UniversalJoint)
    return [component.initial_angle_rad, component.initial_torque_N_m / component.stiffness_N_m_rad]
end

"""
    universal_joint_ratio(bend_angle_rad, base_angle_rad)

카르단 조인트의 속도비 r = ω_F / ω_B = cos A / (1 − sin²A cos²θ_B)를 반환한다.
"""
@inline function universal_joint_ratio(bend_angle_rad, base_angle_rad)
    sine_bend = sin(bend_angle_rad)
    cosine_base = cos(base_angle_rad)
    return cos(bend_angle_rad) / (1 - sine_bend^2 * cosine_base^2)
end

@inline function universal_joint_ratio(component::UniversalJoint, view, point)
    limit = component.maximum_bend_angle_rad
    bend_angle_rad = clamp(input(point, view, 1), -limit, limit)
    return universal_joint_ratio(bend_angle_rad, state(point, view, 1))
end

@inline function evaluate!(residual, jacobian, component::UniversalJoint, view, point, mode)
    ratio = universal_joint_ratio(component, view, point)
    base_node = port_node(view, 1)
    follower_node = port_node(view, 2)
    damping = component.damping_N_m_s_rad
    slip_rad_s = across(point, view, 2) - ratio * across(point, view, 1)
    torque_N_m = component.stiffness_N_m_rad * state(point, view, 2) + damping * slip_rad_s
    add_flow!(residual, view, 2, torque_N_m)
    add_flow!(residual, view, 1, -ratio * torque_N_m)
    # ∂τ/∂ω_F = b, ∂τ/∂ω_B = −b r.
    add_jacobian!(jacobian, follower_node, follower_node, damping)
    add_jacobian!(jacobian, follower_node, base_node, -damping * ratio)
    add_jacobian!(jacobian, base_node, follower_node, -ratio * damping)
    add_jacobian!(jacobian, base_node, base_node, ratio^2 * damping)
    return nothing
end

@inline function state_derivatives!(dx, component::UniversalJoint, view, point, mode)
    ratio = universal_joint_ratio(component, view, point)
    base_velocity_rad_s = across(point, view, 1)
    dx[view.states[1]] = base_velocity_rad_s
    dx[view.states[2]] = across(point, view, 2) - ratio * base_velocity_rad_s
    return nothing
end
