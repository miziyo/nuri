# Driveline Belt Pulley: 회전 축 S와 벨트 두 끝 A, B (병진), 풀리 중심 C (병진)를 잇는다.
# 보호 `.sscp`라 문서 식과 PC MATLAB 탐침 (2026-12-22)을 따른다.

"""
    BeltPulley(; radius_m=0.15, direction=:opposite, damping_N_m_s_rad=0.001, friction=:ideal,
               friction_coefficient=0.5, static_coefficient=0.5, kinetic_coefficient=0.42, wrap_angle_deg=180,
               velocity_threshold_m_s=1e-3)

Simscape Driveline Belt Pulley (평벨트). 포트는 (S 축 회전, A 벨트 끝, B 벨트 끝, C 풀리 중심)이다.
β = +1 (두 끝이 같은 방향, direction=:same) 또는 −1 (반대 방향, :opposite)이다. 내부 미지수는 장력 F_A, F_B [N]
(그리고 마찰 모델이면 미끄럼 속도 V_rel [m/s])이고

    −β V_A = V_C − R ω − β V_rel,   V_B = V_C + R ω + β V_rel
    q_A = F_A,  q_B = F_B,  q_S = −R (β F_A + F_B) + b ω,  q_C = β F_A − F_B

이다 (q는 부품이 포트에서 받는 흐름, 일률 보존에서 나온다. 장력이 양이면 끝을 풀리 쪽으로 당긴다).

- friction=:ideal: 미끄럼이 없다 (V_rel = 0).
- friction=:continuous: 캡스턴 식 −β F_A = F_B exp(−β sgn(F_B) μ_s θ),  μ_s = μ tanh(4 V_rel / v_th).
- friction=:modal: 고착·미끄럼 두 모드 (MATLAB 탐침). 끝 장력 T_A = −β F_A, T_B = F_B, 큰 장력 T_max로
  고착 (V_rel = 0)은 |T_A − T_B| ≤ T_max (1 − e^(−μ_s θ))까지 버틴다. 미끄럼은
  T_A − T_B = s (μ_k / μ_s) T_max (1 − e^(−μ_s θ))이고 s = −β sgn(V_rel)이다 (s = +1이면 T_max = T_A).
  V_rel이 0을 지나면 다시 고착한다. 모드는 1 고착, 2 미끄럼 s = +1, 3 미끄럼 s = −1이다.

원심력, 풀리 관성, 장력 검사, 장력이 음일 때 (압축)의 Modal 미끄럼은 아직 없다.
장력이 모두 0이면 마찰 모델의 V_rel이 정해지지 않으므로 미리 당겨 둔다.
"""
struct BeltPulley <: Component
    radius_m::Float64
    direction::Float64
    damping_N_m_s_rad::Float64
    continuous::Bool
    modal::Bool
    friction_coefficient::Float64
    static_coefficient::Float64
    kinetic_coefficient::Float64
    wrap_angle_rad::Float64
    velocity_threshold_m_s::Float64

    function BeltPulley(; radius_m=0.15, direction=:opposite, damping_N_m_s_rad=0.001, friction=:ideal,
                        friction_coefficient=0.5, static_coefficient=0.5, kinetic_coefficient=0.42,
                        wrap_angle_deg=180, velocity_threshold_m_s=1e-3)
        if direction ∉ (:same, :opposite)
            throw(ArgumentError("direction must be :same or :opposite"))
        end
        if friction ∉ (:ideal, :continuous, :modal)
            throw(ArgumentError("friction must be :ideal, :continuous or :modal"))
        end
        static = checked_positive_parameter(static_coefficient, :static_coefficient)
        kinetic = checked_positive_parameter(kinetic_coefficient, :kinetic_coefficient)
        if kinetic > static
            throw(ArgumentError("kinetic_coefficient must not exceed static_coefficient"))
        end
        return new(checked_positive_parameter(radius_m, :radius_m), direction == :same ? 1.0 : -1.0,
            checked_nonnegative_parameter(damping_N_m_s_rad, :damping_N_m_s_rad), friction == :continuous,
            friction == :modal, checked_nonnegative_parameter(friction_coefficient, :friction_coefficient), static,
            kinetic,
            deg2rad(checked_positive_parameter(wrap_angle_deg, :wrap_angle_deg)),
            checked_positive_parameter(velocity_threshold_m_s, :velocity_threshold_m_s))
    end
end

port_domains(::BeltPulley) = (MechanicalRotational, MechanicalTranslational, MechanicalTranslational,
                              MechanicalTranslational)
component_internals(pulley::BeltPulley) = pulley.continuous || pulley.modal ? 3 : 2
is_linear(pulley::BeltPulley) = !pulley.continuous && !pulley.modal
component_guards(pulley::BeltPulley) = pulley.modal ? 1 : 0
guard_directions(pulley::BeltPulley) = pulley.modal ? (1,) : ()

const BELT_PULLEY_LOCKED = 1
const BELT_PULLEY_SLIP_POSITIVE = 2
const BELT_PULLEY_SLIP_NEGATIVE = 3

# 미끄럼이 멈추는 감시 함수의 문턱 [m/s]. 사건 직후 다시 검사할 때 V_rel ≈ 1e-14가 다시 고착으로 보내지 않게 한다.
const BELT_PULLEY_SLIP_ROUNDING_M_S = 1e-12

initial_mode(::BeltPulley) = BELT_PULLEY_LOCKED
rechecks_after_event(pulley::BeltPulley) = pulley.modal

"""
    belt_capstan_ratio(pulley, slip_m_s, tension_b_N)

캡스턴 비 E = exp(−β sgn(F_B) μ_s θ)와 ∂E/∂V_rel을 반환한다 (μ_s = μ tanh(4 V_rel / v_th)).
"""
function belt_capstan_ratio(pulley::BeltPulley, slip_m_s, tension_b_N)
    tension_sign = tension_b_N >= 0 ? 1.0 : -1.0
    smoothing = tanh(4 * slip_m_s / pulley.velocity_threshold_m_s)
    exponent_scale = -pulley.direction * tension_sign * pulley.friction_coefficient * pulley.wrap_angle_rad
    ratio = exp(exponent_scale * smoothing)
    slope = ratio * exponent_scale * 4 * (1 - smoothing^2) / pulley.velocity_threshold_m_s
    return ratio, slope
end

@inline function evaluate!(residual, jacobian, pulley::BeltPulley, view, point, mode)
    beta = pulley.direction
    radius = pulley.radius_m
    tension_a = internal(point, view, 1)
    tension_b = internal(point, view, 2)
    shaft = port_node(view, 1)
    end_a = port_node(view, 2)
    end_b = port_node(view, 3)
    center = port_node(view, 4)
    column_a = view.internals[1]
    column_b = view.internals[2]
    # 포트 흐름: 장력과 축 토크, 중심 힘.
    add_flow!(residual, view, 2, tension_a)
    add_flow!(residual, view, 3, tension_b)
    add_flow!(residual, view, 1, -radius * (beta * tension_a + tension_b))
    add_flow!(residual, view, 4, beta * tension_a - tension_b)
    add_jacobian!(jacobian, end_a, column_a, 1.0)
    add_jacobian!(jacobian, end_b, column_b, 1.0)
    add_jacobian!(jacobian, shaft, column_a, -radius * beta)
    add_jacobian!(jacobian, shaft, column_b, -radius)
    add_jacobian!(jacobian, center, column_a, beta)
    add_jacobian!(jacobian, center, column_b, -1.0)
    add_shaft_viscous!(residual, jacobian, view, point, 1, pulley.damping_N_m_s_rad)
    # 속도 구속: β V_A + V_C − R ω − β V_rel = 0,  V_B − V_C − R ω − β V_rel = 0.
    slip_m_s = pulley.continuous || pulley.modal ? internal(point, view, 3) : 0.0
    speed = across(point, view, 1)
    velocity_c = across(point, view, 4)
    add_equation!(residual, view, 1, beta * across(point, view, 2) + velocity_c - radius * speed - beta * slip_m_s)
    add_equation!(residual, view, 2, across(point, view, 3) - velocity_c - radius * speed - beta * slip_m_s)
    # 첫째 구속의 행 (내부 미지수 1과 같은 번호).
    row_a = view.internals[1]
    add_jacobian!(jacobian, row_a, end_a, beta)
    add_jacobian!(jacobian, row_a, center, 1.0)
    add_jacobian!(jacobian, row_a, shaft, -radius)
    # 둘째 구속의 행.
    row_b = view.internals[2]
    add_jacobian!(jacobian, row_b, end_b, 1.0)
    add_jacobian!(jacobian, row_b, center, -1.0)
    add_jacobian!(jacobian, row_b, shaft, -radius)
    if pulley.continuous || pulley.modal
        column_slip = view.internals[3]
        add_jacobian!(jacobian, row_a, column_slip, -beta)
        add_jacobian!(jacobian, row_b, column_slip, -beta)
    end
    if pulley.modal
        evaluate_modal_belt!(residual, jacobian, pulley, view, point, mode)
    end
    if pulley.continuous
        # 캡스턴: −β F_A − F_B E(V_rel) = 0.
        ratio, ratio_slope = belt_capstan_ratio(pulley, slip_m_s, tension_b)
        add_equation!(residual, view, 3, -beta * tension_a - tension_b * ratio)
        row_slip = view.internals[3]
        add_jacobian!(jacobian, row_slip, column_a, -beta)
        add_jacobian!(jacobian, row_slip, column_b, -ratio)
        add_jacobian!(jacobian, row_slip, column_slip, -tension_b * ratio_slope)
    end
    return nothing
end

# Modal 마찰의 셋째 식: 고착은 V_rel = 0, 미끄럼은 T_A − T_B = s κ T_max (1 − e^(−μ_s θ)) (κ = μ_k / μ_s).
function evaluate_modal_belt!(residual, jacobian, pulley::BeltPulley, view, point, mode)
    beta = pulley.direction
    row = view.internals[3]
    column_a = view.internals[1]
    column_b = view.internals[2]
    if mode == BELT_PULLEY_LOCKED
        add_equation!(residual, view, 3, internal(point, view, 3))
        add_jacobian!(jacobian, row, row, 1.0)
        return nothing
    end
    capacity = pulley.kinetic_coefficient / pulley.static_coefficient *
               (1 - exp(-pulley.static_coefficient * pulley.wrap_angle_rad))
    tension_a = -beta * internal(point, view, 1)
    tension_b = internal(point, view, 2)
    if mode == BELT_PULLEY_SLIP_POSITIVE
        # T_A (1 − c) − T_B = 0.
        add_equation!(residual, view, 3, tension_a * (1 - capacity) - tension_b)
        add_jacobian!(jacobian, row, column_a, -beta * (1 - capacity))
        add_jacobian!(jacobian, row, column_b, -1.0)
    else
        # T_A − T_B (1 − c) = 0.
        add_equation!(residual, view, 3, tension_a - tension_b * (1 - capacity))
        add_jacobian!(jacobian, row, column_a, -beta)
        add_jacobian!(jacobian, row, column_b, -(1 - capacity))
    end
    return nothing
end

"""
    belt_modal_guard(pulley, mode, tension_a_N, tension_b_N, slip_m_s)

Modal 감시 함수. 고착: |T_A − T_B| − T_max (1 − e^(−μ_s θ)) (양이면 미끄럼 시작).
미끄럼: β s V_rel − ε (양이면 V_rel이 0을 지나 고착, ε = 1e-12 m/s). T_A = −β F_A, T_B = F_B다.
고착 직후 정지 마찰이 모자라면 사건 뒤 모드 정리가 바로 반대쪽 미끄럼으로 보낸다 (`rechecks_after_event`).
"""
function belt_modal_guard(pulley::BeltPulley, mode, tension_a_N, tension_b_N, slip_m_s)
    beta = pulley.direction
    end_a = -beta * tension_a_N
    end_b = tension_b_N
    if mode == BELT_PULLEY_LOCKED
        holding = max(end_a, end_b) * (1 - exp(-pulley.static_coefficient * pulley.wrap_angle_rad))
        return abs(end_a - end_b) - holding
    end
    direction = mode == BELT_PULLEY_SLIP_POSITIVE ? 1.0 : -1.0
    return beta * direction * slip_m_s - BELT_PULLEY_SLIP_ROUNDING_M_S
end

@inline function guards!(guard_values, pulley::BeltPulley, view, point, mode)
    if pulley.modal
        guard_values[view.guards[1]] = belt_modal_guard(pulley, mode, internal(point, view, 1),
            internal(point, view, 2), internal(point, view, 3))
    end
    return nothing
end

function next_mode(pulley::BeltPulley, mode, guard, view, point)
    if mode != BELT_PULLEY_LOCKED
        return BELT_PULLEY_LOCKED
    end
    end_a = -pulley.direction * internal(point, view, 1)
    end_b = internal(point, view, 2)
    return end_a > end_b ? BELT_PULLEY_SLIP_POSITIVE : BELT_PULLEY_SLIP_NEGATIVE
end
