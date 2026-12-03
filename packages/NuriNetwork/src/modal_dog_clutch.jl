# Simscape Driveline Dog Clutch의 "Dynamic modal" 모델을 회로망 부품 `ModalDogClutch`로 정의한다 (열 포트 없음).
# 변속 연결은 직선 보존 포트 S만이다 (Simscape도 이 모델에서 shift_linkage를 무시한다).
# 소스가 암호화되어 있어 법칙은 검은 상자 시험으로 정했다 (작업 040, prototypes/040-dog-clutch-modal/notes.md).
#
# 포트 H (허브, 1번), R (링 쪽 회전, 2번) 회전, S (3번) 직선 (한 포트, 땅 기준). 입력 없음, 출력 X 하나.
# 상태 X [m] 하나 (X′ = v_S). 내부 미지수 둘: τ [N·m] (H에 −τ, R에 +τ를 주는 흐름)와 q [N] (링 멈춤 반력).
# 결합 좌표 u = dir · X [m], 속도 차 Δω = ω_H − ω_R [rad/s]. dir = +1 (:positive) 또는 −1 (:negative).
#
# 모드는 정수 하나이고 회전 부분과 링 부분을 묶는다.
#
#   mode = rot + 3 (ring − 1),  1 ≤ mode ≤ 24
#
#   rot  (회전): 1 잠김 (Δω = 0), 2 풂 (τ = 0), 3 시험 (τ = −1, 충격량 되맞춤 계산에서만)
#   ring (링):   1 자유, 2 뒤 접촉 (v_S = 0), 3 앞 접촉 (v_S = 0),
#                4 막힘 (Δω > w), 5 막힘 (|Δω| ≤ w, u < gap + ov라 아직 결합 못 함), 6 막힘 (Δω < −w),
#                7 되맞춤 자유 (q = 0), 8 되맞춤 시험 (q = 1) (7, 8은 충격량 되맞춤 계산에서만)
#
# 감시 함수 7개 (방향 모두 +1). 모두 −1로 채운 뒤 아래에서 쓰는 것만 덮어쓴다.
#
#   | 모드                         | 감시 함수                                              |
#   | ring 1, rot ≠ 1 (풀린 자유)  | g1 = u − gap − ov.  g2 = −u (back_stop일 때만)         |
#   | ring 1, rot 1 (잠긴 자유)    | g2 = u − gap − h.  g7 = gap − u                        |
#   | ring 2 (뒤 접촉)             | g3 = dir q − f_tol                                     |
#   | ring 3 (앞 접촉)             | g3 = −dir q − f_tol.  g7 = gap − u                     |
#   | ring 4                       | g4 = gap − u.  g5 = w − Δω                             |
#   | ring 5                       | g4 = gap − u.  g1 = u − gap − ov.  g5 = Δω − w.  g6 = −Δω − w |
#   | ring 6                       | g4 = gap − u.  g6 = w + Δω                             |
#
# 속도 띠의 쪽 (ring 4, 5, 6)을 모드에 두는 이유: min(w ∓ Δω, u − gap − ov) 하나로 감시하면 링이 6 mm 둘레에서
# 떨 때 빈 사건이 9~11개 생긴다.
#
# 충격량 되맞춤은 두 경로 (channel)를 쓴다. 경로 1은 회전 잠김 (포트 H − R, 각운동량), 경로 2는 링 멈춤
# (포트 S − 땅, 링 운동량, 맞춤 위치는 상태 X)이다. 되맞춤 자유 모드와 시험 모드는 `reset_free_mode`와
# `reset_probe_mode`의 경로 판에 있다.

const MODAL_ROT_LOCKED = 1
const MODAL_ROT_FREE = 2
const MODAL_ROT_PROBE = 3

const MODAL_RING_FREE = 1
const MODAL_RING_BACK = 2
const MODAL_RING_FRONT = 3
const MODAL_RING_BLOCKED_POSITIVE = 4   # 막힘이고 Δω > w
const MODAL_RING_BLOCKED_SLOW = 5       # 막힘이고 |Δω| ≤ w (u < gap + ov라 아직 결합 못 함)
const MODAL_RING_BLOCKED_NEGATIVE = 6   # 막힘이고 Δω < −w
const MODAL_RING_RESET_FREE = 7
const MODAL_RING_RESET_PROBE = 8

# 충격량 되맞춤 경로 번호.
const MODAL_CHANNEL_ROTATION = 1
const MODAL_CHANNEL_RING = 2

"""
    ModalDogClutch(; engagement_threshold_rad_s=5 * 2π / 60, ring_hub_gap_m=0.003, tooth_height_m=0.01,
                   engagement_overlap_m=0.003, back_stop=true, engaged_viscous_N_s_m=100,
                   disengaged_viscous_N_s_m=50, velocity_tolerance_m_s=0.1, force_tolerance_N=0.001,
                   direction=:positive, block_stiffness_N_m=1e7, block_damping_N_s_m=300, initial_position_m=0)

Simscape Dog Clutch의 Dynamic modal 모델이다 (열 포트 없음, 변속 연결은 직선 보존 포트만).
포트는 (H, R, S)이고 H와 R은 회전, S는 직선 (한 포트, 땅 기준)이다. 입력은 없고 상태 X [m] 하나
(X′ = v_S, 처음값 `initial_position_m`), 출력은 X [m]다.

기호는 w = `engagement_threshold_rad_s` [rad/s], gap = `ring_hub_gap_m` [m], h = `tooth_height_m` [m],
ov = `engagement_overlap_m` [m], b_e = `engaged_viscous_N_s_m` [N·s/m], b_d = `disengaged_viscous_N_s_m` [N·s/m],
v_tol = `velocity_tolerance_m_s` [m/s], f_tol = `force_tolerance_N` [N], k_b = `block_stiffness_N_m` [N/m],
c_b = `block_damping_N_s_m` [N·s/m]다. dir = +1 (`:positive`) 또는 −1 (`:negative`)이고 결합 좌표 u = dir X [m],
u′ = dir v_S, 속도 차 Δω = ω_H − ω_R [rad/s]다. 내부 미지수는 τ [N·m] (H에 −τ, R에 +τ를 주는 흐름)와
q [N] (링 멈춤 반력, 포트 S 흐름에 더한다)다.

회전 법칙:

    잠김:  Δω = 0    (강체, 토크 제한 없음)
    풂:    τ = 0

링 법칙 (포트 S 흐름 = dir F_u + q):

    F_u = b u′                                (자유, 접촉)
    F_u = k_b (u − gap − ov) + c_b u′         (막힘. 링 점성 b는 없다)
    b = b_e (잠김), b_d (풂)
    자유와 막힘: q = 0.   접촉 (뒤, 앞): v_S = 0 (q는 반력)

막힘 힘은 양쪽 방향이다 (당기면 u < gap + ov로 들어간다). 막힘 동안 앞 멈춤은 없다.

멈춤은 반발 0인 충돌 멈춤이다. 뒤 멈춤은 u = 0 (`back_stop`일 때만), 앞 멈춤은 u = gap + h (잠김일 때만)다.
링이 멈춤에 닿으면 링 속도를 0으로 되맞추고 접촉 모드로 간다. 반력이 f_tol을 넘어 링을 떼면 링 속도를
±v_tol로 되맞춘다 (뒤에서 +dir v_tol, 앞에서 −dir v_tol).

전환:

    결합: 풀린 링이 u = gap + ov를 위로 지날 때 |Δω| ≤ w이면 잠김 (각운동량 보존 충격으로 Δω = 0). 아니면 막힘.
    막힘에서 결합: |Δω| ≤ w이고 u ≥ gap + ov일 때 (둘 다)
    막힘에서 풂: u < gap
    잠김에서 풂: u < gap (링은 자유가 된다)

모드는 mode = rot + 3 (ring − 1) (1 ≤ mode ≤ 24)이고 rot은 1 잠김, 2 풂, 3 시험, ring은 1 자유, 2 뒤 접촉,
3 앞 접촉, 4~6 막힘 (속도 띠 Δω > w, |Δω| ≤ w, Δω < −w), 7 되맞춤 자유, 8 되맞춤 시험이다. 감시 함수는
7개이고 이 파일 머리 주석의 표에 있다. 처음 모드는 `back_stop`이고 dir X(0) ≤ 0이면 (풂, 뒤 접촉), 그 밖에는
(풂, 자유)이며 시작 모드 정리가 나머지를 맞춘다. 정지한 링이 앞 멈춤 (dir · X(0) = gap + h)에 있고
속도 차가 |Δω| ≤ w이면 (잠김, 앞 접촉)에서 시작한다 (규칙 1).
처음 결합에서 속도 차가 있으면 운동량 보존으로 Δω = 0을 맞춘다 (`DogClutch`와 같다).

Jacobian: 회전 행은 잠김에서 ∂/∂ω_H = 1, ∂/∂ω_R = −1, 그 밖에서 ∂/∂τ = 1이고, 흐름은 H에 −τ, R에 +τ다.
S 마디는 ∂/∂v_S = b (막힘에서는 c_b), ∂/∂q = 1이다. q 행은 접촉에서 ∂/∂v_S = 1, 그 밖에서 ∂/∂q = 1이다.

검사 (모두 유한해야 한다. w는 Inf 허용): w > 0 (NaN 오류), gap > 0, ov > 0, ov < h, k_b > 0, c_b > 0, b_e ≥ 0,
b_d ≥ 0, v_tol ≥ 0, f_tol ≥ 0, 0 ≤ dir X(0) ≤ gap + h. `back_stop`은 Bool, `direction`은 `:positive` 또는
`:negative`다.
"""
struct ModalDogClutch <: Component
    engagement_threshold_rad_s::Float64
    ring_hub_gap_m::Float64
    tooth_height_m::Float64
    engagement_overlap_m::Float64
    back_stop::Bool
    engaged_viscous_N_s_m::Float64
    disengaged_viscous_N_s_m::Float64
    velocity_tolerance_m_s::Float64
    force_tolerance_N::Float64
    direction_sign::Float64
    block_stiffness_N_m::Float64
    block_damping_N_s_m::Float64
    initial_position_m::Float64

    function ModalDogClutch(; engagement_threshold_rad_s=5 * 2pi / 60, ring_hub_gap_m=0.003,
            tooth_height_m=0.01, engagement_overlap_m=0.003, back_stop=true, engaged_viscous_N_s_m=100,
            disengaged_viscous_N_s_m=50, velocity_tolerance_m_s=0.1, force_tolerance_N=0.001,
            direction=:positive, block_stiffness_N_m=1e7, block_damping_N_s_m=300, initial_position_m=0)
        if direction !== :positive && direction !== :negative
            throw(ArgumentError("direction must be :positive or :negative"))
        end
        if !isa(back_stop, Bool)
            throw(ArgumentError("back_stop must be true or false"))
        end

        # 속도 문턱 w는 Inf를 허용한다 (속도 조건 없음). NaN과 0 이하는 오류다.
        threshold = Float64(engagement_threshold_rad_s)
        if isnan(threshold)
            throw(ArgumentError("engagement_threshold_rad_s must not be NaN"))
        end
        if threshold <= 0
            throw(ArgumentError("engagement_threshold_rad_s must be positive"))
        end

        gap = backlash_positive_parameter(ring_hub_gap_m, :ring_hub_gap_m)
        height = finite_mechanical_parameter(tooth_height_m, :tooth_height_m)
        overlap = backlash_positive_parameter(engagement_overlap_m, :engagement_overlap_m)
        if overlap >= height
            throw(ArgumentError("engagement_overlap_m must be less than tooth_height_m"))
        end
        engaged_viscous = modal_dog_nonnegative_parameter(engaged_viscous_N_s_m, :engaged_viscous_N_s_m)
        disengaged_viscous = modal_dog_nonnegative_parameter(disengaged_viscous_N_s_m, :disengaged_viscous_N_s_m)
        velocity_tolerance = modal_dog_nonnegative_parameter(velocity_tolerance_m_s, :velocity_tolerance_m_s)
        force_tolerance = modal_dog_nonnegative_parameter(force_tolerance_N, :force_tolerance_N)
        block_stiffness = backlash_positive_parameter(block_stiffness_N_m, :block_stiffness_N_m)
        block_damping = backlash_positive_parameter(block_damping_N_s_m, :block_damping_N_s_m)

        if direction == :positive
            direction_sign = 1.0
        else
            direction_sign = -1.0
        end

        # 처음 결합 좌표 u0 = dir X0는 [0, gap + h] 안이어야 한다.
        initial_position = finite_mechanical_parameter(initial_position_m, :initial_position_m)
        initial_coupling = initial_position * direction_sign
        if initial_coupling < 0
            throw(ArgumentError("initial position must not be behind the back stop (dir * initial_position_m >= 0)"))
        end
        if initial_coupling > gap + height
            throw(ArgumentError("initial position must not pass the front stop (dir * initial_position_m <= gap + height)"))
        end
        return new(threshold, gap, height, overlap, back_stop, engaged_viscous, disengaged_viscous,
            velocity_tolerance, force_tolerance, direction_sign, block_stiffness, block_damping, initial_position)
    end
end

# 유한한 0 이상의 값인지 확인하고 Float64로 바꾼다.
function modal_dog_nonnegative_parameter(value, name)
    parameter = finite_mechanical_parameter(value, name)
    if parameter < 0
        throw(ArgumentError("$name must be nonnegative"))
    end
    return parameter
end

# ---------------------------------------------------------------------------------------------
# 모드 인코드와 디코드 (계산은 이 두 함수에서만 한다. 할당이 없다)
# ---------------------------------------------------------------------------------------------

"""
    modal_dog_mode(rot, ring)

회전 부분 rot (1 잠김, 2 풂, 3 시험)와 링 부분 ring (1~8)을 모드 하나로 묶는다.

    mode = rot + 3 (ring − 1)
"""
@inline function modal_dog_mode(rot, ring)
    return rot + 3 * (ring - 1)
end

"""
    modal_dog_mode_parts(mode)

모드에서 (rot, ring)을 꺼낸다. rot = mod(mode − 1, 3) + 1, ring = div(mode − 1, 3) + 1이다.
"""
@inline function modal_dog_mode_parts(mode)
    rot = mod(mode - 1, 3) + 1
    ring = div(mode - 1, 3) + 1
    return rot, ring
end

# 막힘 (ring 4, 5, 6)이면 참이다.
@inline function modal_dog_ring_blocked(ring)
    return ring >= MODAL_RING_BLOCKED_POSITIVE && ring <= MODAL_RING_BLOCKED_NEGATIVE
end

# ---------------------------------------------------------------------------------------------
# 부품 인터페이스
# ---------------------------------------------------------------------------------------------

port_domains(::ModalDogClutch) = (MechanicalRotational, MechanicalRotational, MechanicalTranslational)
component_inputs(::ModalDogClutch) = 0
component_outputs(::ModalDogClutch) = 1
component_states(::ModalDogClutch) = 1
component_internals(::ModalDogClutch) = 2
component_guards(::ModalDogClutch) = 7
guard_directions(::ModalDogClutch) = (1, 1, 1, 1, 1, 1, 1)
is_linear(::ModalDogClutch) = true
initial_states(component::ModalDogClutch) = [component.initial_position_m]
resets_while_settling(::ModalDogClutch) = true

# 처음 모드: back_stop이고 dir X(0) ≤ 0이면 (풂, 뒤 접촉), 그 밖에는 (풂, 자유)다. 시작 모드 정리가 나머지를 맞춘다.
function initial_mode(component::ModalDogClutch)
    if component.back_stop && component.direction_sign * component.initial_position_m <= 0
        return modal_dog_mode(MODAL_ROT_FREE, MODAL_RING_BACK)
    end
    return modal_dog_mode(MODAL_ROT_FREE, MODAL_RING_FREE)
end

# 결합 좌표 u = dir X [m].
@inline function modal_dog_coupling(component::ModalDogClutch, view, point)
    return component.direction_sign * state(point, view, 1)
end

"""
    reset_free_mode(component::ModalDogClutch, mode, channel)

되맞춤 계산의 자유 모드를 반환한다. 경로 1 (회전 잠김)이면 (rot 2, ring 그대로), 경로 2 (링 멈춤)이면
(rot 그대로, ring 7)이다. 경로를 쓰지 않는 2인자 판은 경로 1이다.
"""
function reset_free_mode(::ModalDogClutch, mode, channel)
    rot, ring = modal_dog_mode_parts(mode)
    if channel == MODAL_CHANNEL_ROTATION
        return modal_dog_mode(MODAL_ROT_FREE, ring)
    end
    return modal_dog_mode(rot, MODAL_RING_RESET_FREE)
end

reset_free_mode(component::ModalDogClutch, mode) = reset_free_mode(component, mode, MODAL_CHANNEL_ROTATION)

"""
    reset_probe_mode(component::ModalDogClutch, mode, channel)

되맞춤 계산의 시험 모드를 반환한다. 경로 1이면 (rot 3, ring 그대로: τ = −1), 경로 2이면
(rot 그대로, ring 8: q = 1)이다. 경로를 쓰지 않는 2인자 판은 경로 1이다.
"""
function reset_probe_mode(::ModalDogClutch, mode, channel)
    rot, ring = modal_dog_mode_parts(mode)
    if channel == MODAL_CHANNEL_ROTATION
        return modal_dog_mode(MODAL_ROT_PROBE, ring)
    end
    return modal_dog_mode(rot, MODAL_RING_RESET_PROBE)
end

reset_probe_mode(component::ModalDogClutch, mode) = reset_probe_mode(component, mode, MODAL_CHANNEL_ROTATION)

"""
    reset_channel_velocity(component::ModalDogClutch, channel, view, point)

경로 1이면 속도 차 Δω = ω_H − ω_R [rad/s], 경로 2이면 링 속도 v_S [m/s] (포트 3의 위치량)를 반환한다.
맞춤 위치를 넣는 상태는 두 경로 모두 X (기본값 `reset_channel_state` = 1)다.
"""
function reset_channel_velocity(::ModalDogClutch, channel, view, point)
    if channel == MODAL_CHANNEL_ROTATION
        return across_difference(point, view)
    end
    return across(point, view, 3)
end

"""
    evaluate!(residual, jacobian, component::ModalDogClutch, view, point, mode)

회전 행: 잠김 Δω = 0, 풂 τ = 0, 시험 τ + 1 = 0. H 마디에 −τ, R 마디에 +τ를 더한다.
링: S 마디에 dir F_u + q를 더하고, q 행은 접촉에서 v_S = 0, 되맞춤 시험에서 q − 1 = 0, 그 밖에서 q = 0이다.
F_u = b u′이고 막힘에서는 F_u = k_b (u − gap − ov) + c_b u′ (링 점성 b 없음)다.
"""
function evaluate!(residual, jacobian, component::ModalDogClutch, view, point, mode)
    rot, ring = modal_dog_mode_parts(mode)

    # 회전: H에 −τ, R에 +τ (DogClutch와 같다).
    torque = internal(point, view, 1)
    add_flow!(residual, view, 1, -torque)
    add_flow!(residual, view, 2, torque)
    stamp_internal_flow!(jacobian, view, 1, 2, 1, -1.0)
    torque_row = view.internals[1]
    if rot == MODAL_ROT_LOCKED
        add_equation!(residual, view, 1, across_difference(point, view))
        stamp_across_difference!(jacobian, view, 1, 1, 2)
    else
        target_torque = 0.0
        if rot == MODAL_ROT_PROBE
            target_torque = -1.0
        end
        add_equation!(residual, view, 1, torque - target_torque)
        add_jacobian!(jacobian, torque_row, torque_row, 1.0)
    end

    # 링: 포트 S 흐름 = dir F_u + q.
    ring_force = internal(point, view, 2)
    ring_row = view.internals[2]
    ring_node = port_node(view, 3)
    coupling = modal_dog_coupling(component, view, point)
    coupling_rate = component.direction_sign * across(point, view, 3)
    viscous = component.disengaged_viscous_N_s_m
    if rot == MODAL_ROT_LOCKED
        viscous = component.engaged_viscous_N_s_m
    end
    blocked = modal_dog_ring_blocked(ring)
    if blocked
        # 막힘에서는 링 점성이 없고 막힘 스프링과 감쇠만 있다 (시험 Q6).
        viscous = 0.0
    end
    axial_force = viscous * coupling_rate
    axial_slope = viscous
    if blocked
        block_depth = coupling - component.ring_hub_gap_m - component.engagement_overlap_m
        axial_force += component.block_stiffness_N_m * block_depth + component.block_damping_N_s_m * coupling_rate
        axial_slope += component.block_damping_N_s_m
    end
    add_flow!(residual, view, 3, component.direction_sign * axial_force + ring_force)
    # u′ = dir v_S이고 dir² = 1이라 ∂(dir F_u)/∂v_S = ∂F_u/∂u′다.
    add_jacobian!(jacobian, ring_node, ring_node, axial_slope)
    add_jacobian!(jacobian, ring_node, ring_row, 1.0)

    if ring == MODAL_RING_BACK || ring == MODAL_RING_FRONT
        add_equation!(residual, view, 2, across(point, view, 3))
        add_jacobian!(jacobian, ring_row, ring_node, 1.0)
    else
        target_force = 0.0
        if ring == MODAL_RING_RESET_PROBE
            target_force = 1.0
        end
        add_equation!(residual, view, 2, ring_force - target_force)
        add_jacobian!(jacobian, ring_row, ring_row, 1.0)
    end
    return nothing
end

# 상태 미분: X′ = v_S. 출력: X [m].
function state_derivatives!(dx, ::ModalDogClutch, view, point, mode)
    dx[view.states[1]] = across(point, view, 3)
    return nothing
end

function component_outputs!(y, ::ModalDogClutch, view, point, mode)
    y[view.outputs[1]] = state(point, view, 1)
    return nothing
end

# ---------------------------------------------------------------------------------------------
# 감시 함수
# ---------------------------------------------------------------------------------------------

"""
    guards!(g, component::ModalDogClutch, view, point, mode)

감시 함수 7개를 쓴다 (방향 모두 +1). u = dir X [m], Δω = ω_H − ω_R [rad/s], q는 링 멈춤 반력 [N]이다.
모두 −1로 채운 뒤 모드에 따라 아래를 덮어쓴다.

    ring 1, rot ≠ 1:  g1 = u − gap − ov,  g2 = −u (back_stop일 때만)
    ring 1, rot 1:    g2 = u − gap − h,   g7 = gap − u
    ring 2:           g3 = dir q − f_tol
    ring 3:           g3 = −dir q − f_tol,  g7 = gap − u
    ring 4:           g4 = gap − u,  g5 = w − Δω
    ring 5:           g4 = gap − u,  g1 = u − gap − ov,  g5 = Δω − w,  g6 = −Δω − w
    ring 6:           g4 = gap − u,  g6 = w + Δω
"""
function guards!(guard_values, component::ModalDogClutch, view, point, mode)
    rot, ring = modal_dog_mode_parts(mode)
    for i in 1:7
        guard_values[view.guards[i]] = -1.0
    end

    coupling = modal_dog_coupling(component, view, point)
    slip = across_difference(point, view)
    ring_force = internal(point, view, 2)
    gap = component.ring_hub_gap_m
    threshold = component.engagement_threshold_rad_s
    engage_position = gap + component.engagement_overlap_m

    if ring == MODAL_RING_FREE
        if rot == MODAL_ROT_LOCKED
            guard_values[view.guards[2]] = coupling - gap - component.tooth_height_m
            guard_values[view.guards[7]] = gap - coupling
        else
            guard_values[view.guards[1]] = coupling - engage_position
            if component.back_stop
                guard_values[view.guards[2]] = -coupling
            end
        end
    elseif ring == MODAL_RING_BACK
        # 뒤 접촉: 링을 밀어내는 반력이 문턱을 넘으면 떠난다 (부호는 시험 S4로 정했다).
        guard_values[view.guards[3]] = component.direction_sign * ring_force - component.force_tolerance_N
    elseif ring == MODAL_RING_FRONT
        guard_values[view.guards[3]] = -component.direction_sign * ring_force - component.force_tolerance_N
        guard_values[view.guards[7]] = gap - coupling
    elseif ring == MODAL_RING_BLOCKED_POSITIVE
        guard_values[view.guards[4]] = gap - coupling
        guard_values[view.guards[5]] = threshold - slip
    elseif ring == MODAL_RING_BLOCKED_SLOW
        guard_values[view.guards[4]] = gap - coupling
        guard_values[view.guards[1]] = coupling - engage_position
        guard_values[view.guards[5]] = slip - threshold
        guard_values[view.guards[6]] = -slip - threshold
    elseif ring == MODAL_RING_BLOCKED_NEGATIVE
        guard_values[view.guards[4]] = gap - coupling
        guard_values[view.guards[6]] = threshold + slip
    end
    return nothing
end

# ---------------------------------------------------------------------------------------------
# 모드 전환
# ---------------------------------------------------------------------------------------------

"""
    velocity_reset(component::ModalDogClutch, mode, guard, view, point)

충격량 되맞춤 요청 (새 모드, 목표 속도, 맞춤 위치 또는 `nothing`, 경로)를 반환한다. 아래 순서로 첫 조건이
맞는 것을 쓰고 맞는 것이 없으면 `nothing`이다. rate = u′ = dir v_S [m/s]이고 목표 속도는 경로 1에서 Δω [rad/s],
경로 2에서 v_S [m/s]다.

1. ring 1, rot ≠ 1, 감시 1, |Δω| ≤ w: 잠김 충격 → (모드 (1, 1), 0, `nothing`, 1).
   u ≥ (gap + h) − 2 · `eps(gap + h)`이고 rate == 0이면 모드는 (1, 3)이다. 실행 중 결합은
   u = gap + ov < gap + h에서 일어난다. Simscape는 위치를 그대로 비교하므로 단위 환산과 덧셈의
   반올림으로 같은 위치가 다르게 판정되지 않도록 2 ulp를 허용한다.
2. ring 4 또는 6, 감시 5 또는 6, u ≥ gap + ov: 막힘에서 결합 → ((1, 1), 0, `nothing`, 1)
3. ring 5, 감시 1: 막힘에서 결합 → ((1, 1), 0, `nothing`, 1)
4. ring 1, rot ≠ 1, 감시 2, rate < 0: 뒤 멈춤에 닿음 → ((rot, 2), 0, 0, 2)
5. ring 1, rot 1, 감시 2, rate > 0: 앞 멈춤에 닿음 → ((rot, 3), 0, dir (gap + h), 2)
6. ring 2, 감시 3: 뒤 멈춤을 떠남 → ((rot, 1), dir v_tol, 0, 2)
7. ring 3, 감시 3: 앞 멈춤을 떠남 → ((rot, 1), −dir v_tol, dir (gap + h), 2)

4, 5의 rate 조건과 6, 7의 위치 맞춤 이유: 접촉 중 반올림으로 X가 −4e-19가 되면 떠난 직후 g2 = −u가 이미
양수라 링이 바로 다시 닿는다. 떠날 때 위치를 경계에 맞추고, 충돌은 멈춤 쪽으로 움직일 때만 받는다.
"""
function velocity_reset(component::ModalDogClutch, mode, guard, view, point)
    rot, ring = modal_dog_mode_parts(mode)
    coupling = modal_dog_coupling(component, view, point)
    engage_position = component.ring_hub_gap_m + component.engagement_overlap_m
    locked_mode = modal_dog_mode(MODAL_ROT_LOCKED, MODAL_RING_FREE)

    # 결합: 각운동량 보존 충격 (경로 1).
    if ring == MODAL_RING_FREE && rot != MODAL_ROT_LOCKED && guard == 1
        if abs(across_difference(point, view)) <= component.engagement_threshold_rad_s
            front_stop_m = component.ring_hub_gap_m + component.tooth_height_m
            initial_rate_m_s = component.direction_sign * across(point, view, 3)
            # Simscape 시험 FN, FP, FT에서는 정지한 링이 앞 접촉에서 시작하고 반력이 떠남을 정한다.
            # 앞 접촉은 v_S = 0을 강제한다. 양의 rate는 규칙 5에서 충돌하고 음의 rate는 멈춤에서 멀어진다.
            if coupling >= front_stop_m - 2 * eps(front_stop_m) && initial_rate_m_s == 0
                front_contact_mode = modal_dog_mode(MODAL_ROT_LOCKED, MODAL_RING_FRONT)
                return (front_contact_mode, 0.0, nothing, MODAL_CHANNEL_ROTATION)
            end
            return (locked_mode, 0.0, nothing, MODAL_CHANNEL_ROTATION)
        end
    end
    if ring == MODAL_RING_BLOCKED_POSITIVE || ring == MODAL_RING_BLOCKED_NEGATIVE
        if (guard == 5 || guard == 6) && coupling >= engage_position
            return (locked_mode, 0.0, nothing, MODAL_CHANNEL_ROTATION)
        end
    end
    if ring == MODAL_RING_BLOCKED_SLOW && guard == 1
        return (locked_mode, 0.0, nothing, MODAL_CHANNEL_ROTATION)
    end

    # 링 멈춤 충돌과 떠남 (경로 2). 충돌은 멈춤 쪽으로 움직일 때만 받는다.
    rate = component.direction_sign * across(point, view, 3)
    front_position = component.direction_sign * (component.ring_hub_gap_m + component.tooth_height_m)
    if ring == MODAL_RING_FREE && rot != MODAL_ROT_LOCKED && guard == 2 && rate < 0
        return (modal_dog_mode(rot, MODAL_RING_BACK), 0.0, 0.0, MODAL_CHANNEL_RING)
    end
    if ring == MODAL_RING_FREE && rot == MODAL_ROT_LOCKED && guard == 2 && rate > 0
        return (modal_dog_mode(rot, MODAL_RING_FRONT), 0.0, front_position, MODAL_CHANNEL_RING)
    end
    if ring == MODAL_RING_BACK && guard == 3
        release_velocity = component.direction_sign * component.velocity_tolerance_m_s
        return (modal_dog_mode(rot, MODAL_RING_FREE), release_velocity, 0.0, MODAL_CHANNEL_RING)
    end
    if ring == MODAL_RING_FRONT && guard == 3
        release_velocity = -component.direction_sign * component.velocity_tolerance_m_s
        return (modal_dog_mode(rot, MODAL_RING_FREE), release_velocity, front_position, MODAL_CHANNEL_RING)
    end
    return nothing
end

"""
    next_mode(component::ModalDogClutch, mode, guard, view, point)

`velocity_reset`이 `nothing`일 때의 다음 모드를 반환한다.

- ring 1, rot ≠ 1, 감시 1 (결합 못 함): Δω > 0이면 (rot, 4), 그 밖에는 (rot, 6)
- ring 4, 5, 6, 감시 4: (rot, 1)
- ring 4 또는 6, 감시 5 또는 6 (u < gap + ov): (rot, 5)
- ring 5, 감시 5: (rot, 4). ring 5, 감시 6: (rot, 6)
- 감시 7: (2, 1) (결합에서 gap 아래: 풂)
- 그 밖: 모드를 바꾸지 않는다.
"""
function next_mode(component::ModalDogClutch, mode, guard, view, point)
    rot, ring = modal_dog_mode_parts(mode)
    if ring == MODAL_RING_FREE && rot != MODAL_ROT_LOCKED && guard == 1
        # 결합 못 함 (속도 차 큼): 막힘. 속도 띠의 쪽을 정한다.
        if across_difference(point, view) > 0
            return modal_dog_mode(rot, MODAL_RING_BLOCKED_POSITIVE)
        end
        return modal_dog_mode(rot, MODAL_RING_BLOCKED_NEGATIVE)
    end
    if modal_dog_ring_blocked(ring) && guard == 4
        return modal_dog_mode(rot, MODAL_RING_FREE)
    end
    if ring == MODAL_RING_BLOCKED_POSITIVE || ring == MODAL_RING_BLOCKED_NEGATIVE
        if guard == 5 || guard == 6
            # 속도 띠 안으로 들어왔지만 u < gap + ov라 아직 결합 못 함.
            return modal_dog_mode(rot, MODAL_RING_BLOCKED_SLOW)
        end
    end
    if ring == MODAL_RING_BLOCKED_SLOW && guard == 5
        return modal_dog_mode(rot, MODAL_RING_BLOCKED_POSITIVE)
    end
    if ring == MODAL_RING_BLOCKED_SLOW && guard == 6
        return modal_dog_mode(rot, MODAL_RING_BLOCKED_NEGATIVE)
    end
    if guard == 7
        return modal_dog_mode(MODAL_ROT_FREE, MODAL_RING_FREE)
    end
    return mode
end
