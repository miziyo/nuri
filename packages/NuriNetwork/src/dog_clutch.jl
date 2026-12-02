# Simscape Driveline Dog Clutch (Two-mode 모델)을 회전 포트 두 개의 회로망 부품으로 정의한다.
# 소스가 암호화되어 있어 법칙은 검은 상자 시험으로 정했다 (작업 038).
# 포트 H (허브, 1번)와 R (링, 2번), 입력 S 하나, 출력 X 하나, 내부 미지수 τ 하나 (상태 없음).
#
# 모드: 1 잠김 (ω_H − ω_R = 0), 2 풂 (τ = 0), 3 충격량 시험 (되맞춤 계산에서만, τ = −1).
# 감시 함수 셋 (방향 모두 +1):
#   풂 모드: 1은 w_thr − Δω, 2는 w_thr + Δω (Δω = ω_H − ω_R). 속도 띠 [−w_thr, w_thr]에 위나 아래에서
#            들어오는 순간을 잡는다. |Δω|에 대한 V 모양 함수 하나를 쓰면 한 걸음이 띠를 건너뛸 때
#            걸음 양 끝이 모두 음수라 교차를 놓친다.
#   잠김 모드: 3은 풂 조건이 참이면 양수다.
# 결합할 때는 운동량 보존 충격으로 Δω = 0으로 맞춘다 (impulse_reset.jl).
# 시작과 사건 뒤의 모드 정리에서도 이 되맞춤을 부르도록 `resets_while_settling`이 true다.

const DOG_CLUTCH_LOCKED_MODE = 1
const DOG_CLUTCH_FREE_MODE = 2
const DOG_CLUTCH_PROBE_MODE = 3

"""
    DogClutch(; model=:two_mode, linkage=:logic, engagement_threshold_rad_s=5 * 2pi / 60,
             ring_hub_gap_m=0.003, tooth_height_m=0.01, engagement_overlap_m=0.003)

회전 포트 (H, R)와 입력 S 하나, 출력 X 하나를 가진 Simscape Dog Clutch의 Two-mode 모델이다 (열 포트는 없다).
내부 미지수 τ [N·m]는 H에 주는 토크이고 R에는 −τ가 작용한다. 속도 차는 Δω = ω_H − ω_R [rad/s]다.

    잠김 (모드 1):  Δω = 0   (강체, 토크 제한 없음)
    풂   (모드 2):  τ = 0

결합 조건 E는 다음 둘이 모두 참일 때다.

    `linkage = :logic`:     S == 1 (정확히 1)           `linkage = :position`: z ≥ gap + overlap
    속도 조건:              |Δω| ≤ w_thr

`linkage = :position`에서 S는 변속 위치 z [m]다. 풂 조건은 논리에서 S == 0 (정확히 0), 위치에서 z < gap이다.
그 밖의 S 값에서는 지금 모드를 유지한다. 결합하면 운동량 보존 충격으로 Δω = 0으로 맞춘다.
시작 모드는 E가 참이면 잠김 (충격), 아니면 풂이다.

출력 X [논리는 무차원, 위치는 m]:

    논리:  잠김 1, 풂 0
    위치:  풂 min(max(z, 0), gap + overlap),  잠김 min(max(z, 0), gap + h)

w_thr = `engagement_threshold_rad_s` [rad/s] (기본값 5 rpm), gap = `ring_hub_gap_m` [m],
h = `tooth_height_m` [m], overlap = `engagement_overlap_m` [m]다.
검사는 w_thr > 0 (Inf 허용)이다. `linkage = :position`일 때만 gap > 0, overlap > 0, h > 0,
overlap < h이고 모두 유한해야 한다 (`linkage = :logic`은 위치 매개변수를 검사하지 않는다).
`model`은 `:two_mode`만 지원한다.
"""
struct DogClutch <: Component
    position_linkage::Bool
    engagement_threshold_rad_s::Float64
    ring_hub_gap_m::Float64
    tooth_height_m::Float64
    engagement_overlap_m::Float64

    function DogClutch(; model=:two_mode, linkage=:logic, engagement_threshold_rad_s=5 * 2pi / 60,
            ring_hub_gap_m=0.003, tooth_height_m=0.01, engagement_overlap_m=0.003)
        if model !== :two_mode
            throw(ArgumentError("only the two-mode Dog Clutch model is supported"))
        end
        if linkage !== :logic && linkage !== :position
            throw(ArgumentError("linkage must be :logic or :position"))
        end
        threshold = Float64(engagement_threshold_rad_s)
        if isnan(threshold) || threshold <= 0
            throw(ArgumentError("engagement_threshold_rad_s must be positive"))
        end
        gap = Float64(ring_hub_gap_m)
        height = Float64(tooth_height_m)
        overlap = Float64(engagement_overlap_m)
        position_linkage = linkage === :position
        if position_linkage
            gap = finite_mechanical_parameter(ring_hub_gap_m, :ring_hub_gap_m)
            height = finite_mechanical_parameter(tooth_height_m, :tooth_height_m)
            overlap = finite_mechanical_parameter(engagement_overlap_m, :engagement_overlap_m)
            if gap <= 0
                throw(ArgumentError("ring_hub_gap_m must be positive"))
            end
            if overlap <= 0
                throw(ArgumentError("engagement_overlap_m must be positive"))
            end
            if height <= 0
                throw(ArgumentError("tooth_height_m must be positive"))
            end
            if overlap >= height
                throw(ArgumentError("engagement_overlap_m must be less than tooth_height_m"))
            end
        end
        return new(position_linkage, threshold, gap, height, overlap)
    end
end

port_domains(::DogClutch) = (MechanicalRotational, MechanicalRotational)
component_inputs(::DogClutch) = 1
component_outputs(::DogClutch) = 1
component_internals(::DogClutch) = 1
component_guards(::DogClutch) = 3
guard_directions(::DogClutch) = (1, 1, 1)
is_linear(::DogClutch) = true
initial_mode(::DogClutch) = DOG_CLUTCH_FREE_MODE
reset_free_mode(::DogClutch, mode) = DOG_CLUTCH_FREE_MODE
reset_probe_mode(::DogClutch, mode) = DOG_CLUTCH_PROBE_MODE
resets_while_settling(::DogClutch) = true

# 속도 차 Δω = ω_H − ω_R [rad/s]다.
@inline function dog_clutch_slip(view, point)
    return across(point, view, 1) - across(point, view, 2)
end

# 입력 S가 결합을 허용하는지 반환한다. 논리는 S == 1, 위치는 z ≥ gap + overlap이다.
@inline function dog_clutch_signal_engages(component::DogClutch, signal)
    if component.position_linkage
        return signal >= component.ring_hub_gap_m + component.engagement_overlap_m
    end
    return signal == 1
end

# 결합 조건 E: 입력이 결합을 허용하고 |Δω| ≤ w_thr이다.
@inline function dog_clutch_can_engage(component::DogClutch, view, point)
    signal = input(point, view, 1)
    if !dog_clutch_signal_engages(component, signal)
        return false
    end
    return abs(dog_clutch_slip(view, point)) <= component.engagement_threshold_rad_s
end

# H → R 방향 흐름 q = −τ를 두 포트에 더한다. 잠김은 Δω = 0, 풂은 τ = 0, 시험은 τ = −1을 식으로 쓴다.
@inline function evaluate!(residual, jacobian, component::DogClutch, view, point, mode)
    torque_N_m = internal(point, view, 1)
    row = view.internals[1]
    add_flow!(residual, view, 1, -torque_N_m)
    add_flow!(residual, view, 2, torque_N_m)
    stamp_internal_flow!(jacobian, view, 1, 2, 1, -1.0)
    if mode == DOG_CLUTCH_LOCKED_MODE
        add_equation!(residual, view, 1, across(point, view, 1) - across(point, view, 2))
        stamp_across_difference!(jacobian, view, 1, 1, 2)
        return nothing
    end
    if mode == DOG_CLUTCH_PROBE_MODE
        target_torque_N_m = -1.0
    else
        target_torque_N_m = 0.0
    end
    add_equation!(residual, view, 1, torque_N_m - target_torque_N_m)
    add_jacobian!(jacobian, row, row, 1.0)
    return nothing
end

@inline function guards!(guard_values, component::DogClutch, view, point, mode)
    signal = input(point, view, 1)
    slip = dog_clutch_slip(view, point)
    threshold = component.engagement_threshold_rad_s
    if mode == DOG_CLUTCH_LOCKED_MODE
        # 잠김: 풂 조건이 참이면 감시 3이 양수다. 논리는 S == 0, 위치는 gap − z > 0이다.
        guard_values[view.guards[1]] = -1.0
        guard_values[view.guards[2]] = -1.0
        if component.position_linkage
            guard_values[view.guards[3]] = component.ring_hub_gap_m - signal
        elseif signal == 0
            guard_values[view.guards[3]] = 1.0
        else
            guard_values[view.guards[3]] = -1.0
        end
        return nothing
    end
    # 풂 (시험 모드 포함): 속도 띠에 위에서 (w_thr − Δω)나 아래에서 (w_thr + Δω) 들어오는 순간을 잡는다.
    upper_margin = threshold - slip
    lower_margin = threshold + slip
    if component.position_linkage
        position_margin = signal - component.ring_hub_gap_m - component.engagement_overlap_m
        guard_values[view.guards[1]] = min(upper_margin, position_margin)
        guard_values[view.guards[2]] = min(lower_margin, position_margin)
    elseif signal == 1
        guard_values[view.guards[1]] = upper_margin
        guard_values[view.guards[2]] = lower_margin
    else
        guard_values[view.guards[1]] = -1.0
        guard_values[view.guards[2]] = -1.0
    end
    guard_values[view.guards[3]] = -1.0
    return nothing
end

"""
    next_mode(component::DogClutch, mode, guard, view, point)

감시 함수 guard가 0을 지난 점 point의 값을 보고 다음 모드를 반환한다. 풂 모드의 감시 1, 2는 결합 조건
E (입력과 |Δω| ≤ w_thr)를 그 점에서 확인해 참이면 잠김 1, 거짓이면 모드를 그대로 둔다. 잠김 모드의
감시 3은 풂 2로 바꾼다 (되맞춤 없음).
"""
function next_mode(component::DogClutch, mode, guard, view, point)
    if mode == DOG_CLUTCH_FREE_MODE && guard <= 2 && dog_clutch_can_engage(component, view, point)
        return DOG_CLUTCH_LOCKED_MODE
    end
    if mode == DOG_CLUTCH_LOCKED_MODE && guard == 3
        return DOG_CLUTCH_FREE_MODE
    end
    return mode
end

"""
    velocity_reset(component::DogClutch, mode, guard, view, point)

풂 모드의 감시 1, 2에서 결합 조건 E가 참이면 `(1, 0.0, nothing)` (잠김, 목표 Δω = 0 [rad/s])을 반환한다.
그 밖은 `nothing`이다. 충격량은 운동량 보존으로 정한다 (`impulse_reset!`).
"""
function velocity_reset(component::DogClutch, mode, guard, view, point)
    if mode == DOG_CLUTCH_FREE_MODE && guard <= 2 && dog_clutch_can_engage(component, view, point)
        return (DOG_CLUTCH_LOCKED_MODE, 0.0, nothing)
    end
    return nothing
end

# 출력 X: 논리는 잠김 1, 풂 0. 위치는 z를 [0, 한계]로 자른 값이다 (한계는 풂 gap + overlap, 잠김 gap + h).
function component_outputs!(y, component::DogClutch, view, point, mode)
    if !component.position_linkage
        if mode == DOG_CLUTCH_LOCKED_MODE
            y[view.outputs[1]] = 1.0
        else
            y[view.outputs[1]] = 0.0
        end
        return nothing
    end
    position = max(input(point, view, 1), 0.0)
    if mode == DOG_CLUTCH_LOCKED_MODE
        limit = component.ring_hub_gap_m + component.tooth_height_m
    else
        limit = component.ring_hub_gap_m + component.engagement_overlap_m
    end
    y[view.outputs[1]] = min(position, limit)
    return nothing
end
