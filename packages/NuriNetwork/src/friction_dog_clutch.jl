# Simscape Driveline Dog Clutch의 "Friction clutch approximation" 모델을 회로망 부품 `FrictionDogClutch{L}`로 정의한다.
# L = :ps (변속 위치 신호 z [m]) 또는 :conserving (직선 보존 포트 S, 상태 X [m]). 열 포트는 없다.
# 소스가 암호화되어 있어 법칙은 검은 상자 시험으로 정했다 (작업 041, prototypes/041-dog-clutch-friction/notes.md).
#
# 마찰 클러치 핵심 (`FrictionClutch`, friction_clutches.jl)의 하위 타입이다. 마찰 한계만 결합 좌표 u [m]에 기댄다.
#
#   λ(u) = clamp((u − gap − ov) / (h − ov), 0, 1),   tK = λ T_max,   tP = 1.1 tK,   tM = −tP   [N·m]
#
# 모드는 정수 하나이고 클러치 모드 c와 연결 모드 l을 묶는다 (`ConeClutch{:conserving}`과 같은 방식).
#
#   mode = 10 l + (c + 1),   l = zone + 5 (speed − 1)
#
#   c (클러치 모드, 032와 같다): 1, −1 미끄럼 (τ = ±tK), 0 잠김, 2 자유, 3 시험.
#   zone (u의 구간): 1 뒤 멈춤 (u < 0, conserving이고 back_stop일 때만), 2 물러남 [0, gap]
#        (PS와 back_stop이 false이면 (−∞, gap]), 3 반쯤 (gap, gap + ov), 4 결합 [gap + ov, gap + h], 5 앞 멈춤 (u > gap + h).
#   speed (zone 3이고 conserving이고 ω_e가 유한일 때만 따라간다. 그 밖 1): 1 느림 (|Δω| ≤ ω_e),
#        2 빠름 (Δω > ω_e), 3 빠름 (Δω < −ω_e). 막힘 = zone 3이고 speed ≠ 1.
#
# PS도 한계의 꺾임 (u = gap + ov, gap + h)을 zone 경계에 둔다. 마찰이 생기는 전환에서만 사건 점의
# 미끄럼으로 잠김 또는 미끄럼 방향을 정한다 (035의 문턱 감시 함수를 쓰면 모드 정리가 끝없이 되풀이된다).
#
# 감시 함수 7개 (방향 1, 1, 1, 1, 1, 1, 0): 1 zone 아래 경계 − u, 2 u − zone 위 경계, 3, 4 속도 띠,
# 5, 6, 7 클러치 (한계는 지금 모드의 zone으로 계산한다). zone 1~3의 미끄럼 모드에서는 5~7을 끈다.
# 토크 ±tK = 0이라 방향은 결과에 영향이 없고, 반올림 미끄럼의 부호는 풀이 방법마다 다른 사건을 만든다.

const FRICTION_DOG_ZONE_BACK = 1
const FRICTION_DOG_ZONE_RETRACTED = 2
const FRICTION_DOG_ZONE_PARTIAL = 3
const FRICTION_DOG_ZONE_ENGAGED = 4
const FRICTION_DOG_ZONE_FRONT = 5

const FRICTION_DOG_SPEED_SLOW = 1
const FRICTION_DOG_SPEED_FAST_POSITIVE = 2
const FRICTION_DOG_SPEED_FAST_NEGATIVE = 3

# 정지 마찰 한계는 운동 마찰 한계의 1.1배다 (시험 G3, G6).
const FRICTION_DOG_STATIC_RATIO = 1.1

# 반올림 수준의 미끄럼 기준 (`settled_mode`와 같은 1e-12).
const FRICTION_DOG_SMALL_SLIP = 1e-12

"""
    FrictionDogClutch(; shift_linkage=:ps, max_torque_N_m=1000, mean_radius_m=0.05, ring_hub_gap_m=0.003,
                      tooth_height_m=0.01, engagement_overlap_m=0.003, initial_engaged=false, back_stop=true,
                      stop_stiffness_N_m=1e6, stop_damping_N_s_m=1e3, linkage_viscous_N_s_m=100,
                      engagement_speed_rad_s=Inf, direction=:positive, initial_position_m=0)

Simscape Dog Clutch의 Friction clutch approximation 모델이다 (열 포트 없음). 회전 포트 H (허브, 1번)와 R (링, 2번) 사이를
마찰 클러치 핵심 (`FrictionClutch`)으로 잇는다. 내부 미지수 τ [N·m]는 H에 주는 토크이고 (H → R 흐름 −τ),
미끄럼은 S = ω_R − ω_H [rad/s]다. 기호는 T_max = `max_torque_N_m`, gap = `ring_hub_gap_m`, h = `tooth_height_m`,
ov = `engagement_overlap_m`이고 결합 좌표 u [m]는 PS에서 입력 z, conserving에서 dir X
(dir = +1 `:positive`, −1 `:negative`)다. 한계는

    λ(u) = clamp((u − gap − ov) / (h − ov), 0, 1)
    tK = λ T_max,   tP = 1.1 tK,   tM = −tP   [N·m]

이고 미끄러질 때 전달 토크의 크기는 속도에 기대지 않고 λ T_max다 (τ = ±tK). 잠김에서는 ω_H = ω_R이고
|τ| ≤ 정지 한계 (τ ≤ tP, τ ≥ tM)를 만족한다. 미끄럼이 0을 지나면 잠긴다. `initial_engaged`가 true이면 처음 클러치 모드를
잠김으로 둔다 (아니면 처음 속도로 정한다). `mean_radius_m` = R_m은 검사만 하고 식에 쓰지 않는다.

`shift_linkage = :ps` (기본값): 포트 (H, R), 입력 z [m] 하나, 상태 없음, 출력 X = z [m] (자르지 않음).
conserving 매개변수 (`back_stop`부터 `initial_position_m`까지)는 저장하지만 쓰지 않고 수치는 검사하지 않는다.

`shift_linkage = :conserving`: 포트 (H, R, S) (S는 직선 한 포트, 땅 기준), 입력 없음, 상태 X [m] (X′ = v_S, 처음값
`initial_position_m`), 출력 X [m]. u′ = dir v_S일 때 u 방향 저항 F_u [N]과 포트 S 흐름은

    F_u = b u′ + F_stop,   포트 S 흐름 = dir F_u
    F_stop: 뒤 멈춤 (back_stop이고 u < 0)                         k_t u + c_t u′
            앞 멈춤 (u > gap + h)                                 k_t (u − gap − h) + c_t u′
            막힘 (gap < u < gap + ov이고 |Δω| > ω_e)               k_t (u − gap) + c_t u′
            그 밖 0

b = `linkage_viscous_N_s_m`, k_t = `stop_stiffness_N_m`, c_t = `stop_damping_N_s_m`, Δω = ω_H − ω_R, ω_e = `engagement_speed_rad_s`
(Inf이면 막힘이 없다)다. 이빨 마찰과 충돌 멈춤은 없다.

모드는 mode = 10 l + (c + 1), l = zone + 5 (speed − 1)이다 (c ∈ {−1, 0, 1, 2, 3}, zone ∈ 1:5, speed ∈ 1:3).
감시 함수는 7개 (방향 1, 1, 1, 1, 1, 1, 0)이고 구체적인 식은 이 파일 머리 주석과 `next_mode`에 있다.

검사 (모두 유한해야 한다. ω_e는 Inf 허용): T_max > 0, R_m > 0 (PS에서도), gap > 0, h > 0, ov > 0, ov < h.
conserving만: k_t > 0, c_t > 0, b ≥ 0, ω_e > 0 (NaN 오류), 0 ≤ dir X(0) ≤ gap + h.
`back_stop`과 `initial_engaged`는 Bool, `direction`은 `:positive` 또는 `:negative`다. T_max = Inf는 받지 않는다
(무한 한계는 강체 잠김이라 Two-mode `DogClutch`로 쓴다).
"""
struct FrictionDogClutch{L} <: FrictionClutch
    max_torque_N_m::Float64
    mean_radius_m::Float64
    ring_hub_gap_m::Float64
    tooth_height_m::Float64
    engagement_overlap_m::Float64
    initial_engaged::Bool
    back_stop::Bool
    stop_stiffness_N_m::Float64
    stop_damping_N_s_m::Float64
    linkage_viscous_N_s_m::Float64
    engagement_speed_rad_s::Float64
    direction_sign::Float64
    initial_position_m::Float64

    function FrictionDogClutch(; shift_linkage=:ps, max_torque_N_m=1000, mean_radius_m=0.05,
            ring_hub_gap_m=0.003, tooth_height_m=0.01, engagement_overlap_m=0.003, initial_engaged=false,
            back_stop=true, stop_stiffness_N_m=1e6, stop_damping_N_s_m=1e3, linkage_viscous_N_s_m=100,
            engagement_speed_rad_s=Inf, direction=:positive, initial_position_m=0)
        if shift_linkage !== :ps && shift_linkage !== :conserving
            throw(ArgumentError("shift_linkage must be :ps or :conserving"))
        end
        if direction !== :positive && direction !== :negative
            throw(ArgumentError("direction must be :positive or :negative"))
        end
        if !isa(back_stop, Bool)
            throw(ArgumentError("back_stop must be true or false"))
        end
        if !isa(initial_engaged, Bool)
            throw(ArgumentError("initial_engaged must be true or false"))
        end

        max_torque = backlash_positive_parameter(max_torque_N_m, :max_torque_N_m)
        radius = backlash_positive_parameter(mean_radius_m, :mean_radius_m)
        gap = backlash_positive_parameter(ring_hub_gap_m, :ring_hub_gap_m)
        height = backlash_positive_parameter(tooth_height_m, :tooth_height_m)
        overlap = backlash_positive_parameter(engagement_overlap_m, :engagement_overlap_m)
        if overlap >= height
            throw(ArgumentError("engagement_overlap_m must be less than tooth_height_m"))
        end

        if direction == :positive
            direction_sign = 1.0
        else
            direction_sign = -1.0
        end

        if shift_linkage == :conserving
            stop_stiffness = backlash_positive_parameter(stop_stiffness_N_m, :stop_stiffness_N_m)
            stop_damping = backlash_positive_parameter(stop_damping_N_s_m, :stop_damping_N_s_m)
            viscous = finite_mechanical_parameter(linkage_viscous_N_s_m, :linkage_viscous_N_s_m)
            if viscous < 0
                throw(ArgumentError("linkage_viscous_N_s_m must be nonnegative"))
            end
            # ω_e = Inf는 막힘이 없다는 뜻이다. NaN은 오류이고 0 이하도 오류다.
            engagement_speed = Float64(engagement_speed_rad_s)
            if isnan(engagement_speed)
                throw(ArgumentError("engagement_speed_rad_s must not be NaN"))
            end
            if engagement_speed <= 0
                throw(ArgumentError("engagement_speed_rad_s must be positive"))
            end
            initial_position = finite_mechanical_parameter(initial_position_m, :initial_position_m)
            # 처음 결합 좌표 u0 = dir X0는 [0, gap + h] 안이어야 한다.
            initial_coupling = initial_position * direction_sign
            if initial_coupling < 0
                throw(ArgumentError("initial position must not be behind the back stop (dir * initial_position_m >= 0)"))
            end
            if initial_coupling > gap + height
                throw(ArgumentError("initial position must not pass the front stop (dir * initial_position_m <= gap + height)"))
            end
        else
            # PS는 conserving 매개변수를 쓰지 않으므로 검사하지 않고 값만 옮긴다.
            stop_stiffness = Float64(stop_stiffness_N_m)
            stop_damping = Float64(stop_damping_N_s_m)
            viscous = Float64(linkage_viscous_N_s_m)
            engagement_speed = Float64(engagement_speed_rad_s)
            initial_position = Float64(initial_position_m)
        end
        return new{shift_linkage}(max_torque, radius, gap, height, overlap, initial_engaged, back_stop,
            stop_stiffness, stop_damping, viscous, engagement_speed, direction_sign, initial_position)
    end
end

# ---------------------------------------------------------------------------------------------
# 모드 인코드와 디코드 (계산은 이 두 함수에서만 한다. 할당이 없다)
# ---------------------------------------------------------------------------------------------

"""
    friction_dog_mode(clutch_mode, zone, speed)

클러치 모드 c ∈ {−1, 0, 1, 2, 3}, zone ∈ 1:5, speed ∈ 1:3을 회로망 모드 하나로 묶는다.

    mode = 10 l + (c + 1),   l = zone + 5 (speed − 1)
"""
@inline function friction_dog_mode(clutch_mode, zone, speed)
    link_mode = zone + 5 * (speed - 1)
    return 10 * link_mode + (clutch_mode + 1)
end

"""
    friction_dog_mode_parts(mode)

묶인 모드에서 (c, zone, speed)를 꺼낸다.

    c = mod(mode, 10) − 1,   l = div(mode, 10),   zone = mod(l − 1, 5) + 1,   speed = div(l − 1, 5) + 1
"""
@inline function friction_dog_mode_parts(mode)
    clutch_mode = mod(mode, 10) - 1
    link_mode = div(mode, 10)
    zone = mod(link_mode - 1, 5) + 1
    speed = div(link_mode - 1, 5) + 1
    return clutch_mode, zone, speed
end

# ---------------------------------------------------------------------------------------------
# 연결 방식에 따라 다른 부분: 결합 좌표 u, u′, 뒤 멈춤, 속도 띠
# ---------------------------------------------------------------------------------------------

# 결합 좌표 u [m]. PS는 입력 z, conserving은 dir X.
@inline friction_dog_coupling(::FrictionDogClutch{:ps}, view, point) = input(point, view, 1)

@inline function friction_dog_coupling(component::FrictionDogClutch{:conserving}, view, point)
    return component.direction_sign * state(point, view, 1)
end

# u′ [m/s]. PS는 입력의 기울기를 모르므로 0으로 둔다 (zone 맞춤에서만 쓴다).
@inline friction_dog_coupling_rate(::FrictionDogClutch{:ps}, view, point) = 0.0

@inline function friction_dog_coupling_rate(component::FrictionDogClutch{:conserving}, view, point)
    return component.direction_sign * across(point, view, 3)
end

# zone 1 (뒤 멈춤)과 zone 2의 아래 경계 0은 conserving이고 back_stop일 때만 있다.
@inline friction_dog_has_back_stop(::FrictionDogClutch{:ps}) = false
@inline friction_dog_has_back_stop(component::FrictionDogClutch{:conserving}) = component.back_stop

# 속도 띠를 따라가는 zone: conserving의 zone 3이고 ω_e가 유한일 때만이다.
@inline friction_dog_tracks_speed(::FrictionDogClutch{:ps}, zone) = false

@inline function friction_dog_tracks_speed(component::FrictionDogClutch{:conserving}, zone)
    if zone != FRICTION_DOG_ZONE_PARTIAL
        return false
    end
    return isfinite(component.engagement_speed_rad_s)
end

# 결합 좌표 u [m]가 든 zone이다. 시작 모드에서 쓴다.
function friction_dog_zone_of(component::FrictionDogClutch, coupling)
    gap = component.ring_hub_gap_m
    if friction_dog_has_back_stop(component) && coupling < 0
        return FRICTION_DOG_ZONE_BACK
    elseif coupling <= gap
        return FRICTION_DOG_ZONE_RETRACTED
    elseif coupling < gap + component.engagement_overlap_m
        return FRICTION_DOG_ZONE_PARTIAL
    elseif coupling <= gap + component.tooth_height_m
        return FRICTION_DOG_ZONE_ENGAGED
    end
    return FRICTION_DOG_ZONE_FRONT
end

# 속도 차 Δω = ω_H − ω_R [rad/s]가 속한 속도 띠다. 따라가지 않는 zone이면 1이다.
function friction_dog_speed_of(component::FrictionDogClutch, zone, slip)
    if !friction_dog_tracks_speed(component, zone)
        return FRICTION_DOG_SPEED_SLOW
    end
    if slip > component.engagement_speed_rad_s
        return FRICTION_DOG_SPEED_FAST_POSITIVE
    elseif slip < -component.engagement_speed_rad_s
        return FRICTION_DOG_SPEED_FAST_NEGATIVE
    end
    return FRICTION_DOG_SPEED_SLOW
end

# zone의 결합 좌표 범위 (아래 경계, 위 경계) [m]. 경계가 없으면 ∓Inf다.
function friction_dog_zone_bounds(component::FrictionDogClutch, zone)
    gap = component.ring_hub_gap_m
    if zone == FRICTION_DOG_ZONE_BACK
        return -Inf, 0.0
    elseif zone == FRICTION_DOG_ZONE_RETRACTED
        lower = -Inf
        if friction_dog_has_back_stop(component)
            lower = 0.0
        end
        return lower, gap
    elseif zone == FRICTION_DOG_ZONE_PARTIAL
        return gap, gap + component.engagement_overlap_m
    elseif zone == FRICTION_DOG_ZONE_ENGAGED
        return gap + component.engagement_overlap_m, gap + component.tooth_height_m
    end
    return gap + component.tooth_height_m, Inf
end

# zone에서 마찰 한계 (tK, tP, tM) [N·m]. zone 4는 λ = clamp((u − gap − ov)/(h − ov), 0, 1), zone 5는 1, 그 밖 0이다.
function friction_dog_limits(component::FrictionDogClutch, view, point, zone)
    if zone == FRICTION_DOG_ZONE_ENGAGED
        coupling = friction_dog_coupling(component, view, point)
        engagement = clamp((coupling - component.ring_hub_gap_m - component.engagement_overlap_m) /
            (component.tooth_height_m - component.engagement_overlap_m), 0.0, 1.0)
    elseif zone == FRICTION_DOG_ZONE_FRONT
        engagement = 1.0
    else
        engagement = 0.0
    end
    kinetic = engagement * component.max_torque_N_m
    static_limit = FRICTION_DOG_STATIC_RATIO * kinetic
    return kinetic, static_limit, -static_limit
end

# 반올림 수준의 미끄럼 |S| ≤ 1e-12 max(|ω_H|, |ω_R|, 1)인지 확인한다 (S = ω_R − ω_H).
function friction_dog_small_slip(component::FrictionDogClutch, view, point)
    slip = clutch_slip(component, point, view)
    scale = max(abs(across(point, view, 1)), abs(across(point, view, 2)), 1.0)
    return abs(slip) <= FRICTION_DOG_SMALL_SLIP * scale
end

# ---------------------------------------------------------------------------------------------
# 부품 인터페이스
# ---------------------------------------------------------------------------------------------

port_domains(::FrictionDogClutch{:ps}) = (MechanicalRotational, MechanicalRotational)
port_domains(::FrictionDogClutch{:conserving}) = (MechanicalRotational, MechanicalRotational, MechanicalTranslational)
component_inputs(::FrictionDogClutch{:ps}) = 1
component_inputs(::FrictionDogClutch{:conserving}) = 0
component_states(::FrictionDogClutch{:ps}) = 0
component_states(::FrictionDogClutch{:conserving}) = 1
component_internals(::FrictionDogClutch) = 1
component_outputs(::FrictionDogClutch) = 1
component_guards(::FrictionDogClutch) = 7
guard_directions(::FrictionDogClutch) = (1, 1, 1, 1, 1, 1, 0)
initial_states(::FrictionDogClutch{:ps}) = Float64[]
initial_states(component::FrictionDogClutch{:conserving}) = [component.initial_position_m]
clutch_initial_locked(component::FrictionDogClutch) = component.initial_engaged

# 처음 모드: c = 0 (`initial_engaged`) 또는 2 (자유), zone은 conserving이면 u(0) = dir X(0)의 zone이고 PS는 2, speed 1이다.
# 시작 모드 정리가 나머지를 맞춘다 (예: PS z(0) = 0.013이면 zone 2 → 3 → 4).
function initial_mode(component::FrictionDogClutch{:ps})
    clutch_mode = CLUTCH_FREE_MODE
    if component.initial_engaged
        clutch_mode = 0
    end
    return friction_dog_mode(clutch_mode, FRICTION_DOG_ZONE_RETRACTED, FRICTION_DOG_SPEED_SLOW)
end

function initial_mode(component::FrictionDogClutch{:conserving})
    clutch_mode = CLUTCH_FREE_MODE
    if component.initial_engaged
        clutch_mode = 0
    end
    initial_coupling = component.initial_position_m * component.direction_sign
    zone = friction_dog_zone_of(component, initial_coupling)
    return friction_dog_mode(clutch_mode, zone, FRICTION_DOG_SPEED_SLOW)
end

# ---------------------------------------------------------------------------------------------
# 식과 Jacobian
# ---------------------------------------------------------------------------------------------

# 회전 쪽: H → R 흐름 −τ와 클러치 모드의 식이다 (032 `evaluate!`와 같다).
# 잠김 (c = 0)은 ω_H − ω_R = 0이고 그 밖은 τ − target = 0이다. 한계는 상태 X (또는 입력 z)에만 기대므로 z에 대한 기울기가 없다.
function friction_dog_stamp_clutch!(residual, jacobian, component::FrictionDogClutch, view, point, clutch_mode, zone)
    torque = internal(point, view, 1)
    row = view.internals[1]
    add_flow!(residual, view, 1, -torque)
    add_flow!(residual, view, 2, torque)
    stamp_internal_flow!(jacobian, view, 1, 2, 1, -1.0)
    if clutch_mode == 0
        add_equation!(residual, view, 1, across(point, view, 1) - across(point, view, 2))
        stamp_across_difference!(jacobian, view, 1, 1, 2)
        return nothing
    end
    kinetic, _, _ = friction_dog_limits(component, view, point, zone)
    if clutch_mode == 1
        target = kinetic
    elseif clutch_mode == -1
        target = -kinetic
    elseif clutch_mode == CLUTCH_PROBE_MODE
        target = -1.0
    else
        target = 0.0
    end
    add_equation!(residual, view, 1, torque - target)
    add_jacobian!(jacobian, row, row, 1.0)
    return nothing
end

function evaluate!(residual, jacobian, component::FrictionDogClutch{:ps}, view, point, mode)
    clutch_mode, zone, _ = friction_dog_mode_parts(mode)
    friction_dog_stamp_clutch!(residual, jacobian, component, view, point, clutch_mode, zone)
    return nothing
end

# conserving: 회전 쪽에 더해 S 마디에 링 힘 dir F_u를 더한다. F_u = b u′ + F_stop.
function evaluate!(residual, jacobian, component::FrictionDogClutch{:conserving}, view, point, mode)
    clutch_mode, zone, speed = friction_dog_mode_parts(mode)
    friction_dog_stamp_clutch!(residual, jacobian, component, view, point, clutch_mode, zone)

    coupling = friction_dog_coupling(component, view, point)
    coupling_rate = friction_dog_coupling_rate(component, view, point)
    force = component.linkage_viscous_N_s_m * coupling_rate
    slope = component.linkage_viscous_N_s_m
    # 멈춤 힘: k_t (들어간 깊이) + c_t u′. 들어간 동안 자르지 않는다.
    if zone == FRICTION_DOG_ZONE_BACK
        force += component.stop_stiffness_N_m * coupling + component.stop_damping_N_s_m * coupling_rate
        slope += component.stop_damping_N_s_m
    elseif zone == FRICTION_DOG_ZONE_FRONT
        depth = coupling - component.ring_hub_gap_m - component.tooth_height_m
        force += component.stop_stiffness_N_m * depth + component.stop_damping_N_s_m * coupling_rate
        slope += component.stop_damping_N_s_m
    elseif zone == FRICTION_DOG_ZONE_PARTIAL && speed != FRICTION_DOG_SPEED_SLOW
        # 막힘: 속도 차가 크면 링이 gap에서 막힌다.
        depth = coupling - component.ring_hub_gap_m
        force += component.stop_stiffness_N_m * depth + component.stop_damping_N_s_m * coupling_rate
        slope += component.stop_damping_N_s_m
    end
    stop_node = port_node(view, 3)
    add_flow!(residual, view, 3, component.direction_sign * force)
    # u′ = dir v_S이고 dir² = 1이라 ∂(dir F_u)/∂v_S = ∂F_u/∂u′다.
    add_jacobian!(jacobian, stop_node, stop_node, slope)
    return nothing
end

# 상태 미분 X′ = v_S [m/s] (conserving만).
function state_derivatives!(dx, ::FrictionDogClutch{:conserving}, view, point, mode)
    dx[view.states[1]] = across(point, view, 3)
    return nothing
end

# 출력 X [m]: PS는 입력 z (자르지 않음), conserving은 상태 X.
function component_outputs!(y, ::FrictionDogClutch{:ps}, view, point, mode)
    y[view.outputs[1]] = input(point, view, 1)
    return nothing
end

function component_outputs!(y, ::FrictionDogClutch{:conserving}, view, point, mode)
    y[view.outputs[1]] = state(point, view, 1)
    return nothing
end

# ---------------------------------------------------------------------------------------------
# 감시 함수
# ---------------------------------------------------------------------------------------------

# 클러치 감시 함수 세 개. 마찰 한계가 0인 zone에서는 미끄럼 방향을 따라가지 않는다.
function friction_dog_clutch_guards(component::FrictionDogClutch, view, point, clutch_mode, zone)
    if zone <= FRICTION_DOG_ZONE_PARTIAL && abs(clutch_mode) == 1
        return -1.0, -1.0, -1.0
    end
    if clutch_mode == 1
        return -clutch_slip(component, point, view), -1.0, -1.0
    elseif clutch_mode == -1
        return clutch_slip(component, point, view), -1.0, -1.0
    elseif clutch_mode == 0
        torque = internal(point, view, 1)
        _, upper_limit, lower_limit = friction_dog_limits(component, view, point, zone)
        return torque - upper_limit, lower_limit - torque, -1.0
    elseif clutch_mode == CLUTCH_FREE_MODE
        return -1.0, -1.0, 1.0
    end
    return -1.0, -1.0, -1.0
end

"""
    guards!(g, component::FrictionDogClutch, view, point, mode)

감시 함수 7개를 쓴다 (방향 1, 1, 1, 1, 1, 1, 0). c, zone, speed는 모드에서 꺼내고 u는 결합 좌표 [m],
Δω = ω_H − ω_R, S = ω_R − ω_H, τ는 내부 미지수다. 경계가 없거나 따라가지 않으면 −1이다.

1. zone 아래 경계 − u (zone 2의 아래 경계는 conserving이고 back_stop일 때만 0)
2. u − zone 위 경계
3, 4. 속도 띠 (conserving의 zone 3이고 ω_e 유한일 때만): speed 1이면 Δω − ω_e와 −Δω − ω_e,
   speed 2이면 ω_e − Δω와 −1, speed 3이면 −1과 ω_e + Δω
5, 6, 7. 클러치: zone 1~3이고 c = ±1이면 (−1, −1, −1)이다. 토크 ±tK = 0이라 방향이 결과에 영향이
   없으며, 감시를 끄면 반올림 미끄럼의 부호 때문에 풀이 방법마다 다른 사건이 생기는 일을 막는다.
   zone 4 이상에서는 c = 1이면 (−S, −1, −1), c = −1이면 (S, −1, −1)이다.
   모든 zone에서 c = 0이면 (τ − tP, tM − τ, −1), c = 2이면 (−1, −1, 1), c = 3이면 (−1, −1, −1)이다.
"""
function guards!(guard_values, component::FrictionDogClutch, view, point, mode)
    clutch_mode, zone, speed = friction_dog_mode_parts(mode)
    for i in 1:4
        guard_values[view.guards[i]] = -1.0
    end

    coupling = friction_dog_coupling(component, view, point)
    lower_bound, upper_bound = friction_dog_zone_bounds(component, zone)
    if isfinite(lower_bound)
        guard_values[view.guards[1]] = lower_bound - coupling
    end
    if isfinite(upper_bound)
        guard_values[view.guards[2]] = coupling - upper_bound
    end

    if friction_dog_tracks_speed(component, zone)
        slip = across(point, view, 1) - across(point, view, 2)
        speed_limit = component.engagement_speed_rad_s
        if speed == FRICTION_DOG_SPEED_SLOW
            guard_values[view.guards[3]] = slip - speed_limit
            guard_values[view.guards[4]] = -slip - speed_limit
        elseif speed == FRICTION_DOG_SPEED_FAST_POSITIVE
            guard_values[view.guards[3]] = speed_limit - slip
        else
            guard_values[view.guards[4]] = speed_limit + slip
        end
    end

    clutch_values = friction_dog_clutch_guards(component, view, point, clutch_mode, zone)
    guard_values[view.guards[5]] = clutch_values[1]
    guard_values[view.guards[6]] = clutch_values[2]
    guard_values[view.guards[7]] = clutch_values[3]
    return nothing
end

# ---------------------------------------------------------------------------------------------
# 모드 전환
# ---------------------------------------------------------------------------------------------

# 한계가 0인 동안에는 미끄럼 방향을 따라가지 않으므로 옛 방향이 실제 미끄럼과 다를 수 있다.
# zone 1~3에서 zone 4 이상으로 넘어갈 때 사건 점의 미끄럼으로 잠김이나 방향을 다시 정한다.
function friction_dog_clutch_after_zone_change(component::FrictionDogClutch, view, point, clutch_mode, old_zone, new_zone)
    if old_zone > FRICTION_DOG_ZONE_PARTIAL || new_zone < FRICTION_DOG_ZONE_ENGAGED || abs(clutch_mode) != 1
        return clutch_mode
    end
    if friction_dog_small_slip(component, view, point)
        return 0
    end
    if clutch_slip(component, point, view) > 0
        return 1
    end
    return -1
end

# 사건 뒤 그 부품은 얼려 다시 정리하지 않고, 재시작의 왼쪽 감시 값은 t + δ에서 읽으므로 zone 경계를 같은 순간에 지나는
# 교차는 사건이 되지 않는다. 그래서 사건 점의 u로 zone을 맞춘다. 반올림 거리 tol = 1e-12 (gap + h) 안에서는
# u′ = dir v_S가 움직이는 쪽으로 넘긴다 (PS는 u′ = 0이므로 경계의 허용 거리 규칙을 쓰지 않는다).
# zone이 바뀌면 speed를 그 점의 Δω로 다시 정한다. 한 방향으로만 움직여 허용 거리 안의 경계에서 되풀이하지 않는다.
function friction_dog_sync_zone(component::FrictionDogClutch, view, point, mode)
    clutch_mode, old_zone, _ = friction_dog_mode_parts(mode)
    coupling = friction_dog_coupling(component, view, point)
    coupling_rate = friction_dog_coupling_rate(component, view, point)
    tolerance = 1e-12 * (component.ring_hub_gap_m + component.tooth_height_m)
    zone = old_zone
    moved = 0
    while true
        lower_bound, upper_bound = friction_dog_zone_bounds(component, zone)
        below = coupling < lower_bound || (coupling - lower_bound <= tolerance && coupling_rate < 0)
        above = coupling > upper_bound || (upper_bound - coupling <= tolerance && coupling_rate > 0)
        if below && moved <= 0
            zone -= 1
            moved = -1
        elseif above && moved >= 0
            zone += 1
            moved = 1
        else
            break
        end
    end
    if zone == old_zone
        return mode
    end
    slip = across(point, view, 1) - across(point, view, 2)
    new_clutch = friction_dog_clutch_after_zone_change(component, view, point, clutch_mode, old_zone, zone)
    return friction_dog_mode(new_clutch, zone, friction_dog_speed_of(component, zone, slip))
end

"""
    next_mode(component::FrictionDogClutch, mode, guard, view, point)

감시 함수 guard가 0을 지난 사건 점 point의 값을 보고 다음 모드를 반환한다 (c는 클러치 모드, S = ω_R − ω_H).

- 감시 5~7: c = ±1이고 감시 5이고 |S| ≤ 1e-12 max(|ω_H|, |ω_R|, 1)이면 모드를 바꾸지 않는다 (사건에서는
  `velocity_reset`이 먼저 잠그고, 모드 정리에서 반올림 미끄럼으로 방향을 뒤집지 않는다). 그 밖에는 c를 032의
  3인자 `next_mode(component, c, guard − 4)`로 바꾸고 아래 zone 맞춤을 한다.
- 감시 3: speed 1이면 2, 그 밖 1. 감시 4: speed 1이면 3, 그 밖 1. 그다음 zone 맞춤.
- 감시 1: zone − 1. 감시 2: zone + 1. 새 zone의 speed는 그 점의 Δω로 정한다 (따라가지 않으면 1).
- zone 맞춤: 그 점의 u로 zone을 맞춘다 (`friction_dog_sync_zone`).

감시 2와 zone 맞춤 모두에서 zone 1~3에서 zone 4 이상으로 옮길 때 c = ±1이면 사건 점의 S [rad/s]로
다시 정한다. |S| ≤ 1e-12 max(|ω_H|, |ω_R|, 1)이면 0 (잠김), 그 밖에는 S > 0이면 1, S < 0이면 −1이다.
한계가 0인 동안에는 미끄럼 토크가 0이라 방향을 따라가지 않는다.
"""
function next_mode(component::FrictionDogClutch, mode, guard, view, point)
    clutch_mode, zone, speed = friction_dog_mode_parts(mode)
    if guard >= 5
        if abs(clutch_mode) == 1 && guard == 5 && friction_dog_small_slip(component, view, point)
            return mode
        end
        new_clutch = next_mode(component, clutch_mode, guard - 4)
        return friction_dog_sync_zone(component, view, point, friction_dog_mode(new_clutch, zone, speed))
    end
    if guard == 3
        if speed == FRICTION_DOG_SPEED_SLOW
            speed = FRICTION_DOG_SPEED_FAST_POSITIVE
        else
            speed = FRICTION_DOG_SPEED_SLOW
        end
        return friction_dog_sync_zone(component, view, point, friction_dog_mode(clutch_mode, zone, speed))
    elseif guard == 4
        if speed == FRICTION_DOG_SPEED_SLOW
            speed = FRICTION_DOG_SPEED_FAST_NEGATIVE
        else
            speed = FRICTION_DOG_SPEED_SLOW
        end
        return friction_dog_sync_zone(component, view, point, friction_dog_mode(clutch_mode, zone, speed))
    end

    if guard == 1
        new_zone = zone - 1
    else
        new_zone = zone + 1
    end
    slip = across(point, view, 1) - across(point, view, 2)
    new_speed = friction_dog_speed_of(component, new_zone, slip)
    new_clutch = friction_dog_clutch_after_zone_change(component, view, point, clutch_mode, zone, new_zone)
    return friction_dog_mode(new_clutch, new_zone, new_speed)
end

# 032 `settled_mode`의 규칙을 클러치 모드에 쓴다. 자유 모드 (2)만 미끄럼의 부호로 정한다.
function settled_mode(component::FrictionDogClutch, view, point, mode)
    clutch_mode, zone, speed = friction_dog_mode_parts(mode)
    if clutch_mode != CLUTCH_FREE_MODE
        return mode
    end
    if friction_dog_small_slip(component, view, point)
        return friction_dog_mode(0, zone, speed)
    end
    if clutch_slip(component, point, view) > 0
        return friction_dog_mode(1, zone, speed)
    end
    return friction_dog_mode(-1, zone, speed)
end

# 미끄럼이 0을 지나면 (감시 5) 잠그고 속도를 맞춘다. zone과 speed는 그대로 둔다.
function velocity_reset(component::FrictionDogClutch, mode, guard, view, point)
    clutch_mode, zone, speed = friction_dog_mode_parts(mode)
    if abs(clutch_mode) == 1 && guard == 5
        return (friction_dog_mode(0, zone, speed), 0.0, nothing)
    end
    return nothing
end

# 되맞춤의 자유·시험 모드는 zone과 speed를 잃지 않게 지금 모드와 묶는다.
function reset_free_mode(component::FrictionDogClutch, mode)
    _, zone, speed = friction_dog_mode_parts(mode)
    return friction_dog_mode(CLUTCH_FREE_MODE, zone, speed)
end

function reset_probe_mode(component::FrictionDogClutch, mode)
    _, zone, speed = friction_dog_mode_parts(mode)
    return friction_dog_mode(CLUTCH_PROBE_MODE, zone, speed)
end

"""
    mode_after_reset(component::FrictionDogClutch, old_mode, new_mode, view, point)

되맞춤 뒤 잠긴 모드 (point에서 푼 전달 토크 τ [N·m])를 확정하거나 미끄럼으로 보낸다 (`ConeClutch{:conserving}`과 같다):
τ > tP면 c = 1, τ < tM이면 c = −1, tK ≤ 0이면 c = −c_old, 그 밖은 0이다. 한계 tK, tP, tM은 모드의 zone으로 계산하고
zone과 speed는 그대로 둔다.
"""
function mode_after_reset(component::FrictionDogClutch, old_mode, new_mode, view, point)
    new_clutch, zone, speed = friction_dog_mode_parts(new_mode)
    if new_clutch != 0
        return new_mode
    end
    old_clutch, _, _ = friction_dog_mode_parts(old_mode)
    torque = internal(point, view, 1)
    kinetic, upper, lower = friction_dog_limits(component, view, point, zone)
    if torque > upper
        return friction_dog_mode(1, zone, speed)
    elseif torque < lower
        return friction_dog_mode(-1, zone, speed)
    elseif kinetic <= 0
        return friction_dog_mode(-old_clutch, zone, speed)
    end
    return new_mode
end
