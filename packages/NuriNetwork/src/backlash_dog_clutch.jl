# Simscape Driveline Dog Clutch의 "Dynamic with backlash" 모델을 회로망 부품 `BacklashDogClutch{L}`로 정의한다.
# L = :ps (변속 위치 신호 z [m]) 또는 :conserving (직선 보존 포트 S, 상태 X [m]). 열 포트는 없다.
# 소스가 암호화되어 있어 법칙은 검은 상자 시험으로 정했다 (작업 039, prototypes/039-dog-clutch-models/notes.md).
#
# 모드는 정수 하나이고 다섯 부분을 묶는다 (모든 뜀과 꺾임을 모드 경계로 둔다. 모드 안에서는 매끄럽다).
#
#   mode = zone + 5 (region − 1) + 15 (speed − 1) + 45 (sign − 1) + 90 n
#
#   zone (구역, 결합 좌표 u의 위치): 1 뒤 멈춤 (u < 0), 2 물러남 [0, gap], 3 반쯤 (gap, gap + ov),
#        4 결합 [gap + ov, gap + h], 5 앞 멈춤 (u > gap + h). PS는 2 (풂, u < gap + ov)와 4 (결합)만 쓴다.
#   region (이빨 안의 각 영역): 1 음의 면 (w < −δ/2), 2 데드존 (|w| ≤ δ/2), 3 양의 면 (w > δ/2).
#   speed (속도 띠): 1 느림 (|Δω| ≤ ω_e), 2 빠름 (Δω > ω_e), 3 빠름 (Δω < −ω_e).
#   sign (토크 부호): 1 T ≥ 0, 2 T < 0. |T| = s T (s = ±1)로 이빨 축 마찰을 모드 안에서 매끄럽게 쓴다.
#   n (이빨 번호, 정수, 음수 가능): 감은 각 w = φ − n p, p = 2π/N. w는 모드 안에서 φ의 1차식이라 뛰지 않는다.
#        (φ를 round로 p 안에 접으면 감시 함수가 이빨 반대쪽 w = ±p/2에서 뛰어 큰 걸음이 접촉 사건을 놓친다.)
#
# 각 부분은 따라가는 곳에서만 쓰고 그 밖에서는 기본값 region 2, n 0, speed 1, sign 1로 둔다 (같은 상태가 한 모드 번호를 갖는다).
#
#   | 부분       | PS     | conserving                     |
#   | region, n  | zone 4 | zone 3, 4, 5                   |
#   | speed      | 없음   | zone 3이고 ω_e 유한            |
#   | sign       | 없음   | zone 4, 5이고 region ≠ 2       |
#
# 감시 함수 7개 (방향 모두 +1): 1 구역 아래 경계, 2 구역 위 경계, 3 영역 아래 경계, 4 영역 위 경계,
# 5, 6 속도 띠, 7 토크 부호. 구체적인 식은 `guards!`에 있다.

const BACKLASH_ZONE_BACK = 1
const BACKLASH_ZONE_RETRACTED = 2
const BACKLASH_ZONE_PARTIAL = 3
const BACKLASH_ZONE_ENGAGED = 4
const BACKLASH_ZONE_FRONT = 5

const BACKLASH_REGION_NEGATIVE = 1
const BACKLASH_REGION_DEADZONE = 2
const BACKLASH_REGION_POSITIVE = 3

const BACKLASH_SPEED_SLOW = 1
const BACKLASH_SPEED_FAST_POSITIVE = 2
const BACKLASH_SPEED_FAST_NEGATIVE = 3

const BACKLASH_SIGN_NONNEGATIVE = 1
const BACKLASH_SIGN_NEGATIVE = 2

# 이빨 축 마찰 tanh(4 u′/v_th)의 문턱 속도 v_th [m/s]. 매개변수가 아닌 고정값이다 (시험 D7).
const BACKLASH_AXIAL_THRESHOLD_M_S = 1e-3

"""
    BacklashDogClutch(; shift_linkage=:ps, stiffness_N_m_rad=1e7, damping_N_m_s_rad=100, backlash_rad=10π/180,
                      tooth_count=6, ring_hub_gap_m=0.003, tooth_height_m=0.01, engagement_overlap_m=0.003,
                      initial_angle_rad=0, mean_radius_m=0.05, tooth_friction_coefficient=0.05,
                      stop_stiffness_N_m=1e6, stop_damping_N_s_m=1e3, linkage_viscous_N_s_m=100, back_stop=true,
                      engagement_speed_rad_s=Inf, direction=:positive, initial_position_m=0)

Simscape Dog Clutch의 Dynamic with backlash 모델이다 (열 포트 없음). 회전 포트 H (허브, 1번)와 R (링, 2번)의
토크 T [N·m]는 이빨 틈 δ와 스프링·감쇠로 H에서 R로 전달된다. 기호는 k = `stiffness_N_m_rad`,
c = `damping_N_m_s_rad`, δ = `backlash_rad`, N = `tooth_count`, p = 2π/N [rad] (이빨 간격),
gap = `ring_hub_gap_m`, h = `tooth_height_m`, ov = `engagement_overlap_m`다.

상태 φ [rad]는 φ′ = Δω = ω_H − ω_R [rad/s] (풀린 동안에도 적분한다)이고 처음값은 `initial_angle_rad`다.
결합 좌표 u [m]는 PS에서 입력 z, conserving에서 dir · X (dir = +1 `:positive`, −1 `:negative`)다.

    결합 ⇔ u ≥ gap + ov  (풂 ⇔ u < gap + ov. 이력도 속도 조건도 없다)
    감은 각 w = φ − n p   (n은 모드에 저장한 이빨 번호)
    결합이고 w >  δ/2:  T = k (w − δ/2) + c Δω
    결합이고 w < −δ/2:  T = k (w + δ/2) + c Δω
    그 밖:              T = 0   (데드존에서는 감쇠 항도 없다)

T는 포트 1에 +T, 포트 2에 −T로 흐른다. 토크는 겹침 깊이에 비례하지 않고 자르지 않는다 (`max_torque` 없음).
T는 접촉 경계 w = ±δ/2에서 c Δω만큼, 이음매 w = ±p/2 (다음 이빨)에서 ±k (p/2 − δ/2) + c Δω만큼 뛴다.
둘 다 모드 경계다.

`shift_linkage = :ps` (기본값): 포트 (H, R), 입력 z [m] 하나, 상태 φ 하나, 출력 X = z [m] (자르지 않음).
결합 상한이 없다. conserving 매개변수는 저장하지만 쓰지 않고 검사하지 않는다.

`shift_linkage = :conserving`: 포트 (H, R, S) (S는 직선 한 포트, 땅 기준), 입력 없음, 상태 φ와 X [m]
(X′ = v_S, 처음값 `initial_position_m`), 출력 X [m]. u′ = dir v_S일 때 u 방향 저항 F_u [N]과 포트 S 흐름은

    F_u = b u′ + F_stop + F_tooth,   포트 S 흐름 = dir F_u
    F_stop: 뒤 멈춤 (`back_stop`이고 u < 0)                  k_t u + c_t u′
            앞 멈춤 (u > gap + h)                            k_t (u − gap − h) + c_t u′
            막힘 (gap < u < gap + ov이고 (|w| > δ/2 또는 |Δω| > ω_e))   k_t (u − gap) + c_t u′
            그 밖 0 (멈춤 힘은 들어간 동안 자르지 않는다)
    F_tooth: 결합이고 |w| > δ/2:  μ |T| / R_m tanh(4 u′ / v_th),  v_th = 1e-3 m/s,  그 밖 0

b = `linkage_viscous_N_s_m`, k_t = `stop_stiffness_N_m`, c_t = `stop_damping_N_s_m`, ω_e = `engagement_speed_rad_s`
(Inf이면 속도 조건 없음), μ = `tooth_friction_coefficient`, R_m = `mean_radius_m`이다.

Jacobian: 회전은 ∂T/∂Δω = c (면 접촉이고 결합), 그 밖 0이다. conserving 축은 S 마디 행에
b + (멈춤이면 c_t) + (마찰이면 μ s T / R_m (4/v_th)(1 − θ²)) (s = ±1, θ = tanh(4 u′/v_th))를 더하고,
마찰이면 T가 Δω에 기대므로 열 H에 dir μ s c θ / R_m, 열 R에 그 반대 부호를 더한다.

모드와 감시 함수는 이 파일 머리 주석과 `next_mode`에 있다. 처음 모드는 zone 2 (풂), region 2, speed 1, sign 1,
n 0이고 시작 모드 정리가 감시 함수로 나머지를 맞춘다 (예: X(0) = 8 mm이면 zone 2 → 3 → 4).

검사 (모두 유한해야 한다. ω_e는 Inf 허용): k > 0, c > 0, 0 < δ < p, N은 1 이상의 정수, gap > 0, h > 0, ov > 0,
ov < h. conserving만: R_m > 0, μ > 0, k_t > 0, c_t > 0, b ≥ 0, ω_e > 0 (NaN 오류), 0 ≤ dir X(0) ≤ gap + h.
`back_stop`은 Bool, `direction`은 `:positive` 또는 `:negative`다.
"""
struct BacklashDogClutch{L} <: Component
    stiffness_N_m_rad::Float64
    damping_N_m_s_rad::Float64
    backlash_rad::Float64
    tooth_count::Int
    tooth_pitch_rad::Float64
    ring_hub_gap_m::Float64
    tooth_height_m::Float64
    engagement_overlap_m::Float64
    initial_angle_rad::Float64
    mean_radius_m::Float64
    tooth_friction_coefficient::Float64
    stop_stiffness_N_m::Float64
    stop_damping_N_s_m::Float64
    linkage_viscous_N_s_m::Float64
    back_stop::Bool
    engagement_speed_rad_s::Float64
    direction_sign::Float64
    initial_position_m::Float64

    function BacklashDogClutch(; shift_linkage=:ps, stiffness_N_m_rad=1e7, damping_N_m_s_rad=100,
            backlash_rad=10 * pi / 180, tooth_count=6, ring_hub_gap_m=0.003, tooth_height_m=0.01,
            engagement_overlap_m=0.003, initial_angle_rad=0, mean_radius_m=0.05,
            tooth_friction_coefficient=0.05, stop_stiffness_N_m=1e6, stop_damping_N_s_m=1e3,
            linkage_viscous_N_s_m=100, back_stop=true, engagement_speed_rad_s=Inf, direction=:positive,
            initial_position_m=0)
        if shift_linkage !== :ps && shift_linkage !== :conserving
            throw(ArgumentError("shift_linkage must be :ps or :conserving"))
        end
        if direction !== :positive && direction !== :negative
            throw(ArgumentError("direction must be :positive or :negative"))
        end
        if !isa(back_stop, Bool)
            throw(ArgumentError("back_stop must be true or false"))
        end
        if !isa(tooth_count, Integer) || tooth_count < 1
            throw(ArgumentError("tooth_count must be an integer of at least 1"))
        end

        stiffness = backlash_positive_parameter(stiffness_N_m_rad, :stiffness_N_m_rad)
        damping = backlash_positive_parameter(damping_N_m_s_rad, :damping_N_m_s_rad)
        backlash = backlash_positive_parameter(backlash_rad, :backlash_rad)
        initial_angle = finite_mechanical_parameter(initial_angle_rad, :initial_angle_rad)
        gap = backlash_positive_parameter(ring_hub_gap_m, :ring_hub_gap_m)
        height = backlash_positive_parameter(tooth_height_m, :tooth_height_m)
        overlap = backlash_positive_parameter(engagement_overlap_m, :engagement_overlap_m)
        # 이빨 간격 p = 2π/N [rad]. 이빨 틈 δ는 p보다 작아야 한다.
        tooth_pitch = 2pi / tooth_count
        if backlash >= tooth_pitch
            throw(ArgumentError("backlash_rad must be less than the tooth pitch 2π/tooth_count"))
        end
        if overlap >= height
            throw(ArgumentError("engagement_overlap_m must be less than tooth_height_m"))
        end

        if direction == :positive
            direction_sign = 1.0
        else
            direction_sign = -1.0
        end

        if shift_linkage == :conserving
            radius = backlash_positive_parameter(mean_radius_m, :mean_radius_m)
            friction = backlash_positive_parameter(tooth_friction_coefficient, :tooth_friction_coefficient)
            stop_stiffness = backlash_positive_parameter(stop_stiffness_N_m, :stop_stiffness_N_m)
            stop_damping = backlash_positive_parameter(stop_damping_N_s_m, :stop_damping_N_s_m)
            viscous = finite_mechanical_parameter(linkage_viscous_N_s_m, :linkage_viscous_N_s_m)
            if viscous < 0
                throw(ArgumentError("linkage_viscous_N_s_m must be nonnegative"))
            end
            # ω_e = Inf는 속도 조건 없음이다. NaN은 오류이고 0 이하도 오류다.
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
            radius = Float64(mean_radius_m)
            friction = Float64(tooth_friction_coefficient)
            stop_stiffness = Float64(stop_stiffness_N_m)
            stop_damping = Float64(stop_damping_N_s_m)
            viscous = Float64(linkage_viscous_N_s_m)
            engagement_speed = Float64(engagement_speed_rad_s)
            initial_position = Float64(initial_position_m)
        end
        return new{shift_linkage}(stiffness, damping, backlash, Int(tooth_count), tooth_pitch, gap, height,
            overlap, initial_angle, radius, friction, stop_stiffness, stop_damping, viscous, back_stop,
            engagement_speed, direction_sign, initial_position)
    end
end

# 유한한 양수인지 확인하고 Float64로 바꾼다.
function backlash_positive_parameter(value, name)
    parameter = finite_mechanical_parameter(value, name)
    if parameter <= 0
        throw(ArgumentError("$name must be positive"))
    end
    return parameter
end

# ---------------------------------------------------------------------------------------------
# 모드 인코드와 디코드 (계산은 이 두 함수에서만 한다. 할당이 없다)
# ---------------------------------------------------------------------------------------------

"""
    backlash_dog_mode(zone, region, speed, sign, tooth_index)

구역, 영역, 속도 띠, 토크 부호, 이빨 번호 n을 모드 하나로 묶는다.

    mode = zone + 5 (region − 1) + 15 (speed − 1) + 45 (sign − 1) + 90 n
"""
@inline function backlash_dog_mode(zone, region, speed, sign, tooth_index)
    return zone + 5 * (region - 1) + 15 * (speed - 1) + 45 * (sign - 1) + 90 * tooth_index
end

"""
    backlash_dog_mode_parts(mode)

모드에서 (zone, region, speed, sign, tooth_index)를 꺼낸다. k = mode − 1, n = fld(k, 90)이고
나머지 mod(k, 90)에서 zone, region, speed, sign을 구한다 (n은 음수일 수 있다).
"""
@inline function backlash_dog_mode_parts(mode)
    offset = mode - 1
    tooth_index = fld(offset, 90)
    remainder = mod(offset, 90)
    zone = mod(remainder, 5) + 1
    region = mod(div(remainder, 5), 3) + 1
    speed = mod(div(remainder, 15), 3) + 1
    sign = div(remainder, 45) + 1
    return zone, region, speed, sign, tooth_index
end

# 결합 구역 (zone 4, 5)이면 참이다. 이 구역에서만 토크가 있다.
@inline function backlash_zone_engaged(zone)
    return zone == BACKLASH_ZONE_ENGAGED || zone == BACKLASH_ZONE_FRONT
end

# 토크 부호 s = +1 (sign 1) 또는 −1 (sign 2).
@inline function backlash_sign_factor(sign)
    if sign == BACKLASH_SIGN_NONNEGATIVE
        return 1.0
    end
    return -1.0
end

# 각 영역과 속도 띠와 토크 부호를 따라가는 구역 (머리 주석의 표).
@inline backlash_tracks_region(::BacklashDogClutch{:ps}, zone) = zone == BACKLASH_ZONE_ENGAGED
@inline backlash_tracks_region(::BacklashDogClutch{:conserving}, zone) = zone >= BACKLASH_ZONE_PARTIAL

@inline backlash_tracks_speed(::BacklashDogClutch{:ps}, zone) = false

@inline function backlash_tracks_speed(component::BacklashDogClutch{:conserving}, zone)
    if zone != BACKLASH_ZONE_PARTIAL
        return false
    end
    return isfinite(component.engagement_speed_rad_s)
end

@inline backlash_tracks_sign(::BacklashDogClutch{:ps}, zone, region) = false

@inline function backlash_tracks_sign(component::BacklashDogClutch{:conserving}, zone, region)
    if !backlash_zone_engaged(zone)
        return false
    end
    return region != BACKLASH_REGION_DEADZONE
end

# ---------------------------------------------------------------------------------------------
# 부품 인터페이스
# ---------------------------------------------------------------------------------------------

port_domains(::BacklashDogClutch{:ps}) = (MechanicalRotational, MechanicalRotational)
port_domains(::BacklashDogClutch{:conserving}) = (MechanicalRotational, MechanicalRotational, MechanicalTranslational)
component_inputs(::BacklashDogClutch{:ps}) = 1
component_inputs(::BacklashDogClutch{:conserving}) = 0
component_states(::BacklashDogClutch{:ps}) = 1
component_states(::BacklashDogClutch{:conserving}) = 2
component_outputs(::BacklashDogClutch) = 1
component_guards(::BacklashDogClutch) = 7
guard_directions(::BacklashDogClutch) = (1, 1, 1, 1, 1, 1, 1)
is_linear(::BacklashDogClutch{:ps}) = true
is_linear(::BacklashDogClutch{:conserving}) = false
initial_states(component::BacklashDogClutch{:ps}) = [component.initial_angle_rad]
initial_states(component::BacklashDogClutch{:conserving}) = [component.initial_angle_rad, component.initial_position_m]

# 처음 모드: zone 2 (풂), region 2 (데드존), speed 1, sign 1, n 0. 시작 모드 정리가 나머지를 맞춘다.
function initial_mode(::BacklashDogClutch)
    return backlash_dog_mode(BACKLASH_ZONE_RETRACTED, BACKLASH_REGION_DEADZONE, BACKLASH_SPEED_SLOW,
        BACKLASH_SIGN_NONNEGATIVE, 0)
end

# 결합 좌표 u [m]. PS는 입력 z, conserving은 dir X.
@inline function backlash_coupling(::BacklashDogClutch{:ps}, view, point)
    return input(point, view, 1)
end

@inline function backlash_coupling(component::BacklashDogClutch{:conserving}, view, point)
    return component.direction_sign * state(point, view, 2)
end

# 모드 안의 토크 T [N·m]와 ∂T/∂Δω [N·m·s/rad]를 (T, ∂T/∂Δω)로 반환한다.
# 결합 구역의 면 접촉 (region 1, 3)만 T가 있다. w = φ − n p는 모드의 이빨 번호 n으로 계산한다.
@inline function backlash_torque(component::BacklashDogClutch, view, point, zone, region, tooth_index)
    if !backlash_zone_engaged(zone)
        return 0.0, 0.0
    end
    if region == BACKLASH_REGION_DEADZONE
        return 0.0, 0.0
    end
    wrapped_angle = state(point, view, 1) - component.tooth_pitch_rad * tooth_index
    slip = across_difference(point, view)
    half_backlash = component.backlash_rad / 2
    if region == BACKLASH_REGION_POSITIVE
        torque = component.stiffness_N_m_rad * (wrapped_angle - half_backlash) + component.damping_N_m_s_rad * slip
    else
        torque = component.stiffness_N_m_rad * (wrapped_angle + half_backlash) + component.damping_N_m_s_rad * slip
    end
    return torque, component.damping_N_m_s_rad
end

# 회전 쪽 식: H에 +T, R에 −T를 더하고 ∂T/∂Δω를 두 포트 사이 conductance로 찍는다.
@inline function backlash_stamp_torque!(residual, jacobian, view, torque, slope)
    add_flow!(residual, view, 1, torque)
    add_flow!(residual, view, 2, -torque)
    stamp_conductance!(jacobian, view, 1, 2, slope)
    return nothing
end

function evaluate!(residual, jacobian, component::BacklashDogClutch{:ps}, view, point, mode)
    zone, region, _, _, tooth_index = backlash_dog_mode_parts(mode)
    torque, slope = backlash_torque(component, view, point, zone, region, tooth_index)
    backlash_stamp_torque!(residual, jacobian, view, torque, slope)
    return nothing
end

# conserving: 회전 토크에 더해 S 마디에 축 힘 dir F_u를 더한다. F_u = b u′ + F_stop + F_tooth.
function evaluate!(residual, jacobian, component::BacklashDogClutch{:conserving}, view, point, mode)
    zone, region, speed, sign, tooth_index = backlash_dog_mode_parts(mode)
    torque, slope = backlash_torque(component, view, point, zone, region, tooth_index)
    backlash_stamp_torque!(residual, jacobian, view, torque, slope)

    coupling = backlash_coupling(component, view, point)
    coupling_rate = component.direction_sign * across(point, view, 3)
    axial_force = component.linkage_viscous_N_s_m * coupling_rate
    axial_slope = component.linkage_viscous_N_s_m

    # 멈춤 힘: k_t (들어간 깊이) + c_t u′. 들어간 동안 자르지 않는다.
    has_stop = false
    stop_depth = 0.0
    if zone == BACKLASH_ZONE_BACK
        has_stop = true
        stop_depth = coupling
    elseif zone == BACKLASH_ZONE_PARTIAL
        # 막힘: 이빨이 맞지 않거나 (region ≠ 2) 속도 차가 크면 (speed ≠ 1) 링이 gap에서 막힌다.
        if region != BACKLASH_REGION_DEADZONE || speed != BACKLASH_SPEED_SLOW
            has_stop = true
            stop_depth = coupling - component.ring_hub_gap_m
        end
    elseif zone == BACKLASH_ZONE_FRONT
        has_stop = true
        stop_depth = coupling - component.ring_hub_gap_m - component.tooth_height_m
    end
    if has_stop
        axial_force += component.stop_stiffness_N_m * stop_depth + component.stop_damping_N_s_m * coupling_rate
        axial_slope += component.stop_damping_N_s_m
    end

    stop_node = port_node(view, 3)
    if backlash_tracks_sign(component, zone, region)
        # 이빨 축 마찰 F_tooth = μ s T / R_m tanh(4 u′/v_th), s = ±1 (|T| = s T).
        sign_factor = backlash_sign_factor(sign)
        friction_factor = tanh(4 * coupling_rate / BACKLASH_AXIAL_THRESHOLD_M_S)
        friction_scale = component.tooth_friction_coefficient * sign_factor * torque / component.mean_radius_m
        axial_force += friction_scale * friction_factor
        axial_slope += friction_scale * 4 / BACKLASH_AXIAL_THRESHOLD_M_S * (1 - friction_factor^2)
        # T가 Δω에 기대므로 ∂F_tooth/∂ω_H = μ s c / R_m θ이고 ∂F_tooth/∂ω_R은 그 반대다.
        # S 마디의 흐름은 dir F_u다.
        slip_slope = component.direction_sign * component.tooth_friction_coefficient * sign_factor * slope /
            component.mean_radius_m * friction_factor
        add_jacobian!(jacobian, stop_node, port_node(view, 1), slip_slope)
        add_jacobian!(jacobian, stop_node, port_node(view, 2), -slip_slope)
    end
    add_flow!(residual, view, 3, component.direction_sign * axial_force)
    # u′ = dir v_S이고 dir² = 1이라 ∂(dir F_u)/∂v_S = ∂F_u/∂u′다.
    add_jacobian!(jacobian, stop_node, stop_node, axial_slope)
    return nothing
end

# 상태 미분: φ′ = Δω = ω_H − ω_R (풀린 동안에도 적분한다). conserving은 X′ = v_S도 쓴다.
function state_derivatives!(dx, ::BacklashDogClutch{:ps}, view, point, mode)
    dx[view.states[1]] = across_difference(point, view)
    return nothing
end

function state_derivatives!(dx, ::BacklashDogClutch{:conserving}, view, point, mode)
    dx[view.states[1]] = across_difference(point, view)
    dx[view.states[2]] = across(point, view, 3)
    return nothing
end

# 출력 X [m]: PS는 입력 z (자르지 않음), conserving은 상태 X.
function component_outputs!(y, ::BacklashDogClutch{:ps}, view, point, mode)
    y[view.outputs[1]] = input(point, view, 1)
    return nothing
end

function component_outputs!(y, ::BacklashDogClutch{:conserving}, view, point, mode)
    y[view.outputs[1]] = state(point, view, 2)
    return nothing
end

# ---------------------------------------------------------------------------------------------
# 감시 함수
# ---------------------------------------------------------------------------------------------

# 구역 zone의 결합 좌표 범위 (아래 경계, 위 경계) [m]. 경계가 없으면 ∓Inf다.
# PS: 풂 (zone 2)은 u < gap + ov, 결합 (zone 4)은 u ≥ gap + ov다.
function backlash_zone_bounds(component::BacklashDogClutch{:ps}, zone)
    engage_position = component.ring_hub_gap_m + component.engagement_overlap_m
    if zone == BACKLASH_ZONE_ENGAGED
        return engage_position, Inf
    end
    return -Inf, engage_position
end

# conserving: zone 2의 아래 경계 0은 `back_stop`일 때만 있다.
function backlash_zone_bounds(component::BacklashDogClutch{:conserving}, zone)
    gap = component.ring_hub_gap_m
    if zone == BACKLASH_ZONE_BACK
        return -Inf, 0.0
    elseif zone == BACKLASH_ZONE_RETRACTED
        lower = -Inf
        if component.back_stop
            lower = 0.0
        end
        return lower, gap
    elseif zone == BACKLASH_ZONE_PARTIAL
        return gap, gap + component.engagement_overlap_m
    elseif zone == BACKLASH_ZONE_ENGAGED
        return gap + component.engagement_overlap_m, gap + component.tooth_height_m
    end
    return gap + component.tooth_height_m, Inf
end

# 영역 region의 감은 각 범위 (아래 경계, 위 경계) [rad]. 이빨 번호 n의 경계는 φ = n p + 이 값이다.
function backlash_region_bounds(component::BacklashDogClutch, region)
    half_backlash = component.backlash_rad / 2
    half_pitch = component.tooth_pitch_rad / 2
    if region == BACKLASH_REGION_NEGATIVE
        return -half_pitch, -half_backlash
    elseif region == BACKLASH_REGION_DEADZONE
        return -half_backlash, half_backlash
    end
    return half_backlash, half_pitch
end

"""
    guards!(g, component::BacklashDogClutch, view, point, mode)

감시 함수 7개를 쓴다 (방향 모두 +1). zone, region, speed, sign, n은 모드에서 꺼내고 u는 결합 좌표 [m],
w = φ − n p, Δω = ω_H − ω_R이다. 경계가 없거나 따라가지 않으면 −1이다.

1. 구역 아래 경계 − u        2. u − 구역 위 경계
3. 영역 아래 경계 − w        4. w − 영역 위 경계   (영역을 따라갈 때만)
5, 6. 속도 띠 (ω_e 유한이고 따라갈 때만): 느림은 Δω − ω_e와 −Δω − ω_e, 빠름 (2)는 ω_e − Δω와 −1,
   빠름 (3)은 −1과 ω_e + Δω
7. 토크 부호 (따라갈 때만): sign 1이면 −T, sign 2이면 T
"""
function guards!(guard_values, component::BacklashDogClutch, view, point, mode)
    zone, region, speed, sign, tooth_index = backlash_dog_mode_parts(mode)
    for i in 1:7
        guard_values[view.guards[i]] = -1.0
    end

    coupling = backlash_coupling(component, view, point)
    lower_bound, upper_bound = backlash_zone_bounds(component, zone)
    if isfinite(lower_bound)
        guard_values[view.guards[1]] = lower_bound - coupling
    end
    if isfinite(upper_bound)
        guard_values[view.guards[2]] = coupling - upper_bound
    end

    if backlash_tracks_region(component, zone)
        wrapped_angle = state(point, view, 1) - component.tooth_pitch_rad * tooth_index
        region_lower, region_upper = backlash_region_bounds(component, region)
        guard_values[view.guards[3]] = region_lower - wrapped_angle
        guard_values[view.guards[4]] = wrapped_angle - region_upper
    end

    if backlash_tracks_speed(component, zone)
        slip = across_difference(point, view)
        speed_limit = component.engagement_speed_rad_s
        if speed == BACKLASH_SPEED_SLOW
            guard_values[view.guards[5]] = slip - speed_limit
            guard_values[view.guards[6]] = -slip - speed_limit
        elseif speed == BACKLASH_SPEED_FAST_POSITIVE
            guard_values[view.guards[5]] = speed_limit - slip
        else
            guard_values[view.guards[6]] = speed_limit + slip
        end
    end

    if backlash_tracks_sign(component, zone, region)
        torque, _ = backlash_torque(component, view, point, zone, region, tooth_index)
        if sign == BACKLASH_SIGN_NONNEGATIVE
            guard_values[view.guards[7]] = -torque
        else
            guard_values[view.guards[7]] = torque
        end
    end
    return nothing
end

# ---------------------------------------------------------------------------------------------
# 모드 전환
# ---------------------------------------------------------------------------------------------

# 감시 1이 지난 뒤의 구역: conserving은 zone − 1, PS는 풂 (zone 2).
@inline backlash_zone_below(::BacklashDogClutch{:ps}, zone) = BACKLASH_ZONE_RETRACTED
@inline backlash_zone_below(::BacklashDogClutch{:conserving}, zone) = zone - 1

# 감시 2가 지난 뒤의 구역: conserving은 zone + 1, PS는 결합 (zone 4).
@inline backlash_zone_above(::BacklashDogClutch{:ps}, zone) = BACKLASH_ZONE_ENGAGED
@inline backlash_zone_above(::BacklashDogClutch{:conserving}, zone) = zone + 1

# 각 φ [rad]가 든 이빨 n = round(φ/p)와 그 안의 영역을 (region, n)으로 반환한다.
function backlash_classify_region(component::BacklashDogClutch, angle_rad)
    tooth_index = round(Int, angle_rad / component.tooth_pitch_rad)
    wrapped_angle = angle_rad - component.tooth_pitch_rad * tooth_index
    half_backlash = component.backlash_rad / 2
    if wrapped_angle > half_backlash
        return BACKLASH_REGION_POSITIVE, tooth_index
    elseif wrapped_angle < -half_backlash
        return BACKLASH_REGION_NEGATIVE, tooth_index
    end
    return BACKLASH_REGION_DEADZONE, tooth_index
end

# 속도 차 Δω [rad/s]가 속한 속도 띠를 반환한다.
function backlash_classify_speed(component::BacklashDogClutch, slip)
    if slip > component.engagement_speed_rad_s
        return BACKLASH_SPEED_FAST_POSITIVE
    elseif slip < -component.engagement_speed_rad_s
        return BACKLASH_SPEED_FAST_NEGATIVE
    end
    return BACKLASH_SPEED_SLOW
end

# 새 구역에서 따라가지 않는 부분은 기본값으로, 새로 따라가기 시작하는 부분은 사건 점의 값으로 정해 모드를 완성한다.
function backlash_complete_mode(component, view, point, guard, old_zone, zone, region, speed, sign, tooth_index)
    if backlash_tracks_region(component, zone)
        if !backlash_tracks_region(component, old_zone)
            region, tooth_index = backlash_classify_region(component, state(point, view, 1))
        end
    else
        region = BACKLASH_REGION_DEADZONE
        tooth_index = 0
    end

    if backlash_tracks_speed(component, zone)
        if !backlash_tracks_speed(component, old_zone)
            speed = backlash_classify_speed(component, across_difference(point, view))
        end
    else
        speed = BACKLASH_SPEED_SLOW
    end

    if backlash_tracks_sign(component, zone, region)
        # 사건 뒤 회로망은 이 부품을 얼려 같은 정리 회차에서 다시 보지 않는다 (apply_event!의 frozen).
        # 이음매를 넘으면 T가 뛰어 부호가 바뀔 수 있으므로, 부호 사건 (감시 7)이 아니면 새 모드에서 그 점의 T로 부호를 다시 정한다.
        if guard != 7
            torque, _ = backlash_torque(component, view, point, zone, region, tooth_index)
            if torque == 0
                # 토크가 0인 경계 (데드존에서 면으로 들어가는 순간 T = c Δω)는 Δω의 부호로 정한다.
                torque = across_difference(point, view)
            end
            if torque >= 0
                sign = BACKLASH_SIGN_NONNEGATIVE
            else
                sign = BACKLASH_SIGN_NEGATIVE
            end
        end
    else
        sign = BACKLASH_SIGN_NONNEGATIVE
    end
    return backlash_dog_mode(zone, region, speed, sign, tooth_index)
end

"""
    next_mode(component::BacklashDogClutch, mode, guard, view, point)

감시 함수 guard가 0을 지난 사건 점 point의 값을 보고 다음 모드를 반환한다.

- 감시 1: conserving은 zone − 1, PS는 zone 2. 감시 2: conserving은 zone + 1, PS는 zone 4.
- 감시 3: region 1이면 (region 3, n − 1), 그 밖 region − 1. 감시 4: region 3이면 (region 1, n + 1), 그 밖 region + 1.
- 감시 5: speed 1이면 2, 그 밖 1. 감시 6: speed 1이면 3, 그 밖 1. 감시 7: sign을 바꾼다.

그다음 새 모드를 완성한다. 새 구역에서 따라가지 않는 부분은 기본값 (region 2, n 0, speed 1, sign 1)이다.
새로 따라가기 시작하는 region과 n은 사건 점의 φ로 정한다 (n = round(φ/p), w = φ − n p이고 w > δ/2이면 3,
w < −δ/2이면 1, 그 밖 2). speed는 사건 점의 Δω로 정한다 (Δω > ω_e이면 2, Δω < −ω_e이면 3, 그 밖 1).
따라가는 sign은 감시 7이 아니면 새 모드에서 그 점의 T로 다시 정한다 (T > 0이면 1, T < 0이면 2,
T = 0이면 Δω ≥ 0일 때 1, 그 밖 2). 감시 7이면 바꾼 sign을 쓴다.
"""
function next_mode(component::BacklashDogClutch, mode, guard, view, point)
    zone, region, speed, sign, tooth_index = backlash_dog_mode_parts(mode)
    old_zone = zone
    if guard == 1
        zone = backlash_zone_below(component, zone)
    elseif guard == 2
        zone = backlash_zone_above(component, zone)
    elseif guard == 3
        if region == BACKLASH_REGION_NEGATIVE
            region = BACKLASH_REGION_POSITIVE
            tooth_index -= 1
        else
            region -= 1
        end
    elseif guard == 4
        if region == BACKLASH_REGION_POSITIVE
            region = BACKLASH_REGION_NEGATIVE
            tooth_index += 1
        else
            region += 1
        end
    elseif guard == 5
        if speed == BACKLASH_SPEED_SLOW
            speed = BACKLASH_SPEED_FAST_POSITIVE
        else
            speed = BACKLASH_SPEED_SLOW
        end
    elseif guard == 6
        if speed == BACKLASH_SPEED_SLOW
            speed = BACKLASH_SPEED_FAST_NEGATIVE
        else
            speed = BACKLASH_SPEED_SLOW
        end
    else
        if sign == BACKLASH_SIGN_NONNEGATIVE
            sign = BACKLASH_SIGN_NEGATIVE
        else
            sign = BACKLASH_SIGN_NONNEGATIVE
        end
    end
    return backlash_complete_mode(component, view, point, guard, old_zone, zone, region, speed, sign, tooth_index)
end
