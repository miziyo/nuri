# Simscape Driveline 마찰 클러치 여섯 블록 (Fundamental Friction Clutch와 다섯 감싸개)의 공유 모드,
# 감시 함수, 되맞춤 규칙을 정의한다. 여섯 블록은 모두 회전 또는 직선 포트 두 개 사이에서
# 전달 토크·힘 τ [N·m 또는 N] (기준 포트 B에 주는 값, 반대쪽 F에는 −τ)를 내부 미지수로 가지고,
# 감싸개마다 다른 운동 마찰 한계 tK (쿨롱), 정지 위 한계 tP, 정지 아래 한계 tM [N·m 또는 N]만
# 계산한다 (`torque_limits`). 포트 번호는 보통 (1, 2) = (B, F)이지만 UnidirectionalClutch의
# `direction = :negative`는 이를 뒤집는다 (`clutch_base_port`, `clutch_follower_port`).
#
# 모드: 1 정방향 미끄럼 (τ = tK), −1 역방향 미끄럼 (τ = −tK, 한 방향 클러치는 쓰지 않는다),
# 0 잠김 (e_B − e_F = 0), 2 자유 (τ = 0, 처음 정착 전과 되맞춤의 자유 모드),
# 3 충격량 시험 (되맞춤 계산에서만, B → F 흐름 q = 1).
#
# 감시 함수: 1 (미끄럼 0 지남, 또는 잠김에서 τ가 위 한계 tP를 넘음), 2 (잠김에서 τ가 아래 한계 tM
# 아래로 내려감), 3 (방향 0, 처음 풀림의 정착 또는 Logic-Controlled Clutch의 E − 0.5).
# 문턱 입력이 있는 세 블록 (Loaded-Contact 둘, Disc)은 네 번째 감시 함수를 더 가진다 (방향 +1):
# 미끄럼 모드에서 문턱 여유 m = 입력 − 문턱이 0을 올라 지나는 순간이다. 마찰이 생기는 이 순간을
# 사건으로 잡아야, 한계가 0인 동안 반올림으로 들어간 미끄럼 모드를 잠글 수 있다.
const CLUTCH_FREE_MODE = 2
const CLUTCH_PROBE_MODE = 3
# 반올림 수준의 미끄럼 기준 비율: |S| ≤ 1e-12 max(|e_1|, |e_2|, 1) (`clutch_slip_is_rounding`).
const CLUTCH_ROUNDING_SLIP_RATIO = 1e-12

"""
    FrictionClutch

Simscape Driveline 마찰 클러치 여섯 블록의 공통 상위 타입이다. 기준 포트 B와 반대쪽 포트 F
사이의 미끄럼은 S = e_F − e_B, 전달 토크·힘은 τ [N·m 또는 N] (B에 작용, F에는 −τ)다.
B → F 흐름은 q = −τ + b (e_B − e_F)이며 점성 계수 b는 Loaded-Contact Friction만 0이 아니다.
모드 1 (정방향 미끄럼)은 τ = tK, 모드 −1 (역방향)은 τ = −tK, 모드 0 (잠김)은 e_B = e_F를
만족한다. tK (운동 마찰 한계), tP (정지 위 한계), tM (정지 아래 한계) [N·m 또는 N]는
감싸개마다 다르게 계산한다 (`torque_limits`).
"""
abstract type FrictionClutch <: Component end

"""
    torque_limits(component::FrictionClutch, point, view)

점 point = (z,x,u,t)에서 클러치의 운동 마찰 한계 tK, 정지 위 한계 tP, 정지 아래 한계 tM
[N·m 또는 N]을 반환한다. 감싸개 블록마다 다르게 구현한다.
"""
function torque_limits end

"""
    clutch_viscous_coefficient(component::FrictionClutch)

점성 계수 b [N·m·s/rad 또는 N·s/m]를 반환한다. 기본값은 0이다 (Loaded-Contact Friction만 재정의).
"""
clutch_viscous_coefficient(::FrictionClutch) = 0.0

"""
    clutch_unidirectional(component::FrictionClutch)

한 방향 클러치(S ≥ 0만 허용, 역방향 모드를 쓰지 않음)인지 반환한다.
기본값은 false다 (UnidirectionalClutch만 true).
"""
clutch_unidirectional(::FrictionClutch) = false

"""
    clutch_initial_locked(component::FrictionClutch)

처음 잠긴 상태(`initial_state = :locked`)로 시작하는지 반환한다.
"""
function clutch_initial_locked end

"""
    clutch_base_port(component::FrictionClutch)

기준 포트 B의 부품 포트 번호를 반환한다. 기본값은 1이다
(UnidirectionalClutch의 `direction = :negative`만 2를 돌려준다).
"""
clutch_base_port(::FrictionClutch) = 1

"""
    clutch_follower_port(component::FrictionClutch)

반대쪽 포트 F의 부품 포트 번호를 반환한다. 기본값은 2다.
"""
clutch_follower_port(::FrictionClutch) = 2

"""
    has_clutch_threshold(component::FrictionClutch)

문턱 입력 (수직력 N_min [N] 또는 압력 p_min [Pa])이 있어 마찰 한계가 입력이 문턱을 넘을 때 0에서
커지기 시작하는지 반환한다. true면 문턱 감시 함수 (네 번째)를 가진다. 기본값은 false다
(Loaded-Contact Friction 둘과 Disc Friction Clutch만 true).
"""
has_clutch_threshold(::FrictionClutch) = false

"""
    clutch_threshold_margin(component::FrictionClutch, point, view)

문턱 여유 m = (입력 − 문턱)을 반환한다. 하중 접촉은 m = N − N_min [N], 디스크는 m = P − p_min [Pa]다.
m > 0이면 마찰 한계가 0보다 크다. `has_clutch_threshold`가 true인 블록만 정의한다.
"""
function clutch_threshold_margin end

component_internals(::FrictionClutch) = 1

function component_guards(component::FrictionClutch)
    if has_clutch_threshold(component)
        return 4
    end
    return 3
end

function guard_directions(component::FrictionClutch)
    if has_clutch_threshold(component)
        return (1, 1, 0, 1)
    end
    return (1, 1, 0)
end

is_linear(::FrictionClutch) = true
reset_free_mode(::FrictionClutch) = CLUTCH_FREE_MODE
reset_probe_mode(::FrictionClutch) = CLUTCH_PROBE_MODE
resolves_after_reset(::FrictionClutch) = true

function initial_mode(component::FrictionClutch)
    if clutch_initial_locked(component)
        return 0
    end
    return CLUTCH_FREE_MODE
end

# 미끄럼 S = e_F − e_B [rad/s 또는 m/s]다.
@inline function clutch_slip(component::FrictionClutch, point, view)
    return across(point, view, clutch_follower_port(component)) - across(point, view, clutch_base_port(component))
end

@inline function evaluate!(residual, jacobian, component::FrictionClutch, view, point, mode)
    base_port = clutch_base_port(component)
    follower_port = clutch_follower_port(component)
    torque = internal(point, view, 1)
    row = view.internals[1]
    viscous = clutch_viscous_coefficient(component)
    relative_velocity = across(point, view, base_port) - across(point, view, follower_port)
    # B → F 흐름 = −τ + 점성 b (e_B − e_F).
    flow = -torque + viscous * relative_velocity
    add_flow!(residual, view, base_port, flow)
    add_flow!(residual, view, follower_port, -flow)
    stamp_internal_flow!(jacobian, view, base_port, follower_port, 1, -1.0)
    if viscous != 0.0
        stamp_conductance!(jacobian, view, base_port, follower_port, viscous)
    end
    if mode == 0
        add_equation!(residual, view, 1, across(point, view, base_port) - across(point, view, follower_port))
        stamp_across_difference!(jacobian, view, 1, base_port, follower_port)
        return nothing
    end
    kinetic, _, _ = torque_limits(component, point, view)
    if mode == 1
        target = kinetic
    elseif mode == -1
        target = -kinetic
    elseif mode == CLUTCH_PROBE_MODE
        target = -1.0
    else
        target = 0.0
    end
    add_equation!(residual, view, 1, torque - target)
    add_jacobian!(jacobian, row, row, 1.0)
    return nothing
end

@inline function guards!(guard_values, component::FrictionClutch, view, point, mode)
    if mode == 1
        values = (-clutch_slip(component, point, view), -1.0, -1.0)
    elseif mode == -1
        values = (clutch_slip(component, point, view), -1.0, -1.0)
    elseif mode == 0
        torque = internal(point, view, 1)
        _, upper, lower = torque_limits(component, point, view)
        if clutch_unidirectional(component)
            lower_guard = -1.0
        else
            lower_guard = lower - torque
        end
        values = (torque - upper, lower_guard, -1.0)
    elseif mode == CLUTCH_FREE_MODE
        values = (-1.0, -1.0, 1.0)
    else
        values = (-1.0, -1.0, -1.0)
    end
    values = clutch_direction_guard(component, point, view, mode, values)
    for k in 1:3
        guard_values[view.guards[k]] = values[k]
    end
    if has_clutch_threshold(component)
        # 감시 함수 4: 미끄럼 모드에서는 문턱 여유 m, 그 밖의 모드에서는 −1 (사건 없음).
        if abs(mode) == 1
            guard_values[view.guards[4]] = clutch_threshold_margin(component, point, view)
        else
            guard_values[view.guards[4]] = -1.0
        end
    end
    return nothing
end

"""
    clutch_slip_is_rounding(component::FrictionClutch, point, view)

미끄럼 S = e_F − e_B [rad/s 또는 m/s]가 반올림 수준인지 반환한다:
|S| ≤ 1e-12 · max(|e_1|, |e_2|, 1) (e_1, e_2는 포트 1, 2의 위치량 [rad/s 또는 m/s]).
기어 비나 BDF/NDF 같은 적분 방법은 같은 속도를 1e-15 정도 다르게 만들 수 있어, 이 크기의 미끄럼은
0으로 본다. `next_mode`, `settled_mode`, `velocity_reset`이 같은 기준을 쓴다.
"""
@inline function clutch_slip_is_rounding(component::FrictionClutch, point, view)
    slip = clutch_slip(component, point, view)
    position_scale = max(abs(across(point, view, 1)), abs(across(point, view, 2)), 1.0)
    return abs(slip) <= CLUTCH_ROUNDING_SLIP_RATIO * position_scale
end

"""
    next_mode(component::FrictionClutch, mode, guard, view, point)

감시 함수 guard가 0을 지난 점 point의 값을 보고 다음 모드를 반환한다 (S = e_F − e_B [rad/s 또는 m/s]).

- 미끄럼 모드 (±1)에서 미끄럼 감시 함수 (guard = 1)나 문턱 감시 함수 (guard = 4)가 양수인데
  |S|가 반올림 수준 (`clutch_slip_is_rounding`)이면 모드를 그대로 둔다. 반올림 값 S ≈ 1e-15는
  부호에 방향 정보가 없다. 잠긴 동안 BDF/NDF가 쌓은 S ≈ 1e-15에서 모드 정리가 감시 1로 미끄럼
  방향을 뒤집으면 클러치가 거꾸로 미끄러져 에너지가 생긴다 (결함 D2). S가 실제로 0을 지나는
  사건에서는 `velocity_reset`이 `next_mode`보다 먼저 잠그므로 사건의 동작은 같다.
- 문턱 감시 함수 (guard = 4, 문턱 여유 m = 입력 − 문턱이 0을 올라 지남)는 그 밖에도 모드를 바꾸지
  않는다. 한계가 0인 동안 반올림으로 미끄럼 모드에 들어간 클러치는 마찰이 생기는 사건에서
  `velocity_reset`이 잠근다. 모드 정리 (`resets_while_settling`이 false)에서 `next_mode`가 잠그면
  잠긴 채 입력 계단으로 정지 한계를 넘을 때 잠김 → 미끄럼 (감시 2) → 잠김 (감시 4)이 끝없이
  되풀이된다 (결함 D1).
- 그 밖은 점을 보지 않는 3인자 `next_mode`를 부른다.
"""
function next_mode(component::FrictionClutch, mode, guard, view, point)
    if abs(mode) == 1
        if guard == 1 || guard == 4
            if clutch_slip_is_rounding(component, point, view)
                return mode
            end
        end
    end
    if guard == 4
        return mode
    end
    return next_mode(component, mode, guard)
end

"""
    clutch_direction_guard(component::FrictionClutch, point, view, mode, values)

즉시 맞물림 Logic-Controlled Clutch에서 입력 E가 0.5를 지날 때의 불연속 한계 변화를
적분기가 건너뛰지 않도록 방향 0 감시 함수를 E − 0.5로 바꾼다. 기본값은 그대로 돌려준다.
"""
clutch_direction_guard(::FrictionClutch, point, view, mode, values) = values

function next_mode(::FrictionClutch, mode, guard)
    if mode == 0 && guard == 1
        return 1
    elseif mode == 0 && guard == 2
        return -1
    elseif mode == 1 && guard == 1
        return -1
    elseif mode == -1 && guard == 1
        return 1
    end
    return mode
end

function settled_mode(component::FrictionClutch, view, point, mode)
    if mode != CLUTCH_FREE_MODE
        return mode
    end
    slip = clutch_slip(component, point, view)
    # 반올림 수준의 미끄럼은 0으로 본다 (기어 비 등으로 같은 속도가 1e-17만큼 다를 수 있다).
    if clutch_slip_is_rounding(component, point, view)
        return 0
    end
    if slip > 0
        return 1
    end
    if clutch_unidirectional(component)
        throw(ArgumentError("unidirectional clutch cannot start with negative slip"))
    end
    return -1
end

"""
    velocity_reset(component::FrictionClutch, mode, guard, view, point)

미끄럼 모드 (±1)의 사건에서 속도를 맞춰 잠그는 요청 `(0, 0.0, nothing)`을 반환한다. 요청은 두 경우다.

- 미끄럼 감시 함수 (guard = 1)가 0을 지날 때: S = e_F − e_B = 0 (잠김).
- 문턱 감시 함수 (guard = 4)가 0을 지나는 순간 (마찰이 생김)에 |S|가 반올림 수준
  (`clutch_slip_is_rounding`)일 때: 한계가 0인 동안 반올림으로 들어간 미끄럼 모드는 S = 0 그대로라
  마찰이 생길 때 미끄럼 감시 함수가 0 지남을 놓치므로 잠근다. 이 잠김은 사건에서만 필요하다.
  모드 정리의 `next_mode`가 잠그면 잠김과 미끄럼이 끝없이 되풀이된다 (결함 D1).

되맞춤 뒤 `mode_after_reset`이 잠긴 점의 토크 τ로 잠김과 미끄럼을 정한다. 그 밖은 `nothing`이다.
"""
function velocity_reset(component::FrictionClutch, mode, guard, view, point)
    if abs(mode) == 1
        if guard == 1
            return (0, 0.0, nothing)
        end
        if guard == 4
            if clutch_slip_is_rounding(component, point, view)
                return (0, 0.0, nothing)
            end
        end
    end
    return nothing
end

function idle_released_mode(component::FrictionClutch, mode, view, point)
    if mode != 0
        return mode
    end
    _, upper, lower = torque_limits(component, point, view)
    return upper <= 0 && lower >= 0 ? 1 : mode
end

"""
    clutch_rounding_torque(component::FrictionClutch)

되맞춤 뒤 잠김을 정할 때 정지 한계 밖으로 봐주는 반올림 크기의 토크 [N·m 또는 N]. 기본값은 0이다.
하중이 문턱을 막 넘는 사건 (guard = 4)에서는 한계가 1e-14 정도라, 잠긴 해의 반올림 토크 (예: 1e-12)와
비교한 결과가 사건 위치 (적분 허용 오차)에 따라 바뀐다. 최대 하중의 한계를 아는 블록은 그 1e-12배를 준다.
"""
clutch_rounding_torque(::FrictionClutch) = 0.0

"""
    mode_after_reset(component::FrictionClutch, old_mode, new_mode, view, point)

되맞춤 뒤 잠긴 모드(point)에서 푼 전달 토크 τ로 잠김을 확정하거나 반대쪽 미끄럼으로 보낸다
(배경 "되맞춤 뒤 모드 확정"): τ > tP면 1, 한 방향 클러치면 0, τ < tM이면 −1, tK ≤ 0이면
−old_mode, 그 밖은 0.
"""
function mode_after_reset(component::FrictionClutch, old_mode, new_mode, view, point)
    if new_mode != 0
        return new_mode
    end
    torque = internal(point, view, 1)
    kinetic, upper, lower = torque_limits(component, point, view)
    rounding = clutch_rounding_torque(component)
    if torque > upper + rounding
        return 1
    elseif clutch_unidirectional(component)
        return 0
    elseif torque < lower - rounding
        return -1
    elseif kinetic <= 0
        return -old_mode
    end
    return 0
end

# Fundamental Friction Clutch만 출력 S, M을 가진다. 나머지 블록은 출력이 없다.
component_outputs!(y, ::FrictionClutch, view, point, mode) = nothing

function finite_clutch_parameter(value, name)
    parameter = Float64(value)
    if !isfinite(parameter)
        throw(ArgumentError("$name must be finite"))
    end
    return parameter
end

function validate_clutch_initial_state(initial_state)
    if initial_state !== :unlocked && initial_state !== :locked
        throw(ArgumentError("initial_state must be :unlocked or :locked"))
    end
    return nothing
end

"""
    FundamentalFrictionClutch(; unidirectional=false, initial_state=:unlocked)

회전 포트 (B, F). 입력 순서는 tK, tP, tM [N·m] (운동 마찰 토크, 정지 위·아래 한계)이며
감싸개 계산 없이 그대로 쓴다. 출력은 미끄럼 S = ω_F − ω_B [rad/s]와 방향 표시 M
(+1 정방향, −1 역방향, 0 잠김 또는 처음 풀림) 순서다. `unidirectional`이 true면 S ≥ 0만
허용하고 역방향 모드를 쓰지 않는다.
"""
struct FundamentalFrictionClutch <: FrictionClutch
    unidirectional::Bool
    initial_locked::Bool

    function FundamentalFrictionClutch(; unidirectional=false, initial_state=:unlocked)
        validate_clutch_initial_state(initial_state)
        return new(unidirectional, initial_state == :locked)
    end
end

port_domains(::FundamentalFrictionClutch) = (MechanicalRotational, MechanicalRotational)
component_inputs(::FundamentalFrictionClutch) = 3
component_outputs(::FundamentalFrictionClutch) = 2
clutch_unidirectional(component::FundamentalFrictionClutch) = component.unidirectional
clutch_initial_locked(component::FundamentalFrictionClutch) = component.initial_locked

function torque_limits(::FundamentalFrictionClutch, point, view)
    return input(point, view, 1), input(point, view, 2), input(point, view, 3)
end

@inline function component_outputs!(y, component::FundamentalFrictionClutch, view, point, mode)
    y[view.outputs[1]] = clutch_slip(component, point, view)
    if abs(mode) == 1
        y[view.outputs[2]] = mode
    else
        y[view.outputs[2]] = 0.0
    end
    return nothing
end

"""
    LogicControlledClutch(; kinetic_torque_N_m=10, static_torque_N_m=20, transition=:instant,
                          time_constant_s=0.1, initial_state=:unlocked)

회전 포트 (B, F). 입력은 맞물림 신호 E [무차원]이다. 맞물림 비율 f ∈ [0, 1]은
`transition`에 따라 다르다: `:instant`는 f = [E ≥ 0.5] (입력이 0.5를 지날 때의 불연속
한계 변화는 방향 0 감시 함수 E − 0.5로 잡는다), `:scaled`는 f = min(max(E, 0), 1),
`:time_constant`는 상태 f를 df/dt = ([E ≥ 0.5] − f)/T [1/s]로 적분한다 (초기값은 처음
잠김이면 1, 아니면 0). 한계는 tK = t_f f, tP = t_s f, tM = −t_s f [N·m]이며 t_f (운동 마찰
토크)와 t_s (정지 토크)는 t_f ≥ 0, t_s ≥ t_f를 만족해야 한다. 시간 상수 T [s]는 양수다.
"""
struct LogicControlledClutch <: FrictionClutch
    kinetic_torque_N_m::Float64
    static_torque_N_m::Float64
    transition::Symbol
    time_constant_s::Float64
    initial_locked::Bool

    function LogicControlledClutch(; kinetic_torque_N_m=10, static_torque_N_m=20, transition=:instant,
            time_constant_s=0.1, initial_state=:unlocked)
        kinetic = finite_clutch_parameter(kinetic_torque_N_m, :kinetic_torque_N_m)
        static_torque = finite_clutch_parameter(static_torque_N_m, :static_torque_N_m)
        time_constant = finite_clutch_parameter(time_constant_s, :time_constant_s)
        if kinetic < 0
            throw(ArgumentError("kinetic_torque_N_m must be nonnegative"))
        end
        if static_torque < kinetic
            throw(ArgumentError("static_torque_N_m must be at least kinetic_torque_N_m"))
        end
        if transition !== :instant && transition !== :time_constant && transition !== :scaled
            throw(ArgumentError("transition must be :instant, :time_constant, or :scaled"))
        end
        if transition == :time_constant && time_constant <= 0
            throw(ArgumentError("time_constant_s must be positive"))
        end
        validate_clutch_initial_state(initial_state)
        return new(kinetic, static_torque, transition, time_constant, initial_state == :locked)
    end
end

port_domains(::LogicControlledClutch) = (MechanicalRotational, MechanicalRotational)
component_inputs(::LogicControlledClutch) = 1
clutch_initial_locked(component::LogicControlledClutch) = component.initial_locked

function component_states(component::LogicControlledClutch)
    if component.transition == :time_constant
        return 1
    end
    return 0
end

function initial_states(component::LogicControlledClutch)
    if component.transition == :time_constant
        return [component.initial_locked ? 1.0 : 0.0]
    end
    return Float64[]
end

@inline function clutch_engagement(component::LogicControlledClutch, point, view)
    if component.transition == :instant
        return Float64(input(point, view, 1) >= 0.5)
    elseif component.transition == :scaled
        return min(max(input(point, view, 1), 0.0), 1.0)
    end
    return state(point, view, 1)
end

function torque_limits(component::LogicControlledClutch, point, view)
    engagement = clutch_engagement(component, point, view)
    return component.kinetic_torque_N_m * engagement, component.static_torque_N_m * engagement,
        -component.static_torque_N_m * engagement
end

@inline function state_derivatives!(dx, component::LogicControlledClutch, view, point, mode)
    if component.transition == :time_constant
        target = Float64(input(point, view, 1) >= 0.5)
        dx[view.states[1]] = (target - state(point, view, 1)) / component.time_constant_s
    end
    return nothing
end

function clutch_direction_guard(component::LogicControlledClutch, point, view, mode, values)
    if mode == CLUTCH_FREE_MODE || component.transition != :instant
        return values
    end
    return (values[1], values[2], input(point, view, 1) - 0.5)
end

"""
    UnidirectionalClutch(; direction=:positive, initial_state=:unlocked)

회전 포트 (H, R). 입력이 없고 한계는 tK = tP = tM = 0이다 (운동 마찰 토크 조건 없이, 아래
한계 없이 잠긴다). 한 방향 클러치로 S ≥ 0만 허용한다. `direction = :positive`는 B = H,
F = R이고 `:negative`는 B = R, F = H다 (Simscape 소스와 같다).
"""
struct UnidirectionalClutch <: FrictionClutch
    direction::Symbol
    initial_locked::Bool

    function UnidirectionalClutch(; direction=:positive, initial_state=:unlocked)
        if direction !== :positive && direction !== :negative
            throw(ArgumentError("direction must be :positive or :negative"))
        end
        validate_clutch_initial_state(initial_state)
        return new(direction, initial_state == :locked)
    end
end

port_domains(::UnidirectionalClutch) = (MechanicalRotational, MechanicalRotational)
clutch_unidirectional(::UnidirectionalClutch) = true
clutch_initial_locked(component::UnidirectionalClutch) = component.initial_locked

function clutch_base_port(component::UnidirectionalClutch)
    if component.direction == :positive
        return 1
    end
    return 2
end

function clutch_follower_port(component::UnidirectionalClutch)
    if component.direction == :positive
        return 2
    end
    return 1
end

torque_limits(::UnidirectionalClutch, point, view) = (0.0, 0.0, 0.0)

"""
    clutch_effective_radius(geometry, effective_radius_m, outer_diameter_m, inner_diameter_m)

접촉면의 유효 반지름 r [m]을 반환한다. `geometry = :radius`면 주어진 유효 반지름이고,
`:annular`면 바깥·안 지름 d_o > d_i > 0에서 r = (d_o³ − d_i³) / (3 (d_o² − d_i²))이다.
"""
function clutch_effective_radius(geometry, effective_radius_m, outer_diameter_m, inner_diameter_m)
    if geometry == :radius
        radius = finite_clutch_parameter(effective_radius_m, :effective_radius_m)
        if radius <= 0
            throw(ArgumentError("effective_radius_m must be positive"))
        end
        return radius
    end
    outer = finite_clutch_parameter(outer_diameter_m, :outer_diameter_m)
    inner = finite_clutch_parameter(inner_diameter_m, :inner_diameter_m)
    if inner <= 0
        throw(ArgumentError("inner_diameter_m must be positive"))
    end
    if outer <= inner
        throw(ArgumentError("outer_diameter_m must exceed inner_diameter_m"))
    end
    return (outer^3 - inner^3) / (3 * (outer^2 - inner^2))
end

"""
    LoadedContactRotationalFriction(; geometry=:radius, effective_radius_m=0.13,
                                    outer_diameter_m=0.15, inner_diameter_m=0.1,
                                    static_coefficient=0.35, kinetic_coefficient=0.3,
                                    threshold_force_N=1, viscous_N_m_s_rad=0, initial_state=:unlocked)

회전 포트 (B, F). 입력은 수직력 N [N]이다. s = (N − N_min) r [N ≥ N_min, 0 그 밖]이고
r [m]은 `geometry = :radius`면 주어진 유효 반지름, `:annular`면
r = (d_o³ − d_i³) / (3 (d_o² − d_i²)) (바깥·안 지름 d_o > d_i > 0)이다. 한계는
tK = μ_k s, tP = μ_s s, tM = −μ_s s [N·m]이며 μ_k > 0, μ_s > μ_k, N_min ≥ 0이다.
점성 계수 b [N·m·s/rad]는 0 이상이다.
"""
struct LoadedContactRotationalFriction <: FrictionClutch
    effective_radius_m::Float64
    static_coefficient::Float64
    kinetic_coefficient::Float64
    threshold_force_N::Float64
    viscous_N_m_s_rad::Float64
    initial_locked::Bool

    function LoadedContactRotationalFriction(; geometry=:radius, effective_radius_m=0.13,
            outer_diameter_m=0.15, inner_diameter_m=0.1, static_coefficient=0.35, kinetic_coefficient=0.3,
            threshold_force_N=1, viscous_N_m_s_rad=0, initial_state=:unlocked)
        if geometry !== :radius && geometry !== :annular
            throw(ArgumentError("geometry must be :radius or :annular"))
        end
        static_mu = finite_clutch_parameter(static_coefficient, :static_coefficient)
        kinetic_mu = finite_clutch_parameter(kinetic_coefficient, :kinetic_coefficient)
        threshold = finite_clutch_parameter(threshold_force_N, :threshold_force_N)
        viscous = finite_clutch_parameter(viscous_N_m_s_rad, :viscous_N_m_s_rad)
        if kinetic_mu <= 0
            throw(ArgumentError("kinetic_coefficient must be positive"))
        end
        if static_mu <= kinetic_mu
            throw(ArgumentError("static_coefficient must exceed kinetic_coefficient"))
        end
        if threshold < 0
            throw(ArgumentError("threshold_force_N must be nonnegative"))
        end
        if viscous < 0
            throw(ArgumentError("viscous_N_m_s_rad must be nonnegative"))
        end
        radius = clutch_effective_radius(geometry, effective_radius_m, outer_diameter_m, inner_diameter_m)
        validate_clutch_initial_state(initial_state)
        return new(radius, static_mu, kinetic_mu, threshold, viscous, initial_state == :locked)
    end
end

port_domains(::LoadedContactRotationalFriction) = (MechanicalRotational, MechanicalRotational)
component_inputs(::LoadedContactRotationalFriction) = 1
clutch_viscous_coefficient(component::LoadedContactRotationalFriction) = component.viscous_N_m_s_rad
clutch_initial_locked(component::LoadedContactRotationalFriction) = component.initial_locked
has_clutch_threshold(::LoadedContactRotationalFriction) = true

# m = N − N_min [N].
function clutch_threshold_margin(component::LoadedContactRotationalFriction, point, view)
    normal_force = input(point, view, 1)
    return normal_force - component.threshold_force_N
end

function torque_limits(component::LoadedContactRotationalFriction, point, view)
    normal_force = input(point, view, 1)
    if normal_force >= component.threshold_force_N
        scale = (normal_force - component.threshold_force_N) * component.effective_radius_m
    else
        scale = 0.0
    end
    kinetic = component.kinetic_coefficient * scale
    static_limit = component.static_coefficient * scale
    return kinetic, static_limit, -static_limit
end

"""
    LoadedContactTranslationalFriction(; static_coefficient=0.35, kinetic_coefficient=0.3,
                                       threshold_force_N=1, viscous_N_s_m=0, initial_state=:unlocked)

직선 포트 (B, F). 입력은 수직력 N [N]이다. s = (N − N_min) [N ≥ N_min, 0 그 밖]이고
한계는 tK = μ_k s, tP = μ_s s, tM = −μ_s s [N]이며 μ_k > 0, μ_s > μ_k, N_min ≥ 0이다
(Simscape의 바퀴·축 변환과 같은 식에서 반지름을 1 m로 둔 것과 같다). 점성 계수
b [N·s/m]는 0 이상이다.
"""
struct LoadedContactTranslationalFriction <: FrictionClutch
    static_coefficient::Float64
    kinetic_coefficient::Float64
    threshold_force_N::Float64
    viscous_N_s_m::Float64
    initial_locked::Bool

    function LoadedContactTranslationalFriction(; static_coefficient=0.35, kinetic_coefficient=0.3,
            threshold_force_N=1, viscous_N_s_m=0, initial_state=:unlocked)
        static_mu = finite_clutch_parameter(static_coefficient, :static_coefficient)
        kinetic_mu = finite_clutch_parameter(kinetic_coefficient, :kinetic_coefficient)
        threshold = finite_clutch_parameter(threshold_force_N, :threshold_force_N)
        viscous = finite_clutch_parameter(viscous_N_s_m, :viscous_N_s_m)
        if kinetic_mu <= 0
            throw(ArgumentError("kinetic_coefficient must be positive"))
        end
        if static_mu <= kinetic_mu
            throw(ArgumentError("static_coefficient must exceed kinetic_coefficient"))
        end
        if threshold < 0
            throw(ArgumentError("threshold_force_N must be nonnegative"))
        end
        if viscous < 0
            throw(ArgumentError("viscous_N_s_m must be nonnegative"))
        end
        validate_clutch_initial_state(initial_state)
        return new(static_mu, kinetic_mu, threshold, viscous, initial_state == :locked)
    end
end

port_domains(::LoadedContactTranslationalFriction) = (MechanicalTranslational, MechanicalTranslational)
component_inputs(::LoadedContactTranslationalFriction) = 1
clutch_viscous_coefficient(component::LoadedContactTranslationalFriction) = component.viscous_N_s_m
clutch_initial_locked(component::LoadedContactTranslationalFriction) = component.initial_locked
has_clutch_threshold(::LoadedContactTranslationalFriction) = true

# m = N − N_min [N].
function clutch_threshold_margin(component::LoadedContactTranslationalFriction, point, view)
    normal_force = input(point, view, 1)
    return normal_force - component.threshold_force_N
end

function torque_limits(component::LoadedContactTranslationalFriction, point, view)
    normal_force = input(point, view, 1)
    if normal_force >= component.threshold_force_N
        scale = normal_force - component.threshold_force_N
    else
        scale = 0.0
    end
    kinetic = component.kinetic_coefficient * scale
    static_limit = component.static_coefficient * scale
    return kinetic, static_limit, -static_limit
end

"""
    DiscFrictionClutch(; geometry=:radius, effective_radius_m=0.13, outer_diameter_m=0.15,
                       inner_diameter_m=0.1, surface_count=4, piston_area_m2=0.001, derating_factor=1,
                       threshold_pressure_Pa=100, static_coefficient=0.35, kinetic_coefficient=0.3,
                       viscous_N_m_s_rad=0, unidirectional=false, initial_state=:unlocked)

회전 포트 (B, F). 입력은 작동 압력 P [Pa]다. s = (P − p_min) r nS A d_f [N·m] (P ≥ p_min, 0 그 밖)이고
r [m]은 `geometry = :radius`면 주어진 유효 반지름, `:annular`면 (d_o³ − d_i³) / (3 (d_o² − d_i²))이다.
nS는 마찰면 수, A [m²]는 피스톤 면적, d_f는 감쇠 계수 (derating factor), p_min [Pa]는 문턱 압력이다.
한계는 tK = μ_k s, tP = μ_s s, tM = −μ_s s [N·m]이며 `LoadedContactRotationalFriction`과 같은 검사
(기하, μ_k > 0, μ_s > μ_k, b ≥ 0)에 nS ≥ 1, A > 0, 0 < d_f ≤ 1, p_min ≥ 0을 더한다.
`unidirectional`이 true면 S ≥ 0만 허용하고 역방향 모드와 아래 한계를 쓰지 않는다.
"""
struct DiscFrictionClutch <: FrictionClutch
    effective_radius_m::Float64
    surface_count::Float64
    piston_area_m2::Float64
    derating_factor::Float64
    threshold_pressure_Pa::Float64
    static_coefficient::Float64
    kinetic_coefficient::Float64
    viscous_N_m_s_rad::Float64
    unidirectional::Bool
    initial_locked::Bool

    function DiscFrictionClutch(; geometry=:radius, effective_radius_m=0.13, outer_diameter_m=0.15,
            inner_diameter_m=0.1, surface_count=4, piston_area_m2=0.001, derating_factor=1,
            threshold_pressure_Pa=100, static_coefficient=0.35, kinetic_coefficient=0.3,
            viscous_N_m_s_rad=0, unidirectional=false, initial_state=:unlocked)
        if geometry !== :radius && geometry !== :annular
            throw(ArgumentError("geometry must be :radius or :annular"))
        end
        static_mu = finite_clutch_parameter(static_coefficient, :static_coefficient)
        kinetic_mu = finite_clutch_parameter(kinetic_coefficient, :kinetic_coefficient)
        threshold = finite_clutch_parameter(threshold_pressure_Pa, :threshold_pressure_Pa)
        viscous = finite_clutch_parameter(viscous_N_m_s_rad, :viscous_N_m_s_rad)
        surfaces = finite_clutch_parameter(surface_count, :surface_count)
        piston_area = finite_clutch_parameter(piston_area_m2, :piston_area_m2)
        derating = finite_clutch_parameter(derating_factor, :derating_factor)
        if kinetic_mu <= 0
            throw(ArgumentError("kinetic_coefficient must be positive"))
        end
        if static_mu <= kinetic_mu
            throw(ArgumentError("static_coefficient must exceed kinetic_coefficient"))
        end
        if threshold < 0
            throw(ArgumentError("threshold_pressure_Pa must be nonnegative"))
        end
        if viscous < 0
            throw(ArgumentError("viscous_N_m_s_rad must be nonnegative"))
        end
        if surfaces < 1
            throw(ArgumentError("surface_count must be at least 1"))
        end
        if piston_area <= 0
            throw(ArgumentError("piston_area_m2 must be positive"))
        end
        if derating <= 0 || derating > 1
            throw(ArgumentError("derating_factor must be in (0, 1]"))
        end
        radius = clutch_effective_radius(geometry, effective_radius_m, outer_diameter_m, inner_diameter_m)
        validate_clutch_initial_state(initial_state)
        return new(radius, surfaces, piston_area, derating, threshold, static_mu, kinetic_mu, viscous,
            unidirectional, initial_state == :locked)
    end
end

port_domains(::DiscFrictionClutch) = (MechanicalRotational, MechanicalRotational)
component_inputs(::DiscFrictionClutch) = 1
clutch_viscous_coefficient(component::DiscFrictionClutch) = component.viscous_N_m_s_rad
clutch_unidirectional(component::DiscFrictionClutch) = component.unidirectional
clutch_initial_locked(component::DiscFrictionClutch) = component.initial_locked
has_clutch_threshold(::DiscFrictionClutch) = true

# m = P − p_min [Pa].
function clutch_threshold_margin(component::DiscFrictionClutch, point, view)
    pressure_Pa = input(point, view, 1)
    return pressure_Pa - component.threshold_pressure_Pa
end

function torque_limits(component::DiscFrictionClutch, point, view)
    pressure_Pa = input(point, view, 1)
    # s = (P − p_min) r nS A d_f [N·m]: 압력 초과분 × 피스톤 힘 계수 × 유효 반지름.
    if pressure_Pa >= component.threshold_pressure_Pa
        scale = (pressure_Pa - component.threshold_pressure_Pa) * component.effective_radius_m *
            component.surface_count * component.piston_area_m2 * component.derating_factor
    else
        scale = 0.0
    end
    kinetic = component.kinetic_coefficient * scale
    static_limit = component.static_coefficient * scale
    return kinetic, static_limit, -static_limit
end
