# 절댓값과 상태 이벤트로 출력을 바꾸거나 기록하는 신호 블록을 정의한다.

"""
    Abs(; zero_crossing=false)

입력과 같은 SI 단위로 y = |u₁|을 출력한다. 감시를 켜면 걸음 안에서
y = s u₁의 부호 s = ±1을 고정하고 g = u₁의 양방향 교차에서 뒤집는다.
"""
struct Abs <: Block
    zero_crossing::Bool

    function Abs(; zero_crossing=false)
        return new(zero_crossing)
    end
end

n_inputs(::Abs) = 1
n_outputs(::Abs) = 1
has_direct_feedthrough(::Abs) = true
n_events(block::Abs) = Int(block.zero_crossing)
event_directions(block::Abs) = block.zero_crossing ? [0] : Int[]
event_terminal(block::Abs) = fill(true, n_events(block))
simulation_internal_state(block::Abs) = block.zero_crossing ? SignalMode(1) : nothing

function outputs!(y, ::Abs, x, u, t)
    y[1] = abs(u[1])
    return nothing
end

function simulation_output!(y, ::Abs, x, u, t, mode::SignalMode, workspace)
    y[1] = mode.region * u[1]
    return nothing
end

function event_values!(g, ::Abs, x, u, t, mode)
    g[1] = u[1]
    return nothing
end

function apply_event!(x, ::Abs, u, t, index, mode)
    mode.region = -mode.region
    return nothing
end

function refresh_mode!(mode, ::Abs, x, u, t)
    if u[1] > 0
        mode.region = 1
    elseif u[1] < 0
        mode.region = -1
    end
    return nothing
end

function start_mode!(mode, ::Abs, x, u, t, x_probe, u_probe, t_probe)
    mode.region = u[1] < 0 ? -1 : 1
    return nothing
end

"""
    Switch(threshold)

u₂ > threshold이면 y = u₁, u₂ < threshold이면 y = u₃이다.
감시 함수 g = u₂ − threshold의 양방향 교차에서 모드를 반대쪽으로 바꾸고 적분을 다시 시작한다.
u₂ = threshold이면 모드를 그대로 둔다 (시작할 때는 y = u₃).
u₂와 threshold는 같은 SI 단위를 쓰고 u₁, u₃, y도 단위를 맞춘다.
"""
struct Switch <: Block
    threshold::Float64
end

mutable struct SwitchMode
    upper::Bool
end

n_inputs(::Switch) = 3
n_outputs(::Switch) = 1
has_direct_feedthrough(::Switch) = true
n_events(::Switch) = 1
event_directions(::Switch) = [0]
event_terminal(::Switch) = [true]
simulation_internal_state(::Switch) = SwitchMode(false)

function outputs!(y, block::Switch, x, u, t)
    y[1] = u[2] > block.threshold ? u[1] : u[3]
    return nothing
end

function simulation_output!(y, ::Switch, x, u, t, mode, workspace)
    # 걸음 안에서 모드를 고정해야 우변의 불연속으로 오차 추정이 깨지지 않는다.
    y[1] = mode.upper ? u[1] : u[3]
    return nothing
end

function event_values!(g, block::Switch, x, u, t, mode)
    g[1] = u[2] - block.threshold
    return nothing
end

function apply_event!(x, ::Switch, u, t, index, mode)
    # 교차는 제어 입력이 반대쪽으로 넘어갔다는 뜻이다.
    # 사건 시각에 g가 정확히 0이어도 교차 방향의 모드를 고른다.
    mode.upper = !mode.upper
    return nothing
end

function refresh_mode!(mode, block::Switch, x, u, t)
    # 부호가 분명할 때만 모드를 정한다. g = 0이면 사건이 정한 모드를 지킨다.
    if u[2] > block.threshold
        mode.upper = true
    elseif u[2] < block.threshold
        mode.upper = false
    end
    return nothing
end

function jump_mode!(mode, block::Switch, x, u, t)
    mode.upper = u[2] >= block.threshold
    return nothing
end

"""
    Toggle(; direction=-1, initial=0.0)

초깃값이 0 또는 1인 무차원 값 y를 출력한다.
지정한 방향에서 g = u₁이 0을 지나면 y⁺ = 1 − y⁻로 바꾸고 재시작한다.
방향은 −1, 0, +1이며 각각 하강, 양쪽, 상승이다.
"""
struct Toggle <: Block
    direction::Int
    initial::Float64

    function Toggle(; direction=-1, initial=0.0)
        check_event_direction(direction)
        if initial != 0 && initial != 1
            throw(ArgumentError("toggle initial value must be 0 or 1"))
        end
        return new(direction, initial)
    end
end

mutable struct ToggleMode
    value::Float64
end

n_inputs(::Toggle) = 1
n_outputs(::Toggle) = 1
has_direct_feedthrough(::Toggle) = false
n_events(::Toggle) = 1
event_directions(block::Toggle) = [block.direction]
event_terminal(::Toggle) = [true]
simulation_internal_state(block::Toggle) = ToggleMode(block.initial)

function outputs!(y, block::Toggle, x, u, t)
    y[1] = block.initial
    return nothing
end

function simulation_output!(y, ::Toggle, x, u, t, mode, workspace)
    y[1] = mode.value
    return nothing
end

function event_values!(g, ::Toggle, x, u, t, mode)
    g[1] = u[1]
    return nothing
end

function apply_event!(x, ::Toggle, u, t, index, mode)
    mode.value = 1.0 - mode.value
    return nothing
end

"""
    HitCrossing(; direction=0)

입력을 그대로 출력한다(y = u₁). g = u₁이 지정 방향으로 0을 지나면 기록한다.
방향은 −1, 0, +1이며 각각 하강, 양쪽, 상승이다.
"""
struct HitCrossing <: Block
    direction::Int

    function HitCrossing(; direction=0)
        check_event_direction(direction)
        return new(direction)
    end
end

n_inputs(::HitCrossing) = 1
n_outputs(::HitCrossing) = 1
has_direct_feedthrough(::HitCrossing) = true
n_events(::HitCrossing) = 1
event_directions(block::HitCrossing) = [block.direction]
event_terminal(::HitCrossing) = [false]

function outputs!(y, ::HitCrossing, x, u, t)
    y[1] = u[1]
    return nothing
end

function event_values!(g, ::HitCrossing, x, u, t, mode)
    g[1] = u[1]
    return nothing
end
