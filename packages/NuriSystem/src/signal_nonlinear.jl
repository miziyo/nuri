# 구간별 신호 식과 영점 교차에 따른 모드 전환을 정의한다.

"""
    Sign()

SI 단위의 입력에서 무차원 y = sign(u₁)을 얻는다. 시작 모드는 −1, 0, 1 중
입력의 부호다. 입력이 0에서 출발하면 부호를 직접 읽는다. 양수나 음수로 정한
모드는 g = u₁의 양방향 교차에서 뒤집고 적분 걸음 안에서는 유지한다.
"""
struct Sign <: Block end

n_inputs(::Sign) = 1
n_outputs(::Sign) = 1
has_direct_feedthrough(::Sign) = true
n_events(::Sign) = 1
event_directions(::Sign) = [0]
event_terminal(::Sign) = [true]
simulation_internal_state(::Sign) = SignalMode(0)

function outputs!(y, ::Sign, x, u, t)
    y[1] = sign(u[1])
    return nothing
end

function simulation_output!(y, ::Sign, x, u, t, mode, workspace)
    # 0에서 출발한 연속 입력은 첫 번째 교차가 오기 전에도 부호가 생긴다.
    y[1] = mode.region == 0 ? sign(u[1]) : mode.region
    return nothing
end

function event_values!(g, ::Sign, x, u, t, mode)
    g[1] = u[1]
    return nothing
end

function apply_event!(x, ::Sign, u, t, index, mode)
    mode.region = -mode.region
    return nothing
end

function refresh_mode!(mode, ::Sign, x, u, t)
    if u[1] != 0 && mode.region * u[1] <= 0
        mode.region = Int(sign(u[1]))
    end
    return nothing
end

# 연속 교차에서는 0에서 모드를 보존한다. 앞 블록의 사건으로 입력이 0으로 뛰면 sign(0) = 0이다.
function jump_mode!(mode, ::Sign, x, u, t)
    mode.region = Int(sign(u[1]))
    return nothing
end

function start_mode!(mode, ::Sign, x, u, t, x_probe, u_probe, t_probe)
    mode.region = Int(sign(u[1]))
    return nothing
end

"""
    Max(; zero_crossing=true)

u₁ ≥ u₂이면 y = u₁, 그 외에는 y = u₂다. 입출력은 같은 SI 단위를 쓴다.
감시를 켜면 g = u₁ − u₂의 양방향 교차에서 선택한 포트(모드 1 또는 2)를 바꾼다.
"""
struct Max <: Block
    zero_crossing::Bool

    function Max(; zero_crossing=true)
        return new(zero_crossing)
    end
end

"""
    Min(; zero_crossing=true)

u₁ ≤ u₂이면 y = u₁, 그 외에는 y = u₂다. 입출력은 같은 SI 단위를 쓴다.
감시를 켜면 g = u₁ − u₂의 양방향 교차에서 선택한 포트(모드 1 또는 2)를 바꾼다.
"""
struct Min <: Block
    zero_crossing::Bool

    function Min(; zero_crossing=true)
        return new(zero_crossing)
    end
end

const ExtremeSignal = Union{Max, Min}

n_inputs(::ExtremeSignal) = 2
n_outputs(::ExtremeSignal) = 1
has_direct_feedthrough(::ExtremeSignal) = true
n_events(block::ExtremeSignal) = Int(block.zero_crossing)
event_directions(block::ExtremeSignal) = block.zero_crossing ? [0] : Int[]
event_terminal(block::ExtremeSignal) = fill(true, n_events(block))
simulation_internal_state(block::ExtremeSignal) = block.zero_crossing ? SignalMode(1) : nothing

extreme_port(::Max, u) = u[1] >= u[2] ? 1 : 2
extreme_port(::Min, u) = u[1] <= u[2] ? 1 : 2

function outputs!(y, block::ExtremeSignal, x, u, t)
    y[1] = u[extreme_port(block, u)]
    return nothing
end

function simulation_output!(y, ::ExtremeSignal, x, u, t, mode::SignalMode, workspace)
    y[1] = u[mode.region]
    return nothing
end

function event_values!(g, ::ExtremeSignal, x, u, t, mode)
    g[1] = u[1] - u[2]
    return nothing
end

function apply_event!(x, ::ExtremeSignal, u, t, index, mode)
    mode.region = 3 - mode.region
    return nothing
end

function refresh_mode!(mode, block::ExtremeSignal, x, u, t)
    if u[1] != u[2]
        mode.region = extreme_port(block, u)
    end
    return nothing
end

function start_mode!(mode, block::ExtremeSignal, x, u, t, x_probe, u_probe, t_probe)
    mode.region = extreme_port(block, u)
    return nothing
end

"""
    Saturation(; upper=0.5, lower=-0.5, zero_crossing=true)

y = max(min(u₁, upper), lower). 입출력과 한계는 같은 SI 단위를 쓴다.
감시를 켜면 g₁ = u₁ − upper, g₂ = u₁ − lower의 양방향 교차에서
아래(−1), 가운데(0), 위(1) 모드를 전환한다.
"""
struct Saturation <: Block
    upper::Float64
    lower::Float64
    zero_crossing::Bool

    function Saturation(; upper=0.5, lower=-0.5, zero_crossing=true)
        lower_limit, upper_limit = signal_limits(lower, upper)
        return new(upper_limit, lower_limit, zero_crossing)
    end
end

"""
    DeadZone(; upper=0.5, lower=-0.5, zero_crossing=true)

y = min(u₁ − lower, 0) + max(u₁ − upper, 0). 입출력과 한계는 같은 SI 단위를 쓴다.
감시를 켜면 g₁ = u₁ − upper, g₂ = u₁ − lower의 양방향 교차에서
아래(−1), 가운데(0), 위(1) 모드를 전환한다.
"""
struct DeadZone <: Block
    upper::Float64
    lower::Float64
    zero_crossing::Bool

    function DeadZone(; upper=0.5, lower=-0.5, zero_crossing=true)
        lower_limit, upper_limit = signal_limits(lower, upper)
        return new(upper_limit, lower_limit, zero_crossing)
    end
end

const BoundedSignal = Union{Saturation, DeadZone}

n_inputs(::BoundedSignal) = 1
n_outputs(::BoundedSignal) = 1
has_direct_feedthrough(::BoundedSignal) = true
n_events(block::BoundedSignal) = block.zero_crossing ? 2 : 0
event_directions(block::BoundedSignal) = fill(0, n_events(block))
event_terminal(block::BoundedSignal) = fill(true, n_events(block))
simulation_internal_state(block::BoundedSignal) = block.zero_crossing ? SignalMode(0) : nothing

function outputs!(y, block::Saturation, x, u, t)
    y[1] = max(min(u[1], block.upper), block.lower)
    return nothing
end

function outputs!(y, block::DeadZone, x, u, t)
    y[1] = min(u[1] - block.lower, 0.0) + max(u[1] - block.upper, 0.0)
    return nothing
end

function simulation_output!(y, block::Saturation, x, u, t, mode::SignalMode, workspace)
    if mode.region == 1
        y[1] = block.upper
    elseif mode.region == -1
        y[1] = block.lower
    else
        y[1] = u[1]
    end
    return nothing
end

function simulation_output!(y, block::DeadZone, x, u, t, mode::SignalMode, workspace)
    if mode.region == 1
        y[1] = u[1] - block.upper
    elseif mode.region == -1
        y[1] = u[1] - block.lower
    else
        y[1] = 0.0
    end
    return nothing
end

function event_values!(g, block::BoundedSignal, x, u, t, mode)
    g[1] = u[1] - block.upper
    g[2] = u[1] - block.lower
    return nothing
end

function apply_event!(x, ::BoundedSignal, u, t, index, mode)
    if index == 1
        mode.region = mode.region == 1 ? 0 : 1
    else
        mode.region = mode.region == -1 ? 0 : -1
    end
    return nothing
end

function bounded_region(block, u)
    if u > block.upper
        return 1
    elseif u < block.lower
        return -1
    end
    return 0
end

function within_bounded_region(block, region, u)
    if region == 1
        return u >= block.upper
    elseif region == -1
        return u <= block.lower
    end
    return block.lower <= u <= block.upper
end

function refresh_mode!(mode, block::BoundedSignal, x, u, t)
    if !within_bounded_region(block, mode.region, u[1])
        mode.region = bounded_region(block, u[1])
    end
    return nothing
end

function start_mode!(mode, block::Saturation, x, u, t, x_probe, u_probe, t_probe)
    # 처음 값이 경계에 놓였으면 바로 다음에 들어가는 구간으로 시작한다.
    if u[1] == block.lower && u_probe[1] < block.lower
        mode.region = -1
    elseif u[1] == block.upper && u_probe[1] > block.upper
        mode.region = 1
    else
        mode.region = bounded_region(block, u[1])
    end
    return nothing
end

function start_mode!(mode, block::BoundedSignal, x, u, t, x_probe, u_probe, t_probe)
    mode.region = bounded_region(block, u[1])
    return nothing
end

"""
    ThresholdSwitch(; threshold=0.5, zero_crossing=true)

u₂ ≥ threshold이면 y = u₁, 그 외에는 y = u₃다. u₂와 문턱값은 같은 SI 단위를
쓰고, u₁, u₃, y도 단위를 맞춘다. 감시를 켜면 g = u₂ − threshold의 양방향
교차에서 모드 1(u₁)과 0(u₃)을 바꾼다. 시작할 때 문턱값과 같으면 모드는 1이다.
다른 사건으로 u₂가 뛰어 문턱값과 정확히 같아져도 모드는 1이다. 같은 시각에 교차로 바꾼 모드는 그대로 둔다.
"""
struct ThresholdSwitch <: Block
    threshold::Float64
    zero_crossing::Bool

    function ThresholdSwitch(; threshold=0.5, zero_crossing=true)
        return new(signal_parameter(threshold, "ThresholdSwitch threshold"), zero_crossing)
    end
end

mutable struct ThresholdSwitchMode
    region::Int
    crossed_s::Float64      # 마지막으로 교차에서 모드를 바꾼 시각 [s]
    crossed_input::Float64  # 그때의 제어 입력
end

n_inputs(::ThresholdSwitch) = 3
n_outputs(::ThresholdSwitch) = 1
has_direct_feedthrough(::ThresholdSwitch) = true
n_events(block::ThresholdSwitch) = Int(block.zero_crossing)
event_directions(block::ThresholdSwitch) = block.zero_crossing ? [0] : Int[]
event_terminal(block::ThresholdSwitch) = fill(true, n_events(block))
simulation_internal_state(block::ThresholdSwitch) = block.zero_crossing ? ThresholdSwitchMode(0, NaN, NaN) : nothing

function outputs!(y, block::ThresholdSwitch, x, u, t)
    y[1] = u[2] >= block.threshold ? u[1] : u[3]
    return nothing
end

function simulation_output!(y, ::ThresholdSwitch, x, u, t, mode::ThresholdSwitchMode, workspace)
    y[1] = mode.region == 1 ? u[1] : u[3]
    return nothing
end

function event_values!(g, block::ThresholdSwitch, x, u, t, mode)
    g[1] = u[2] - block.threshold
    return nothing
end

function apply_event!(x, ::ThresholdSwitch, u, t, index, mode)
    mode.region = 1 - mode.region
    mode.crossed_s = t
    mode.crossed_input = u[2]
    return nothing
end

function refresh_mode!(mode, block::ThresholdSwitch, x, u, t)
    # 찾은 교차 시각은 반올림만큼 이를 수 있다. 입력이 그대로면 교차가 고른 모드를 지킨다.
    if mode.crossed_s == t && mode.crossed_input == u[2]
        return nothing
    elseif u[2] > block.threshold
        mode.region = 1
    elseif u[2] < block.threshold
        mode.region = 0
    elseif mode.crossed_s != t
        mode.region = 1
    end
    return nothing
end

function start_mode!(mode, block::ThresholdSwitch, x, u, t, x_probe, u_probe, t_probe)
    # 문턱에서 시작하면 바로 다음 순간의 쪽을 고른다.
    control = u[2] == block.threshold ? u_probe[2] : u[2]
    mode.region = control >= block.threshold ? 1 : 0
    return nothing
end

"""
    RoundingFunction(kind; zero_crossing=true)

y = floor(u₁), ceil(u₁), round(u₁) 또는 trunc(u₁)을 계산한다. kind는 각각
:floor, :ceil, :round, :fix다. 반올림에서 절반은 0에서 먼 쪽으로 보낸다.
입출력은 같은 SI 단위를 쓴다. 걸음 안에서 정수 출력 모드 k를 고정한다.
g₁ = u₁ − hi(k)의 상승 교차에서는 k + 1, g₂ = u₁ − lo(k)의 하강
교차에서는 k − 1로 바꾼다. `zero_crossing=false`면 모드를 두지 않고
입력에서 바로 계산한다. 표본 사이에 값이 고정되는 신호에 쓴다.
"""
struct RoundingFunction <: Block
    kind::Symbol
    zero_crossing::Bool

    function RoundingFunction(kind; zero_crossing=true)
        if kind ∉ (:floor, :ceil, :round, :fix)
            throw(ArgumentError("invalid RoundingFunction kind: $kind"))
        end
        return new(kind, zero_crossing)
    end
end

n_inputs(::RoundingFunction) = 1
n_outputs(::RoundingFunction) = 1
has_direct_feedthrough(::RoundingFunction) = true
n_events(block::RoundingFunction) = block.zero_crossing ? 2 : 0
event_directions(block::RoundingFunction) = block.zero_crossing ? [1, -1] : Int[]
event_terminal(block::RoundingFunction) = block.zero_crossing ? [true, true] : Bool[]
simulation_internal_state(block::RoundingFunction) = block.zero_crossing ? SignalMode(0.0) : nothing

function rounding_value(kind, u)
    if kind == :floor
        return floor(u)
    elseif kind == :ceil
        return ceil(u)
    elseif kind == :round
        return round(u, RoundNearestTiesAway)
    end
    return trunc(u)
end

function rounding_bounds(kind, k)
    if kind == :floor
        return k, k + 1
    elseif kind == :ceil
        return k - 1, k
    elseif kind == :round
        return k - 0.5, k + 0.5
    elseif k > 0
        return k, k + 1
    elseif k < 0
        return k - 1, k
    end
    # :fix에서 모드 0의 감시 경계는 −1과 +1이다.
    return -1.0, 1.0
end

function outputs!(y, block::RoundingFunction, x, u, t)
    y[1] = rounding_value(block.kind, u[1])
    return nothing
end

function simulation_output!(y, block::RoundingFunction, x, u, t, mode, workspace)
    y[1] = block.zero_crossing ? mode.region : rounding_value(block.kind, u[1])
    return nothing
end

function event_values!(g, block::RoundingFunction, x, u, t, mode)
    lower, upper = rounding_bounds(block.kind, mode.region)
    g[1] = u[1] - upper
    g[2] = u[1] - lower
    return nothing
end

function apply_event!(x, ::RoundingFunction, u, t, index, mode)
    mode.region += index == 1 ? 1 : -1
    return nothing
end

function refresh_mode!(mode, block::RoundingFunction, x, u, t)
    lower, upper = rounding_bounds(block.kind, mode.region)
    if u[1] < lower || u[1] > upper
        mode.region = rounding_value(block.kind, u[1])
    end
    return nothing
end

function jump_mode!(mode, block::RoundingFunction, x, u, t)
    mode.region = rounding_value(block.kind, u[1])
    return nothing
end

function start_mode!(mode, block::RoundingFunction, x, u, t, x_probe, u_probe, t_probe)
    mode.region = rounding_value(block.kind, u[1])
    return nothing
end
