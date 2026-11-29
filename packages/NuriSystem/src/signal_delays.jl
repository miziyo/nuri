# 고정 지연과 가변 지연으로 입력의 과거 값을 조회한다.

mutable struct SignalHistoryMode
    history::SignalHistory
    region::Int
end

mutable struct ConstantDelayMode
    history::SignalHistory
    region::Int
    breaks_s::Vector{Float64}
end

"""
    ConstantDelay(; delay_s=1, input_history=0)

지연 τ = delay_s [s] 뒤의 신호 y(t) = u(t − τ)를 출력한다(모드 1).
t < τ에서는 y(t) = input_history다(모드 0). 신호는 해당 SI 단위를 쓴다.
감시 함수 g = t − b는 첫 지연 시각과 입력의 도약을 옮긴 시각 b에서 상승 교차한다.
"""
struct ConstantDelay <: Block
    delay_s::Float64
    input_history::Float64

    function ConstantDelay(; delay_s=1, input_history=0)
        delay_s = signal_parameter(delay_s, "delay_s")
        if delay_s <= 0
            throw(ArgumentError("delay_s must be positive"))
        end
        return new(delay_s, signal_parameter(input_history, "input_history"))
    end
end

n_inputs(::ConstantDelay) = 1
n_outputs(::ConstantDelay) = 1
has_direct_feedthrough(::ConstantDelay) = false
n_events(::ConstantDelay) = 1
event_directions(::ConstantDelay) = [1]
event_terminal(::ConstantDelay) = [true]
records_history(::ConstantDelay) = true
block_maximum_step_s(block::ConstantDelay) = block.delay_s
history_lookback_s(block::ConstantDelay) = block.delay_s

function simulation_internal_state(block::ConstantDelay)
    return ConstantDelayMode(SignalHistory(), 0, [block.delay_s])
end

function outputs!(y, block::ConstantDelay, x, u, t)
    y[1] = block.input_history
    return nothing
end

function simulation_output!(y, block::ConstantDelay, x, u, t, mode, workspace)
    past = mode.region == 1 ? lookup_history(mode.history, t - block.delay_s) : nothing
    y[1] = isnothing(past) ? block.input_history : past[1]
    return nothing
end

function event_values!(g, block::ConstantDelay, x, u, t, mode)
    g[1] = isempty(mode.breaks_s) ? -1.0 : t - first(mode.breaks_s)
    return nothing
end

function apply_event!(x, block::ConstantDelay, u, t, index, mode)
    mode.region = 1
    return nothing
end

function refresh_mode!(mode, block::ConstantDelay, x, u, t)
    mode.region = t < block.delay_s ? 0 : 1
    while !isempty(mode.breaks_s) && first(mode.breaks_s) <= t
        popfirst!(mode.breaks_s)
    end
    return nothing
end

function record_history!(mode, block::ConstantDelay, x, u, t, new_segment)
    history = mode.history
    # 같은 시각의 사건 전후 입력이 실제로 다를 때만 도약을 전파한다.
    if new_segment && !isempty(history.segments)
        previous = last(last(history.segments).nodes)
        if u[1] != previous.values[1]
            push!(mode.breaks_s, t + block.delay_s)
        end
    end
    return store_block_history!(history, t, [u[1]], nothing, new_segment, history_lookback_s(block))
end

"""
    VariableDelay(; maximum_delay_s=10)

입력 (u₁, d, h)에서 y(t) = u₁(t − d(t)) (모드 1) 또는
y(t) = h(t) (t − d(t) < 0인 모드 0)를 출력한다. d는 [s]이며
0 ≤ d ≤ maximum_delay_s여야 한다. u₁, h, y는 같은 SI 단위다.
감시 함수 g = t − d의 양방향 교차에서 모드를 바꾼다.
"""
struct VariableDelay <: Block
    maximum_delay_s::Float64

    function VariableDelay(; maximum_delay_s=10)
        maximum_delay_s = signal_parameter(maximum_delay_s, "maximum_delay_s")
        if maximum_delay_s <= 0
            throw(ArgumentError("maximum_delay_s must be positive"))
        end
        return new(maximum_delay_s)
    end
end

n_inputs(::VariableDelay) = 3
n_outputs(::VariableDelay) = 1
has_direct_feedthrough(::VariableDelay) = true
n_events(::VariableDelay) = 1
event_directions(::VariableDelay) = [0]
event_terminal(::VariableDelay) = [true]
records_history(::VariableDelay) = true
history_lookback_s(block::VariableDelay) = block.maximum_delay_s
simulation_internal_state(::VariableDelay) = SignalHistoryMode(SignalHistory(), 0)

function outputs!(y, block::VariableDelay, x, u, t)
    y[1] = u[3]
    return nothing
end

function simulation_output!(y, block::VariableDelay, x, u, t, mode, workspace)
    delay_s = u[2]
    if !isfinite(delay_s) || delay_s < 0 || delay_s > block.maximum_delay_s
        throw(ArgumentError("delay time must be within [0, MaxDelayTime]"))
    end
    lookup_s = t - delay_s
    history = mode.history
    if mode.region == 0
        y[1] = u[3]
    elseif delay_s == 0
        y[1] = u[1]
    elseif isempty(history.segments)
        y[1] = u[3]
    elseif lookup_s > last(last(history.segments).nodes).time_s
        # 현재 입력을 끝 마디로 추가해 아직 기록하지 않은 걸음 안의 값을 보간한다.
        y[1] = lookup_with_current_input(history, lookup_s, t, u[1])
    else
        past = lookup_history(history, lookup_s)
        y[1] = isnothing(past) ? u[3] : past[1]
    end
    return nothing
end

function event_values!(g, block::VariableDelay, x, u, t, mode)
    g[1] = t - u[2]
    return nothing
end

function apply_event!(x, block::VariableDelay, u, t, index, mode)
    mode.region = 1 - mode.region
    return nothing
end

function start_mode!(mode, block::VariableDelay, x, u, t, x_probe, u_probe, t_probe)
    mode.region = t - u[2] >= 0 ? 1 : 0
    return nothing
end

function refresh_mode!(mode, block::VariableDelay, x, u, t)
    lookup_s = t - u[2]
    if lookup_s > 0
        mode.region = 1
    elseif lookup_s < 0
        mode.region = 0
    end
    return nothing
end

function record_history!(mode, block::VariableDelay, x, u, t, new_segment)
    return store_block_history!(mode.history, t, [u[1]], nothing, new_segment, history_lookback_s(block))
end
