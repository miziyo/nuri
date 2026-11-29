# 트리거의 부호와 자기 감시 함수가 적용된 시각을 보관한다.

mutable struct SignalEdgeState
    positive::Bool
    last_trigger::Float64
    handled_s::Float64
end

SignalEdgeState() = SignalEdgeState(false, 0.0, NaN)

function check_signal_reset_options(reset, initial_condition)
    if reset ∉ (:none, :rising, :falling, :either)
        throw(ArgumentError("invalid reset method: $reset"))
    end
    if initial_condition ∉ (:internal, :external)
        throw(ArgumentError("invalid initial condition specification: $initial_condition"))
    end
    return nothing
end

function reset_guard_count(reset)
    if reset == :none
        return 0
    elseif reset == :either
        return 1
    end
    return 2
end

function reset_guard_directions(reset)
    if reset == :rising
        return [1, -1]
    elseif reset == :falling
        return [-1, 1]
    elseif reset == :either
        return [0]
    end
    return Int[]
end

function start_signal_edge!(edge, trigger)
    edge.positive = trigger > 0
    edge.last_trigger = trigger
    return nothing
end

function mark_signal_edge!(edge, reset, index, trigger, t)
    # 한쪽 방향 검사에서는 근의 반올림 값 대신 감시 함수의 방향을 쓴다.
    if reset == :either
        edge.positive = trigger > 0
    elseif reset == :rising
        edge.positive = index == 1
    else
        edge.positive = index == 2
    end
    edge.last_trigger = trigger
    edge.handled_s = t
    return nothing
end

function jumped_signal_edge!(edge, reset, trigger, t)
    if edge.handled_s == t
        return false
    end
    positive = trigger > 0
    if reset == :rising
        fires = !edge.positive && positive
    elseif reset == :falling
        fires = edge.positive && !positive
    else
        fires = sign(trigger) != sign(edge.last_trigger)
    end
    edge.positive = positive
    edge.last_trigger = trigger
    return fires
end
