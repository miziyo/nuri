# 식 부품의 지연 함수 delay(식, 지연 시간, 최대 지연[, 시작 전의 값]): 받아들인 걸음의 값을 기록하고 지난 값을 찾는다.

"""
    DelayMemory(time_leaf)

지연 함수가 읽는 식 v(t)의 기록이다. `operands[j]`는 j번째 지연 함수가 읽는 식의 줄 번호,
`maximum_delays_s[j]`는 그 지연 시간의 상한 [s]이다. `time_leaf`는 시각의 줄 번호다.
"""
struct DelayMemory
    history::NuriSystem.SignalHistory
    operands::Vector{Int}
    maximum_delays_s::Vector{Float64}
    time_leaf::Int
end

DelayMemory(time_leaf) = DelayMemory(NuriSystem.SignalHistory(), Int[], Float64[], time_leaf)

"""
    interpolated_value(points, time_s) -> (값, 시간 기울기)

`(시각, 값)`의 목록 `points`를 모두 지나는 다항식의 값과 기울기를 Neville 방법으로 구한다.

    P[i..j](s) = ((s − tᵢ) P[i+1..j] − (s − tⱼ) P[i..j−1]) / (tⱼ − tᵢ)
"""
function interpolated_value(points, time_s)
    values = Float64[value for (_, value) in points]
    slopes = zeros(length(points))
    for width in 1:length(points)-1, i in 1:length(points)-width
        left_s, right_s = points[i][1], points[i + width][1]
        span_s = right_s - left_s
        slopes[i] = (values[i + 1] - values[i] + (time_s - left_s) * slopes[i + 1] - (time_s - right_s) * slopes[i]) / span_s
        values[i] = ((time_s - left_s) * values[i + 1] - (time_s - right_s) * values[i]) / span_s
    end
    return values[1], slopes[1]
end

# 사건으로 잘린 짧은 걸음에서는 이웃 마디의 시각이 같을 수 있다. 뒤의 마디만 쓴다.
function distinct_points(nodes, delay)
    points = Tuple{Float64, Float64}[]
    for node in nodes
        if !isempty(points) && points[end][1] == node.time_s
            pop!(points)
        end
        push!(points, (node.time_s, node.values[delay]))
    end
    return points
end

"""
    delayed_value(memory, delay, time_s, now_s, current) -> (값, ∂/∂time_s, ∂/∂current)

기록에서 `delay`번째 식의 시각 `time_s` [s]의 값을 찾는다. 걸음마다 기록한 다섯 마디를 4차 다항식으로 잇는다.
마지막 기록보다 뒤 (풀고 있는 걸음 안)는 마지막 마디들과 지금 값 `current`를 이어 구한다.
첫 기록보다 앞이면 `nothing`이다.
"""
function delayed_value(memory::DelayMemory, delay, time_s, now_s, current)
    segments = memory.history.segments
    number = searchsortedlast(segments, time_s; by=NuriSystem.history_time)
    if number == 0
        return nothing
    end
    nodes = segments[number].nodes
    if number == length(segments) && time_s > last(nodes).time_s
        points = distinct_points(view(nodes, max(1, length(nodes) - 3):length(nodes)), delay)
        if now_s <= points[end][1]
            return points[end][2], 0.0, 0.0
        end
        value, slope = interpolated_value([points; (now_s, 0.0)], time_s)
        weight = prod((time_s - point[1]) / (now_s - point[1]) for point in points)
        weight_slope = weight * sum(1 / (time_s - point[1]) for point in points)
        return value + weight * current, slope + weight_slope * current, weight
    end
    left = clamp(searchsortedlast(nodes, time_s; by=NuriSystem.history_time), 1, max(1, length(nodes) - 1))
    first_index = 1 + 4 * div(left - 1, 4)
    points = distinct_points(view(nodes, first_index:min(first_index + 4, length(nodes))), delay)
    value, slope = interpolated_value(points, time_s)
    return value, slope, 0.0
end

"""
    run_delay!(tape, step, k, needs_gradient)

줄 k에 v(t − τ)와 그 편미분을 넣는다. Newton 반복 도중 τ가 [0, 최대 지연]을 벗어나면 끝값을 쓰되,
τ에 대한 기울기는 남겨 반복이 돌아오게 한다. t − τ가 시작 시각보다 앞이면 시작 전의 값을 쓴다.
시작 전의 값을 주지 않았으면 첫 값이다.
"""
function run_delay!(tape, step, k, needs_gradient)
    memory = tape.delays
    values = tape.values
    now_s = values[memory.time_leaf]
    current = values[step.first]
    wanted_s = now_s - values[step.second]
    time_s = clamp(wanted_s, now_s - memory.maximum_delays_s[step.table], now_s)
    found = isnan(time_s) ? (NaN, NaN, NaN) : delayed_value(memory, step.table, time_s, now_s, current)
    clamped = time_s != wanted_s
    if found === nothing && step.third != 0
        values[k] = values[step.third]
        needs_gradient && add_gradient!(tape, k, 1.0, step.third)
        return nothing
    elseif found === nothing
        segments = memory.history.segments
        if isempty(segments)
            found = (current, 0.0, 1.0)
        else
            nodes = segments[1].nodes
            points = distinct_points(view(nodes, 1:min(5, length(nodes))), step.table)
            value, slope = interpolated_value(points, points[1][1])
            found = (value, slope, 0.0)
        end
        clamped = true
    end
    value, slope, weight = found
    values[k] = value
    if needs_gradient
        add_gradient!(tape, k, -slope, step.second)
        add_gradient!(tape, k, weight, step.first)
        if !clamped
            add_gradient!(tape, k, slope, memory.time_leaf)
            # 걸음 안에서는 지금 시각도 보간의 마디다.
            if weight != 0
                add_gradient!(tape, k, -weight * end_slope(memory, step.table, now_s, current), memory.time_leaf)
            end
        end
    end
    return nothing
end

# 마지막 마디들과 지금 값을 이은 다항식의 지금 시각에서의 기울기. 지금 시각만 옮기면 값이 −(무게 × 이 기울기)만큼 바뀐다.
function end_slope(memory, delay, now_s, current)
    nodes = last(memory.history.segments).nodes
    points = distinct_points(view(nodes, max(1, length(nodes) - 3):length(nodes)), delay)
    if now_s <= points[end][1]
        return 0.0
    end
    return interpolated_value([points; (now_s, current)], now_s)[2]
end

"받아들인 걸음의 마디 하나를 기록한다. 줄의 값은 이미 계산되어 있어야 한다."
function record_delays!(tape, new_segment)
    memory = tape.delays
    operands = [tape.values[line] for line in memory.operands]
    NuriSystem.store_block_history!(memory.history, tape.values[memory.time_leaf], operands, nothing, new_segment,
        maximum(memory.maximum_delays_s))
    return nothing
end

"""
    has_delays(component::Component) -> Bool

지난 값을 읽는 부품이면 true다. 기본값은 거짓이다.
"""
has_delays(::Component) = false

"""
    record_component_history!(component, view, point, mode, new_segment)

받아들인 걸음의 점 `point`에서 부품이 나중에 읽을 값을 기록한다. `new_segment`가 참이면 시작이나 사건 뒤의 첫 마디다.
"""
record_component_history!(::Component, view, point, mode, new_segment) = nothing

"""
    forget_component_history!(component)

새 시뮬레이션을 시작하도록 기록을 지운다.
"""
forget_component_history!(::Component) = nothing

has_delays(wrapped::Union{FixedInputs, FilteredInputs}) = has_delays(wrapped.component)
forget_component_history!(wrapped::Union{FixedInputs, FilteredInputs}) = forget_component_history!(wrapped.component)

function record_component_history!(fixed::FixedInputs, view, point, mode, new_segment)
    return record_component_history!(fixed.component, inner_view(fixed, view), inner_point(fixed, point), mode, new_segment)
end

function record_component_history!(filtered::FilteredInputs, view, point, mode, new_segment)
    return record_component_history!(filtered.component, inner_view(filtered, view), inner_point(point), mode, new_segment)
end
