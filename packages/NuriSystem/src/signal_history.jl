# 사건으로 나눈 구간마다 받아들인 걸음의 마디를 보관한다.

struct SignalHistoryNode
    time_s::Float64
    values::Vector{Float64}
    derivatives::Union{Nothing, Vector{Float64}}
end

struct SignalHistorySegment
    nodes::Vector{SignalHistoryNode}
end

"""
    SignalHistory()

신호 값 v(t)와 선택적 도함수 dv/dt를 시간순으로 보관한다. 시각은 [s],
값과 도함수는 성분별 SI 단위다. 걸음마다 양 끝과 1/4, 1/2, 3/4 마디를 쓴다.
사건 시각에는 새 구간을 열어 사건 전후의 값을 각각 보관한다.
"""
struct SignalHistory
    segments::Vector{SignalHistorySegment}
end

SignalHistory() = SignalHistory(SignalHistorySegment[])

history_time(time_s::Real) = time_s
history_time(node::SignalHistoryNode) = node.time_s
history_time(segment::SignalHistorySegment) = first(segment.nodes).time_s

"""
    store_history!(history, t, values, derivatives, new_segment)

t [s]에서 v(t)와 dv/dt의 복사본을 보관한다. 도함수가 없으면 `nothing`을 쓴다.
`new_segment`가 참이면 사건 뒤의 첫 마디를 기록한다. 이어지는 걸음은 왼쪽 끝을
공유하므로 tₗ + h/4, tₗ + h/2, tₗ + 3h/4, tₗ + h를 차례로 기록한다.
"""
function store_history!(history::SignalHistory, t, values, derivatives, new_segment)
    if new_segment || isempty(history.segments)
        push!(history.segments, SignalHistorySegment(SignalHistoryNode[]))
    end
    slopes = isnothing(derivatives) ? nothing : Vector{Float64}(derivatives)
    node = SignalHistoryNode(t, Vector{Float64}(values), slopes)
    push!(last(history.segments).nodes, node)
    return nothing
end

function lagrange_history(nodes, indices, time_s)
    # 상수 입력은 가중치 합이 반올림 때문에 1에서 벗어나도 원래 값과 정확히 같아야 한다.
    # 복사해서 반환해야 기록을 읽은 쪽이 보관 중인 표본을 바꾸지 못한다.
    first_values = nodes[first(indices)].values
    if all(i -> isequal(nodes[i].values, first_values), indices)
        return copy(first_values)
    end
    values = zeros(length(first_values))
    for node_index in indices
        node = nodes[node_index]
        if time_s == node.time_s
            return copy(node.values)
        end
        # 사건으로 잘린 아주 짧은 걸음에서는 여러 마디가 같은 시각으로 반올림될 수 있다.
        if node_index < last(indices) && node.time_s == nodes[node_index + 1].time_s
            continue
        end
        weight = 1.0
        for other_index in indices
            other_s = nodes[other_index].time_s
            if node_index == other_index
                continue
            end
            if other_index < last(indices) && other_s == nodes[other_index + 1].time_s
                continue
            end
            weight *= (time_s - other_s) / (node.time_s - other_s)
        end
        values .+= weight .* node.values
    end
    return values
end

function hermite_history(left, right, time_s)
    dt = right.time_s - left.time_s
    fraction = (time_s - left.time_s) / dt
    left_value_weight = 2 * fraction^3 - 3 * fraction^2 + 1
    left_slope_weight = fraction^3 - 2 * fraction^2 + fraction
    right_value_weight = -2 * fraction^3 + 3 * fraction^2
    right_slope_weight = fraction^3 - fraction^2
    return left_value_weight .* left.values .+ left_slope_weight * dt .* left.derivatives .+
        right_value_weight .* right.values .+ right_slope_weight * dt .* right.derivatives
end

"""
    lookup_history(history, time_s)

시각 τ = time_s [s]의 v(τ)를 반환한다. 구간 시작보다 앞이면 `nothing`이다.
같은 사건 시각에서는 새 구간의 값을 쓴다. 한 걸음의 다섯 마디로 4차 Lagrange
보간을 하고, 도함수를 보관한 경우에는 이웃 두 마디로 3차 Hermite 보간을 한다.
"""
function lookup_history(history::SignalHistory, time_s)
    segment_index = searchsortedlast(history.segments, time_s; by=history_time)
    if segment_index == 0
        return nothing
    end
    nodes = history.segments[segment_index].nodes
    node_index = searchsortedlast(nodes, time_s; by=history_time)
    if length(nodes) == 1 || nodes[node_index].time_s == time_s
        return copy(nodes[node_index].values)
    end
    left_index = min(node_index, length(nodes) - 1)
    if !isnothing(nodes[left_index].derivatives)
        # 끝 마디와 시각이 겹친 마디를 건너뛰고 마지막 양의 간격을 쓴다.
        right = nodes[left_index + 1]
        while left_index > 1 && nodes[left_index].time_s == right.time_s
            left_index -= 1
        end
        return hermite_history(nodes[left_index], right, time_s)
    end
    # 네 마디가 추가될 때마다 다음 걸음이 시작된다. 앞뒤 걸음의 다항식을 섞지 않는다.
    first_index = 1 + 4 * div(left_index - 1, 4)
    last_index = min(first_index + 4, length(nodes))
    return lagrange_history(nodes, first_index:last_index, time_s)
end

function lookup_with_current_input(history, time_s, t, value)
    nodes = last(history.segments).nodes
    first_index = max(1, length(nodes) - 3)
    end_nodes = nodes[first_index:end]
    push!(end_nodes, SignalHistoryNode(t, [value], nothing))
    return only(lagrange_history(end_nodes, eachindex(end_nodes), time_s))
end

"""
    prune_history!(history, cutoff_s)

오른쪽 끝 tᵣ < cutoff_s [s]인 걸음이 256개 이상 쌓이면 함께 버린다.
남기는 첫 걸음의 왼쪽 끝도 보존하여 τ ≥ cutoff_s의 보간 결과를 유지한다.
"""
function prune_history!(history::SignalHistory, cutoff_s)
    expired_steps = 0
    expired_segments = 0
    expired_prefix_nodes = 0
    for (i, segment) in enumerate(history.segments)
        nodes = segment.nodes
        if i < length(history.segments) && last(nodes).time_s < cutoff_s
            expired_steps += div(length(nodes) - 1, 4)
            expired_segments = i
            continue
        end
        # 오른쪽 끝이 잘라낼 시각보다 앞선 온전한 걸음만 센다.
        first_kept_node = searchsortedfirst(nodes, cutoff_s; by=history_time)
        prefix_steps = div(max(0, first_kept_node - 2), 4)
        expired_prefix_nodes = 4 * prefix_steps
        expired_steps += prefix_steps
        break
    end
    if expired_steps >= 256
        deleteat!(history.segments, 1:expired_segments)
        deleteat!(first(history.segments).nodes, 1:expired_prefix_nodes)
    end
    return nothing
end

function store_block_history!(history, t, values, derivatives, new_segment, lookback_s)
    if !new_segment && !isempty(history.segments)
        nodes = last(history.segments).nodes
        if mod(length(nodes) - 1, 4) == 0
            # 진행 중인 걸음의 출력 기록도 조회할 수 있도록 왼쪽 끝에서 L만큼 남긴다.
            prune_history!(history, last(nodes).time_s - lookback_s)
        end
    end
    return store_history!(history, t, values, derivatives, new_segment)
end

"""
    records_history(block::Block)

출력 또는 우변이 과거 값 v(t − L)을 조회하도록 기록할지 반환한다. 기본값은 거짓이다.
"""
records_history(::Block) = false

"""
    record_history!(internal_state, block, x, u, t, new_segment)

시각 t [s]의 상태 x(t), 입력 u(t)에서 과거 조회에 필요한 v(t)를 보관한다.
`new_segment`가 참이면 시작 또는 사건 뒤의 첫 마디다.
"""
function record_history! end

"""
    block_maximum_step_s(block::Block)

블록이 요구하는 걸음 상한 hₘₐₓ [s]를 반환한다. 기본값은 Inf다.
"""
block_maximum_step_s(::Block) = Inf

"""
    history_lookback_s(block)

기록 블록이 v(t − τ)를 조회하는 최대 거리 L ≥ τ [s]를 반환한다.
"""
function history_lookback_s end
