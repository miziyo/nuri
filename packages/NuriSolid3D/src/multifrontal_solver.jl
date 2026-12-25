# 대칭 희소 행렬의 다중 프런트 LDLᵀ 분해이다 (Duff–Reid 1983). 3차원 격자에서 스카이라인보다 훨씬 빠르다.
# 1. 그래프를 분리 집합으로 되풀이해 나눠 (nested dissection, George 1973) 분해 나무를 만든다.
# 2. 잎에서 뿌리로 가며 마디마다 작은 조밀 행렬 (프런트)을 모아 부분 분해하고, 남은 부분을 부모에게 넘긴다.

"""
    MultifrontalLDLT(; leaf_size=96)

다중 프런트 LDLᵀ 직접 풀이. 피벗을 바꾸지 않으므로 `SkylineLDLT`와 같은 행렬에 쓰고 같은 해를 준다.
`leaf_size`보다 작은 부분 그래프는 더 나누지 않는다.
마지막에 쓴 소거 순서를 기억한다. 이어서 분해하는 행렬의 0이 아닌 자리가 같으면 순서를 다시 찾지 않는다.
"""
struct MultifrontalLDLT <: AbstractLinearSolver
    leaf_size::Int
    last_plan::Ref{Any}
end

function MultifrontalLDLT(; leaf_size::Integer=96)
    if leaf_size < 1
        throw(ArgumentError("leaf_size must be positive, got $(leaf_size)"))
    end
    return MultifrontalLDLT(leaf_size, Ref{Any}(nothing))
end

"""
    FrontNode

분해 나무의 마디. 새 번호 `first_pivot`부터 `pivot_count`개를 소거한다.
`boundary`는 이 마디의 소거가 닿는 뒤쪽 새 번호 (오름차순)다.
`factor`의 위쪽 `pivot_count`행은 단위 아래 삼각 L₁₁ (대각은 D), 나머지 행은 L₂₁이다.
"""
struct FrontNode
    first_pivot::Int
    pivot_count::Int
    boundary::Vector{Int}
    factor::Matrix{Float64}
end

"""
    MultifrontalFactorization

`permutation[k]` = 새 번호 k의 원래 번호. `fronts`는 소거 순서 (자식이 부모보다 먼저)다.
`subtrees`와 `top_nodes`는 `EliminationPlan`과 같다.
"""
struct MultifrontalFactorization
    permutation::Vector{Int}
    fronts::Vector{FrontNode}
    subtrees::Vector{UnitRange{Int}}
    top_nodes::Vector{Int}
end

# 분해 나무를 만드는 동안의 마디: 소거할 묶음 (그래프 꼭짓점)과 자식 마디 번호
struct DissectionNode
    vertices::Vector{Int}
    children::Vector{Int}
end

# 연결 구조가 같은 이웃 열 (한 절점의 세 성분)을 한 묶음으로 만든다. 묶음의 첫 열 목록 (끝 다음 번호 포함)
function column_groups(matrix::SparseMatrixCSC)
    N = size(matrix, 2)
    rows = rowvals(matrix)
    starts = Int[1]
    for column in 2:N
        range = nzrange(matrix, column)
        previous = nzrange(matrix, column - 1)
        # 묶음은 서로 이어져 있어야 한다 (조밀 블록): 앞 열의 행에 이 열이 있어야 한다.
        same = length(range) == length(previous) && view(rows, range) == view(rows, previous) &&
               insorted(column, view(rows, previous))
        if !same
            push!(starts, column)
        end
    end
    push!(starts, N + 1)
    return starts
end

# 묶음 그래프의 이웃 목록 (자기 자신 제외)
function group_graph(matrix::SparseMatrixCSC, starts::Vector{Int})
    group_of = zeros(Int, size(matrix, 2))
    for group in 1:(length(starts) - 1)
        group_of[starts[group]:(starts[group + 1] - 1)] .= group
    end
    rows = rowvals(matrix)
    neighbors = Vector{Vector{Int}}(undef, length(starts) - 1)
    for group in eachindex(neighbors)
        list = Int[]
        for entry in nzrange(matrix, starts[group])
            other = group_of[rows[entry]]
            if other != group && (isempty(list) || list[end] != other)
                push!(list, other)
            end
        end
        neighbors[group] = list
    end
    return neighbors
end

# `region[v] == label`인 꼭짓점 안에서 start부터 너비 우선으로 층을 매긴다. 층 순서로 놓은 꼭짓점과 층의 시작 위치
function breadth_first_levels(neighbors, region, label, level, start)
    order = Int[start]
    level[start] = 1
    level_starts = Int[1]
    position = 1
    # 꼭짓점 번호는 모두 `neighbors`에서 나오고 작업 배열은 꼭짓점 수만큼 길다.
    @inbounds while position <= length(order)
        level_end = length(order)
        current = length(level_starts)
        while position <= level_end
            for other in neighbors[order[position]]
                if region[other] == label && level[other] == 0
                    level[other] = current + 1
                    push!(order, other)
                end
            end
            position += 1
        end
        push!(level_starts, level_end + 1)
    end
    for vertex in order
        level[vertex] = 0
    end
    return order, level_starts
end

# 분리 집합을 찾는 동안의 꼭짓점 표시: 앞쪽, 사이의 띠, 뒤쪽 (0은 이 부분 그래프 밖)
const SOURCE_SIDE = 1
const BAND = 2
const SINK_SIDE = 3

# 띠 안의 그래프: 꼭짓점 k의 이웃은 `neighbors[starts[k]:(starts[k + 1] - 1)]`이다.
struct BandGraph
    neighbors::Vector{Int}
    starts::Vector{Int}
    touches_sink::Vector{Bool}
end

Base.@propagate_inbounds band_neighbors(graph::BandGraph, k::Int) = view(graph.neighbors, graph.starts[k]:(graph.starts[k + 1] - 1))

"""
    smallest_separator(neighbors, side, band, source_front, workspace) -> (separator, reached)

앞쪽과 뒤쪽을 끊는 띠 안의 꼭짓점 집합 가운데 가장 작은 것. 앞쪽과 뒤쪽은 서로 닿지 않아야 한다.
`band`는 띠의 꼭짓점, `source_front`는 띠와 닿을 수 있는 앞쪽 꼭짓점이다.

꼭짓점이 겹치지 않는 길의 최대 수가 가장 작은 분리 집합의 크기와 같다 (Menger 1927). 길은 가장 짧은 것부터
한꺼번에 늘린다 (Dinic 1970). 꼭짓점 v를 들어오는 자리 2v − 1과 나가는 자리 2v로 나눠 생각하고,
이미 길이 지나는 꼭짓점에 들어가면 그 길을 거꾸로만 갈 수 있다. 더 늘릴 길이 없을 때
들어갈 수는 있고 나올 수는 없는 꼭짓점이 분리 집합이다. `reached`는 띠에서 앞쪽에 남는 꼭짓점이다.
`workspace`는 되풀이해 쓰는 배열 (`DissectionWorkspace`)이다.
"""
function smallest_separator(neighbors, side, band, source_front, workspace)
    number = workspace.number
    for (k, vertex) in enumerate(band)
        number[vertex] = k
    end
    count = length(band)
    # 띠 안의 이웃 (작은 번호)과 뒤쪽에 닿는지. 이웃 목록은 배열 하나에 이어 붙인다: k의 이웃은 inner_starts[k]부터다.
    inner = workspace.inner
    resize!(inner, max(length(inner), sum(vertex -> length(neighbors[vertex]), band)))
    inner_starts = Vector{Int}(undef, count + 1)
    touches_sink = fill(false, count)
    inner_count = 0
    @inbounds for (k, vertex) in enumerate(band)
        inner_starts[k] = inner_count + 1
        for other in neighbors[vertex]
            if side[other] == BAND
                inner_count += 1
                inner[inner_count] = number[other]
            elseif side[other] == SINK_SIDE
                touches_sink[k] = true
            end
        end
    end
    inner_starts[count + 1] = inner_count + 1
    inside = BandGraph(inner, inner_starts, touches_sink)
    is_start = fill(false, count)
    @inbounds for vertex in source_front, other in neighbors[vertex]
        if side[other] == BAND
            is_start[number[other]] = true
        end
    end
    starts = findall(is_start)
    previous = zeros(Int, count)   # 길에서 앞 꼭짓점 (PATH_START: 앞쪽에서 바로 옴, 0: 지나는 길이 없음)
    distance = zeros(Int, 2 * count)
    queue = empty!(workspace.queue)
    while reach_sink!(distance, queue, inside, starts, previous)
        for start in starts
            if distance[2 * start - 1] == 1 && extend_path!(distance, inside, previous, 2 * start - 1)
                previous[start] = PATH_START
            end
        end
    end
    separator = [band[k] for k in 1:count if distance[2 * k - 1] > 0 && distance[2 * k] == 0]
    reached = [band[k] for k in 1:count if distance[2 * k] > 0]
    return separator, reached
end

const PATH_START = -1

# 앞쪽에서 자리마다의 거리 (1부터, 0은 못 감)를 매기고, 뒤쪽에 닿는지 돌려준다.
function reach_sink!(distance, queue, inside, starts, previous)
    fill!(distance, 0)
    empty!(queue)
    for start in starts
        distance[2 * start - 1] = 1
        push!(queue, 2 * start - 1)
    end
    found = false
    position = 1
    @inbounds while position <= length(queue)
        place = queue[position]
        position += 1
        vertex = (place + 1) >> 1
        is_entry = isodd(place)
        if is_entry
            before = previous[vertex]
            target = before == 0 ? 2 * vertex : 2 * before
            if before != PATH_START && distance[target] == 0
                distance[target] = distance[place] + 1
                push!(queue, target)
            end
        else
            found = found || inside.touches_sink[vertex]
            for other in band_neighbors(inside, vertex)
                if distance[2 * other - 1] == 0 && previous[other] != vertex
                    distance[2 * other - 1] = distance[place] + 1
                    push!(queue, 2 * other - 1)
                end
            end
            # 길이 지나는 꼭짓점의 나가는 자리에서는 들어오는 자리로 되돌아갈 수 있다.
            if previous[vertex] != 0 && distance[place - 1] == 0
                distance[place - 1] = distance[place] + 1
                push!(queue, place - 1)
            end
        end
    end
    return found
end

# 거리가 하나씩 커지는 자리를 따라 뒤쪽까지 길을 잇는다. 이으면 지나온 꼭짓점의 `previous`를 고치고 true를 돌려준다.
# 한 번 들른 자리는 거리를 0으로 지워 다시 들르지 않는다 (자리마다 길 하나만 지난다).
function extend_path!(distance, inside, previous, place)
    next_distance = distance[place] + 1
    distance[place] = 0
    vertex = (place + 1) >> 1
    if isodd(place)
        before = previous[vertex]
        if before == PATH_START
            return false
        end
        target = before == 0 ? 2 * vertex : 2 * before
        return distance[target] == next_distance && extend_path!(distance, inside, previous, target)
    end
    if inside.touches_sink[vertex]
        return true
    end
    for other in band_neighbors(inside, vertex)
        entry = 2 * other - 1
        if distance[entry] == next_distance && previous[other] != vertex &&
           extend_path!(distance, inside, previous, entry)
            previous[other] = vertex
            return true
        end
    end
    if previous[vertex] != 0 && distance[place - 1] == next_distance &&
       extend_path!(distance, inside, previous, place - 1)
        previous[vertex] = 0
        return true
    end
    return false
end

# 띠의 가운데 층은 양쪽에 `CENTER_SIDE`씩, 띠는 `SMALLEST_SIDE`씩 남기는 곳에서 고른다. 둘을 같게 하면 (0.1이나 0.2)
# 브래킷 격자의 계산량이 1.5~3배가 된다. 치우친 정도는 값 (`split_cost`)으로도 가린다.
const CENTER_SIDE = 0.2
const SMALLEST_SIDE = 0.1

# 가장 좋은 층에서 양쪽으로 이 비율의 꼭짓점까지를 띠로 잡고 그 안에서 가장 작은 분리 집합을 찾는다.
# 띠를 전체로 넓히면 채움 수는 거의 같고 찾는 시간이 3~4배다 (보고서 103l).
const BAND_SHARE = 0.03

# 이 수보다 큰 부분 그래프는 여섯 방향, 작은 부분 그래프는 네 방향에서 시작해 본다.
const LARGE_REGION = 3000

# 나눔의 값: 분리 집합이 작을수록, 양쪽이 고를수록 작다. 지수 0.3은 채움 수를 비교해 정했다 (보고서 116).
split_cost(separator_size, smaller_side, total) = separator_size * (total / max(smaller_side, 0.01 * total))^0.3

# 나무를 만드는 동안 함께 쓰는 배열 (꼭짓점 수 길이)
struct DissectionWorkspace
    region::Vector{Int}   # 지금 속한 부분 그래프의 표시
    level::Vector{Int}    # 너비 우선 층, 분리 집합을 찾을 때는 SOURCE_SIDE 등
    nearest::Vector{Int}  # 이미 쓴 시작점까지의 가장 짧은 층 수
    number::Vector{Int}   # 띠 안의 번호
    inner::Vector{Int}    # 띠 안의 이웃 목록 (`BandGraph`)
    queue::Vector{Int}
end

DissectionWorkspace(count::Integer) = DissectionWorkspace(ones(Int, count), zeros(Int, count), zeros(Int, count), zeros(Int, count), Int[], Int[])

"""
    dissection_tree(neighbors, sizes, leaf_size) -> Vector{DissectionNode}

그래프를 되풀이해 둘로 나눈다. 서로 먼 꼭짓점 몇 개에서 너비 우선 층을 매기고, `split_cost`가 가장 작은 층 둘레의
좁은 띠에서 가장 작은 분리 집합을 찾는다 (`smallest_separator`). 그 가운데 `split_cost`가 가장 작은 것을 쓴다.
분리 집합은 양쪽보다 뒤에 소거한다. 마디는 자식이 부모보다 먼저 온다.
"""
function dissection_tree(neighbors, sizes, leaf_size::Integer)
    nodes = DissectionNode[]
    count = length(neighbors)
    workspace = DissectionWorkspace(count)
    next_label = Ref(1)
    for vertex in eachindex(neighbors)
        if workspace.region[vertex] == 1
            component, _ = breadth_first_levels(neighbors, workspace.region, 1, workspace.level, vertex)
            dissect!(nodes, neighbors, sizes, workspace, next_label, component, leaf_size)
        end
    end
    return nodes
end

# 이어진 꼭짓점 집합을 나누고, 만든 마디 번호 (하나)를 돌려준다. 다룬 꼭짓점은 새 표시를 받는다.
function dissect!(nodes, neighbors, sizes, workspace, next_label, component, leaf_size)
    region = workspace.region
    next_label[] += 1
    label = next_label[]
    for vertex in component
        region[vertex] = label
    end
    total = sum(vertex -> sizes[vertex], component)
    children = Int[]
    separator = total > leaf_size ? best_separator(neighbors, sizes, workspace, label, component, total) : Int[]
    if isempty(separator)
        separator = component
    else
        for vertex in separator
            region[vertex] = 0
        end
        for vertex in component
            if region[vertex] == label
                part, _ = breadth_first_levels(neighbors, region, label, workspace.level, vertex)
                push!(children, dissect!(nodes, neighbors, sizes, workspace, next_label, part, leaf_size))
            end
        end
    end
    push!(nodes, DissectionNode(separator, children))
    return length(nodes)
end

# 여러 시작점의 나눔 가운데 값이 가장 작은 분리 집합. 나눌 수 없으면 (모두 서로 이웃) 빈 목록
function best_separator(neighbors, sizes, workspace, label, component, total)
    region, level, nearest = workspace.region, workspace.level, workspace.nearest
    order, _ = breadth_first_levels(neighbors, region, label, level, component[1])
    start = order[end]
    for vertex in component
        nearest[vertex] = typemax(Int)
    end
    best = Int[]
    best_cost = Inf
    for _ in 1:(total > LARGE_REGION ? 6 : 4)
        order, level_starts = breadth_first_levels(neighbors, region, label, level, start)
        separator, cost = level_separator(neighbors, sizes, workspace, order, level_starts, total)
        if cost < best_cost
            best, best_cost = separator, cost
        end
        # 다음 시작점: 지금까지의 시작점 모두에서 가장 먼 꼭짓점
        for k in 1:(length(level_starts) - 1), position in level_starts[k]:(level_starts[k + 1] - 1)
            nearest[order[position]] = min(nearest[order[position]], k)
        end
        start = order[argmax(view(nearest, order))]
    end
    return best
end

# 너비 우선 층 하나로 나눌 때 값이 가장 작은 층을 고르고, 그 둘레의 띠에서 찾은 가장 작은 분리 집합과 그 값
function level_separator(neighbors, sizes, workspace, order, level_starts, total)
    level = workspace.level
    level_count = length(level_starts) - 1
    if level_count < 3
        return Int[], Inf
    end
    widths = [sum(vertex -> sizes[vertex], view(order, level_starts[k]:(level_starts[k + 1] - 1))) for k in 1:level_count]
    reached = cumsum(widths)
    lowest = clamp(searchsortedfirst(reached, CENTER_SIDE * total), 2, level_count - 1)
    highest = clamp(searchsortedlast(reached, (1 - CENTER_SIDE) * total), lowest, level_count - 1)
    center = argmin(k -> split_cost(widths[k], min(reached[k - 1], total - reached[k]), total), lowest:highest)
    first_level = last_level = center
    while first_level > 2 && reached[first_level - 1] > SMALLEST_SIDE * total &&
          reached[center - 1] - reached[first_level - 1] < BAND_SHARE * total
        first_level -= 1
    end
    while last_level < level_count - 1 && total - reached[last_level] > SMALLEST_SIDE * total &&
          reached[last_level] - reached[center] < BAND_SHARE * total
        last_level += 1
    end
    for k in 1:level_count, position in level_starts[k]:(level_starts[k + 1] - 1)
        level[order[position]] = k < first_level ? SOURCE_SIDE : k > last_level ? SINK_SIDE : BAND
    end
    band = view(order, level_starts[first_level]:(level_starts[last_level + 1] - 1))
    source_front = view(order, level_starts[first_level - 1]:(level_starts[first_level] - 1))
    separator, front_part = smallest_separator(neighbors, level, band, source_front, workspace)
    for vertex in order
        level[vertex] = 0
    end
    separator_size = sum(vertex -> sizes[vertex], separator)
    front_size = reached[first_level - 1] + sum(vertex -> sizes[vertex], front_part; init=0)
    return separator, split_cost(separator_size, min(front_size, total - front_size - separator_size), total)
end

"""
    EliminationPlan

행렬의 0이 아닌 자리만으로 정하는 것: 소거 순서와 프런트의 크기. 자리가 같고 값만 바뀌는 행렬들은 이것을 함께 쓴다.
`first_pivots[k]`는 마디 k가 소거하는 첫 새 번호다. `subtrees`는 서로 무관해서 CPU마다 나눠 소거하는 가지 (마디 번호의 범위)이고,
`top_nodes`는 그 뒤에 차례로 소거하는 나머지 마디다.
"""
struct EliminationPlan
    tree::Vector{DissectionNode}
    group_starts::Vector{Int}
    permutation::Vector{Int}
    new_number::Vector{Int}
    boundaries::Vector{Vector{Int}}
    first_pivots::Vector{Int}
    subtrees::Vector{UnitRange{Int}}
    top_nodes::Vector{Int}
end

# 0이 아닌 자리의 지문. 자리의 목록은 커서 (자유도 30만 개에 약 0.5 GB) 풀이가 들고 있지 않는다.
function pattern_fingerprint(matrix::SparseMatrixCSC)
    mix(code, position) = (code ⊻ (position % UInt64)) * 0x9e3779b97f4a7c15 ⊻ (code >> 29)
    return size(matrix), nnz(matrix), foldl(mix, matrix.colptr; init=UInt64(1)), foldl(mix, rowvals(matrix); init=UInt64(1))
end

# `thread_count`개의 CPU로 나눠 소거한다. 나누는 방법만 바뀌고 소거 순서는 같다.
# 바로 전의 행렬과 0이 아닌 자리가 같으면 그때 찾은 순서를 돌려준다.
function elimination_plan(solver::MultifrontalLDLT, stiffness::SparseMatrixCSC; thread_count::Integer=Threads.nthreads())
    key = (pattern_fingerprint(stiffness), thread_count)
    remembered = solver.last_plan[]
    if remembered !== nothing && remembered[1] == key
        return remembered[2]::EliminationPlan
    end
    plan = find_elimination_plan(solver, stiffness, thread_count)
    solver.last_plan[] = (key, plan)
    return plan
end

function find_elimination_plan(solver::MultifrontalLDLT, stiffness::SparseMatrixCSC, thread_count::Integer)
    N = size(stiffness, 1)
    if size(stiffness, 2) != N
        throw(ArgumentError("stiffness matrix must be square"))
    end
    starts = column_groups(stiffness)
    sizes = diff(starts)
    tree = dissection_tree(group_graph(stiffness, starts), sizes, solver.leaf_size)
    permutation = Int[]
    sizehint!(permutation, N)
    for node in tree, group in node.vertices
        append!(permutation, starts[group]:(starts[group + 1] - 1))
    end
    new_number = zeros(Int, N)
    new_number[permutation] = 1:N
    boundaries = front_boundaries(stiffness, tree, sizes, permutation, new_number)
    pivot_counts = [sum(group -> sizes[group], node.vertices) for node in tree]
    first_pivots = [1; 1 .+ cumsum(pivot_counts)[1:(end - 1)]]
    subtrees = independent_subtrees(tree, pivot_counts, boundaries, thread_count)
    top_nodes = setdiff(eachindex(tree), subtrees...)
    return EliminationPlan(tree, starts, permutation, new_number, boundaries, first_pivots, subtrees, top_nodes)
end

# CPU마다 이만큼의 가지로 나눈다. 가지의 계산량이 고르지 않아도 CPU가 놀지 않는다.
const SUBTREES_PER_THREAD = 4

# 서로 무관한 가지. 계산량이 가장 많은 가지를 되풀이해 자식으로 나누고, 계산량이 많은 것부터 돌려준다. CPU가 하나면 나누지 않는다.
function independent_subtrees(tree, pivot_counts, boundaries, thread_count::Integer)
    if thread_count == 1 || isempty(tree)
        return UnitRange{Int}[]
    end
    # 자식이 부모보다 먼저 오므로 가지는 마디 번호가 이어진 범위다.
    first_nodes = collect(eachindex(tree))
    work = [Float64(pivots) * (pivots + length(boundary))^2 for (pivots, boundary) in zip(pivot_counts, boundaries)]
    is_root = trues(length(tree))
    for (number, node) in enumerate(tree), child in node.children
        first_nodes[number] = min(first_nodes[number], first_nodes[child])
        work[number] += work[child]
        is_root[child] = false
    end
    roots = findall(is_root)
    while length(roots) < SUBTREES_PER_THREAD * thread_count
        largest = argmax(root -> work[root], roots)
        if isempty(tree[largest].children)
            break
        end
        roots = [filter(!=(largest), roots); tree[largest].children]
    end
    return [first_nodes[root]:root for root in sort(roots; by=root -> -work[root])]
end

# 행렬 곱이 쓰는 CPU 수를 `count`로 바꿔 `work`를 하고 되돌린다. 작은 곱을 여럿 나눠서 할 때는 곱마다 1개가 가장 빠르다.
function with_blas_threads(work, count::Integer)
    count_before = BLAS.get_num_threads()
    BLAS.set_num_threads(count)
    try
        return work()
    finally
        BLAS.set_num_threads(count_before)
    end
end

factorize_stiffness(solver::MultifrontalLDLT, stiffness::SparseMatrixCSC) =
    factorize_stiffness(solver, stiffness, elimination_plan(solver, stiffness))

function factorize_stiffness(::MultifrontalLDLT, stiffness::SparseMatrixCSC, plan::EliminationPlan)
    (; subtrees, top_nodes) = plan
    fronts = Vector{FrontNode}(undef, length(plan.tree))
    subtree_updates = Vector{Vector{Float64}}(undef, length(subtrees))
    failures = Vector{Union{Nothing, ArgumentError}}(nothing, length(subtrees))
    with_blas_threads(isempty(subtrees) ? BLAS.get_num_threads() : 1) do
        Threads.@threads :greedy for index in eachindex(subtrees)
            try
                subtree_updates[index] = eliminate_nodes!(fronts, stiffness, plan, subtrees[index], Dict{Int, Vector{Float64}}())
            catch failure
                # 실패한 까닭을 스레드의 오류로 감싸지 않고 그대로 알린다.
                failures[index] = failure isa ArgumentError ? failure : rethrow()
            end
        end
    end
    failure = findfirst(!isnothing, failures)
    if failure !== nothing
        throw(failures[failure])
    end
    with_blas_threads(max(BLAS.get_num_threads(), Threads.nthreads())) do
        eliminate_nodes!(fronts, stiffness, plan, top_nodes, Dict(zip(last.(subtrees), subtree_updates)))
    end
    return MultifrontalFactorization(plan.permutation, fronts, subtrees, top_nodes)
end

# `numbers`의 마디를 차례로 소거해 `fronts`에 적는다. 먼저 소거한 가지가 넘긴 부분 행렬은 `finished_updates`에 뿌리 번호로 들어 있다.
# 마지막 마디가 넘기는 부분 행렬이 돌려주는 배열의 앞에 남는다.
function eliminate_nodes!(fronts, stiffness, plan::EliminationPlan, numbers, finished_updates)
    (; tree, permutation, new_number, boundaries, first_pivots) = plan
    rows = rowvals(stiffness)
    matrix_values = nonzeros(stiffness)
    # 부모에게 넘길 부분 행렬은 배열 하나에 차례로 쌓는다. 자식이 부모보다 먼저 오므로 자식의 행렬은 언제나 맨 위에 있다.
    update_stack = zeros(update_stack_length(tree, boundaries, numbers, finished_updates))
    stack_top = 0
    local_index = zeros(Int, length(permutation))
    for number in numbers
        node = tree[number]
        boundary = boundaries[number]
        first_pivot = first_pivots[number]
        last_pivot = (number == length(tree) ? length(permutation) : first_pivots[number + 1] - 1)
        pivot_count = last_pivot - first_pivot + 1
        for pivot in first_pivot:last_pivot
            local_index[pivot] = pivot - first_pivot + 1
        end
        for (index, row) in enumerate(boundary)
            local_index[row] = pivot_count + index
        end
        # 프런트 = 피벗 열 (왼쪽)과 부모에게 넘길 부분 (오른쪽 아래). 아래 삼각만 쓴다.
        update_size = length(boundary)
        factor = zeros(pivot_count + update_size, pivot_count)
        update_range = (stack_top + 1):(stack_top + update_size^2)
        update = reshape(view(update_stack, update_range), update_size, update_size)
        fill!(update, 0.0)
        for pivot in first_pivot:last_pivot
            column = local_index[pivot]
            for entry in nzrange(stiffness, permutation[pivot])
                row = new_number[rows[entry]]
                if row >= pivot
                    factor[local_index[row], column] += matrix_values[entry]
                end
            end
        end
        for child in Iterators.reverse(node.children)
            child_boundary = boundaries[child]
            child_size = length(child_boundary)
            if haskey(finished_updates, child)
                child_update = reshape(view(pop!(finished_updates, child), 1:child_size^2), child_size, child_size)
            else
                stack_top -= child_size^2
                child_update = reshape(view(update_stack, (stack_top + 1):(stack_top + child_size^2)), child_size, child_size)
            end
            add_child_update!(factor, update, child_update, child_boundary, local_index, pivot_count)
        end
        eliminate_front!(factor, update, pivot_count, view(permutation, first_pivot:last_pivot))
        # 다 쓴 자식의 자리로 내린다.
        copyto!(update_stack, stack_top + 1, update_stack, first(update_range), length(update_range))
        stack_top += length(update_range)
        fronts[number] = FrontNode(first_pivot, pivot_count, boundary, factor)
    end
    return update_stack
end

# 마디마다 소거가 닿는 뒤쪽 새 번호 (오름차순): 행렬의 원래 값과 자식이 넘긴 부분
function front_boundaries(stiffness::SparseMatrixCSC, tree, sizes, permutation, new_number)
    rows = rowvals(stiffness)
    boundaries = Vector{Vector{Int}}(undef, length(tree))
    marker = zeros(Int, length(permutation))
    first_pivot = 1
    for (number, node) in enumerate(tree)
        last_pivot = first_pivot + sum(group -> sizes[group], node.vertices) - 1
        boundary = Int[]
        for pivot in first_pivot:last_pivot
            for entry in nzrange(stiffness, permutation[pivot])
                row = new_number[rows[entry]]
                if row > last_pivot && marker[row] != number
                    marker[row] = number
                    push!(boundary, row)
                end
            end
        end
        for child in node.children, row in boundaries[child]
            if row > last_pivot && marker[row] != number
                marker[row] = number
                push!(boundary, row)
            end
        end
        boundaries[number] = sort!(boundary)
        first_pivot = last_pivot + 1
    end
    return boundaries
end

# 넘길 행렬을 쌓는 데 필요한 가장 큰 길이. 부모의 행렬을 만드는 동안은 자식의 행렬도 남아 있다.
function update_stack_length(tree, boundaries, numbers, finished_updates)
    current = 0
    largest = 0
    for number in numbers
        current += length(boundaries[number])^2
        largest = max(largest, current)
        current -= sum(child -> haskey(finished_updates, child) ? 0 : length(boundaries[child])^2, tree[number].children; init=0)
    end
    return largest
end

# 자식이 넘긴 대칭 행렬 (아래 삼각)을 부모 프런트의 자리에 더한다. 번호가 오름차순이라 아래 삼각이 그대로 아래 삼각이 된다.
function add_child_update!(factor, update, child_update, child_boundary, local_index, pivot_count)
    count = length(child_boundary)
    @inbounds for j in 1:count
        column = local_index[child_boundary[j]]
        if column <= pivot_count
            for i in j:count
                factor[local_index[child_boundary[i]], column] += child_update[i, j]
            end
        else
            for i in j:count
                update[local_index[child_boundary[i]] - pivot_count, column - pivot_count] += child_update[i, j]
            end
        end
    end
    return nothing
end

const FRONT_BLOCK_SIZE = 64

"""
    eliminate_front!(factor, update, pivot_count, equations)

프런트 [A₁₁ ·; A₂₁ A₂₂]의 앞 `pivot_count`열을 블록으로 분해한다: A₁₁ = L₁₁ D L₁₁ᵀ, L₂₁ = A₂₁ L₁₁⁻ᵀ D⁻¹.
`update`는 A₂₂ − L₂₁ D L₂₁ᵀ가 된다 (아래 삼각). `equations`는 오류에 적을 원래 방정식 번호다.
"""
function eliminate_front!(factor::Matrix{Float64}, update::AbstractMatrix{Float64}, pivot_count::Int, equations)
    front_size = size(factor, 1)
    for block_start in 1:FRONT_BLOCK_SIZE:pivot_count
        block_end = min(block_start + FRONT_BLOCK_SIZE - 1, pivot_count)
        # 블록 안: 열마다 소거한다 (대각 블록만).
        @inbounds for k in block_start:block_end
            pivot = factor[k, k]
            if pivot == 0 || !isfinite(pivot)
                throw(ArgumentError("stiffness matrix is singular at equation $(equations[k]): check supports (rigid body motion)"))
            end
            for j in (k + 1):block_end
                multiplier = factor[j, k] / pivot
                for i in j:block_end
                    factor[i, j] -= factor[i, k] * multiplier
                end
            end
            for i in (k + 1):block_end
                factor[i, k] /= pivot
            end
        end
        below = (block_end + 1):front_size
        if isempty(below)
            continue
        end
        block = block_start:block_end
        diagonal = [factor[k, k] for k in block]
        panel = view(factor, below, block)
        # G = A₂₁ L₁₁⁻ᵀ, L₂₁ = G D⁻¹
        BLAS.trsm!('R', 'L', 'T', 'U', 1.0, view(factor, block, block), panel)
        scaled = Matrix(panel)
        for (column, pivot) in enumerate(diagonal)
            view(panel, :, column) ./= pivot
        end
        # 뒤쪽 열 고치기: 열 블록마다 대각 아래만 곱한다.
        for column_start in (block_end + 1):FRONT_BLOCK_SIZE:pivot_count
            columns = column_start:min(column_start + FRONT_BLOCK_SIZE - 1, pivot_count)
            offset = column_start - block_end
            BLAS.gemm!('N', 'T', -1.0, view(panel, offset:length(below), :), view(scaled, columns .- block_end, :), 1.0,
                       view(factor, column_start:front_size, columns))
        end
        first_update = pivot_count - block_end
        update_size = front_size - pivot_count
        for column_start in 1:(4 * FRONT_BLOCK_SIZE):update_size
            columns = column_start:min(column_start + 4 * FRONT_BLOCK_SIZE - 1, update_size)
            BLAS.gemm!('N', 'T', -1.0, view(panel, (first_update + column_start):length(below), :),
                       view(scaled, first_update .+ columns, :), 1.0, view(update, column_start:update_size, columns))
        end
    end
    return nothing
end

"""
    solve_factored(factorization::MultifrontalFactorization, f) -> u

앞으로 대입 (잎 → 뿌리), 대각 나누기, 뒤로 대입 (뿌리 → 잎). `f`가 행렬이면 열마다의 해를 한꺼번에 구한다.
"""
function solve_factored(factorization::MultifrontalFactorization, rhs::AbstractVector)
    (; permutation, fronts, subtrees, top_nodes) = factorization
    x = Vector{Float64}(rhs[permutation])
    # 가지마다 자기 피벗의 값은 `x`에서 바로 고치고, 가지 밖의 값에서 뺄 몫은 따로 모았다가 차례로 뺀다.
    changes = [zeros(length(fronts[last(subtree)].boundary)) for subtree in subtrees]
    solve_each_subtree(subtrees) do index
        outside = zeros(length(x))
        own_last = fronts[last(subtrees[index])].first_pivot + fronts[last(subtrees[index])].pivot_count - 1
        solve_forward!(x, view(fronts, subtrees[index]), own_last, outside)
        changes[index] .= view(outside, fronts[last(subtrees[index])].boundary)
    end
    for (subtree, change) in zip(subtrees, changes)
        view(x, fronts[last(subtree)].boundary) .+= change
    end
    solve_forward!(x, view(fronts, top_nodes), length(x), x)
    for front in fronts, k in 1:front.pivot_count
        x[front.first_pivot + k - 1] /= front.factor[k, k]
    end
    solve_backward!(x, view(fronts, top_nodes))
    solve_each_subtree(index -> solve_backward!(x, view(fronts, subtrees[index])), subtrees)
    u = similar(x)
    u[permutation] = x
    return u
end

function solve_each_subtree(work, subtrees)
    if isempty(subtrees)
        return nothing
    end
    with_blas_threads(1) do
        Threads.@threads :greedy for index in eachindex(subtrees)
            work(index)
        end
    end
    return nothing
end

largest_boundary(fronts) = maximum(front -> length(front.boundary), fronts; init=0)

# 앞으로 대입. 새 번호가 `own_last`보다 큰 자리의 몫은 `outside`에 더한다.
function solve_forward!(x, fronts, own_last::Int, outside)
    below = zeros(largest_boundary(fronts))
    for front in fronts
        part, triangle, panel = front_blocks(front, x)
        ldiv!(triangle, part)
        change = view(below, 1:length(front.boundary))
        mul!(change, panel, part)
        for (index, row) in enumerate(front.boundary)
            if row <= own_last
                x[row] -= change[index]
            else
                outside[row] -= change[index]
            end
        end
    end
    return x
end

# 뒤로 대입
function solve_backward!(x, fronts)
    below = zeros(largest_boundary(fronts))
    for front in Iterators.reverse(fronts)
        part, triangle, panel = front_blocks(front, x)
        known = view(below, 1:length(front.boundary))
        for (index, row) in enumerate(front.boundary)
            known[index] = x[row]
        end
        mul!(part, transpose(panel), known, -1.0, 1.0)
        ldiv!(transpose(triangle), part)
    end
    return x
end

# 프런트의 피벗 자리의 값, L의 대각 삼각형, 그 아래 부분
function front_blocks(front::FrontNode, x::Vector{Float64})
    pivots = front.first_pivot:(front.first_pivot + front.pivot_count - 1)
    triangle = UnitLowerTriangular(view(front.factor, 1:front.pivot_count, 1:front.pivot_count))
    return view(x, pivots), triangle, view(front.factor, (front.pivot_count + 1):size(front.factor, 1), :)
end

function solve_factored(factorization::MultifrontalFactorization, rhs::AbstractMatrix)
    permutation = factorization.permutation
    x = Matrix{Float64}(rhs[permutation, :])
    for front in factorization.fronts
        pivots = front.first_pivot:(front.first_pivot + front.pivot_count - 1)
        triangle = UnitLowerTriangular(view(front.factor, 1:front.pivot_count, :))
        part = x[pivots, :]
        ldiv!(triangle, part)
        x[pivots, :] = part
        if !isempty(front.boundary)
            x[front.boundary, :] .-= view(front.factor, (front.pivot_count + 1):size(front.factor, 1), :) * part
        end
    end
    for front in factorization.fronts, k in 1:front.pivot_count
        x[front.first_pivot + k - 1, :] ./= front.factor[k, k]
    end
    for front in Iterators.reverse(factorization.fronts)
        pivots = front.first_pivot:(front.first_pivot + front.pivot_count - 1)
        part = x[pivots, :]
        if !isempty(front.boundary)
            part .-= transpose(view(front.factor, (front.pivot_count + 1):size(front.factor, 1), :)) * x[front.boundary, :]
        end
        ldiv!(transpose(UnitLowerTriangular(view(front.factor, 1:front.pivot_count, :))), part)
        x[pivots, :] = part
    end
    u = similar(x)
    u[permutation, :] = x
    return u
end

negative_pivot_count(factorization::MultifrontalFactorization) =
    sum(front -> count(k -> front.factor[k, k] < 0, 1:front.pivot_count), factorization.fronts; init=0)
