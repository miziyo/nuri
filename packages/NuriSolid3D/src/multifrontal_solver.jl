# 대칭 희소 행렬의 다중 프런트 LDLᵀ 분해이다 (Duff–Reid 1983). 3차원 격자에서 스카이라인보다 훨씬 빠르다.
# 1. 그래프를 분리 집합으로 되풀이해 나눠 (nested dissection, George 1973) 분해 나무를 만든다.
# 2. 잎에서 뿌리로 가며 마디마다 작은 조밀 행렬 (프런트)을 모아 부분 분해하고, 남은 부분을 부모에게 넘긴다.

"""
    MultifrontalLDLT(; leaf_size=96)

다중 프런트 LDLᵀ 직접 풀이. 피벗을 바꾸지 않으므로 `SkylineLDLT`와 같은 행렬에 쓰고 같은 해를 준다.
`leaf_size`보다 작은 부분 그래프는 더 나누지 않는다.
"""
struct MultifrontalLDLT <: AbstractLinearSolver
    leaf_size::Int
end

function MultifrontalLDLT(; leaf_size::Integer=96)
    if leaf_size < 1
        throw(ArgumentError("leaf_size must be positive, got $(leaf_size)"))
    end
    return MultifrontalLDLT(leaf_size)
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
"""
struct MultifrontalFactorization
    permutation::Vector{Int}
    fronts::Vector{FrontNode}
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
    while position <= length(order)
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

"""
    dissection_tree(neighbors, sizes, leaf_size) -> Vector{DissectionNode}

그래프를 되풀이해 둘로 나눈다. 가장 먼 꼭짓점에서 시작한 너비 우선 층 가운데, 양쪽에 30 % 넘게 남기는 가장 작은 층이
분리 집합이다. 분리 집합은 양쪽보다 뒤에 소거한다. 마디는 자식이 부모보다 먼저 온다.
"""
function dissection_tree(neighbors, sizes, leaf_size::Integer)
    nodes = DissectionNode[]
    region = ones(Int, length(neighbors))
    level = zeros(Int, length(neighbors))
    next_label = Ref(1)
    for vertex in eachindex(neighbors)
        if region[vertex] == 1
            component, _ = breadth_first_levels(neighbors, region, 1, level, vertex)
            dissect!(nodes, neighbors, sizes, region, level, next_label, component, leaf_size)
        end
    end
    return nodes
end

# 이어진 꼭짓점 집합을 나누고, 만든 마디 번호 (하나)를 돌려준다. 다룬 꼭짓점은 새 표시를 받는다.
function dissect!(nodes, neighbors, sizes, region, level, next_label, component, leaf_size)
    next_label[] += 1
    label = next_label[]
    for vertex in component
        region[vertex] = label
    end
    total = sum(vertex -> sizes[vertex], component)
    children = Int[]
    separator = component
    if total > leaf_size
        order, level_starts = breadth_first_levels(neighbors, region, label, level, component[1])
        for _ in 1:3
            farther, farther_starts = breadth_first_levels(neighbors, region, label, level, order[end])
            is_longer = length(farther_starts) > length(level_starts)
            order, level_starts = farther, farther_starts
            if !is_longer
                break
            end
        end
        level_count = length(level_starts) - 1
        level_sizes = [sum(vertex -> sizes[vertex], view(order, level_starts[k]:(level_starts[k + 1] - 1))) for k in 1:level_count]
        before = 0
        best_level = 0
        best_size = typemax(Int)
        for k in 1:level_count
            after = total - before - level_sizes[k]
            if before >= 0.3 * total && after >= 0.3 * total && level_sizes[k] < best_size
                best_level, best_size = k, level_sizes[k]
            end
            before += level_sizes[k]
        end
        if best_level == 0 && level_count >= 3
            # 큰 층이 있어 30 %를 지킬 수 없으면 가운데를 지나는 층을 쓴다.
            best_level = clamp(searchsortedfirst(cumsum(level_sizes), total / 2), 2, level_count - 1)
        end
        if best_level > 0
            candidate = order[level_starts[best_level]:(level_starts[best_level + 1] - 1)]
            for vertex in view(order, level_starts[best_level + 1]:length(order))
                level[vertex] = 2
            end
            # 다음 층과 닿지 않는 꼭짓점은 앞쪽에 남겨 분리 집합을 줄인다.
            separator = [vertex for vertex in candidate if any(other -> level[other] == 2, neighbors[vertex])]
            for vertex in view(order, level_starts[best_level + 1]:length(order))
                level[vertex] = 0
            end
            for vertex in separator
                region[vertex] = 0
            end
            for vertex in order
                if region[vertex] == label
                    part, _ = breadth_first_levels(neighbors, region, label, level, vertex)
                    push!(children, dissect!(nodes, neighbors, sizes, region, level, next_label, part, leaf_size))
                end
            end
        end
    end
    push!(nodes, DissectionNode(separator, children))
    return length(nodes)
end

function factorize_stiffness(solver::MultifrontalLDLT, stiffness::SparseMatrixCSC)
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

    rows = rowvals(stiffness)
    matrix_values = nonzeros(stiffness)
    fronts = Vector{FrontNode}(undef, length(tree))
    updates = Vector{Matrix{Float64}}(undef, length(tree))
    local_index = zeros(Int, N)
    marker = zeros(Int, N)
    first_pivot = 1
    for (number, node) in enumerate(tree)
        pivot_count = sum(group -> sizes[group], node.vertices)
        last_pivot = first_pivot + pivot_count - 1
        # 이 마디의 소거가 닿는 뒤쪽 번호: 행렬의 원래 값과 자식이 넘긴 부분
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
        for child in node.children, row in fronts[child].boundary
            if row > last_pivot && marker[row] != number
                marker[row] = number
                push!(boundary, row)
            end
        end
        sort!(boundary)
        for pivot in first_pivot:last_pivot
            local_index[pivot] = pivot - first_pivot + 1
        end
        for (index, row) in enumerate(boundary)
            local_index[row] = pivot_count + index
        end
        front_size = pivot_count + length(boundary)
        # 프런트 = 피벗 열 (왼쪽)과 부모에게 넘길 부분 (오른쪽 아래). 아래 삼각만 쓴다.
        factor = zeros(front_size, pivot_count)
        update = zeros(length(boundary), length(boundary))
        for pivot in first_pivot:last_pivot
            column = local_index[pivot]
            for entry in nzrange(stiffness, permutation[pivot])
                row = new_number[rows[entry]]
                if row >= pivot
                    factor[local_index[row], column] += matrix_values[entry]
                end
            end
        end
        for child in node.children
            add_child_update!(factor, update, updates[child], fronts[child].boundary, local_index, pivot_count)
            updates[child] = zeros(0, 0)
        end
        eliminate_front!(factor, update, pivot_count, view(permutation, first_pivot:last_pivot))
        fronts[number] = FrontNode(first_pivot, pivot_count, boundary, factor)
        updates[number] = update
        first_pivot = last_pivot + 1
    end
    return MultifrontalFactorization(permutation, fronts)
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
function eliminate_front!(factor::Matrix{Float64}, update::Matrix{Float64}, pivot_count::Int, equations)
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

앞으로 대입 (잎 → 뿌리), 대각 나누기, 뒤로 대입 (뿌리 → 잎).
"""
function solve_factored(factorization::MultifrontalFactorization, rhs::AbstractVector)
    permutation = factorization.permutation
    x = Vector{Float64}(rhs[permutation])
    for front in factorization.fronts
        pivots = front.first_pivot:(front.first_pivot + front.pivot_count - 1)
        triangle = UnitLowerTriangular(view(front.factor, 1:front.pivot_count, :))
        part = x[pivots]
        ldiv!(triangle, part)
        x[pivots] = part
        if !isempty(front.boundary)
            x[front.boundary] .-= view(front.factor, (front.pivot_count + 1):size(front.factor, 1), :) * part
        end
    end
    for front in factorization.fronts, k in 1:front.pivot_count
        x[front.first_pivot + k - 1] /= front.factor[k, k]
    end
    for front in Iterators.reverse(factorization.fronts)
        pivots = front.first_pivot:(front.first_pivot + front.pivot_count - 1)
        part = x[pivots]
        if !isempty(front.boundary)
            part .-= transpose(view(front.factor, (front.pivot_count + 1):size(front.factor, 1), :)) * x[front.boundary]
        end
        ldiv!(transpose(UnitLowerTriangular(view(front.factor, 1:front.pivot_count, :))), part)
        x[pivots] = part
    end
    u = Vector{Float64}(undef, length(x))
    u[permutation] = x
    return u
end

negative_pivot_count(factorization::MultifrontalFactorization) =
    sum(front -> count(k -> front.factor[k, k] < 0, 1:front.pivot_count), factorization.fronts; init=0)
