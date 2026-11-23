# 희소 배열에서 값과 무관하게 저장된 위치로 재정렬과 색칠을 계산한다.

using SparseArrays: SparseMatrixCSC, nzrange, rowvals, nonzeros

function square_pattern_size(pattern)
    N = size(pattern, 1)
    if size(pattern, 2) != N
        throw(ArgumentError("pattern must be square"))
    end
    return N
end

"""
    reverse_cuthill_mckee(pattern::SparseMatrixCSC) -> Vector{Int}

구조에 (i,j) 또는 (j,i)가 있으면 두 정점을 연결한다. 대각은 생략한다.
차수, 원래 번호 순으로 너비 우선 방문한 목록을 뒤집는다.
`permutation[k]`는 새 번호 k에 해당하는 원래 번호다.
"""
function reverse_cuthill_mckee(pattern::SparseMatrixCSC)
    N = square_pattern_size(pattern)
    neighbors = [Int[] for column in 1:N]
    rows = rowvals(pattern)
    for column in 1:N
        for index in nzrange(pattern, column)
            row = rows[index]
            if row != column
                push!(neighbors[column], row)
                push!(neighbors[row], column)
            end
        end
    end
    for adjacent in neighbors
        unique!(sort!(adjacent))
    end
    degrees = length.(neighbors)
    priority(vertex) = (degrees[vertex], vertex)
    for adjacent in neighbors
        sort!(adjacent; by=priority)
    end
    starts = sort!(collect(1:N); by=priority)
    visited = falses(N)
    order = Vector{Int}(undef, N)
    head = 1
    tail = 0
    # 방문 순서 목록의 아직 처리하지 않은 구간을 탐색 큐로 쓴다.
    for start in starts
        if visited[start]
            continue
        end
        visited[start] = true
        tail += 1
        order[tail] = start
        while head <= tail
            vertex = order[head]
            head += 1
            for neighbor in neighbors[vertex]
                if !visited[neighbor]
                    visited[neighbor] = true
                    tail += 1
                    order[tail] = neighbor
                end
            end
        end
    end
    return reverse!(order)
end

function permutation_positions(permutation, N)
    if length(permutation) != N
        throw(ArgumentError("permutation length must match pattern"))
    end
    positions = zeros(Int, N)
    for new_number in 1:N
        old_number = permutation[new_number]
        if old_number < 1 || old_number > N || positions[old_number] != 0
            throw(ArgumentError("permutation must contain each index once"))
        end
        positions[old_number] = new_number
    end
    return positions
end

"""
    matrix_bandwidths(pattern::SparseMatrixCSC, permutation)

`pos[permutation[k]] = k`로 번호를 바꾼다. 구조 위치 (i,j)에서
`pos[i] − pos[j]`의 최댓값을 아래 띠폭, 반대 차이의 최댓값을 위 띠폭으로
계산한다. 빈 구조와 대각만 있는 구조의 띠폭은 (0, 0)이다.
"""
function matrix_bandwidths(pattern::SparseMatrixCSC, permutation)
    N = square_pattern_size(pattern)
    positions = permutation_positions(permutation, N)
    lower_bandwidth = 0
    upper_bandwidth = 0
    for column in 1:N
        for index in nzrange(pattern, column)
            offset = positions[rowvals(pattern)[index]] - positions[column]
            lower_bandwidth = max(lower_bandwidth, offset)
            upper_bandwidth = max(upper_bandwidth, -offset)
        end
    end
    return lower_bandwidth, upper_bandwidth
end

"""
    column_coloring(pattern::SparseMatrixCSC) -> Vector{Int}

열 j = 1,…,N 순으로 같은 구조 행을 공유하는 앞선 열의 색을 제외한다.
남은 가장 작은 양의 정수를 열 j의 색으로 반환한다.
"""
function column_coloring(pattern::SparseMatrixCSC)
    N = square_pattern_size(pattern)
    row_columns = [Int[] for row in 1:N]
    rows = rowvals(pattern)
    for column in 1:N
        for index in nzrange(pattern, column)
            push!(row_columns[rows[index]], column)
        end
    end

    colors = Vector{Int}(undef, N)
    last_used = zeros(Int, N)
    for column in 1:N
        for index in nzrange(pattern, column)
            for neighbor in row_columns[rows[index]]
                if neighbor >= column
                    break
                end
                last_used[colors[neighbor]] = column
            end
        end
        color = 1
        while last_used[color] == column
            color += 1
        end
        colors[column] = color
    end
    return colors
end
