# 최대곱 매칭으로 정사각 행렬의 행과 열 척도를 정한다 (Duff와 Koster의 MC64 방식).

"""
    matching_scaling(matrix) -> (row_scales, column_scales)

정사각 행렬 A의 완전 매칭 σ 중 곱 ∏ⱼ |a_σ(j) j|가 가장 큰 것을 찾고, 행 척도 r과 열 척도 c를 돌려준다.
척도를 곱한 행렬 Â = diag(r) A diag(c)는 다음을 만족한다.

    |Âᵢⱼ| ≤ 1 (모든 i, j),   |Â_σ(j) j| = 1 (매칭된 항)

열 j의 최대 절댓값을 aⱼ라 하면 비용 cᵢⱼ = log aⱼ − log |aᵢⱼ| (aᵢⱼ = 0이면 ∞)의 최소 비용 배정을 Hungarian 방법으로 풀고,
쌍대 변수 uᵢ, vⱼ (cᵢⱼ − uᵢ − vⱼ ≥ 0, 매칭에서 등호)로 rᵢ = exp(uᵢ), cⱼ = exp(vⱼ) / aⱼ를 만든다.
최대 절댓값 맞춤과 달리 작은 항이 매칭에 꼭 필요하면 그 항을 1로 키운다.

검사: 정사각 행렬, 유한한 값, 완전 매칭 (구조적 정칙성). 아니면 `ArgumentError`다. 계산량은 O(N³)이다.
"""
function matching_scaling(matrix::AbstractMatrix)
    N = size(matrix, 1)
    if size(matrix, 2) != N
        throw(ArgumentError("matching_scaling needs a square matrix"))
    end
    if !all(isfinite, matrix)
        throw(ArgumentError("matching_scaling needs finite entries"))
    end
    column_maxima = zeros(N)
    for column in 1:N, row in 1:N
        column_maxima[column] = max(column_maxima[column], abs(matrix[row, column]))
    end
    if any(==(0.0), column_maxima)
        throw(ArgumentError("matching_scaling needs a structurally nonsingular matrix"))
    end
    # 비용 cᵢⱼ = log aⱼ − log |aᵢⱼ| ≥ 0. 0인 항은 쓸 수 없는 간선 (∞)이다.
    cost = fill(Inf, N, N)
    for column in 1:N, row in 1:N
        magnitude = abs(matrix[row, column])
        if magnitude > 0
            cost[row, column] = log(column_maxima[column]) - log(magnitude)
        end
    end
    row_potential, column_potential = hungarian_potentials(cost)
    row_scales = exp.(row_potential)
    column_scales = exp.(column_potential) ./ column_maxima
    return row_scales, column_scales
end

"""
    hungarian_potentials(cost) -> (row_potential, column_potential)

N × N 비용 행렬의 최소 비용 완전 배정을 Hungarian 방법 (쌍대 변수와 최단 증가 경로)으로 풀고 쌍대 변수 u, v를 돌려준다.

    cᵢⱼ − uᵢ − vⱼ ≥ 0 (모든 i, j),   c_σ(j) j − u_σ(j) − vⱼ = 0 (배정된 항)

비용 ∞는 쓸 수 없는 간선이다. 완전 배정이 없으면 `ArgumentError`다.
"""
function hungarian_potentials(cost)
    N = size(cost, 1)
    # 배열 위치 1은 가상의 열 0 (경로의 시작)이고, 열 j는 위치 j + 1에 둔다.
    row_potential = zeros(N)
    column_potential = zeros(N + 1)
    column_owner = zeros(Int, N + 1)
    previous_column = zeros(Int, N + 1)
    shortest = zeros(N + 1)
    visited = falses(N + 1)
    for new_row in 1:N
        column_owner[1] = new_row
        current = 1
        fill!(shortest, Inf)
        fill!(visited, false)
        # 새 행에서 비어 있는 열까지 줄인 비용이 가장 작은 경로를 늘린다.
        while true
            visited[current] = true
            row = column_owner[current]
            step = Inf
            next = 0
            for position in 2:(N + 1)
                if visited[position]
                    continue
                end
                reduced = cost[row, position - 1] - row_potential[row] - column_potential[position]
                if reduced < shortest[position]
                    shortest[position] = reduced
                    previous_column[position] = current
                end
                if shortest[position] < step
                    step = shortest[position]
                    next = position
                end
            end
            if next == 0
                throw(ArgumentError("matching_scaling needs a structurally nonsingular matrix"))
            end
            # 쌍대 변수를 step만큼 옮겨 경로 위의 줄인 비용을 0으로 유지한다.
            for position in 1:(N + 1)
                if visited[position]
                    row_potential[column_owner[position]] += step
                    column_potential[position] -= step
                else
                    shortest[position] -= step
                end
            end
            current = next
            if column_owner[current] == 0
                break
            end
        end
        # 찾은 경로를 따라 배정을 바꾼다.
        while current != 1
            before = previous_column[current]
            column_owner[current] = column_owner[before]
            current = before
        end
    end
    return row_potential, column_potential[2:end]
end
