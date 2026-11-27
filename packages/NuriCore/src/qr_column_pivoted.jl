# 열 피벗 Householder QR과 후진 대입으로 영공간을 구한다.

function column_tail_norm(matrix, first_row, column)
    magnitude = 0.0
    for row in first_row:size(matrix, 1)
        magnitude = hypot(magnitude, matrix[row, column])
    end
    return magnitude
end

function qr_column_pivoted!(matrix::Matrix{Float64}, relative_tolerance)
    row_count, column_count = size(matrix)
    pivots = collect(1:column_count)
    rank = 0
    leading_norm = 0.0
    for diagonal in 1:min(row_count, column_count)
        pivot_column = diagonal
        pivot_norm = column_tail_norm(matrix, diagonal, diagonal)
        for column in (diagonal + 1):column_count
            candidate_norm = column_tail_norm(matrix, diagonal, column)
            if candidate_norm > pivot_norm
                pivot_column = column
                pivot_norm = candidate_norm
            end
        end
        if diagonal == 1
            leading_norm = pivot_norm
        end
        if pivot_norm <= relative_tolerance * leading_norm
            break
        end
        if pivot_column != diagonal
            for row in 1:row_count
                matrix[row, diagonal], matrix[row, pivot_column] = matrix[row, pivot_column], matrix[row, diagonal]
            end
            pivots[diagonal], pivots[pivot_column] = pivots[pivot_column], pivots[diagonal]
        end

        # H = I − τ v vᵀ에 쓸 v를 첫 성분이 1이 되게 맞춘다.
        scaled_first = matrix[diagonal, diagonal] / pivot_norm
        reflector_first = scaled_first + copysign(1.0, scaled_first)
        reflector_weight = 1 + abs(scaled_first)
        for row in (diagonal + 1):row_count
            matrix[row, diagonal] = (matrix[row, diagonal] / pivot_norm) / reflector_first
        end
        for column in (diagonal + 1):column_count
            projection = matrix[diagonal, column]
            for row in (diagonal + 1):row_count
                projection += matrix[row, diagonal] * matrix[row, column]
            end
            projection *= reflector_weight
            matrix[diagonal, column] -= projection
            for row in (diagonal + 1):row_count
                matrix[row, column] -= matrix[row, diagonal] * projection
            end
        end
        matrix[diagonal, diagonal] = -copysign(pivot_norm, scaled_first)
        rank += 1
    end
    return pivots, rank
end

"""
    null_space(A::AbstractMatrix; relative_tolerance=1e-10) -> Matrix{Float64}

열 피벗 Householder 분해 A P = Q R에서 |Rᵢᵢ| > relative_tolerance · |R₁₁|인
대각 성분의 수 k를 계수로 삼는다. A v = 0의 바탕 P [−R₁₁⁻¹ R₁₂; I]의
각 열을 2-노름 1로 맞춘다. 여기서 R₁₁은 k × k 윗삼각 블록이다.
영행렬은 단위 행렬을, 열이 모두 독립이면 열이 0개인 행렬을 반환한다.
"""
function null_space(matrix::AbstractMatrix; relative_tolerance=1e-10)
    if relative_tolerance < 0 || !isfinite(relative_tolerance)
        throw(ArgumentError("relative_tolerance must be nonnegative and finite"))
    end
    triangular = Matrix{Float64}(matrix)
    pivots, rank = qr_column_pivoted!(triangular, relative_tolerance)
    column_count = length(pivots)
    basis = zeros(column_count, column_count - rank)
    for free_column in (rank + 1):column_count
        vector_index = free_column - rank
        basis[pivots[free_column], vector_index] = 1.0
        # R₁₁ v₁ = −R₁₂ v₂를 뒤에서부터 풀고 원래 열 위치에 쓴다.
        magnitude = 1.0
        for row in rank:-1:1
            value = -triangular[row, free_column]
            for column in (row + 1):rank
                value -= triangular[row, column] * basis[pivots[column], vector_index]
            end
            value /= triangular[row, row]
            basis[pivots[row], vector_index] = value
            magnitude = hypot(magnitude, value)
        end
        for row in 1:column_count
            basis[row, vector_index] /= magnitude
        end
    end
    return basis
end
