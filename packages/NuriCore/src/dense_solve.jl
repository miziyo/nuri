# 작은 절점 방정식을 외부 선형대수 솔버 없이 풀기 위한 소거법이다.

"""
    solve_dense(A::AbstractMatrix, b::AbstractVector) -> Vector{Float64}

부분 피벗팅 Gauss 소거법으로 `A x = b`를 푼다. 계수와 우변의 단위는
호출하는 물리식에 따르며, 입력을 복사하므로 원래 배열은 보존된다.
정사각 행렬이 아니거나 크기가 다르거나 피벗이 0이면 `ArgumentError`를 던진다.
"""
function solve_dense(matrix::AbstractMatrix, right_hand_side::AbstractVector)
    N = size(matrix, 1)
    if size(matrix, 2) != N
        throw(ArgumentError("A must be square"))
    end
    if length(right_hand_side) != N
        throw(ArgumentError("b length must match A"))
    end
    coefficients = Matrix{Float64}(matrix)
    remaining_right_hand_side = Vector{Float64}(right_hand_side)

    for pivot_column in 1:N
        # 가장 큰 절댓값으로 나누면 소거 배수가 커지는 것을 억제할 수 있다.
        pivot_row = pivot_column
        pivot_magnitude = abs(coefficients[pivot_row, pivot_column])
        for row in (pivot_column + 1):N
            magnitude = abs(coefficients[row, pivot_column])
            if magnitude > pivot_magnitude
                pivot_row = row
                pivot_magnitude = magnitude
            end
        end
        if pivot_magnitude == 0
            throw(ArgumentError("singular matrix at pivot column $pivot_column"))
        end

        # 같은 방정식의 계수와 우변을 함께 옮겨 해를 보존한다.
        if pivot_row != pivot_column
            for column in 1:N
                saved_coefficient = coefficients[pivot_column, column]
                coefficients[pivot_column, column] = coefficients[pivot_row, column]
                coefficients[pivot_row, column] = saved_coefficient
            end
            saved_value = remaining_right_hand_side[pivot_column]
            remaining_right_hand_side[pivot_column] = remaining_right_hand_side[pivot_row]
            remaining_right_hand_side[pivot_row] = saved_value
        end

        # 피벗 방정식의 배수를 빼서 아래쪽 미지수를 차례로 제거한다.
        for row in (pivot_column + 1):N
            multiplier = coefficients[row, pivot_column] / coefficients[pivot_column, pivot_column]
            coefficients[row, pivot_column] = 0.0
            for column in (pivot_column + 1):N
                coefficients[row, column] -= multiplier * coefficients[pivot_column, column]
            end
            remaining_right_hand_side[row] -= multiplier * remaining_right_hand_side[pivot_column]
        end
    end

    # 상삼각 식의 마지막 미지수부터 대입하면 앞선 미지수를 하나씩 구할 수 있다.
    solution = zeros(N)
    for row in N:-1:1
        remaining_value = remaining_right_hand_side[row]
        for column in (row + 1):N
            remaining_value -= coefficients[row, column] * solution[column]
        end
        solution[row] = remaining_value / coefficients[row, row]
    end
    return solution
end
