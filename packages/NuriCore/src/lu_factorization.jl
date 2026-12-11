# 밀집 행렬을 한 번 분해하여 여러 우변을 푼다.

"""
    LUFactorization

부분 피벗팅 분해 P A = L U를 보관한다.
L의 단위 대각은 생략하고, L의 나머지 원소와 U를 한 행렬에 저장한다.
순열 벡터는 분해 후 각 행에 대응하는 원래 행 번호를 담는다.
"""
struct LUFactorization
    coefficients::Matrix{Float64}
    permutation::Vector{Int}
end

"""
    lu_factorize(matrix::AbstractMatrix) -> LUFactorization

입력을 보존하며 부분 피벗팅 Doolittle 분해 P A = L U를 계산한다.
N×N 행렬의 분해는 O(N³), 분해를 사용한 우변 한 개의 풀이는 O(N²)다.
정사각이 아니거나 피벗이 0이면 `ArgumentError`를 던진다.
"""
function lu_factorize(matrix::AbstractMatrix)
    N = size(matrix, 1)
    if size(matrix, 2) != N
        throw(ArgumentError("A must be square"))
    end
    factorization = LUFactorization(Matrix{Float64}(matrix), Vector{Int}(undef, N))
    return factorize_lu!(factorization)
end

# 호출자가 준비한 행렬을 분해 결과로 덮어쓴다.
function factorize_lu!(factorization::LUFactorization)
    try_factorize_lu!(factorization.coefficients, factorization.permutation, Val(true))
    return factorization
end

function try_factorize_lu!(coefficients, permutation, ::Val{ThrowOnSingular}) where {ThrowOnSingular}
    N = length(permutation)
    if size(coefficients) != (N, N)
        throw(DimensionMismatch("coefficients must be N × N with N = length(permutation)"))
    end
    @inbounds begin
        for row in 1:N
            permutation[row] = row
        end
        for pivot_column in 1:N
            # 소거 배수의 절댓값이 1을 넘지 않도록 현재 열의 최대 원소를 고른다.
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
                if ThrowOnSingular
                    throw(ArgumentError("singular matrix at pivot column $pivot_column"))
                end
                return false
            end
            if pivot_row != pivot_column
                # 이미 계산한 L의 앞쪽 열도 해당 행과 함께 옮긴다.
                for column in 1:N
                    saved_coefficient = coefficients[pivot_column, column]
                    coefficients[pivot_column, column] = coefficients[pivot_row, column]
                    coefficients[pivot_row, column] = saved_coefficient
                end
                saved_row = permutation[pivot_column]
                permutation[pivot_column] = permutation[pivot_row]
                permutation[pivot_row] = saved_row
            end
            pivot = coefficients[pivot_column, pivot_column]
            # 피벗 아래에는 L의 소거 배수를, 나머지 부분에는 갱신된 U 후보를 저장한다.
            for row in (pivot_column + 1):N
                coefficients[row, pivot_column] /= pivot
            end
            for column in (pivot_column + 1):N
                upper_value = coefficients[pivot_column, column]
                # 띠 LU와 같이 U의 원소가 0인 열은 갱신할 값이 없어 건너뛴다.
                if upper_value == 0
                    continue
                end
                @inbounds @simd for row in (pivot_column + 1):N
                    coefficients[row, column] -= coefficients[row, pivot_column] * upper_value
                end
            end
        end
    end
    return true
end

"""
    lu_solve(factorization::LUFactorization, right_hand_side::AbstractVector) -> Vector{Float64}

전진 대입 L z = P b와 후진 대입 U x = z로 A x = b를 푼다.
분해의 O(N³)과 달리 우변 한 개를 푸는 데 O(N²)이 든다.
분해 결과와 우변은 보존한다. 우변 길이가 다르면 `ArgumentError`를 던진다.
"""
function lu_solve(factorization::LUFactorization, right_hand_side::AbstractVector)
    N = length(factorization.permutation)
    if length(right_hand_side) != N
        throw(ArgumentError("b length must match A"))
    end
    solution = Vector{Float64}(undef, N)
    return lu_solve!(solution, factorization, right_hand_side)
end

# 해 벡터를 전진 대입의 중간값 z와 후진 대입의 결과 x에 차례로 사용한다.
function lu_solve!(solution, factorization::LUFactorization, right_hand_side)
    coefficients = factorization.coefficients
    permutation = factorization.permutation
    N = length(permutation)
    for row in 1:N
        remaining_value = Float64(right_hand_side[permutation[row]])
        @inbounds for column in 1:(row - 1)
            remaining_value -= coefficients[row, column] * solution[column]
        end
        solution[row] = remaining_value
    end
    for row in N:-1:1
        remaining_value = solution[row]
        @inbounds for column in (row + 1):N
            remaining_value -= coefficients[row, column] * solution[column]
        end
        solution[row] = remaining_value / coefficients[row, row]
    end
    return solution
end
