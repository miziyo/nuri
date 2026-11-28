# LAPACK gbtrf의 저장 형식으로 비블록 띠 LU 분해를 계산한다.

"""
    BandedLUFactorization

부분 피벗팅 분해 P A = L U를 띠 배열에 보관한다.
열 j의 원소 A[i, j]는 배열의 행 kl + ku + 1 + i − j에 놓인다.
`pivots`는 단계별 교환 행, `permutation`은 교환 후의 원래 행 번호,
`upper_fill`은 채움을 포함한 U의 위 띠폭이다.
L의 배수는 각 단계의 행 교환 직후의 번호로 보관한다.
"""
mutable struct BandedLUFactorization
    coefficients::Matrix{Float64}
    pivots::Vector{Int}
    permutation::Vector{Int}
    lower_bandwidth::Int
    upper_bandwidth::Int
    upper_fill::Int
end

function banded_lu_workspace(N, lower_bandwidth, upper_bandwidth)
    band_height = 2 * lower_bandwidth + upper_bandwidth + 1
    return BandedLUFactorization(zeros(band_height, N), Vector{Int}(undef, N),
        Vector{Int}(undef, N), lower_bandwidth, upper_bandwidth, upper_bandwidth)
end

"""
    banded_lu_factorize(matrix::AbstractMatrix, lower_bandwidth, upper_bandwidth)

입력을 보존하며 아래 띠폭 kl, 위 띠폭 ku인 행렬의 P A = L U를 구한다.
분해는 O(N·kl·(kl+ku)), 우변 한 개의 풀이는 O(N·(2kl+ku))다.
띠폭은 음이 아닌 정수다. 정사각이 아니거나 띠 밖의 비영 원소 또는
0인 피벗이 있으면 `ArgumentError`를 던진다.
"""
function banded_lu_factorize(matrix::AbstractMatrix, lower_bandwidth, upper_bandwidth)
    N = size(matrix, 1)
    if size(matrix, 2) != N
        throw(ArgumentError("A must be square"))
    end
    if lower_bandwidth isa Integer && upper_bandwidth isa Integer &&
            lower_bandwidth >= 0 && upper_bandwidth >= 0
        factorization = banded_lu_workspace(N, Int(lower_bandwidth), Int(upper_bandwidth))
    else
        throw(ArgumentError("bandwidths must be nonnegative integers"))
    end
    copy_band!(factorization, matrix)
    return factorize_banded_lu!(factorization)
end

function store_band_entry!(factorization, row, column, value)
    offset = row - column
    if offset > factorization.lower_bandwidth || offset < -factorization.upper_bandwidth
        if !iszero(value)
            throw(ArgumentError("matrix has an entry outside the band"))
        end
    else
        diagonal = factorization.lower_bandwidth + factorization.upper_bandwidth + 1
        factorization.coefficients[diagonal + offset, column] = value
    end
    return nothing
end

function copy_band!(factorization, matrix::AbstractMatrix)
    for column in axes(matrix, 2)
        for row in axes(matrix, 1)
            store_band_entry!(factorization, row, column, matrix[row, column])
        end
    end
    return nothing
end

function copy_band!(factorization, matrix::SparseMatrixCSC)
    for column in axes(matrix, 2)
        for index in nzrange(matrix, column)
            store_band_entry!(factorization, rowvals(matrix)[index], column, nonzeros(matrix)[index])
        end
    end
    return nothing
end

# 호출자가 채움 영역을 0으로 두고 조립한 저장소를 분해 결과로 덮어쓴다.
function factorize_banded_lu!(factorization::BandedLUFactorization)
    try_factorize_banded_lu!(factorization, Val(true))
    return factorization
end

function try_factorize_banded_lu!(factorization, ::Val{ThrowOnSingular}) where {ThrowOnSingular}
    coefficients = factorization.coefficients
    pivots = factorization.pivots
    permutation = factorization.permutation
    N = length(pivots)
    kl = factorization.lower_bandwidth
    ku = factorization.upper_bandwidth
    diagonal = kl + ku + 1
    upper_fill = ku
    last_column = 0
    for column in 1:N
        permutation[column] = column
    end
    for column in 1:N
        lower_count = min(kl, N - column)
        pivot_offset = 0
        pivot_magnitude = abs(coefficients[diagonal, column])
        for offset in 1:lower_count
            @inbounds magnitude = abs(coefficients[diagonal + offset, column])
            if magnitude > pivot_magnitude
                pivot_offset = offset
                pivot_magnitude = magnitude
            end
        end
        if pivot_magnitude == 0
            if ThrowOnSingular
                throw(ArgumentError("singular matrix at pivot column $column"))
            end
            return false
        end
        pivot_row = column + pivot_offset
        pivots[column] = pivot_row
        last_column = max(last_column, min(column + ku + pivot_offset, N))
        upper_fill = max(upper_fill, last_column - column)

        # 앞쪽 열의 L은 교환하지 않는다. 전진 대입에서 같은 순서로 우변을 교환한다.
        if pivot_offset != 0
            for updated_column in column:last_column
                band_row = diagonal + column - updated_column
                saved = coefficients[band_row, updated_column]
                coefficients[band_row, updated_column] = coefficients[band_row + pivot_offset, updated_column]
                coefficients[band_row + pivot_offset, updated_column] = saved
            end
            saved_row = permutation[column]
            permutation[column] = permutation[pivot_row]
            permutation[pivot_row] = saved_row
        end
        pivot = coefficients[diagonal, column]
        for offset in 1:lower_count
            @inbounds coefficients[diagonal + offset, column] /= pivot
        end
        # 각 열의 아래쪽에서 A[i,j] ← A[i,j] − L[i,column] U[column,j]를 계산한다.
        for updated_column in (column + 1):last_column
            band_row = diagonal + column - updated_column
            upper_entry = coefficients[band_row, updated_column]
            if !iszero(upper_entry)
                @inbounds @simd for offset in 1:lower_count
                    coefficients[band_row + offset, updated_column] -=
                        coefficients[diagonal + offset, column] * upper_entry
                end
            end
        end
    end
    factorization.upper_fill = upper_fill
    return true
end

"""
    banded_lu_solve(factorization::BandedLUFactorization, right_hand_side::AbstractVector)

우변의 행을 피벗 순서로 교환하면서 전진 대입하고, U x = z를 후진 대입한다.
분해를 재사용하면 O(N·(2kl+ku))에 A x = b를 푼다.
분해 결과와 우변은 보존한다. 우변 길이가 다르면 `ArgumentError`를 던진다.
"""
function banded_lu_solve(factorization::BandedLUFactorization, right_hand_side::AbstractVector)
    N = length(factorization.pivots)
    if length(right_hand_side) != N
        throw(ArgumentError("b length must match A"))
    end
    return banded_lu_solve!(Vector{Float64}(undef, N), factorization, right_hand_side)
end

function banded_lu_solve!(solution, factorization::BandedLUFactorization, right_hand_side)
    copyto!(solution, right_hand_side)
    coefficients = factorization.coefficients
    N = length(solution)
    kl = factorization.lower_bandwidth
    diagonal = kl + factorization.upper_bandwidth + 1
    for column in 1:N
        pivot_row = factorization.pivots[column]
        value = solution[pivot_row]
        solution[pivot_row] = solution[column]
        solution[column] = value
        for offset in 1:min(kl, N - column)
            @inbounds solution[column + offset] -= coefficients[diagonal + offset, column] * value
        end
    end
    for column in N:-1:1
        value = solution[column] / coefficients[diagonal, column]
        solution[column] = value
        @inbounds @simd for offset in 1:min(factorization.upper_fill, column - 1)
            solution[column - offset] -= coefficients[diagonal - offset, column] * value
        end
    end
    return solution
end
