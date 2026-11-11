# 삼중대각 연립방정식을 Thomas 알고리즘으로 푼다.
# 입출력은 각 함수에 명시한 SI 단위를 사용한다.

"""
solve_tridiagonal(lower, diag, upper, rhs)

입력을 보존하며 Thomas 알고리즘으로 삼중대각계를 푼다.

수식: `lower[i-1] x[i-1] + diag[i] x[i] + upper[i] x[i+1] = rhs[i].`

인자와 단위: diag와 rhs 길이는 n, 두 비대각 길이는 n-1이며 계수와 우변은 일관된 SI 단위를 쓴다.
반환값: 길이 n의 Float64 해 벡터를 반환한다.
오류: 빈 계, 맞지 않는 길이 또는 0인 소거 피벗에는 ArgumentError를 던진다.
"""
function solve_tridiagonal(lower, diag, upper, rhs)
    system_size = length(diag)
    if !(system_size >= 1)
        throw(ArgumentError("empty tridiagonal system"))
    end
    if !(length(lower) == length(upper) == system_size - 1 && length(rhs) == system_size)
        throw(ArgumentError("inconsistent tridiagonal dimensions"))
    end
    # 원본 계수와 우변을 보존하도록 작업용 배열을 복사한다.
    diagonal_work = Float64.(diag)
    rhs_work = Float64.(rhs)
    # 전진 소거: factor = lower[i-1] / diagonal_work[i-1]로 아래 대각을 지운다.
    # 대각과 우변에 같은 행 연산을 적용하여 해를 유지한다.
    for i in 2:system_size
        if iszero(diagonal_work[i-1])
            throw(ArgumentError("zero Thomas pivot"))
        end
        factor = lower[i-1] / diagonal_work[i-1]
        diagonal_work[i] -= factor * upper[i-1]
        rhs_work[i] -= factor * rhs_work[i-1]
    end
    if iszero(diagonal_work[system_size])
        throw(ArgumentError("zero Thomas pivot"))
    end
    x = Vector{Float64}(undef, system_size)
    # 후진 대입: 마지막 행부터 x[i] = (rhs[i] - upper[i] x[i+1]) / diag[i].
    x[system_size] = rhs_work[system_size] / diagonal_work[system_size]
    for i in system_size-1:-1:1
        x[i] = (rhs_work[i] - upper[i] * x[i+1]) / diagonal_work[i]
    end
    return x
end
