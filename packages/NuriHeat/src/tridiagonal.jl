# 삼중대각 연립방정식을 Thomas 알고리즘으로 푼다.
# 입출력은 각 함수에 명시한 SI 단위를 사용한다.

"""
    solve_tridiagonal(lower, diag, upper, rhs)

입력을 보존하며 Thomas 알고리즘으로 삼중대각 연립방정식을 푼다.

    lower[i-1] x[i-1] + diag[i] x[i] + upper[i] x[i+1] = rhs[i]

# 인자
- `lower`, `upper`: 길이 N-1인 아래·위 대각 계수.
- `diag`: 길이 N인 주대각 계수. 계수의 단위는 호출하는 물리식에 따른다.
- `rhs`: 길이 N인 우변. 단위는 계수 단위와 해의 SI 단위의 곱이다.

길이 N의 Float64 해 벡터를 반환한다.
빈 계, 맞지 않는 길이 또는 0인 소거 피벗에는 `ArgumentError`를 던진다.
"""
function solve_tridiagonal(lower, diag, upper, rhs)
    system_size = length(diag)
    if system_size < 1
        throw(ArgumentError("empty tridiagonal system"))
    end
    if length(lower) != length(upper) || length(upper) != system_size - 1 || length(rhs) != system_size
        throw(ArgumentError("inconsistent tridiagonal dimensions"))
    end
    # 원본 계수와 우변을 보존하도록 작업용 배열을 복사한다.
    diagonal_work = Float64.(diag)
    rhs_work = Float64.(rhs)
    # 엄격한 행 대각 지배는 피벗팅 없이 소거할 수 있는 충분조건이다.
    # 여기서는 일반 입력도 허용하되, 소거 중 0인 피벗은 오류로 처리한다.
    # 각 행에서 바로 이웃한 대각과 우변만 갱신하므로 전진·후진 계산량은 O(N)이다.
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
