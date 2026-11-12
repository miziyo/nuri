# 일차원 균일 제어체적 격자와 셀 중심 좌표를 정의한다.
# 입출력은 각 함수에 명시한 SI 단위를 사용한다.

"""
    UniformGrid1D(L, N)

일차원 구간을 균일한 제어체적으로 나눈다.

    dx = L/N
    xᵢ = (i - 1/2) dx

# 인자
- `L`: 구간 길이 [m].
- `N`: 2 이상의 정수 셀 수 [무차원].

길이가 양수가 아니거나 NaN이거나 셀 수가 2 미만이면 `ArgumentError`를 던진다.
"""
struct UniformGrid1D
    L::Float64
    N::Int
    dx::Float64
    function UniformGrid1D(L::Real, N::Integer)
        if N < 2
            throw(ArgumentError("N must be at least 2"))
        end
        if isnan(L) || L <= 0
            throw(ArgumentError("L [m] must be positive"))
        end
        new(Float64(L), Int(N), Float64(L / N))
    end
end

"""
    cell_centers(grid::UniformGrid1D)

균일 격자의 셀 중심 좌표 벡터 [m]를 반환한다.

    xᵢ = (i - 1/2) grid.dx
"""
function cell_centers(grid::UniformGrid1D)
    return [(i - 0.5) * grid.dx for i in 1:grid.N]
end
