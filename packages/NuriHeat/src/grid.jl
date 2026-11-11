# 일차원 균일 제어체적 격자와 셀 중심 좌표를 정의한다.
# 입출력은 각 함수에 명시한 SI 단위를 사용한다.

"""
UniformGrid1D(L, N)

일차원 구간을 균일한 제어체적으로 나눈다.

수식: `dx = L/N; 셀 중심은 xᵢ = (i - 1/2) dx.`

인자와 단위: L은 길이 [m], N은 2 이상의 정수 셀 수다.
반환값: L, N, dx를 저장한 격자를 반환한다.
오류: L이 양수가 아니거나 N이 2 미만이면 ArgumentError를 던진다.
"""
struct UniformGrid1D
    L::Float64
    N::Int
    dx::Float64
    function UniformGrid1D(L::Real, N::Integer)
        if !(N >= 2)
            throw(ArgumentError("N must be at least 2"))
        end
        if !(L > 0)
            throw(ArgumentError("L [m] must be positive"))
        end
        new(Float64(L), Int(N), Float64(L / N))
    end
end

"""
균일 격자의 셀 중심 좌표를 계산한다.

수식: `xᵢ = (i - 1/2) dx.`

인자와 단위: grid는 UniformGrid1D이며 dx의 단위는 [m]다.
반환값: 좌표 벡터 [m]를 반환한다.
오류: 별도의 오류 조건은 없다.
"""
function cell_centers(grid::UniformGrid1D)
    return [(i - 0.5) * grid.dx for i in 1:grid.N]
end
