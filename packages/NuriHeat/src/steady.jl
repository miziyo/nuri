# 정상 열전도 문제와 유한체적 계수 조립을 정의한다.
# 입출력은 각 함수에 명시한 SI 단위를 사용한다.

"""
SteadyHeat1D(grid, k, q, T_left, T_right)

고정 온도 경계를 갖는 정상 열전도 문제를 정의한다.

수식: `-d/dx(k dT/dx) = q(x).`

인자와 단위: grid의 길이는 [m], k는 [W/(m K)], q(x)는 [W/m³], 양끝 온도는 [K]다.
반환값: 정상 문제 객체를 반환한다.
오류: k가 양수가 아니면 ArgumentError를 던진다.
"""
struct SteadyHeat1D{Source}
    grid::UniformGrid1D
    k::Float64
    q::Source
    T_left::Float64
    T_right::Float64
    function SteadyHeat1D(grid::UniformGrid1D, k::Real, source_W_m3::Source,
                          T_left::Real, T_right::Real) where {Source}
        if !(k > 0)
            throw(ArgumentError("k [W/(m K)] must be positive"))
        end
        new{Source}(grid, Float64(k), source_W_m3, Float64(T_left), Float64(T_right))
    end
end

"""
solve(problem::SteadyHeat1D) -> Vector{Float64}

정상 열전도의 셀 온도를 계산한다.

수식: `F_right - F_left = q(xᵢ) dx, F = -k dT/dx; A T = rhs.`

인자와 단위: problem은 SteadyHeat1D이며 경계 온도는 [K], 열유속은 [W/m²]다.
반환값: 셀 중심 온도 벡터 [K]를 반환한다.
오류: 삼중대각 풀이의 크기 또는 피벗 오류는 ArgumentError로 전달한다.
"""
function solve(problem::SteadyHeat1D)
    return solve_tridiagonal(assemble(problem)...)
end

"""
정상 열전도 유한체적 방정식의 계수와 우변을 조립한다.

수식: `A T = rhs; 내부 면 계수는 k/dx, 경계 면 계수는 2k/dx.`

인자와 단위: problem은 SI 단위의 SteadyHeat1D다.
반환값: lower, diag, upper [W/(m² K)]와 rhs [W/m²]를 튜플로 반환한다.
오류: 입력 열원 함수의 평가 오류는 그대로 전달한다.
"""
function assemble(problem::SteadyHeat1D)
    grid = problem.grid
    # 내부 면의 전도 계수는 k/dx, 경계 면은 반 셀 거리이므로 2k/dx이다.
    # 따라서 경계 셀의 대각 계수는 k/dx + 2k/dx = 3k/dx이다.
    conductance = problem.k / grid.dx
    lower = fill(-conductance, grid.N - 1)
    upper = copy(lower)
    diag = fill(2conductance, grid.N)
    diag[1] = diag[end] = 3conductance
    rhs = Float64[problem.q(x_m) * grid.dx for x_m in cell_centers(grid)]
    rhs[1] += 2conductance * problem.T_left
    rhs[end] += 2conductance * problem.T_right
    return lower, diag, upper, rhs
end
