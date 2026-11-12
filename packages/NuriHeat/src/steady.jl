# 정상 열전도 문제와 유한체적 계수 조립을 정의한다.
# 입출력은 각 함수에 명시한 SI 단위를 사용한다.

"""
    SteadyHeat1D(grid, k, source_W_m3, T_left, T_right)

양끝의 고정 온도를 갖는 정상 열전도 문제를 정의한다.

    -d/dx(k dT/dx) = source_W_m3(x)

# 인자
- `grid`: 길이 [m]의 균일 격자.
- `k`: 열전도율 [W/(m K)].
- `source_W_m3`: 좌표 [m]에서 체적 열원 [W/m³]을 반환하는 함수.
- `T_left`, `T_right`: 양끝 온도 [K].

열전도율이 양수가 아니거나 NaN이면 `ArgumentError`를 던진다.
"""
struct SteadyHeat1D{Source}
    grid::UniformGrid1D
    k::Float64
    q::Source
    T_left::Float64
    T_right::Float64
    function SteadyHeat1D(grid::UniformGrid1D, k::Real, source_W_m3::Source,
                          T_left::Real, T_right::Real) where {Source}
        if isnan(k) || k <= 0
            throw(ArgumentError("k [W/(m K)] must be positive"))
        end
        new{Source}(grid, Float64(k), source_W_m3, Float64(T_left), Float64(T_right))
    end
end

"""
    solve(problem::SteadyHeat1D) -> Vector{Float64}

정상 열전도의 셀 중심 온도 벡터 [K]를 계산한다.

    F_right - F_left = q(xᵢ) dx
    F = -k dT/dx

삼중대각 풀이의 크기 또는 피벗 오류는 `ArgumentError`로 전달한다.
"""
function solve(problem::SteadyHeat1D)
    return solve_tridiagonal(assemble(problem)...)
end

"""
    assemble(problem::SteadyHeat1D)

정상 열전도 유한체적 방정식의 계수와 우변을 조립한다.

    A T = rhs
    내부 면 계수 = k/dx
    경계 면 계수 = 2k/dx

`lower`, `diag`, `upper` [W/(m² K)]와 `rhs` [W/m²]를 튜플로 반환한다.
입력 열원 함수의 평가 오류는 그대로 전달한다.
"""
function assemble(problem::SteadyHeat1D)
    grid = problem.grid
    # 한 내부 면의 열유속을 이웃한 두 셀이 같은 크기, 반대 부호로 사용한다.
    # 모든 셀의 수지를 더하면 내부 면이 상쇄되어 경계 유출과 체적 열원만 남는다.
    # 셀 중심에서 경계까지 거리는 dx/2이므로 경계 면 계수는 2k/dx이다.
    # 경계 셀의 대각 계수는 내부 면과 경계 면의 합인 3k/dx이다.
    conductance = problem.k / grid.dx
    lower = fill(-conductance, grid.N - 1)
    upper = copy(lower)
    diag = fill(2conductance, grid.N)
    diag[end] = 3conductance
    diag[1] = diag[end]
    rhs = Float64[problem.q(x_m) * grid.dx for x_m in cell_centers(grid)]
    rhs[1] += 2conductance * problem.T_left
    rhs[end] += 2conductance * problem.T_right
    return lower, diag, upper, rhs
end
