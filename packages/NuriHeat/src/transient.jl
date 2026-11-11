# 비정상 열전도 방정식을 θ 기법으로 적분한다.
# 입출력은 각 함수에 명시한 SI 단위를 사용한다.

"""
TransientHeat1D(steady, rho_c, T0, t_end, n_steps)

정상 공간 이산화에 열용량과 초기 조건을 추가한다.

수식: `ρc ∂t T = ∂x(k ∂x T) + q; dt = t_end/n_steps.`

인자와 단위: rho_c는 [J/(m³ K)], T0(x)는 [K], x는 [m], t_end는 [s], n_steps는 정수다.
반환값: 비정상 열전도 문제 객체를 반환한다.
오류: rho_c 또는 t_end가 양수가 아니거나 n_steps가 1 미만이면 ArgumentError를 던진다.
"""
struct TransientHeat1D{SteadyProblem<:SteadyHeat1D, InitialField}
    steady::SteadyProblem
    rho_c::Float64
    T0::InitialField
    t_end::Float64
    n_steps::Int
    function TransientHeat1D(steady::SteadyProblem, rho_c::Real, T0::InitialField,
                             t_end::Real, n_steps::Integer) where {SteadyProblem<:SteadyHeat1D, InitialField}
        if !(rho_c > 0)
            throw(ArgumentError("rho_c [J/(m³ K)] must be positive"))
        end
        if !(t_end > 0)
            throw(ArgumentError("t_end [s] must be positive"))
        end
        if !(n_steps >= 1)
            throw(ArgumentError("n_steps must be at least 1"))
        end
        new{SteadyProblem, InitialField}(steady, Float64(rho_c), T0, Float64(t_end), Int(n_steps))
    end
end

"""
solve(problem::TransientHeat1D, integrator::TimeIntegrator)

θ 기법으로 종료 시각의 셀 온도를 계산한다.

수식: `(capacity_rate I + θ A) T_new = (capacity_rate I - (1-θ) A) T + source; capacity_rate = ρc dx/dt.`

인자와 단위: problem은 TransientHeat1D, integrator는 TimeIntegrator이며 시간은 [s]다.
반환값: 종료 시각의 셀 온도 벡터 [K]를 반환한다.
오류: 전진 Euler에서 dt > ρc dx²/(2k)이면 ArgumentError를 던진다. 삼중대각 풀이 오류도 전달한다.
"""
function solve(problem::TransientHeat1D, integrator::TimeIntegrator)
    steady = problem.steady
    grid = steady.grid
    dt_s = problem.t_end / problem.n_steps
    theta_value = theta(integrator)
    limit_s = problem.rho_c * grid.dx^2 / (2steady.k)
    if iszero(theta_value) && dt_s > limit_s
        throw(ArgumentError("dt = $dt_s s exceeds stability limit = $limit_s s"))
    end
    lower, diag, upper, source = assemble(steady)
    capacity_rate = problem.rho_c * grid.dx / dt_s
    # 좌변: (capacity_rate I + θ A) T_new. capacity_rate = ρc dx/dt.
    lhs_lower = theta_value .* lower
    lhs_diag = capacity_rate .+ theta_value .* diag
    lhs_upper = theta_value .* upper
    temperature_K = Float64[problem.T0(x_m) for x_m in cell_centers(grid)]
    rhs = similar(temperature_K)
    for _ in 1:problem.n_steps
        # 우변: capacity_rate T - (1-θ) A T + source.
        # 이웃 셀의 기여는 원래 순서대로 더한다.
        for i in 1:grid.N
            action = diag[i] * temperature_K[i]
            if i > 1
                action += lower[i-1] * temperature_K[i-1]
            end
            if i < grid.N
                action += upper[i] * temperature_K[i+1]
            end
            rhs[i] = capacity_rate * temperature_K[i] - (1-theta_value) * action + source[i]
        end
        temperature_K = solve_tridiagonal(lhs_lower, lhs_diag, lhs_upper, rhs)
    end
    return temperature_K
end
