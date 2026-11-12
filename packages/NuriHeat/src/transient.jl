# 비정상 열전도 방정식을 θ 기법으로 적분한다.
# 입출력은 각 함수에 명시한 SI 단위를 사용한다.

"""
    TransientHeat1D(steady, rho_c, T0, t_end, n_steps)

정상 공간 이산화에 열용량과 초기 조건을 추가한다.

    ρc ∂T/∂t = ∂/∂x(k ∂T/∂x) + q
    dt = t_end/n_steps

# 인자
- `steady`: SI 단위의 정상 열전도 문제.
- `rho_c`: 체적 열용량 [J/(m³ K)].
- `T0`: 좌표 [m]에서 초기 온도 [K]를 반환하는 함수.
- `t_end`: 종료 시각 [s].
- `n_steps`: 정수 시간 단계 수 [무차원].

열용량이나 종료 시각이 양수가 아니거나 NaN인 경우,
또는 단계 수가 1 미만이면 `ArgumentError`를 던진다.
"""
struct TransientHeat1D{SteadyProblem<:SteadyHeat1D, InitialField}
    steady::SteadyProblem
    rho_c::Float64
    T0::InitialField
    t_end::Float64
    n_steps::Int
    function TransientHeat1D(steady::SteadyProblem, rho_c::Real, T0::InitialField,
                             t_end::Real, n_steps::Integer) where {SteadyProblem<:SteadyHeat1D, InitialField}
        if isnan(rho_c) || rho_c <= 0
            throw(ArgumentError("rho_c [J/(m³ K)] must be positive"))
        end
        if isnan(t_end) || t_end <= 0
            throw(ArgumentError("t_end [s] must be positive"))
        end
        if n_steps < 1
            throw(ArgumentError("n_steps must be at least 1"))
        end
        new{SteadyProblem, InitialField}(steady, Float64(rho_c), T0, Float64(t_end), Int(n_steps))
    end
end

"""
    solve(problem::TransientHeat1D, integrator::TimeIntegrator)

θ 기법으로 종료 시각의 셀 중심 온도 벡터 [K]를 계산한다.

    (capacity_rate I + θ A) T_new = (capacity_rate I - (1-θ) A) T + source
    capacity_rate = ρc dx/dt

# 인자
- `problem`: SI 단위의 비정상 열전도 문제.
- `integrator`: 새 시각의 가중치 θ를 정하는 시간 적분법.

전진 Euler에서 dt > ρc dx²/(2k)이면 `ArgumentError`를 던진다.
삼중대각 풀이 오류도 전달한다.
"""
function solve(problem::TransientHeat1D, integrator::TimeIntegrator)
    steady = problem.steady
    grid = steady.grid
    dt_s = problem.t_end / problem.n_steps
    theta_value = theta(integrator)
    # 전진 Euler의 확산 안정 한계는 dt <= ρc dx²/(2k)이다.
    # 한계를 넘으면 고주파 오차가 감쇠하지 않고 진동하며 증폭될 수 있다.
    limit_s = problem.rho_c * grid.dx^2 / (2steady.k)
    if iszero(theta_value) && dt_s > limit_s
        throw(ArgumentError("dt = $dt_s s exceeds stability limit = $limit_s s"))
    end
    lower, diag, upper, source = assemble(steady)
    capacity_rate = problem.rho_c * grid.dx / dt_s
    # 열용량 항과 새 시각의 전도 항을 좌변에 모으면 (capacity_rate I + θ A)다.
    # θ가 0이 아니면 새 온도끼리 결합되므로 매 단계 연립방정식을 풀어야 한다.
    lhs_lower = theta_value .* lower
    lhs_diag = capacity_rate .+ theta_value .* diag
    lhs_upper = theta_value .* upper
    temperature_K = Float64[problem.T0(x_m) for x_m in cell_centers(grid)]
    rhs = similar(temperature_K)
    for _ in 1:problem.n_steps
        # 옛 시각의 열용량과 전도 기여, 일정한 열원을 우변에 모은다.
        # rhs = capacity_rate T - (1-θ) A T + source이며 이웃 면의 기여를 더한다.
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
