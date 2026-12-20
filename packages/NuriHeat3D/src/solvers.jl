# 정상 해석 K T = F와 비정상 해석 (BDF2) M dT/dt + K T = F(t).

"""
    HeatSolution

정상 해석 결과: 연산자, 자유 절점 온도, 전체 절점 온도 (K), 선형 풀이 기록.
"""
struct HeatSolution{O}
    operator::O
    free_temperature_K::Vector{Float64}
    temperature_K::Vector{Float64}
    linear_stats::LinearSolveStats
end

"""
    solve_steady(problem, space; nitsche_penalty=DEFAULT_NITSCHE_PENALTY, tolerance=1e-10) -> HeatSolution

정상 열전도 K T = F를 푼다 (−∇·(k∇T) = f와 경계 조건). K는 대칭 양의 정부호이므로 PCG로 푼다.
"""
function solve_steady(problem::HeatProblem3D, space::Q1Space; nitsche_penalty::Real=DEFAULT_NITSCHE_PENALTY,
                      tolerance::Real=1e-10, max_iterations::Union{Nothing,Integer}=nothing)
    operator = assemble_operator(problem, space; nitsche_penalty=nitsche_penalty, require_reference=true)
    load = assemble_load(operator, 0.0)
    limit = isnothing(max_iterations) ? max(100,10*length(load)) : max_iterations
    free_temperature, stats = solve_spd(operator.stiffness, load; tolerance=tolerance, max_iterations=limit)
    return HeatSolution(operator, free_temperature, expand_solution(space, free_temperature), stats)
end

"""
    initial_free_values(operator) -> Vector{Float64}

초기 온도의 자유 절점 값: 질량 행렬 L2 투영 M T₀ = ∫ ρc T_init N_i. 초기 온도가 상수이면 그 값.
"""
function initial_free_values(operator::HeatOperator)
    problem = operator.problem
    space = operator.space
    initial = problem.initial_temperature_K
    if initial isa Real
        return fill(Float64(initial), free_count(space))
    end
    rho_c = problem.density_heat_capacity_J_m3K
    projection_all = zeros(node_count(space))
    for element_number in 1:element_count(space)
        h = space.element_sizes[element_number]
        corner = space.element_corners[element_number]
        quadrature = space.quadratures[element_number]
        nodes = view(space.element_nodes, :, element_number)
        for (xi, weight) in zip(quadrature.volume_points, quadrature.volume_weights)
            x = add3(corner, scale3(xi, h))
            value = evaluate_data(initial, x, 0.0)
            shape_values = q1_shape_values(xi)
            for a in 1:8
                projection_all[nodes[a]] += weight * rho_c * value * shape_values[a]
            end
        end
    end
    projection = Vector(space.constraint' * projection_all)
    values, _ = solve_spd(operator.mass, projection; tolerance=1e-12)
    return values
end

"""
    TransientHeatResult

비정상 해석 결과: 시각 (s), 시각마다 전체 절점 온도 (K), 연산자.
"""
struct TransientHeatResult{O}
    operator::O
    times_s::Vector{Float64}
    temperatures_K::Vector{Vector{Float64}}
end

"""
    solve_transient(problem, space; end_time_s, time_step_s, save_every=1,
                    nitsche_penalty=DEFAULT_NITSCHE_PENALTY) -> TransientHeatResult

M dT/dt + K T = F(t)를 시간 적분한다. 첫 단계는 후방 오일러, 그 뒤는 BDF2 (2차):

    후방 오일러: (M/Δt + K) Tⁿ⁺¹ = F(tⁿ⁺¹) + (M/Δt) Tⁿ
    BDF2:       (3M/(2Δt) + K) Tⁿ⁺¹ = F(tⁿ⁺¹) + M (4Tⁿ − Tⁿ⁻¹) / (2Δt)

첫 단계를 Δt/2 두 번의 후방 오일러로 나누지 않으므로 국부 오차는 첫 단계만 O(Δt²)이고 전체는 2차다.
"""
function solve_transient(problem::HeatProblem3D, space::Q1Space; end_time_s::Real, time_step_s::Real,
                         save_every::Integer=1, nitsche_penalty::Real=DEFAULT_NITSCHE_PENALTY)
    if problem.density_heat_capacity_J_m3K <= 0
        throw(ArgumentError("transient analysis needs density * heat capacity > 0"))
    end
    if save_every < 1
        throw(ArgumentError("save_every must be a positive integer"))
    end
    if !isfinite(time_step_s) || time_step_s <= 0
        throw(ArgumentError("time step must be positive, got $(time_step_s)"))
    end
    if !isfinite(end_time_s) || end_time_s <= 0
        throw(ArgumentError("end time must be positive, got $(end_time_s)"))
    end
    step_count = round(Int, end_time_s / time_step_s)
    if abs(step_count * time_step_s - end_time_s) > 1e-9 * end_time_s
        throw(ArgumentError("end time $(end_time_s) must be a multiple of the time step $(time_step_s)"))
    end
    dt = Float64(time_step_s)
    operator = assemble_operator(problem, space; nitsche_penalty=nitsche_penalty)
    mass = operator.mass
    stiffness = operator.stiffness
    current = initial_free_values(operator)
    previous = copy(current)
    times = [0.0]
    temperatures = [expand_solution(space, current)]
    euler_matrix = mass / dt + stiffness
    euler_preconditioner = incomplete_cholesky(euler_matrix)
    bdf2_matrix = 1.5 * mass / dt + stiffness
    bdf2_preconditioner = incomplete_cholesky(bdf2_matrix)
    time_dependent = load_depends_on_time(problem)
    constant_load = time_dependent ? Float64[] : assemble_load(operator, 0.0)
    for step in 1:step_count
        t = step * dt
        load = time_dependent ? assemble_load(operator, t) : constant_load
        if step == 1
            rhs = load + mass * current / dt
            next, _ = solve_spd(euler_matrix, rhs; preconditioner=euler_preconditioner, x0=current)
        else
            rhs = load + mass * (4 * current - previous) / (2 * dt)
            next, _ = solve_spd(bdf2_matrix, rhs; preconditioner=bdf2_preconditioner, x0=current)
        end
        previous = current
        current = next
        if step % save_every == 0 || step == step_count
            push!(times, t)
            push!(temperatures, expand_solution(space, current))
        end
    end
    return TransientHeatResult(operator, times, temperatures)
end
