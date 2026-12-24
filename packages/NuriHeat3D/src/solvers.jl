# 정상 해석 K T = F와 비정상 해석 (BDF2) M dT/dt + K T = F(t).

"""
    HeatSolution

정상 해석 결과: 연산자, 자유 절점 온도, 전체 절점 온도 (K), 선형 풀이 기록, 복사의 점과 공동 (없거나 남기지 않았으면 `nothing`).
"""
struct HeatSolution{O}
    operator::O
    free_temperature_K::Vector{Float64}
    temperature_K::Vector{Float64}
    linear_stats::LinearSolveStats
    radiation::Union{Nothing, RadiationTerms}
end

HeatSolution(operator, free_temperature_K, temperature_K, linear_stats) = HeatSolution(operator, free_temperature_K, temperature_K, linear_stats, nothing)

"""
    solve_steady(problem, space; nitsche_penalty=DEFAULT_NITSCHE_PENALTY, tolerance=1e-10) -> HeatSolution
    solve_steady(operator; tolerance=1e-10) -> HeatSolution

정상 열전도 K T = F를 푼다 (−∇·(k∇T) = f와 경계 조건). K는 대칭 양의 정부호이므로 PCG로 푼다.
복사 조건이 있으면 뉴턴 방법으로 반복하고, 결과의 연산자는 푼 온도에서 선형으로 바꾼 행렬을 담는다.
"""
function solve_steady(problem, space; nitsche_penalty::Real=DEFAULT_NITSCHE_PENALTY, tolerance::Real=1e-10)
    return solve_steady(assemble_operator(problem, space; nitsche_penalty=nitsche_penalty); tolerance=tolerance)
end

function solve_steady(operator; tolerance::Real=1e-10)
    load = assemble_load(operator, 0.0)
    terms = radiation_terms(operator)
    start = fill(terms === nothing ? 0.0 : radiation_start(operator.problem), length(load))
    free_temperature, stiffness, stats = solve_with_radiation(terms, operator.stiffness, load, start, 0.0; tolerance=tolerance)
    return HeatSolution(with_stiffness(operator, stiffness), free_temperature, expand_solution(operator.space, free_temperature), stats, terms)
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

비정상 해석 결과: 남긴 시각 (s), 시각마다 전체 절점 온도 (K), 연산자, 시간 간격, 남긴 간격 (단계의 수).
"""
struct TransientHeatResult{O}
    operator::O
    times_s::Vector{Float64}
    temperatures_K::Vector{Vector{Float64}}
    time_step_s::Float64
    save_every::Int
end

"""
    solve_transient(problem, space; end_time_s, time_step_s, save_every=1,
                    nitsche_penalty=DEFAULT_NITSCHE_PENALTY) -> TransientHeatResult
    solve_transient(operator; end_time_s, time_step_s, save_every=1, saved_steps=[], keeps_extremes=false) -> TransientHeatResult

`save_every` 단계마다, `saved_steps`의 단계에, 그리고 끝에 온도를 남긴다. `keeps_extremes`이면 부품이 가장 뜨거웠던 단계와 가장 차가웠던 단계도 남긴다.

M dT/dt + K T = F(t)를 시간 적분한다. 첫 단계는 후방 오일러, 그 뒤는 BDF2 (2차):

    후방 오일러: (M/Δt + K) Tⁿ⁺¹ = F(tⁿ⁺¹) + (M/Δt) Tⁿ
    BDF2:       (3M/(2Δt) + K) Tⁿ⁺¹ = F(tⁿ⁺¹) + M (4Tⁿ − Tⁿ⁻¹) / (2Δt)

복사 조건이 있으면 단계마다 뉴턴 방법으로 반복한다.

첫 단계를 Δt/2 두 번의 후방 오일러로 나누지 않으므로 국부 오차는 첫 단계만 O(Δt²)이고 전체는 2차다.
"""
function solve_transient(problem, space; end_time_s::Real, time_step_s::Real,
                         save_every::Integer=1, nitsche_penalty::Real=DEFAULT_NITSCHE_PENALTY)
    count_time_steps(problem, end_time_s, time_step_s) # 행렬을 만들기 전에 입력을 본다.
    operator = assemble_operator(problem, space; nitsche_penalty=nitsche_penalty)
    return solve_transient(operator; end_time_s=end_time_s, time_step_s=time_step_s, save_every=save_every)
end

has_heat_capacity(problem::HeatProblem3D) = problem.density_heat_capacity_J_m3K > 0

function count_time_steps(problem, end_time_s::Real, time_step_s::Real)
    if !has_heat_capacity(problem)
        throw(ArgumentError("transient analysis needs density * heat capacity > 0"))
    end
    if time_step_s <= 0
        throw(ArgumentError("time step must be positive, got $(time_step_s)"))
    end
    if end_time_s <= 0
        throw(ArgumentError("end time must be positive, got $(end_time_s)"))
    end
    step_count = round(Int, end_time_s / time_step_s)
    if abs(step_count * time_step_s - end_time_s) > 1e-9 * end_time_s
        throw(ArgumentError("end time $(end_time_s) must be a multiple of the time step $(time_step_s)"))
    end
    return step_count
end

function solve_transient(operator; end_time_s::Real, time_step_s::Real, save_every::Integer=1, saved_steps=Int[],
                         keeps_extremes::Bool=false)
    problem, space = operator.problem, operator.space
    step_count = count_time_steps(problem, end_time_s, time_step_s)
    dt = Float64(time_step_s)
    mass = operator.mass
    stiffness = operator.stiffness
    current = initial_free_values(operator)
    previous = copy(current)
    saved = Dict(0 => expand_solution(space, current))
    # (온도, 단계, 절점 온도): 지금까지 가장 뜨거웠던 때와 가장 차가웠던 때
    hottest, coldest = (-Inf, 0, saved[0]), (Inf, 0, saved[0])
    euler_matrix = mass / dt + stiffness
    euler_preconditioner = incomplete_cholesky(euler_matrix)
    bdf2_matrix = 1.5 * mass / dt + stiffness
    bdf2_preconditioner = incomplete_cholesky(bdf2_matrix)
    constant_load = load_depends_on_time(problem) ? nothing : assemble_load(operator, 0.0)
    load_at = constant_load === nothing ? load_in_time(operator) : t -> constant_load
    terms = radiation_terms(operator)
    for step in 1:step_count
        t = step * dt
        load = load_at(t)
        if step == 1
            rhs = load + mass * current / dt
            next, _ = solve_with_radiation(terms, euler_matrix, rhs, current, t; preconditioner=euler_preconditioner)
        else
            rhs = load + mass * (4 * current - previous) / (2 * dt)
            next, _ = solve_with_radiation(terms, bdf2_matrix, rhs, current, t; preconditioner=bdf2_preconditioner)
        end
        previous = current
        current = next
        is_saved = step % save_every == 0 || step == step_count || step in saved_steps
        if is_saved || keeps_extremes
            temperature_K = expand_solution(space, current)
            if is_saved
                saved[step] = temperature_K
            end
            if keeps_extremes
                extremes = temperature_extremes(space, temperature_K)
                hottest = extremes.highest[1] > hottest[1] ? (extremes.highest[1], step, temperature_K) : hottest
                coldest = extremes.lowest[1] < coldest[1] ? (extremes.lowest[1], step, temperature_K) : coldest
            end
        end
    end
    if keeps_extremes
        saved[hottest[2]], saved[coldest[2]] = hottest[3], coldest[3]
    end
    steps = sort!(collect(keys(saved)))
    return TransientHeatResult(operator, steps .* dt, [saved[step] for step in steps], dt, save_every)
end
