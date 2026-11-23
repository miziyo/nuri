# 준등간격 BDF를 목표 시각까지 진행한다.

mutable struct BDFIntegrator{Problem, Work}
    problem::Problem
    method::BDF
    coefficients::Vector{Vector{Float64}}
    predictor_coefficients::Vector{Vector{Float64}}
    history::Matrix{Float64}
    interpolated::Matrix{Float64}
    predictor::Vector{Float64}
    work::Work
    history_count::Int
    q::Int
    time_s::Float64
    step_s::Float64
    steps_at_size::Int
    steps::Int
    failed_steps::Int
    jacobian_fresh::Bool
    factored_step_s::Float64
    factored_order::Int
end

function BDFIntegrator(problem::ODEProblem, method::BDF, first_stop_s=last(problem.t_span))
    N = length(problem.x0)
    jacobian, linear_system = newton_storage(problem.jacobian_pattern, N, problem.jacobian!)
    work = BDFWork(N, jacobian, linear_system)
    return initialize_bdf(problem, method, first_stop_s, work)
end

function initialize_bdf(problem, method, first_stop_s, work)
    N = length(problem.x0)
    k = method.order
    step_s = starting_step!(work, problem, method, first_stop_s)
    history = Matrix{Float64}(undef, N, k + 2)
    # 첫 외삽에 필요한 과거 한 점은 초기 기울기를 뒤로 연장해 만든다.
    for i in eachindex(problem.x0)
        history[i, 1] = problem.x0[i]
        history[i, 2] = problem.x0[i] - step_s * work.base_rhs[i]
    end
    t = first(problem.t_span)
    evaluate_jacobian!(work, problem, problem.x0, t, method.absolute_tolerance)
    return BDFIntegrator(problem, method, [bdf_coefficients(q) for q in 1:k],
        [predictor_coefficients(q) for q in 1:k], history, similar(history), zeros(N),
        work, 2, 1, t, step_s, 0, 0, 0, true, 0.0, 0)
end

function change_step!(integrator, step_s, ratio, q)
    if step_s != integrator.step_s || q != integrator.q
        reinterpolate_history!(integrator.history, integrator.interpolated,
            integrator.history_count, ratio, q)
        integrator.q = q
        integrator.step_s = step_s
        integrator.steps_at_size = 0
    end
    return nothing
end

function predict_state!(integrator, q)
    predictor = integrator.predictor
    fill!(predictor, 0.0)
    for column in 1:(q + 1)
        coefficient = integrator.predictor_coefficients[q][column]
        for i in eachindex(predictor)
            predictor[i] += coefficient * integrator.history[i, column]
        end
    end
    return nothing
end

function set_error_weights!(integrator, estimate)
    rtol = integrator.method.relative_tolerance
    atol = integrator.method.absolute_tolerance
    for i in eachindex(estimate)
        state_scale = max(abs(integrator.history[i, 1]), abs(estimate[i]))
        integrator.work.weights[i] = max(atol, rtol * state_scale)
    end
    return nothing
end

function prepare_newton_matrix!(integrator, q, leading)
    if integrator.step_s != integrator.factored_step_s || q != integrator.factored_order
        if !factor_newton_matrix!(integrator.work, leading, integrator.step_s)
            integrator.factored_order = 0
            return false
        end
        integrator.factored_step_s = integrator.step_s
        integrator.factored_order = q
    end
    return true
end

function advance_bdf_step!(integrator::BDFIntegrator, stop_s)
    work = integrator.work
    t = integrator.time_s
    failures_this_step = 0
    while true
        order_limit = integrator.method.variable_order ? integrator.q : integrator.method.order
        q = min(order_limit, integrator.history_count - 1)
        integrator.q = q
        # 목표 바로 앞에 반올림 크기의 잔여 단계가 남지 않도록 끝 간격을 맞춘다.
        step_s = integrator.step_s
        reaches_stop = t + step_s >= stop_s - 1e-14 * abs(stop_s)
        if reaches_stop
            step_s = stop_s - t
            change_step!(integrator, step_s, step_s / integrator.step_s, q)
        end
        if step_s < 16 * eps(max(abs(t), 1.0))
            throw(NuriCore.ConvergenceError("BDF step size too small at t = $t"))
        end
        next_time_s = reaches_stop ? stop_s : t + step_s

        coefficients = integrator.coefficients[q]
        leading = coefficients[1]
        predict_state!(integrator, q)
        known_history!(work.known, coefficients, integrator.history)
        matrix_ready = prepare_newton_matrix!(integrator, q, leading)
        set_error_weights!(integrator, integrator.predictor)
        copyto!(work.x, integrator.predictor)
        if !matrix_ready || !simplified_newton!(work, integrator.problem, next_time_s, step_s, leading)
            if integrator.jacobian_fresh
                integrator.failed_steps += 1
                change_step!(integrator, step_s / 4, 0.25, q)
            else
                copyto!(work.x, view(integrator.history, :, 1))
                evaluate_jacobian!(work, integrator.problem, work.x, t,
                    integrator.method.absolute_tolerance)
                integrator.jacobian_fresh = true
                integrator.factored_order = 0
            end
            continue
        end

        # 예측값과 수정값의 차이는 (q+1)차 도함수에 비례한다.
        # q+1로 나눈 추정량은 ode15s와 같은 규약으로 실제 국소 오차의 약 1.5~2.5배다.
        set_error_weights!(integrator, work.x)
        for i in eachindex(work.x)
            work.correction[i] = work.x[i] - integrator.predictor[i]
        end
        error_estimate = weighted_maximum(work.correction, work.weights) / (q + 1)
        if error_estimate > 1
            integrator.failed_steps += 1
            reject_bdf_step!(integrator, q, error_estimate, failures_this_step)
            failures_this_step += 1
            continue
        end

        integrator.time_s = next_time_s
        integrator.history_count = min(integrator.history_count + 1, size(integrator.history, 2))
        push_history!(integrator.history, integrator.history_count, work.x)
        integrator.jacobian_fresh = false
        integrator.steps_at_size += 1
        integrator.steps += 1
        grow_bdf_step!(integrator, q, error_estimate)
        return nothing
    end
end

"""
    solve_ode(problem::ODEProblem, method::BDF) -> ODESolution

초기값에서 a₀ x_next + Σ aⱼ x_history[j] = h f(x_next,t+h)를 풀어 전진한다.
오차에 따라 간격 h [s]와 설정에 따라 차수 q를 바꾼다.
초기값과 받아들인 모든 단계를 반환한다.
마지막 시각은 문제의 종료 시각과 일치한다.
"""
function solve_ode(problem::ODEProblem, method::BDF)
    integrator = BDFIntegrator(problem, method)
    return solve_bdf!(integrator, last(problem.t_span))
end

function solve_bdf!(integrator::BDFIntegrator, stop_s)
    problem = integrator.problem
    times = [integrator.time_s]
    # 상태는 연속 저장소에 모아 단계마다 별도의 벡터를 만들지 않는다.
    states = copy(problem.x0)
    while integrator.time_s < stop_s
        advance_bdf_step!(integrator, stop_s)
        push!(times, integrator.time_s)
        append!(states, integrator.work.x)
    end
    work = integrator.work
    statistics = ODEStatistics(integrator.steps, integrator.failed_steps, work.rhs_evaluations,
        work.jacobian_evaluations, work.lu_factorizations, work.linear_solves)
    return ODESolution(times, reshape(states, length(problem.x0), length(times)), statistics)
end

# 매크로 시각마다 호출하되 적분기와 과거 값은 호출 사이에 유지한다.
function advance_bdf_to!(integrator::BDFIntegrator, stop_s)
    while integrator.time_s < stop_s
        advance_bdf_step!(integrator, stop_s)
    end
    return integrator.work.x
end
