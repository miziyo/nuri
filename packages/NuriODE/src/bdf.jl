# 준등간격 BDF와 NDF를 목표 시각까지 진행한다.

mutable struct BDFIntegrator{Problem, Method, Work}
    problem::Problem
    method::Method
    coefficients::Vector{Vector{Float64}}
    predictor_coefficients::Vector{Vector{Float64}}
    kappa_gamma::Vector{Float64}
    error_scales::Vector{Float64}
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
    last_history::Matrix{Float64}
    last_order::Int
    last_step_s::Float64
    previous_time_s::Float64
    last_time_s::Float64
    state_peak::Vector{Float64}
    tiny_step_score::Int
    checked_failures::Int
end

function BDFIntegrator(problem::ODEProblem, method::Union{BDF, NDF}, first_stop_s=last(problem.t_span))
    N = length(problem.x0)
    jacobian, linear_system = newton_storage(problem.jacobian_pattern, N, problem.jacobian!)
    work = BDFWork(N, jacobian, linear_system)
    return initialize_bdf(problem, method, first_stop_s, work)
end

"""
    BDFIntegrator(previous::BDFIntegrator, problem, first_stop_s)

`previous`와 우변의 구조가 같은 문제를 새 시작점에서 푼다. 희소 구조에서 구한 열 묶음과 띠 번호는 바뀌지 않으므로
이어 쓰고, 이력과 걸음은 처음부터 다시 정한다. 사건이 많은 모델은 재시작이 잦아 이 준비 비용이 크다.
"""
function BDFIntegrator(previous::BDFIntegrator, problem::ODEProblem, first_stop_s)
    work = BDFWork(length(problem.x0), previous.work.jacobian, previous.work.linear_system)
    return initialize_bdf(problem, previous.method, first_stop_s, work)
end

# t + h가 t와 구별되는 가장 작은 걸음 (s). 시각의 반올림 크기만 따르므로 t = 0에서는 0에 가깝다.
# 1초 같은 절대 시간 척도를 넣으면 시간 상수가 1e-10 s보다 짧은 회로가 t = 0에서 시작하지 못한다.
smallest_step(t) = 16 * eps(abs(t))

const TINY_STEP_FAILURE = 10
const TINY_STEP_LIMIT = 2000

"""
    check_step_size!(integrator, step_s)

걸음이 시각의 반올림보다 작거나, 아주 작은 걸음 (16 eps(1 s) ≈ 3.6e-15 s 미만)이 자꾸 실패하면 `ConvergenceError`를 던진다.
빠른 변화를 따라가는 작은 걸음은 거의 실패하지 않는다 (5 % 아래). 허용 오차가 상태의 반올림보다 작으면 걸음을 줄여도
네 번에 한 번쯤 실패하고 걸음이 커지지 않는다. 실패는 `TINY_STEP_FAILURE`점을 더하고 성공은 1점을 빼서 둘을 가른다.
"""
function check_step_size!(integrator, step_s)
    t = integrator.time_s
    if step_s < smallest_step(max(abs(t), 1.0))
        failures = integrator.failed_steps - integrator.checked_failures
        integrator.tiny_step_score = max(0, integrator.tiny_step_score + (failures > 0 ? TINY_STEP_FAILURE : -1))
    end
    integrator.checked_failures = integrator.failed_steps
    # 우변이 NaN을 주면 첫 걸음도 NaN이 된다. 비교가 모두 거짓이라 따로 걸러야 끝없이 돌지 않는다.
    if isnan(step_s) || step_s < smallest_step(t) || integrator.tiny_step_score > TINY_STEP_LIMIT
        throw(NuriCore.ConvergenceError("BDF step size too small at t = $t"))
    end
    return nothing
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
    evaluate_jacobian!(work, problem, problem.x0, t, jacobian_floor(method))
    coefficients = [bdf_coefficients(q) for q in 1:k]
    kappa_gamma = [bdf_kappa(method, q) * coefficients[q][1] for q in 1:k]
    error_scales = [bdf_error_scale(kappa_gamma[q], q) for q in 1:k]
    return BDFIntegrator(problem, method, coefficients,
        [predictor_coefficients(q) for q in 1:k], kappa_gamma, error_scales, history,
        similar(history), zeros(N),
        work, 2, 1, t, step_s, 0, 0, 0, true, 0.0, 0,
        Matrix{Float64}(undef, N, k + 1), 0, 0.0, t, t, abs.(problem.x0), 0, 0)
end

function change_step!(integrator, step_s, ratio, q)
    maximum_step_s = integrator.method.maximum_step_s
    if step_s > maximum_step_s
        ratio *= maximum_step_s / step_s
        step_s = maximum_step_s
    end
    if step_s != integrator.step_s || q != integrator.q
        reinterpolate_history!(integrator.history, integrator.interpolated,
            integrator.history_count, ratio, q)
        integrator.q = q
        integrator.step_s = step_s
        integrator.steps_at_size = 0
    end
    return nothing
end

"""
    predict_state!(integrator, q)

차수 q의 외삽값 x_pred = xₙ + Σⱼ≥2 cⱼ (xⱼ − xₙ)을 예측 배열에 쓴다.
xₙ은 최근 이력 값이며, 상태는 성분별 SI 단위를 쓴다.
"""
function predict_state!(integrator, q)
    predictor = integrator.predictor
    history = integrator.history
    # 예측 계수의 합은 1이다. 최근 값과의 차이만 가중합하면 큰 상태값에서 생기는 반올림을 줄인다.
    fill!(predictor, 0.0)
    for column in 2:(q + 1)
        coefficient = integrator.predictor_coefficients[q][column]
        for i in eachindex(predictor)
            predictor[i] += coefficient * (history[i, column] - history[i, 1])
        end
    end
    for i in eachindex(predictor)
        predictor[i] += history[i, 1]
    end
    return nothing
end

function set_error_weights!(integrator, estimate)
    rtol = integrator.method.relative_tolerance
    for i in eachindex(estimate)
        state_scale = max(abs(integrator.history[i, 1]), abs(estimate[i]))
        # 성분 i의 절대 허용치 atolᵢ는 자동 크기 조절을 켜면 지금까지 본 최대 크기를 따른다.
        atol = component_absolute_tolerance(integrator.method, integrator.state_peak, i)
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
            remaining_s = stop_s - t
            if remaining_s > integrator.method.maximum_step_s
                # 상한을 넘기는 대신 간격을 줄여 반올림 크기의 잔여 걸음을 피한다.
                reaches_stop = false
                step_s = min(step_s, remaining_s / 2)
            else
                step_s = remaining_s
            end
            change_step!(integrator, step_s, step_s / integrator.step_s, q)
        end
        check_step_size!(integrator, step_s)
        next_time_s = reaches_stop ? stop_s : t + step_s

        coefficients = integrator.coefficients[q]
        kappa_gamma = integrator.kappa_gamma[q]
        leading = bdf_leading_coefficient(coefficients[1], kappa_gamma)
        predict_state!(integrator, q)
        known_history!(work, coefficients, integrator.history)
        if kappa_gamma != 0
            # κ_q γ_q (x_pred − x)에서 기준값을 빼도 차이는 같다.
            # −κ_q γ_q (x − base)는 앞 계수에 넣었으므로 예측값 쪽 차이만 더한다.
            for i in eachindex(work.known)
                work.known[i] += kappa_gamma * (integrator.predictor[i] - work.base[i])
            end
        end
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
                    jacobian_floor(integrator.method))
                integrator.jacobian_fresh = true
                integrator.factored_order = 0
            end
            continue
        end

        # 예측값과 수정값의 차이는 (q+1)차 도함수에 비례한다.
        # BDF의 q+1 나눗셈을 유지하고 NDF에는 오차 상수의 비를 곱한다.
        set_error_weights!(integrator, work.x)
        for i in eachindex(work.x)
            work.correction[i] = work.x[i] - integrator.predictor[i]
        end
        error_estimate = weighted_maximum(work.correction, work.weights) / (q + 1)
        error_estimate *= integrator.error_scales[q]
        if error_estimate > 1
            integrator.failed_steps += 1
            reject_bdf_step!(integrator, q, error_estimate, failures_this_step)
            failures_this_step += 1
            continue
        end

        integrator.time_s = next_time_s
        integrator.history_count = min(integrator.history_count + 1, size(integrator.history, 2))
        push_history!(integrator.history, integrator.history_count, work.x)
        if integrator.method.auto_scale_absolute_tolerance
            update_state_peak!(integrator.state_peak, work.x)
        end
        save_bdf_interpolation!(integrator, q, step_s, t, next_time_s)
        integrator.jacobian_fresh = false
        integrator.steps_at_size += 1
        integrator.steps += 1
        grow_bdf_step!(integrator, q, error_estimate)
        return nothing
    end
end

"""
    solve_ode(problem::ODEProblem, method::Union{BDF, NDF}) -> ODESolution

초기값에서 a₀ x_next + Σ aⱼ x_history[j] − κ_q γ_q (x_next − x_pred) = h f(x_next,t+h)를 푼다.
κ_q는 방법과 차수가 정하며 BDF에서는 0이다.
오차에 따라 간격 h [s]와 설정에 따라 차수 q를 바꾼다.
초기값과 받아들인 모든 단계를 반환한다.
마지막 시각은 문제의 종료 시각과 일치한다.
"""
function solve_ode(problem::ODEProblem, method::Union{BDF, NDF})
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
    return ODESolution(times, reshape(states, length(problem.x0), length(times)), bdf_statistics(integrator))
end

function bdf_statistics(integrator)
    work = integrator.work
    return ODEStatistics(integrator.steps, integrator.failed_steps, work.rhs_evaluations,
        work.jacobian_evaluations, work.lu_factorizations, work.linear_solves)
end

# 매크로 시각마다 호출하되 적분기와 과거 값은 호출 사이에 유지한다.
function advance_bdf_to!(integrator::BDFIntegrator, stop_s)
    while integrator.time_s < stop_s
        advance_bdf_step!(integrator, stop_s)
    end
    return integrator.work.x
end
