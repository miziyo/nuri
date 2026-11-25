# 시제품: 015 명세에 쓸 이벤트 구동 알고리즘 그대로 (DOPRI5, BDF, NDF).
#
# 1. 한 걸음 [left, right]를 받아들인 뒤 모든 감시 함수 g를 right에서 계산한다.
# 2. 왼쪽 값: 보통은 앞 걸음의 오른쪽 값이다. 재시작(또는 시작) 뒤 첫 걸음에서는
#    left + δ의 보간값을 쓴다. δ = max(100 eps(right), 1e-9 (right − left)).
#    값이 정확히 0이면 δ를 10배씩 키운다 (right − left를 넘지 않는다).
#    → 방금 일어난 사건의 감시 함수가 0 근처(반대쪽 포함)에 있어도 출발 방향을 바르게 읽는다.
# 3. 방향에 맞는 부호 변화가 있으면 걸음 안의 보간식에서 Illinois 법으로 근을 찾는다
#    (구간 폭 ≤ 4 eps(t)). 사건 시각은 구간의 오른쪽 끝이다.
# 4. 가장 이른 종료 사건 t*와 4 eps(t*) 안의 종료 사건을 함께 처리한다 (번호 순).
#    t* + 4 eps(t*)까지의 비종료 사건은 시각 순서로 관찰만 한다 (종료 사건 처리 전).
# 5. 종료 사건이면 보간 상태 x(t*)에 affect!를 적용하고 적분기를 새로 만든다 (시작 간격도 다시 계산).
#
# 보간: DOPRI5는 014 밀집 출력. BDF·NDF는 걸음 직후, 간격·차수를 바꾸기 전의 기록 q+1개를 지나는
# q차 라그랑주 다항식 (마디 t_n − j h, j = 0 … q).

using NuriODE
using Printf

const NO = NuriODE

# ---------------------------------------------------------------- BDF 보간용 기록 저장 (시제품 전용 훅)

mutable struct SavedBDFStep
    history::Matrix{Float64}
    q::Int
    step_s::Float64
    time_s::Float64
end

const SAVED_BDF = Ref{Union{Nothing, SavedBDFStep}}(nothing)

Core.eval(NuriODE, quote
    function grow_bdf_step!(integrator, q, error_estimate)
        # 시제품 훅: 간격·차수를 바꾸기 전의 기록을 저장한다.
        Main.save_bdf_step!(integrator, q)
        if integrator.steps_at_size < q + 2
            return nothing
        end
        ratio = error_estimate > 0 ? min(10.0, 1 / (1.2 * error_estimate^(1 / (q + 1)))) : 10.0
        new_order = q
        if integrator.method.variable_order
            history = integrator.history
            weights = integrator.work.weights
            newest = integrator.work.x
            if q > 1
                error_lower = backward_difference_error(history, 2, newest,
                    integrator.predictor_coefficients[q - 1], weights, integrator.error_scales[q - 1])
                ratio_lower = error_lower > 0 ? min(10.0, 1 / (1.3 * error_lower^(1 / q))) : 10.0
                if ratio_lower > ratio
                    ratio = ratio_lower
                    new_order = q - 1
                end
            end
            if q < integrator.method.order && integrator.history_count >= q + 3
                error_higher = backward_difference_error(history, 2, newest,
                    integrator.predictor_coefficients[q + 1], weights, integrator.error_scales[q + 1])
                ratio_higher = error_higher > 0 ? min(10.0, 1 / (1.4 * error_higher^(1 / (q + 2)))) : 10.0
                if ratio_higher > ratio
                    ratio = ratio_higher
                    new_order = q + 1
                end
            end
        end
        if ratio > 1
            change_step!(integrator, integrator.step_s * ratio, ratio, new_order)
        end
        return nothing
    end
end)

function save_bdf_step!(integrator, q)
    count = min(q + 1, integrator.history_count)
    saved = SAVED_BDF[]
    if saved === nothing || size(saved.history) != size(integrator.history)
        saved = SavedBDFStep(similar(integrator.history), q, 0.0, 0.0)
        SAVED_BDF[] = saved
    end
    for column in 1:count
        for i in axes(integrator.history, 1)
            saved.history[i, column] = integrator.history[i, column]
        end
    end
    saved.q = count - 1
    saved.step_s = integrator.step_s
    saved.time_s = integrator.time_s
    return nothing
end

# ---------------------------------------------------------------- 풀이기 어댑터

make_integrator(method::NO.DormandPrince, problem, first_stop) = NO.DormandPrinceIntegrator(problem, method, first_stop)
make_integrator(method::Union{NO.BDF, NO.NDF}, problem, first_stop) = NO.BDFIntegrator(problem, method, first_stop)

step!(integrator::NO.DormandPrinceIntegrator, stop_s) = NO.advance_dopri5_step!(integrator, stop_s)
step!(integrator::NO.BDFIntegrator, stop_s) = NO.advance_bdf_step!(integrator, stop_s)

current_state(integrator::NO.DormandPrinceIntegrator) = integrator.state
current_state(integrator::NO.BDFIntegrator) = view(integrator.history, :, 1)

interpolate!(y, integrator::NO.DormandPrinceIntegrator, t) = NO.dense_output!(y, integrator, t)

function interpolate!(y, integrator::NO.BDFIntegrator, t)
    saved = SAVED_BDF[]
    count = saved.q + 1
    s = (t - saved.time_s) / saved.step_s
    fill!(y, 0.0)
    for source in 1:count
        weight = 1.0
        for other in 1:count
            if other != source
                weight *= (s + (other - 1)) / (other - source)
            end
        end
        for i in eachindex(y)
            y[i] += weight * saved.history[i, source]
        end
    end
    return y
end

# ---------------------------------------------------------------- 사건 찾기

crosses(left, right, direction) =
    (direction <= 0 && left > 0 && right <= 0) || (direction >= 0 && left < 0 && right >= 0)

function locate(guard_value, integrator, buffer, left, right)
    g(t) = guard_value(interpolate!(buffer, integrator, t), t)
    gl = g(left)
    gr = g(right)
    side = 0
    for iteration in 1:200
        if right - left <= 4 * eps(right)
            break
        end
        t = right - gr * (right - left) / (gr - gl)
        if !(left < t < right)
            t = (left + right) / 2
        end
        gt = g(t)
        if (gt > 0) == (gl > 0)
            left, gl = t, gt
            if side == 1
                gr /= 2
            end
            side = 1
        else
            right, gr = t, gt
            if side == -1
                gl /= 2
            end
            side = -1
        end
    end
    return right
end

# ---------------------------------------------------------------- 혼성 적분

# guards!(g, x, t)는 모든 감시 함수 값을 g에 쓴다.
# affect!(x, t, indices)는 종료 사건에서 상태를 바꾼다 (모드는 닫힌 변수로 바꾼다).
# observe!(x, t, index)는 비종료 사건을 기록한다. stops는 기록 시각 (마지막이 끝 시각).
# record!(x, t)는 기록 시각마다 부른다.
function run_events(rhs!, x0, t0, stops, method; guards!, directions, terminal, affect!,
        observe! = (x, t, i) -> nothing, record! = (x, t) -> nothing, max_events = 100_000)
    calls = Ref(0)
    counted_rhs!(dy, y, t) = (calls[] += 1; rhs!(dy, y, t); nothing)
    n_guards = length(directions)
    g_left = zeros(n_guards)
    g_right = zeros(n_guards)
    g_probe = zeros(n_guards)
    left_times = zeros(n_guards)
    event_times = fill(Inf, n_guards)
    state = copy(x0)
    buffer = similar(x0)
    time_s = t0
    stop_index = 1
    terminal_count = 0
    restarts = 0
    steps = 0
    failed = 0
    record!(state, time_s)
    while stop_index <= length(stops)
        problem = NO.ODEProblem(counted_rhs!, copy(state), (time_s, last(stops)))
        integrator = make_integrator(method, problem, stops[stop_index])
        first_step = true
        restart = false
        while true
            stop_s = stops[stop_index]
            left = integrator.time_s
            step!(integrator, stop_s)
            right = integrator.time_s
            guards!(g_right, current_state(integrator), right)
            if first_step
                delta = max(100 * eps(right), 1e-9 * (right - left))
                guards!(g_probe, interpolate!(buffer, integrator, left + delta), left + delta)
                for i in 1:n_guards
                    probe_delta = delta
                    value = g_probe[i]
                    while value == 0 && probe_delta * 10 < right - left
                        probe_delta *= 10
                        guards!(g_probe, interpolate!(buffer, integrator, left + probe_delta), left + probe_delta)
                        value = g_probe[i]
                    end
                    g_left[i] = value
                    left_times[i] = left + probe_delta
                end
            else
                for i in 1:n_guards
                    left_times[i] = left
                end
            end
            first_terminal = Inf
            for i in 1:n_guards
                event_times[i] = Inf
                if crosses(g_left[i], g_right[i], directions[i])
                    guard_i(x, t) = (guards!(g_probe, x, t); g_probe[i])
                    event_times[i] = locate(guard_i, integrator, buffer, left_times[i], right)
                    if terminal[i] && event_times[i] < first_terminal
                        first_terminal = event_times[i]
                    end
                end
            end
            # 종료 사건 앞의 비종료 사건을 시각 순서로 관찰한다.
            observe_limit = first_terminal == Inf ? Inf : first_terminal + 4 * eps(first_terminal)
            observed = [i for i in 1:n_guards if !terminal[i] && event_times[i] < Inf && event_times[i] <= observe_limit]
            sort!(observed; by=i -> event_times[i])
            for i in observed
                observe!(interpolate!(buffer, integrator, event_times[i]), event_times[i], i)
            end
            if first_terminal < Inf
                indices = [i for i in 1:n_guards if terminal[i] && event_times[i] <= first_terminal + 4 * eps(first_terminal)]
                state = copy(interpolate!(buffer, integrator, first_terminal))
                time_s = first_terminal
                affect!(state, time_s, indices)
                terminal_count += 1
                if terminal_count > max_events
                    error("too many events")
                end
                restart = true
                break
            end
            copyto!(g_left, g_right)
            first_step = false
            if right == stop_s
                record!(current_state(integrator), right)
                stop_index += 1
                if stop_index > length(stops)
                    break
                end
            end
        end
        steps += integrator.steps
        failed += integrator.failed_steps
        if restart
            restarts += 1
            continue
        end
        break
    end
    return (; calls=calls[], steps, failed, restarts)
end
