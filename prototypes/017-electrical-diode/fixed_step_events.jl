# 시제품 017: 고정 간격 풀이기(Euler, Heun, RK4)의 상태 이벤트 처리.
#
# 방식 "rollback" (2026-11-25 사용자 결정):
#   격자 t_n → t_{n+1}을 한 걸음 계산한다. 걸음 끝에서 감시 함수가 정해진 방향으로 0을 지났으면
#   그 걸음을 버리고, 같은 방법의 짧은 걸음 τ로 사건 시각을 찾는다:
#       φ(τ) = g_k(Φ(x_n, τ), t_n + τ) = 0,   Φ = 같은 방법의 한 걸음
#   φ의 근을 Illinois 법으로 찾는다 (015의 locate_event!와 같은 규칙). 사건 상태 x_e = Φ(x_n, τ*)에
#   affect!를 적용하고, 남은 길이 t_{n+1} − (t_n + τ*)를 한 걸음으로 계산해 원래 격자로 돌아간다.
#   한 걸음 안의 사건이 여러 개면 이 과정을 되풀이한다.
#   Φ의 국소 오차가 O(h^{p+1})이므로 사건 시각과 상태도 같은 차수로 맞는다. 그래서 전역 차수 p가 남는다.
#
# 비교 방식 "late": 걸음 끝에서 교차를 발견하면 그 걸음 끝 상태에 바로 affect!를 적용한다.
#   사건이 최대 한 걸음 늦으므로 전역 오차가 1차로 떨어진다.
#
# 사용 (저장소 최상위): julia --project=. prototypes/017-electrical-diode/fixed_step_events.jl

using NuriODE: EventProblem
using Printf

# ------------------------------------------------------------ 고정 간격 한 걸음 (제자리 우변 rhs!(dx, x, t))
function make_stepper(method::Symbol, rhs!, n)
    k1 = zeros(n)
    k2 = zeros(n)
    k3 = zeros(n)
    k4 = zeros(n)
    stage = zeros(n)
    function step!(x_next, x, t, h)
        if method == :euler
            rhs!(k1, x, t)
            @. x_next = x + h * k1
        elseif method == :heun
            rhs!(k1, x, t)
            @. stage = x + h * k1
            rhs!(k2, stage, t + h)
            @. x_next = x + (h / 2) * (k1 + k2)
        elseif method == :rk4
            rhs!(k1, x, t)
            @. stage = x + (h / 2) * k1
            rhs!(k2, stage, t + h / 2)
            @. stage = x + (h / 2) * k2
            rhs!(k3, stage, t + h / 2)
            @. stage = x + h * k3
            rhs!(k4, stage, t + h)
            @. x_next = x + (h / 6) * (k1 + 2 * k2 + 2 * k3 + k4)
        else
            throw(ArgumentError("unknown method $method"))
        end
        return x_next
    end
    return step!
end

crosses(left, right, direction) = (direction <= 0 && left > 0 && right <= 0) || (direction >= 0 && left < 0 && right >= 0)

# ------------------------------------------------------------ 고정 간격 사건 풀이
function solve_fixed(problem::EventProblem, method::Symbol, h; strategy=:rollback, t_end=last(problem.problem.t_span),
        record_times=Float64[])
    ode = problem.problem
    events = problem.events
    n = length(ode.x0)
    step! = make_stepper(method, ode.rhs!, n)
    m = length(events.directions)
    g_left = zeros(m)
    g_right = zeros(m)
    g_probe = zeros(m)
    x = copy(ode.x0)
    x_trial = similar(x)
    x_probe = similar(x)
    t = first(ode.t_span)
    event_log = Tuple{Float64, Int}[]
    records = Vector{Vector{Float64}}()
    record_index = 1
    n_steps = round(Int, (t_end - t) / h)
    rhs_steps = 0
    for step in 1:n_steps
        t_grid = first(ode.t_span) + step * h
        while true
            remaining = t_grid - t
            step!(x_trial, x, t, remaining)
            rhs_steps += 1
            events.guards!(g_left, x, t)
            events.guards!(g_right, x_trial, t_grid)
            crossing = [k for k in 1:m if crosses(g_left[k], g_right[k], events.directions[k])]
            if isempty(crossing)
                copyto!(x, x_trial)
                break
            end
            if strategy == :late
                copyto!(x, x_trial)
                t = t_grid
                push!(event_log, (t, crossing[1]))
                events.affect!(x, t, crossing)
                break
            end
            # 교차한 감시 함수마다 가장 이른 근 τ*를 찾는다.
            tau_event = remaining
            first_indices = Int[]
            for k in crossing
                tau = locate_tau(step!, events.guards!, g_probe, x_probe, x, t, remaining, k, g_left[k], g_right[k])
                rhs_steps += 0
                if tau < tau_event - 4 * eps(t_grid)
                    tau_event = tau
                    first_indices = [k]
                elseif abs(tau - tau_event) <= 4 * eps(t_grid)
                    push!(first_indices, k)
                end
            end
            step!(x, copy(x), t, tau_event)
            t = t + tau_event
            push!(event_log, (t, first(first_indices)))
            events.affect!(x, t, sort(first_indices))
            if t_grid - t <= 4 * eps(t_grid)
                t = t_grid
                break
            end
        end
        t = t_grid
        while record_index <= length(record_times) && record_times[record_index] <= t + 0.5 * h && abs(record_times[record_index] - t) <= 0.5 * h
            push!(records, copy(x))
            record_index += 1
        end
    end
    return x, event_log, records
end

# φ(τ) = g_k(Φ(x, τ), t + τ)의 근을 Illinois 법으로 찾는다. 왼쪽 값 g_left (τ = 0), 오른쪽 값 g_right (τ = remaining).
function locate_tau(step!, guards!, g_probe, x_probe, x, t, remaining, k, g_left, g_right)
    left = 0.0
    right = remaining
    left_value = g_left
    right_value = g_right
    updated_side = 0
    for iteration in 1:200
        if right - left <= 4 * eps(t + remaining)
            break
        end
        tau = right - right_value * (right - left) / (right_value - left_value)
        if !isfinite(tau) || tau <= left || tau >= right
            tau = (left + right) / 2
        end
        step!(x_probe, x, t, tau)
        guards!(g_probe, x_probe, t + tau)
        value = g_probe[k]
        if (value > 0) == (left_value > 0)
            left = tau
            left_value = value
            if updated_side == 1
                right_value /= 2
            end
            updated_side = 1
        else
            right = tau
            right_value = value
            if updated_side == -1
                left_value /= 2
            end
            updated_side = -1
        end
    end
    return right
end

# ------------------------------------------------------------ 관측 차수
function observed_orders(errors, steps)
    return [log(errors[k] / errors[k + 1]) / log(steps[k] / steps[k + 1]) for k in 1:length(errors) - 1]
end

function report(name, steps, errors)
    orders = observed_orders(errors, steps)
    @printf("  %-22s", name)
    for (h, e) in zip(steps, errors)
        @printf("  h=%.3g: %.3e", h, e)
    end
    print("  | 차수")
    for p in orders
        @printf(" %.2f", p)
    end
    println()
    return orders
end
