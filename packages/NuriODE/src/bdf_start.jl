# 초기 기울기와 그 변화량으로 첫 시간 간격을 고른다.

function weighted_maximum(values, weights)
    norm = 0.0
    for i in eachindex(values, weights)
        norm = max(norm, abs(values[i]) / weights[i])
    end
    return norm
end

const TRIAL_REDUCTIONS = 20

"""
    evaluate_trial_slope!(evaluate!, trial_state, trial_rhs, state, slope, t, step_s) -> h0

첫 걸음의 크기를 고르는 Euler 시험점 x + h₀ f에서 우변을 구하고, 실제로 쓴 간격 h₀ [s]를 돌려준다.

상태가 모두 0이면 h₀ = 1e-6 s에서 시작한다. 시간 상수가 이보다 훨씬 짧으면 (예: pF 접합 용량에 mA 전류) 시험점이
물리 범위를 크게 벗어나 우변의 대수 풀이가 실패하거나 값이 유한하지 않다. 그러면 h₀를 1/10로 줄여 다시 구한다.
`TRIAL_REDUCTIONS`번 줄여도 실패하면 그 오류를 그대로 던진다.
"""
function evaluate_trial_slope!(evaluate!, trial_state, trial_rhs, state, slope, t, step_s)
    for reduction in 0:TRIAL_REDUCTIONS
        for i in eachindex(state)
            trial_state[i] = state[i] + step_s * slope[i]
        end
        last_trial = reduction == TRIAL_REDUCTIONS || step_s / 10 < smallest_step(t)
        try
            evaluate!(trial_rhs, trial_state, t + step_s)
            if last_trial || all(isfinite, trial_rhs)
                return step_s
            end
        catch exception
            if last_trial || !isa(exception, NuriCore.ConvergenceError)
                rethrow()
            end
        end
        step_s /= 10
    end
    return step_s
end

function starting_step!(work, problem, method, first_stop_s)
    t_start_s = first(problem.t_span)
    duration_s = min(first_stop_s - t_start_s, method.maximum_step_s)
    x = problem.x0
    f_initial = work.base_rhs
    evaluate_rhs!(f_initial, work, problem, x, t_start_s)

    # Hairer–Wanner 시작 간격의 초기 상태와 기울기 크기를 가중 최대 노름으로 잰다.
    for i in eachindex(x)
        work.weights[i] = max(method.absolute_tolerance, method.relative_tolerance * abs(x[i]))
    end
    d0 = weighted_maximum(x, work.weights)
    d1 = weighted_maximum(f_initial, work.weights)
    trial_step_s = (d0 < 1e-5 || d1 < 1e-5) ? 1e-6 : 0.01 * d0 / d1
    trial_step_s = min(trial_step_s, duration_s)

    # Euler 시험점에서 기울기를 한 번 더 평가해 기울기의 시간 변화율을 추정한다.
    evaluate!(output, state, t) = evaluate_rhs!(output, work, problem, state, t)
    h0_s = evaluate_trial_slope!(evaluate!, work.trial, work.rhs, x, f_initial, t_start_s, trial_step_s)
    for i in eachindex(x)
        work.rhs[i] -= f_initial[i]
    end
    d2 = weighted_maximum(work.rhs, work.weights) / h0_s
    derivative_scale = max(d1, d2)
    h1_s = derivative_scale <= 1e-15 ? max(1e-6, 1e-3 * h0_s) : sqrt(0.01 / derivative_scale)
    # 사건 뒤처럼 t > 0에서 시작하면 시각의 반올림보다 짧은 걸음은 뜻이 없다.
    return min(max(min(100 * h0_s, h1_s), smallest_step(t_start_s)), duration_s)
end
