# 초기 기울기와 그 변화량으로 첫 시간 간격을 고른다.

function weighted_maximum(values, weights)
    norm = 0.0
    for i in eachindex(values, weights)
        norm = max(norm, abs(values[i]) / weights[i])
    end
    return norm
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
    h0_s = (d0 < 1e-5 || d1 < 1e-5) ? 1e-6 : 0.01 * d0 / d1
    h0_s = min(h0_s, duration_s)

    # Euler 시험점에서 기울기를 한 번 더 평가해 기울기의 시간 변화율을 추정한다.
    for i in eachindex(x)
        work.trial[i] = x[i] + h0_s * f_initial[i]
    end
    evaluate_rhs!(work.rhs, work, problem, work.trial, t_start_s + h0_s)
    for i in eachindex(x)
        work.rhs[i] -= f_initial[i]
    end
    d2 = weighted_maximum(work.rhs, work.weights) / h0_s
    derivative_scale = max(d1, d2)
    h1_s = derivative_scale <= 1e-15 ? max(1e-6, 1e-3 * h0_s) : sqrt(0.01 / derivative_scale)
    # 사건 뒤처럼 t > 0에서 시작하면 시각의 반올림보다 짧은 걸음은 뜻이 없다.
    return min(max(min(100 * h0_s, h1_s), smallest_step(t_start_s)), duration_s)
end
