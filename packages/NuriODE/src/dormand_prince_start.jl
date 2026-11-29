# DOPRI5의 HINIT으로 첫 걸음의 간격을 고른다.

function dopri5_starting_step!(k1, trial_rhs, trial_state, problem, method, first_stop_s)
    t = first(problem.t_span)
    y = problem.x0
    maximum_step_s = min(first_stop_s - t, method.maximum_step_s)
    rtol = method.relative_tolerance
    atol = method.absolute_tolerance
    problem.rhs!(k1, y, t)

    # 초기 상태와 기울기의 가중 제곱합을 구한다. 성분 수로 나누지 않는다.
    dnf = 0.0
    dny = 0.0
    for i in eachindex(y)
        scale = atol + rtol * abs(y[i])
        dnf += (k1[i] / scale)^2
        dny += (y[i] / scale)^2
    end
    # 상태와 기울기의 크기 비로 Euler 시험 간격 [s]을 고른다.
    if dnf <= 1e-10 || dny <= 1e-10
        trial_step_s = 1e-6
    else
        trial_step_s = 0.01 * sqrt(dny / dnf)
    end
    trial_step_s = min(trial_step_s, maximum_step_s)

    # Euler 시험점에서 기울기를 한 번 더 구한다.
    for i in eachindex(y)
        trial_state[i] = y[i] + trial_step_s * k1[i]
    end
    problem.rhs!(trial_rhs, trial_state, t + trial_step_s)

    # 두 기울기의 차분으로 이차 도함수의 가중 크기를 추정한다.
    difference_sum = 0.0
    for i in eachindex(y)
        scale = atol + rtol * abs(y[i])
        difference_sum += ((trial_rhs[i] - k1[i]) / scale)^2
    end
    der2 = sqrt(difference_sum) / trial_step_s
    der12 = max(abs(der2), sqrt(dnf))

    # 4차 해의 한 걸음 오차가 h⁵에 비례하므로 1/5 지수로 첫 간격을 정한다.
    if der12 <= 1e-15
        estimated_step_s = max(1e-6, 1e-3 * abs(trial_step_s))
    else
        estimated_step_s = (0.01 / der12)^(1 / 5)
    end
    # Euler 시험 간격에 비해 너무 커지거나 첫 목표 시각을 넘지 않게 제한한다.
    return min(100 * abs(trial_step_s), estimated_step_s, maximum_step_s)
end
