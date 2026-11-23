# 관측 수렴 차수를 검증할 수 있도록 일정한 차수와 간격으로 전진한다.

"""
    bdf_fixed_step(problem, order, step_s, starting_history) -> Vector{Float64}

등간격 식 a₀ x_next + Σ aⱼ x_history[j] = h f(x_next,t+h)만 사용한다.
`starting_history`에는 t₀ + (order−1)h부터 t₀까지의 정확한 상태 벡터를 담는다.
간격 h = `step_s` [s]의 격자에서 마지막 상태를 반환한다.
"""
function bdf_fixed_step(problem, order, step_s, starting_history)
    method = BDF(; order)
    if !isfinite(step_s) || step_s <= 0
        throw(ArgumentError("step_s must be positive and finite"))
    end
    if length(starting_history) != order
        throw(ArgumentError("starting_history must have order states"))
    end
    t_start_s, t_end_s = problem.t_span
    intervals = (t_end_s - t_start_s) / step_s
    n_steps = round(Int, intervals)
    if abs(intervals - n_steps) > 16 * eps(max(intervals, 1.0)) || n_steps < order - 1
        throw(ArgumentError("t_end must be on the fixed grid after or at the starting history"))
    end
    N = length(problem.x0)
    history = Matrix{Float64}(undef, N, order)
    for column in 1:order
        state = starting_history[column]
        if length(state) != N
            throw(ArgumentError("starting_history state length must match x0"))
        end
        copyto!(view(history, :, column), state)
    end
    work = BDFWork(N)
    copyto!(work.x, view(history, :, 1))
    coefficients = bdf_coefficients(order)
    leading = coefficients[1]
    for n in order:n_steps
        previous_time_s = t_start_s + (n - 1) * step_s
        t = n == n_steps ? t_end_s : t_start_s + n * step_s
        evaluate_jacobian!(work, problem, work.x, previous_time_s, method.absolute_tolerance)
        if !factor_newton_matrix!(work, leading, step_s)
            throw(NuriCore.ConvergenceError("singular fixed-step BDF Newton matrix at t = $t"))
        end
        known_history!(work.known, coefficients, history)
        solve_fixed_newton!(work, problem, t, step_s, leading)
        push_history!(history, order, work.x)
    end
    return work.x
end

function solve_fixed_newton!(work, problem, t, step_s, leading)
    for iteration in 1:50
        newton_correction!(work, problem, t, step_s, leading)
        correction_norm = maximum(abs, work.correction; init=0.0)
        state_norm = maximum(abs, work.x; init=0.0)
        if correction_norm <= 1e-14 * (1 + state_norm)
            return nothing
        end
    end
    throw(NuriCore.ConvergenceError("fixed-step BDF Newton iteration failed at t = $t"))
end
