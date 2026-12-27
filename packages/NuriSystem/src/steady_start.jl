# 시작 입력을 고정하고 상태 미분이 0인 상태를 찾아 그 상태에서 적분을 시작한다.

const STEADY_START_ITERATIONS = 200
# 상태가 움직이는 데 걸리는 시간이 끝 시각의 이 배수보다 길면 정상 상태로 본다.
const STEADY_START_TOLERANCE = 1e-10
# 한 상태를 바꾸었을 때의 미분 변화가 같은 행의 가장 큰 변화의 이 비율보다 작으면 다시 풀 때마다 달라지는 반올림으로 본다.
const RATE_CHANGE_ROUNDING = 1e-12

"""
    find_steady_start!(rhs, x, t_end; ranges=())

시작 시각 t = 0의 입력을 고정하고 F(X, 0) = 0인 상태 X로 `x`를 바꾼다.

가짜 시간 간격 h를 키우며 후진 오일러 한 걸음씩 나아간다.

    (I/h − ∂F/∂X) ΔX = F(X, 0),   X ← X + ΔX

h가 작으면 원래 식을 따라가고, h가 커지면 Newton 방법이 된다. h는 |F|가 줄어든 비율만큼 키운다.
∂F/∂X는 앞 차분으로 구하고, 상태의 구속 C X + c₀ = 0을 벗어나는 성분을 뺀다. 차분 오차가 h배로 커지기 때문이다.
사건이 있는 블록 (`ranges`)의 모드는 걸음마다 지금 상태에 맞춘다.
한 걸음의 변화가 상태의 크기에 비해 1e-10보다 작고 h가 `t_end`보다 크면 끝난다.
다른 상태에 영향을 주지 않는 상태 (∂F/∂X의 열이 0. 예: 일정한 속도로 도는 축의 각도)는 정상 상태를 찾지 않고 초기값에 둔다.
정상 상태가 없는 시스템 (예: 일정한 힘만 받는 질량. 속도가 끝없이 커지며 위치를 움직인다)에는 `ConvergenceError`를 던진다.
"""
function find_steady_start!(rhs, x, t_end; ranges=())
    if isempty(x)
        return nothing
    end
    rate = similar(x)
    trial_rate = similar(x)
    is_free = falses(length(x))
    constraints = SystemStateConstraints(rhs)
    steady_start_rate!(rate, rhs, x, ranges)
    pseudo_step_s = 1e-6 * t_end
    for iteration in 1:STEADY_START_ITERATIONS
        jacobian = rate_jacobian(rhs, x, rate)
        constraint_rows = constraints()
        remove_constraint_part!(jacobian, constraint_rows)
        map!(column -> all(iszero, column), is_free, eachcol(jacobian))
        searched_rate = ifelse.(is_free, 0.0, rate)
        accepted = false
        while !accepted
            step = pseudo_time_step(jacobian, searched_rate, pseudo_step_s)
            step[is_free] .= 0
            remove_constraint_part!(step, constraint_rows)
            trial = x .+ step
            accepted = all(isfinite, trial) && try_steady_rate!(trial_rate, rhs, trial, ranges)
            if accepted
                searched_trial_rate = ifelse.(is_free, 0.0, trial_rate)
                small = all(abs.(step) .<= STEADY_START_TOLERANCE .* (abs.(trial) .+ maximum(abs, trial) .* 1e-6 .+ 1e-12))
                # 미분이 정확히 0이면 이미 정상 상태다. 0/0을 피하고 간격만 키워 끝낸다.
                growth = all(iszero, searched_trial_rate) ? 5.0 :
                    clamp(sqrt(sum(abs2, searched_rate) / max(sum(abs2, searched_trial_rate), floatmin(Float64))), 0.5, 5.0)
                copyto!(x, trial)
                copyto!(rate, trial_rate)
                if small && pseudo_step_s >= t_end
                    return nothing
                end
                pseudo_step_s = min(2 * growth * pseudo_step_s, 1e9 * t_end)
            else
                pseudo_step_s /= 10
                if pseudo_step_s < 1e-20 * t_end
                    throw(NuriCore.ConvergenceError("steady start failed at iteration $iteration"))
                end
            end
        end
    end
    throw(NuriCore.ConvergenceError("steady start did not converge: the system may have no steady state at t = 0"))
end

# A ← A − Cᵀ (C Cᵀ)⁻¹ C A. 그러면 C A = 0이다.
remove_constraint_part!(values, ::Nothing) = nothing

function remove_constraint_part!(values, constraint_rows)
    factors = NuriCore.lu_factorize(constraint_rows * constraint_rows')
    for column in eachcol(values)
        column .-= constraint_rows' * NuriCore.lu_solve(factors, constraint_rows * column)
    end
    return nothing
end

# (I/h − ∂F/∂X) ΔX = F
function pseudo_time_step(jacobian, rate, pseudo_step_s)
    coefficients = .-jacobian
    for i in axes(coefficients, 1)
        coefficients[i, i] += 1 / pseudo_step_s
    end
    return NuriCore.lu_solve(NuriCore.lu_factorize(coefficients), rate)
end

function steady_start_rate!(rate, rhs, x, ranges)
    if !isempty(ranges)
        refresh_event_modes!(rhs, ranges, x, 0.0)
    end
    rhs(rate, x, 0.0)
    return nothing
end

# 너무 큰 걸음은 부품의 식이 정의되지 않은 곳으로 갈 수 있다. 그러면 false를 돌려준다.
function try_steady_rate!(rate, rhs, x, ranges)
    try
        steady_start_rate!(rate, rhs, x, ranges)
    catch error
        if error isa Union{NuriCore.ConvergenceError, DomainError}
            return false
        end
        rethrow()
    end
    return all(isfinite, rate)
end

function rate_jacobian(rhs, x, rate)
    jacobian = zeros(length(x), length(x))
    perturbed = copy(x)
    column_rate = similar(rate)
    steps = similar(x)
    for column in eachindex(x)
        step = sqrt(eps()) * max(abs(x[column]), 1e-3 * maximum(abs, x), 1e-6)
        perturbed[column] = x[column] + step
        rhs(column_rate, perturbed, 0.0)
        steps[column] = step
        jacobian[:, column] = column_rate .- rate
        perturbed[column] = x[column]
    end
    for (row, changes) in enumerate(eachrow(jacobian))
        rounding = max(RATE_CHANGE_ROUNDING * maximum(abs, changes), 4 * eps() * abs(rate[row]))
        changes[abs.(changes) .<= rounding] .= 0
    end
    # 계산된 미분이 0이 아닌데 열 전체가 소거되면 대수 풀이의 분해능보다 차분이 작은지 확인한다.
    for column in eachindex(x)
        if iszero(rate[column]) || !all(iszero, view(jacobian, :, column)) || steps[column] >= sqrt(eps())
            continue
        end
        perturbed[column] = x[column] + sqrt(eps())
        if !try_steady_rate!(column_rate, rhs, perturbed, ())
            perturbed[column] = x[column]
            continue
        end
        steps[column] = perturbed[column] - x[column]
        for row in eachindex(rate)
            change = column_rate[row] - rate[row]
            if abs(change) > 4 * eps() * abs(rate[row])
                jacobian[row, column] = change
            end
        end
        perturbed[column] = x[column]
    end
    jacobian ./= steps'
    return jacobian
end
