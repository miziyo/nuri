# BDF 잔차와 단순 Newton 반복에 필요한 배열을 재사용한다.

mutable struct BDFWork{Jacobian, LinearSystem}
    rhs::Vector{Float64}
    base_rhs::Vector{Float64}
    trial::Vector{Float64}
    weights::Vector{Float64}
    known::Vector{Float64}
    base::Vector{Float64}
    residual::Vector{Float64}
    correction::Vector{Float64}
    x::Vector{Float64}
    jacobian::Jacobian
    linear_system::LinearSystem
    constraint_projection::Union{Nothing, StateConstraintProjection}
    rhs_evaluations::Int
    jacobian_evaluations::Int
    lu_factorizations::Int
    linear_solves::Int
end

function BDFWork(N)
    return BDFWork(N, zeros(N, N), dense_newton_system(N))
end

function BDFWork(N, jacobian, linear_system)
    return BDFWork(zeros(N), zeros(N), zeros(N), zeros(N), zeros(N), zeros(N), zeros(N),
        zeros(N), zeros(N), jacobian, linear_system, nothing, 0, 0, 0, 0)
end

function evaluate_rhs!(output, work, problem, x, t)
    work.rhs_evaluations += 1
    evaluate_callback!(problem.rhs!, output, x, t, "rhs!")
    if length(output) != length(x)
        throw(ArgumentError("rhs! output length must match x0"))
    end
    return output
end

function evaluate_callback!(callback, output, x, t, name)
    if !applicable(callback, output, x, t)
        throw(ArgumentError("$name must accept an output array, state and time"))
    end
    try
        callback(output, x, t)
    catch exception
        if exception isa DimensionMismatch || (exception isa BoundsError && exception.a === output)
            throw(ArgumentError("$name dimensions must match x0"))
        end
        rethrow()
    end
    return nothing
end

# 차분 Jacobian 간격의 하한 [상태 단위]: 상태의 유의 문턱 atol/rtol이다 (MATLAB `odearguments`의 threshold).
# 간격은 sqrt(eps) max(|x_j|, 하한)이다. 하한이 atol이면 0 근처 상태의 간격이 f의 반올림보다 작아진다.
# 그러면 차분이 반올림 잡음이 되고, 상태 제약 방향 (Wᵀ f = 0)도 Jacobian에서 깨진다 (050 문제 기록).
jacobian_floor(method) = method.absolute_tolerance / method.relative_tolerance

function evaluate_jacobian!(work, problem, x, t, floor)
    work.jacobian_evaluations += 1
    evaluate_jacobian!(work.jacobian, work, problem, x, t, floor)
    return project_state_constraints!(work.jacobian, work, problem)
end

"""
    start_linearization!(rhs!)

야코비안을 차분하기 직전에, 기준점의 우변을 구한 뒤 부른다. 우변이 안에서 대수식을 푸는 경우에는
`finish_linearization!`까지 그 식을 기준점에서 선형으로 바꾼 식으로 풀 수 있다. 기본 메서드는 아무 일도 하지 않는다.
"""
start_linearization!(rhs!) = nothing

"차분이 끝나면 부른다. 우변은 다시 원래의 대수식을 푼다."
finish_linearization!(rhs!) = nothing

function difference_linearized!(difference!, rhs!)
    start_linearization!(rhs!)
    try
        difference!()
    finally
        finish_linearization!(rhs!)
    end
    return nothing
end

function evaluate_jacobian!(jacobian::Matrix, work, problem, x, t, floor)
    if isnothing(problem.jacobian!)
        evaluate_rhs!(work.base_rhs, work, problem, x, t)
        evaluate(trial) = evaluate_rhs!(work.rhs, work, problem, trial, t)
        difference_linearized!(problem.rhs!) do
            NuriCore.finite_difference_jacobian(evaluate, jacobian, work.trial, x, work.base_rhs; floor)
        end
    else
        evaluate_callback!(problem.jacobian!, jacobian, x, t, "jacobian!")
    end
    return nothing
end

function evaluate_jacobian!(jacobian::ColoredJacobian, work, problem, x, t, floor)
    matrix = jacobian.matrix
    if isnothing(problem.jacobian!)
        evaluate_rhs!(work.base_rhs, work, problem, x, t)
        evaluate(trial) = evaluate_rhs!(work.rhs, work, problem, trial, t)
        difference_linearized!(problem.rhs!) do
            NuriCore.colored_difference!(matrix, evaluate, x, work.base_rhs, jacobian.differences; floor)
        end
    else
        fill!(nonzeros(matrix), 0.0)
        evaluate_callback!(problem.jacobian!, matrix, x, t, "jacobian!")
        if matrix.colptr != jacobian.column_pointers || rowvals(matrix) != jacobian.rows
            throw(ArgumentError("jacobian! must keep the jacobian_pattern structure"))
        end
    end
    return nothing
end

function factor_newton_matrix!(work, leading, step_s)
    assemble_newton_matrix!(work.linear_system, work.jacobian, leading, step_s)
    work.lu_factorizations += 1
    try
        factor_newton!(work.linear_system)
    catch exception
        # 이 분해에서 생기는 ArgumentError는 0인 피벗을 뜻한다.
        if exception isa ArgumentError
            return false
        end
        rethrow()
    end
    return true
end

"""
    known_history!(work::BDFWork, coefficients, history)

최근 상태 base = history[:, 1]과 알려진 항
known = Σⱼ≥2 aⱼ₊₁ (history[:, j] − base)를 작업 공간에 쓴다.
base와 known은 상태의 성분별 SI 단위를 쓴다.
"""
function known_history!(work::BDFWork, coefficients, history)
    base = work.base
    known = work.known
    for i in eachindex(base)
        base[i] = history[i, 1]
    end
    # 전체 BDF 계수의 합이 0이라 기준값을 빼도 잔차는 같다. 첫 이력 값의 차이는 0이다.
    fill!(known, 0.0)
    for column in 2:(length(coefficients) - 1)
        for i in eachindex(known)
            known[i] += coefficients[column + 1] * (history[i, column] - base[i])
        end
    end
    return nothing
end

"""
    newton_correction!(work, problem, t, step_s, leading)

시각 t [s]와 간격 h = step_s [s]에서 잔차 R = a (x − base) + known − h f(x,t)를 만든다.
앞 계수 a = leading을 쓰는 선형 보정식 M δ = −R을 풀어 x에 δ를 더한다.
"""
function newton_correction!(work, problem, t, step_s, leading)
    evaluate_rhs!(work.rhs, work, problem, work.x, t)
    # 현재 상태는 최근 상태에 가까워 x − base의 반올림이 작다.
    for i in eachindex(work.x)
        work.residual[i] = -(leading * (work.x[i] - work.base[i]) + work.known[i] - step_s * work.rhs[i])
    end
    # M δ = −R의 해로 현재 상태를 수정한다. M의 LU는 반복 중 고정한다.
    solve_newton!(work.correction, work.linear_system, work.residual)
    work.linear_solves += 1
    for i in eachindex(work.x)
        work.x[i] += work.correction[i]
    end
    return nothing
end

function simplified_newton!(work, problem, t, step_s, leading)
    previous_norm = 0.0
    for iteration in 1:4
        try
            newton_correction!(work, problem, t, step_s, leading)
        catch exception
            # 시험 상태에서 우변의 대수 풀이가 실패하면 (예: 물리 범위를 벗어난 상태) 수렴하지 않은 것으로 보고 걸음을 줄인다.
            if exception isa NuriCore.ConvergenceError
                return false
            end
            rethrow()
        end
        correction_norm = weighted_maximum(work.correction, work.weights)
        if iteration == 1
            if correction_norm <= 0.01
                return true
            end
        else
            # 수정량 감소율로 남은 수정량의 기하급수 합을 추정한다.
            rate = correction_norm / previous_norm
            if rate >= 0.9
                return false
            end
            if rate / (1 - rate) * correction_norm <= 0.1
                return true
            end
        end
        previous_norm = correction_norm
    end
    return false
end
