# BDF 잔차와 단순 Newton 반복에 필요한 배열을 재사용한다.

import NuriCore

mutable struct BDFWork
    rhs::Vector{Float64}
    base_rhs::Vector{Float64}
    trial::Vector{Float64}
    weights::Vector{Float64}
    known::Vector{Float64}
    residual::Vector{Float64}
    correction::Vector{Float64}
    x::Vector{Float64}
    jacobian::Matrix{Float64}
    factorization::NuriCore.LUFactorization
    rhs_evaluations::Int
    jacobian_evaluations::Int
    lu_factorizations::Int
    linear_solves::Int
end

function BDFWork(N)
    factorization = NuriCore.LUFactorization(zeros(N, N), Vector{Int}(undef, N))
    return BDFWork(zeros(N), zeros(N), zeros(N), zeros(N), zeros(N), zeros(N), zeros(N),
        zeros(N), zeros(N, N), factorization, 0, 0, 0, 0)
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

function evaluate_jacobian!(work, problem, x, t, atol)
    work.jacobian_evaluations += 1
    if isnothing(problem.jacobian!)
        evaluate_rhs!(work.base_rhs, work, problem, x, t)
        evaluate(trial) = evaluate_rhs!(work.rhs, work, problem, trial, t)
        NuriCore.finite_difference_jacobian(evaluate, work.jacobian, work.trial, x,
            work.base_rhs; floor=atol)
    else
        evaluate_callback!(problem.jacobian!, work.jacobian, x, t, "jacobian!")
    end
    return nothing
end

function factor_newton_matrix!(work, leading, step_s)
    matrix = work.factorization.coefficients
    # M = a₀ I − h J를 LU 작업 행렬에 직접 조립한다.
    for column in axes(matrix, 2)
        for row in axes(matrix, 1)
            matrix[row, column] = -step_s * work.jacobian[row, column]
        end
        matrix[column, column] += leading
    end
    work.lu_factorizations += 1
    try
        NuriCore.factorize_lu!(work.factorization)
    catch exception
        # 이 분해에서 생기는 ArgumentError는 0인 피벗을 뜻한다.
        if exception isa ArgumentError
            return false
        end
        rethrow()
    end
    return true
end

function known_history!(known, coefficients, history)
    fill!(known, 0.0)
    for column in 1:(length(coefficients) - 1)
        for i in eachindex(known)
            known[i] += coefficients[column + 1] * history[i, column]
        end
    end
    return nothing
end

function newton_correction!(work, problem, t, step_s, leading)
    evaluate_rhs!(work.rhs, work, problem, work.x, t)
    for i in eachindex(work.x)
        work.residual[i] = -(leading * work.x[i] + work.known[i] - step_s * work.rhs[i])
    end
    # M δ = −R의 해로 현재 상태를 수정한다. M의 LU는 반복 중 고정한다.
    NuriCore.lu_solve!(work.correction, work.factorization, work.residual)
    work.linear_solves += 1
    for i in eachindex(work.x)
        work.x[i] += work.correction[i]
    end
    return nothing
end

function simplified_newton!(work, problem, t, step_s, leading)
    previous_norm = 0.0
    for iteration in 1:4
        newton_correction!(work, problem, t, step_s, leading)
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
