# BDF·NDF 걸음의 기록 상태를 강성 방정식 dx/dt = f(x,t)에 한 번 맞춘다.

# 허용 오차 크기의 상태 오차가 기울기에서 이 배수보다 크게 불어나는 걸음만 바로잡는다.
const STIFF_RECORD_GROWTH = 10.0

accumulate_row_sums!(sums, jacobian::ColoredJacobian, weights) =
    accumulate_row_sums!(sums, jacobian.matrix, weights)

function accumulate_row_sums!(sums, jacobian::Matrix, weights)
    for column in axes(jacobian, 2)
        for row in axes(jacobian, 1)
            sums[row] += abs(jacobian[row, column]) * weights[column]
        end
    end
    return nothing
end

function accumulate_row_sums!(sums, jacobian::SparseMatrixCSC, weights)
    for column in axes(jacobian, 2)
        for index in nzrange(jacobian, column)
            sums[rowvals(jacobian)[index]] += abs(nonzeros(jacobian)[index]) * weights[column]
        end
    end
    return nothing
end

"""
    slope_error_growth(integrator::BDFIntegrator) -> growth

마지막 걸음에서 허용 오차 wⱼ만큼의 상태 오차가 h f에서 불어나는 배수 maxᵢ Σⱼ |h Jᵢⱼ| wⱼ / wᵢ를 구한다.
강성이 없는 걸음에서는 1 안팎이다.
"""
function slope_error_growth(integrator::BDFIntegrator)
    work = integrator.work
    sums = work.residual
    fill!(sums, 0.0)
    accumulate_row_sums!(sums, work.jacobian, work.weights)
    return integrator.last_step_s * weighted_maximum(sums, work.weights)
end

"""
    record_slopes_pending(integrator::BDFIntegrator) -> Bool

기록할 때 우변을 더 평가하면 참이다. 마지막 걸음의 Newton 행렬이 남아 있고 `slope_error_growth`가
`STIFF_RECORD_GROWTH`보다 클 때다. 강성이 없는 걸음은 보간식을 그대로 쓴다.
"""
function record_slopes_pending(integrator::BDFIntegrator)
    if integrator.last_order == 0 || integrator.factored_order != integrator.last_order ||
            integrator.factored_step_s != integrator.last_step_s
        return false
    end
    return slope_error_growth(integrator) > STIFF_RECORD_GROWTH
end

# 보간식 y(t)의 h dy/dt. s = (t − tₙ)/h에 대한 라그랑주 기저의 미분을 마디 차이에 곱한다.
function interpolated_slope!(slope, integrator::BDFIntegrator, t)
    relative_time = (t - integrator.last_time_s) / integrator.last_step_s
    count = integrator.last_order + 1
    fill!(slope, 0.0)
    for source in 2:count
        weight = 0.0
        for removed in 1:count
            if removed != source
                term = 1.0 / (removed - source)
                for other in 1:count
                    if other != source && other != removed
                        term *= (relative_time + (other - 1)) / (other - source)
                    end
                end
                weight += term
            end
        end
        for i in eachindex(slope)
            slope[i] += weight * (integrator.last_history[i, source] - integrator.last_history[i, 1])
        end
    end
    return slope
end

"""
    settle_record_state!(y, integrator::BDFIntegrator, t) -> y

보간한 상태 y를 dx/dt = f(x,t)에 한 번 맞춘다. 마지막 걸음의 분해한 Newton 행렬 M = a₀ I − h J를 다시 써서

    r = h f(y,t) − h dy/dt,  δ = −M⁻¹ h J M⁻¹ r = M⁻¹ r − a₀ M⁻¹ (M⁻¹ r),  y ← y + δ

로 바꾼다. 빠르게 사라지는 성분 (|h λ| ≫ 1)에서는 기울기가 상태의 오차 e로 정해져 r ≈ h λ e이고 δ ≈ −e다.
느린 성분 (|h λ| ≪ 1)은 거의 바뀌지 않는다. 직렬 저항이 아주 작은 커패시터의 전류처럼 상태의 작은 오차를
크게 불리는 출력도 이 상태에서는 맞는다. δ가 허용 오차보다 크거나 우변을 풀지 못하면 보간한 값을 그대로 둔다.
"""
function settle_record_state!(y, integrator::BDFIntegrator, t)
    if !record_slopes_pending(integrator)
        return y
    end
    work = integrator.work
    order = integrator.last_order
    try
        evaluate_rhs!(work.rhs, work, integrator.problem, y, t)
    catch exception
        if exception isa NuriCore.ConvergenceError
            return y
        end
        rethrow()
    end
    # 아래 배열은 다음 걸음이 처음부터 다시 채운다.
    slope = interpolated_slope!(work.known, integrator, t)
    for i in eachindex(y)
        work.residual[i] = integrator.last_step_s * work.rhs[i] - slope[i]
    end
    once = work.correction
    twice = work.known
    solve_newton!(once, work.linear_system, work.residual)
    copyto!(work.residual, once)
    solve_newton!(twice, work.linear_system, work.residual)
    work.linear_solves += 2
    leading = bdf_leading_coefficient(integrator.coefficients[order][1], integrator.kappa_gamma[order])
    for i in eachindex(y)
        once[i] -= leading * twice[i]
    end
    # NaN도 이 비교에서 걸러진다.
    if weighted_maximum(once, work.weights) <= 1
        for i in eachindex(y)
            y[i] += once[i]
        end
    end
    return y
end

function record_state!(y, integrator::BDFIntegrator, t)
    return settle_record_state!(interpolate_state!(y, integrator, t), integrator, t)
end

function record_event_state!(y, solver::BDFIntegrator, t)
    return settle_record_state!(bdf_interpolate!(y, solver, t), solver, t)
end
