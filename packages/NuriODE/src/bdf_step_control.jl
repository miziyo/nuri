# 등간격 후진 차분 오차로 다음 걸음의 크기와 차수를 고른다.

function backward_difference_error(history, first_column, newest, coefficients, weights, error_scale)
    # p차의 오차 추정은 ∇^(p+1)x에 공식의 오차 상수 C_p를 곱한다.
    # ∇^(p+1)x는 최신 상태에서 이전 p+1개 상태의 외삽값을 뺀 값이다.
    norm = 0.0
    for i in eachindex(newest, weights)
        prediction = 0.0
        for index in eachindex(coefficients)
            prediction += coefficients[index] * history[i, first_column + index - 1]
        end
        norm = max(norm, abs(newest[i] - prediction) / weights[i])
    end
    return (norm / length(coefficients)) * error_scale
end

function reject_bdf_step!(integrator, q, error_estimate, failures_this_step)
    if failures_this_step > 0
        # 같은 걸음에서 오차 추정으로 정한 간격이 이미 실패했으므로 반으로 줄인다.
        change_step!(integrator, integrator.step_s * 0.5, 0.5, q)
        return nothing
    end
    ratio = max(0.1, 0.833 * error_estimate^(-1 / (q + 1)))
    new_order = q
    if integrator.method.variable_order && q > 1
        error_lower = backward_difference_error(integrator.history, 1, integrator.work.x,
            integrator.predictor_coefficients[q - 1], integrator.work.weights,
            integrator.error_scales[q - 1])
        ratio_lower = error_lower > 0 ? max(0.1, 0.769 * error_lower^(-1 / q)) : 1.0
        if ratio_lower > ratio
            ratio = min(1.0, ratio_lower)
            new_order = q - 1
        end
    end
    change_step!(integrator, integrator.step_s * ratio, ratio, new_order)
    return nothing
end

function grow_bdf_step!(integrator, q, error_estimate)
    # 재보간한 옛 점은 q차 다항식 위에 있어 높은 차수의 오차를 추정할 수 없다.
    # q+2걸음을 기다리면 q+2차 차분에 필요한 실제 상태 q+3개가 쌓인다.
    if integrator.steps_at_size < q + 2
        return nothing
    end
    # 현재·낮은·높은 차수에는 각각 ∇^(q+1), ∇^q, ∇^(q+2)와 해당 오차 상수를 쓴다.
    # 차수 변경에는 1.2보다 큰
    # 안전 계수 1.3과 1.4를 써 불필요한 변경을 줄인다.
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
