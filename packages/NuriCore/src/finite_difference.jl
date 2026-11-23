# 잔차를 좌표별로 교란하여 야코비안의 각 열을 근사한다.

"""
    finite_difference_jacobian(residual, x, residual_at_x) -> Matrix{Float64}

전진 차분으로 잔차의 야코비안을 구한다.

    hⱼ = √eps(Float64) · max(|xⱼ|, 1)
    J[:, j] = (residual(x + hⱼ eⱼ) - residual_at_x) / hⱼ

`residual_at_x`는 호출자가 계산한 `residual(x)`다. 입력 `x`는 보존한다.
각 원소의 단위는 잔차 성분의 SI 단위를 미지수 성분의 SI 단위로 나눈 것이다.
"""
function finite_difference_jacobian(residual, x, residual_at_x)
    jacobian = Matrix{Float64}(undef, length(residual_at_x), length(x))
    trial = Vector{Float64}(x)
    # 간격 h가 크면 절단 오차 O(h)가, 작으면 반올림 오차 O(eps/h)가 커진다.
    # 두 오차가 비슷해지는 상대 간격은 약 sqrt(eps)다.
    step_scale = sqrt(eps(Float64))
    for column in eachindex(trial)
        original_value = trial[column]
        step = step_scale * max(abs(original_value), 1)
        trial[column] = original_value + step
        perturbed_residual = residual(trial)
        for row in eachindex(residual_at_x)
            jacobian[row, column] = (perturbed_residual[row] - residual_at_x[row]) / step
        end
        trial[column] = original_value
    end
    return jacobian
end
