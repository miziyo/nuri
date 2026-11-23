# 잔차를 좌표별로 교란하여 야코비안의 각 열을 근사한다.

"""
    finite_difference_jacobian(residual, x, residual_at_x; floor=1.0) -> Matrix{Float64}

전진 차분으로 잔차의 야코비안을 구한다.

    hⱼ = √eps(Float64) · max(|xⱼ|, floorⱼ)
    J[:, j] = (residual(x + hⱼ eⱼ) - residual_at_x) / hⱼ

`residual_at_x`는 호출자가 계산한 `residual(x)`다. 입력 `x`는 보존한다.
`floor`는 스칼라 또는 `x`와 길이가 같은 벡터다.
각 원소의 단위는 잔차 성분의 SI 단위를 미지수 성분의 SI 단위로 나눈 것이다.
"""
function finite_difference_jacobian(residual, x, residual_at_x; floor=1.0)
    jacobian = Matrix{Float64}(undef, length(residual_at_x), length(x))
    trial = Vector{Float64}(undef, length(x))
    evaluate(trial) = residual(trial)
    return finite_difference_jacobian(evaluate, jacobian, trial, x, residual_at_x; floor)
end

perturbation_floor(floor::Real, column) = floor
perturbation_floor(floor::AbstractVector, column) = floor[column]

# 작업 벡터와 야코비안 저장소를 호출자가 다시 사용할 수 있다.
function finite_difference_jacobian(evaluate, jacobian, trial, x, residual_at_x; floor)
    if floor isa AbstractVector && length(floor) != length(x)
        throw(ArgumentError("floor length must match x"))
    end
    copyto!(trial, x)
    # 간격 h가 크면 절단 오차 O(h)가, 작으면 반올림 오차 O(eps/h)가 커진다.
    # 두 오차가 비슷해지는 상대 간격은 약 sqrt(eps)다.
    # ROBER의 약 10⁻¹³인 성분에 기본 간격 약 1.5×10⁻⁸을 쓰면 교란이 더 크다.
    # 검수 시제품의 ROBER 실패는 ode15s처럼 절대 허용 오차를 하한으로 쓰자 해결되었다.
    step_scale = sqrt(eps(Float64))
    for column in eachindex(trial)
        original_value = trial[column]
        step = step_scale * max(abs(original_value), perturbation_floor(floor, column))
        trial[column] = original_value + step
        perturbed_residual = evaluate(trial)
        for row in eachindex(residual_at_x)
            jacobian[row, column] = (perturbed_residual[row] - residual_at_x[row]) / step
        end
        trial[column] = original_value
    end
    return jacobian
end
