# DOPRI5의 기록 시각에 쓸 5차 Hermite–Birkhoff 보간을 구성한다.

# 강성 걸음에서는 내부 상태의 4차 보간 오차가 추가 기울기로 커진다.
const RECORD_STIFFNESS_LIMIT = 0.5

const QUINTIC_RECORD_BASIS = let
    # A의 두 상태 조건과 네 기울기 조건으로 다항식 계수를 정한다.
    conditions = zeros(6, 6)
    conditions[1, 1] = 1.0
    conditions[2, :] .= 1.0
    for (node_index, theta) in enumerate((0.0, 1 / 3, 2 / 3, 1.0))
        for power_index in 2:6
            conditions[2 + node_index, power_index] = (power_index - 1) * theta^(power_index - 2)
        end
    end
    # B = A⁻¹의 열을 불변 튜플로 보관한다.
    Tuple(Tuple(column) for column in eachcol(inv(conditions)))
end

"""
    dopri5_stiffness_estimate(integrator) -> Float64

마지막으로 받아들인 걸음에서 무차원 강성 추정값 hρ = h ‖k₇ − k₆‖₂ / ‖y₇ − y₆‖₂를
반환한다. h [s]는 걸음 간격이다. FSAL로 저장된 끝 기울기는 k₇이고,
걸음 시작 기울기는 h k₁⁰ = r₂ + r₃으로 되찾는다.
6단계와 7단계 상태가 같아 ‖y₇ − y₆‖₂ = 0이면 0을 반환한다.
"""
function dopri5_stiffness_estimate(integrator::DormandPrinceIntegrator)
    a61, a62, a63, a64, a65 = DOPRI5_A6
    b1, _, b3, b4, b5, b6 = DOPRI5_B
    dense = integrator.dense
    step_s = integrator.last_step_s
    slope_difference_sq = 0.0
    state_difference_sq = 0.0
    for i in eachindex(integrator.state)
        # y₇ − y₆는 두 단계의 계수 차이로 계산해 시작 상태의 상쇄를 피한다.
        scaled_start_slope = dense.r2[i] + dense.r3[i]
        state_difference = (b1 - a61) * scaled_start_slope + step_s * (-a62 * integrator.k2[i] +
            (b3 - a63) * integrator.k3[i] + (b4 - a64) * integrator.k4[i] +
            (b5 - a65) * integrator.k5[i] + b6 * integrator.k6[i])
        slope_difference_sq += (integrator.k1[i] - integrator.k6[i])^2
        state_difference_sq += state_difference^2
    end
    if state_difference_sq == 0.0
        return 0.0
    end
    return step_s * sqrt(slope_difference_sq / state_difference_sq)
end

function dopri5_record_interpolate!(y, integrator::DormandPrinceIntegrator, t)
    record = integrator.record
    previous_s = integrator.previous_time_s
    step_s = integrator.last_step_s
    if record_slopes_pending(integrator)
        record.use_quintic = dopri5_stiffness_estimate(integrator) <= RECORD_STIFFNESS_LIMIT
        if record.use_quintic
            # 4차 연속 확장의 내부 상태에서 새 기울기 두 개를 구한다.
            one_third_s = previous_s + step_s / 3
            two_thirds_s = previous_s + 2 * step_s / 3
            dense_output!(record.stage_state, integrator, one_third_s)
            integrator.problem.rhs!(record.slope_one_third, record.stage_state, one_third_s)
            dense_output!(record.stage_state, integrator, two_thirds_s)
            integrator.problem.rhs!(record.slope_two_thirds, record.stage_state, two_thirds_s)
            record.rhs_evaluations += 2
        end
        record.steps = integrator.steps
        record.time_s = integrator.time_s
    end
    if !record.use_quintic
        return dense_output!(y, integrator, t)
    end

    theta = (t - previous_s) / step_s
    weights = record.weights
    for weight_index in eachindex(weights)
        coefficients = QUINTIC_RECORD_BASIS[weight_index]
        weight = 0.0
        power = 1.0
        for power_index in eachindex(coefficients)
            weight += coefficients[power_index] * power
            power *= theta
        end
        weights[weight_index] = weight
    end

    # 시작 상태에 차이만 더해 단항식 계수를 먼저 합칠 때 생기는 반올림을 줄인다.
    dense = integrator.dense
    for i in eachindex(y)
        scaled_start_slope = dense.r3[i] + dense.r2[i]
        scaled_end_slope = dense.r2[i] - dense.r3[i] - dense.r4[i]
        y[i] = dense.r1[i] + (weights[2] * dense.r2[i] + weights[3] * scaled_start_slope +
            weights[4] * step_s * record.slope_one_third[i] + weights[5] * step_s * record.slope_two_thirds[i] +
            weights[6] * scaled_end_slope)
    end
    return y
end

"""
    record_state!(y, integrator, t) -> y

마지막 걸음 안의 기록 시각 t [s]에서 상태를 `y`에 쓴다. 오른쪽 끝에서는
현재 상태를 복사하고, 범위 밖에서는 `ArgumentError`를 던진다.
DOPRI5는 hρ ≤ 0.5이면 θ = (t − tₗ)/h에서 다음 5차 보간을 쓴다.

    wₘ(θ) = Σⱼ B[j,m] θ^(j−1),  B = A⁻¹
    y = r₁ + (w₂ r₂ + w₃ h f₀ + w₄ h f(1/3) + w₅ h f(2/3) + w₆ h f₁)
    h f₀ = r₃ + r₂,  h f₁ = r₂ − r₃ − r₄

A는 양 끝 상태와 θ = 0, 1/3, 2/3, 1의 기울기를 정하는 조건 행렬이다.
강성 걸음은 `interpolate_state!`의 보간식을 쓴다. BDF·NDF는 보간한 상태를 강성 걸음에서만 `settle_record_state!`로 방정식에 맞추고,
사건 시각 앞의 기록에는 사건 전 풀이기의 걸음을 쓴다.
"""
function record_state!(y, integrator::DormandPrinceIntegrator, t)
    right_s = integrator.time_s
    check_interpolation_time(t, integrator.previous_time_s, right_s)
    if t == right_s
        return copyto!(y, integrator.state)
    end
    return dopri5_record_interpolate!(y, integrator, t)
end

"""
    record_slopes_pending(integrator) -> Bool

다음 기록에서 추가 우변 평가가 필요할 수 있으면 `true`를 반환한다.
DOPRI5는 받아들인 걸음이 있고 자료의 (걸음 번호, 시각 [s])가 그 걸음과 다를 때
참이다. BDF·NDF에는 따로 메서드가 있다. 사건 적분기는 안쪽 풀이기의 판정을 쓰며 그 밖의 적분기에서는 거짓이다.
"""
function record_slopes_pending(integrator::DormandPrinceIntegrator)
    if integrator.steps == 0
        return false
    end
    record = integrator.record
    return record.steps != integrator.steps || record.time_s != integrator.time_s
end

record_slopes_pending(integrator) = false
