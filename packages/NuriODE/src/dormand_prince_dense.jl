# 받아들인 한 걸음의 양 끝 상태와 기울기로 4차 보간을 구성한다.

function set_dopri5_dense!(dense, y, next_state, step_s, k1, k3, k4, k5, k6, k7)
    d1, _, d3, d4, d5, d6, d7 = DOPRI5_D
    for i in eachindex(y)
        # r₁은 시작 상태, r₂는 걸음의 상태 변화량이다.
        dense.r1[i] = y[i]
        dense.r2[i] = next_state[i] - y[i]
        # r₃과 r₄는 보간 다항식의 양 끝 기울기를 맞춘다.
        dense.r3[i] = step_s * k1[i] - dense.r2[i]
        dense.r4[i] = dense.r2[i] - step_s * k7[i] - dense.r3[i]
        # r₅는 걸음 내부의 4차 정확도를 위한 단계 기울기의 가중합이다.
        dense.r5[i] = step_s * (d1 * k1[i] + d3 * k3[i] + d4 * k4[i] +
            d5 * k5[i] + d6 * k6[i] + d7 * k7[i])
    end
    return nothing
end

"""
    dense_output!(y, integrator, t)

마지막으로 받아들인 걸음 [t_prev, t_now] 안의 시각 t [s]에서 상태를 보간한다.
θ = (t − t_prev)/h, θ₁ = 1 − θ에 대해
r₁ + θ(r₂ + θ₁(r₃ + θ(r₄ + θ₁ r₅)))를 `y`에 쓰고 반환한다.
받아들인 걸음이 없거나 t가 범위 밖이면 `ArgumentError`를 던진다.
"""
function dense_output!(y, integrator::DormandPrinceIntegrator, t)
    if integrator.steps == 0
        throw(ArgumentError("dense output needs an accepted step"))
    end
    previous_s = integrator.previous_time_s
    current_s = integrator.time_s
    if !isfinite(t) || t < previous_s || t > current_s
        throw(ArgumentError("dense output time $t is outside the last step [$previous_s, $current_s]"))
    end
    # 저장한 끝 상태를 직접 쓰면 시각의 반올림과 상태 차분의 상쇄를 피할 수 있다.
    if t == current_s
        return copyto!(y, integrator.state)
    end
    theta = (t - previous_s) / integrator.last_step_s
    complement = 1 - theta
    dense = integrator.dense
    # 연속 확장을 안쪽 항부터 계산한다.
    for i in eachindex(dense.r1)
        y[i] = dense.r1[i] + theta * (dense.r2[i] + complement *
            (dense.r3[i] + theta * (dense.r4[i] + complement * dense.r5[i])))
    end
    return y
end
