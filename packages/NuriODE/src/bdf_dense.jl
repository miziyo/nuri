# 받아들인 BDF·NDF 걸음의 준등간격 기록을 보간한다.

function save_bdf_interpolation!(integrator, q, step_s, previous_time_s, time_s)
    # 다음 간격에 맞춰 기록을 재보간하기 전에 x(t − jh)를 복사한다.
    for column in 1:(q + 1)
        for i in axes(integrator.history, 1)
            integrator.last_history[i, column] = integrator.history[i, column]
        end
    end
    integrator.last_order = q
    integrator.last_step_s = step_s
    integrator.previous_time_s = previous_time_s
    integrator.last_time_s = time_s
    return nothing
end

"""
    bdf_interpolate!(y, integrator::BDFIntegrator, t)

마지막으로 받아들인 걸음 안의 시각 t [s]에서 상태 y를 계산한다.
s = (t − tₙ)/h, j = 0,…,q일 때 라그랑주 기저
Lⱼ(s) = ∏ₘ≠ⱼ (s + m)/(m − j)로
y = x(tₙ) + Σⱼ≥1 Lⱼ(s) (x(tₙ − jh) − x(tₙ))를 구한다.
x와 y에는 성분별 SI 단위를 쓴다.
"""
function bdf_interpolate!(y, integrator::BDFIntegrator, t)
    if integrator.last_order == 0
        throw(ArgumentError("BDF interpolation needs an accepted step"))
    end
    if !isfinite(t) || t < integrator.previous_time_s || t > integrator.last_time_s
        throw(ArgumentError("BDF interpolation time $t is outside the last step [t_prev, t_now]"))
    end
    # 마디의 간격을 1로 정규화하면 마디 좌표는 0, −1, …, −q다.
    relative_time = (t - integrator.last_time_s) / integrator.last_step_s
    count = integrator.last_order + 1
    # 라그랑주 기저의 합이 1이라 최근 상태는 한 번만 더하고, 마디 사이 차이를 가중합한다.
    fill!(y, 0.0)
    for source in 2:count
        # source번째 마디의 라그랑주 기저값을 곱으로 구한다.
        weight = 1.0
        for other in 1:count
            if other != source
                weight *= (relative_time + (other - 1)) / (other - source)
            end
        end
        for i in eachindex(y)
            y[i] += weight * (integrator.last_history[i, source] - integrator.last_history[i, 1])
        end
    end
    for i in eachindex(y)
        y[i] += integrator.last_history[i, 1]
    end
    return y
end
