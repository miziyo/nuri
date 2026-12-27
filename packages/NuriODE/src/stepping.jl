# 적분기별 한 걸음 진행과 마지막 걸음 안의 상태 보간을 제공한다.

"""
    advance_step!(integrator) -> integrator

dx/dt = f(x,t)의 받아들인 걸음 하나를 진행한다. 시간 목표 [s]는 문제의
끝 시각이다. 이미 끝 시각이면 `ArgumentError`를 던진다.
`EventIntegrator`는 종료 사건 t*에서 x(t*⁻)를 준비한다. 다음 호출에서
시각을 전진시키지 않고 x(t*⁺) = R(x(t*⁻),t*)를 적용한다.
끝 시각의 종료 사건에도 재설정을 적용한다.
"""
function advance_step!(integrator::Union{DormandPrinceIntegrator, BDFIntegrator})
    end_s = last(integrator.problem.t_span)
    if integrator.time_s == end_s
        throw(ArgumentError("integrator is already at t_end"))
    end
    # 기록 시각과 무관하게 풀이기가 제안한 간격으로 진행한다.
    event_step!(integrator, end_s)
    return integrator
end

function advance_step!(integrator::EventIntegrator)
    if integrator.pending_terminal
        # 끝 시각의 사건도 시각을 전진시키지 않고 재설정한다.
        apply_pending_events!(integrator)
    else
        end_s = last(integrator.problem.problem.t_span)
        if integrator.time_s == end_s
            throw(ArgumentError("integrator is already at t_end"))
        end
        # 사건 전 상태와 보간 구간을 호출자가 쓸 수 있게 남긴다.
        find_event_step!(integrator, end_s)
    end
    update_event_statistics!(integrator)
    return integrator
end

"""
    integrator_time(integrator) -> Float64

현재 상태 x(t)의 시각 t [s]를 반환한다. 대기 중인 종료 사건에서는 t = t*다.
"""
function integrator_time(integrator::Union{DormandPrinceIntegrator, BDFIntegrator, EventIntegrator})
    return integrator.time_s
end

function check_interpolation_time(t, left_s, right_s)
    if !isfinite(t) || t < left_s || t > right_s
        throw(ArgumentError("interpolation time $t is outside the last step [$left_s, $right_s]"))
    end
    return nothing
end

"""
    interpolate_state!(y, integrator, t) -> y

마지막 걸음 안의 시각 t [s]에서 상태를 `y`에 쓴다.
아래 식의 tₗ, tᵣ는 풀이기가 받아들인 걸음의 양 끝이다.
Dormand–Prince는 θ = (t − tₗ)/h, θ₁ = 1 − θ인 4차 연속 확장
r₁ + θ(r₂ + θ₁(r₃ + θ(r₄ + θ₁ r₅)))를 쓴다.
BDF와 NDF는 s = (t − tᵣ)/h와 라그랑주 기저 Lⱼ(s) = ∏ₘ≠ⱼ (s + m)/(m − j)로
y = Σⱼ₌₀^q Lⱼ(s) x(tᵣ − jh)를 계산한다. h와 q는 그 걸음의 간격과 차수다.
종료 사건이 걸음 내부에 있으면 사건 시각까지만 이 보간식으로 접근할 수 있다.

현재 시각이면 현재 상태를 복사한다. 종료 사건이 대기 중이면 사건 전 상태다.
재설정 직후에는 사건 시각의 사건 뒤 상태만 반환한다.
아직 진행한 걸음이 없으면 시작 시각의 초기 상태만 반환한다.
범위 밖에서는 `ArgumentError`를 던진다. 상태에는 성분별 SI 단위를 쓴다.
"""
function interpolate_state!(y, integrator::DormandPrinceIntegrator, t)
    right_s = integrator.time_s
    check_interpolation_time(t, integrator.previous_time_s, right_s)
    # 초기 시각과 걸음의 오른쪽 끝에서는 저장한 상태를 그대로 쓴다.
    if t == right_s
        return copyto!(y, integrator.state)
    end
    return dense_output!(y, integrator, t)
end

function interpolate_state!(y, integrator::BDFIntegrator, t)
    right_s = integrator.time_s
    check_interpolation_time(t, integrator.previous_time_s, right_s)
    if t == right_s
        # 첫 걸음 전에는 기록의 첫 열에 초기 상태가 있다.
        if integrator.last_order == 0
            return copyto!(y, view(integrator.history, :, 1))
        end
        return copyto!(y, integrator.work.x)
    end
    return bdf_interpolate!(y, integrator, t)
end

function interpolate_state!(y, integrator::EventIntegrator, t)
    right_s = integrator.time_s
    check_interpolation_time(t, integrator.step_start_s, right_s)
    # 사건 시각에서는 현재 처리 단계에 맞는 상태를 쓴다.
    if t == right_s
        return copyto!(y, integrator.state)
    end
    # 재시작 전까지 풀이기가 보관하는 사건 전 걸음으로 보간한다.
    return interpolate_event!(y, integrator.solver, t)
end

"""
    event_pending(integrator::EventIntegrator) -> Bool

gᵢ(x,t*) = 0인 종료 사건을 찾았고 x⁺ = R(x⁻,t*)를 아직 적용하지 않았으면
`true`를 반환한다. 이때 현재 상태는 사건 전 상태 x⁻다.
"""
function event_pending(integrator::EventIntegrator)
    return integrator.pending_terminal
end

"""
    event_pending(integrator::EventIntegrator, index::Int) -> Bool

이번 걸음에서 처리할 종료 사건인지 확인한다. 동시 사건의 범위 tᵢ ≤ t₁ + 4 eps(t₁)는
적분기가 저장한 경계를 그대로 쓴다. 관찰만 하는 사건에는 거짓을 돌려준다.
"""
function event_pending(integrator::EventIntegrator, index::Int)
    if !integrator.pending_terminal
        return false
    end
    return integrator.problem.events.terminal[index] && integrator.root_times[index] <= integrator.pending_limit_s
end

# Dormand–Prince의 기록은 걸음 끝에서 현재 상태를 그대로 쓴다.
settle_record_state!(y, integrator::DormandPrinceIntegrator, t) = y

function record_state!(y, integrator::EventIntegrator, t)
    right_s = integrator.time_s
    check_interpolation_time(t, integrator.step_start_s, right_s)
    if t == right_s
        copyto!(y, integrator.state)
        # 종료 사건의 앞뒤 상태는 사건이 정하므로 받아들인 걸음의 끝 상태만 바로잡는다.
        if integrator.pending_terminal || integrator.pending_restart
            return y
        end
        return settle_record_state!(y, integrator.solver, t)
    end
    # 사건 전 시각에는 재시작하기 전의 풀이기로 보간한다.
    return record_event_state!(y, integrator.solver, t)
end

function record_event_state!(y, solver::DormandPrinceIntegrator, t)
    return dopri5_record_interpolate!(y, solver, t)
end

function record_slopes_pending(integrator::EventIntegrator)
    return record_slopes_pending(integrator.solver)
end
