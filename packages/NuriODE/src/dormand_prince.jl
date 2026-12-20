# Dormand–Prince 5(4)의 단계, 오차 판정, 적분 상태를 관리한다.

"""
    DormandPrince(; relative_tolerance=1e-6, absolute_tolerance=1e-9, maximum_step_s=Inf,
                  auto_scale_absolute_tolerance=false)

초기값 문제 y′ = f(y,t)를 DOPRI5의 명시적 5(4)차 공식으로 푸는 방법이다.
상대 허용 오차는 무차원이고 절대 허용 오차는 상태의 SI 단위를 따른다.
두 허용 오차는 유한한 양수 스칼라여야 한다.
`maximum_step_s`는 걸음 간격의 상한 [s]이며 양수 또는 Inf다.
`auto_scale_absolute_tolerance`가 참이면 성분 i의 절대 허용치를 걸음마다
atolᵢ = max(atol, rtol pᵢ)로 바꾼다. pᵢ = max(|y₀ᵢ|, 지금까지 받아들인 걸음 끝의 |yᵢ|)이며
Simulink의 AutoScaleAbsTol과 같은 뜻이다. 오차 척도는 scᵢ = atolᵢ + rtol max(|yᵢ|, |y₁ᵢ|)다.
거짓(기본값)이면 atolᵢ = atol이다.
"""
struct DormandPrince <: ODEMethod
    relative_tolerance::Float64
    absolute_tolerance::Float64
    maximum_step_s::Float64
    auto_scale_absolute_tolerance::Bool

    function DormandPrince(; relative_tolerance=1e-6, absolute_tolerance=1e-9, maximum_step_s=Inf,
            auto_scale_absolute_tolerance=false)
        rtol = bdf_tolerance(relative_tolerance, "relative_tolerance")
        atol = bdf_tolerance(absolute_tolerance, "absolute_tolerance")
        return new(rtol, atol, checked_maximum_step(maximum_step_s), auto_scale_absolute_tolerance)
    end
end

function with_maximum_step(method::DormandPrince, maximum_step_s)
    limit_s = checked_maximum_step(maximum_step_s)
    return DormandPrince(; relative_tolerance=method.relative_tolerance,
        absolute_tolerance=method.absolute_tolerance, maximum_step_s=min(method.maximum_step_s, limit_s),
        auto_scale_absolute_tolerance=method.auto_scale_absolute_tolerance)
end

struct DormandPrinceDenseOutput
    r1::Vector{Float64}
    r2::Vector{Float64}
    r3::Vector{Float64}
    r4::Vector{Float64}
    r5::Vector{Float64}
end

"""
    DormandPrinceRecordSlopes(N)

길이 N인 상태 y의 5차 기록 보간에 쓰는 f(y(θ), t) 두 개(θ = 1/3, 2/3)와
작업 공간을 보관한다. 자료의 걸음 번호와 끝 시각 [s]은 처음에 −1과 NaN이며,
5차 보간을 쓰지 않은 상태에서 우변 호출 수를 0으로 시작한다.
"""
mutable struct DormandPrinceRecordSlopes
    slope_one_third::Vector{Float64}
    slope_two_thirds::Vector{Float64}
    stage_state::Vector{Float64}
    weights::Vector{Float64}
    steps::Int
    time_s::Float64
    use_quintic::Bool
    rhs_evaluations::Int
end

function DormandPrinceRecordSlopes(N)
    return DormandPrinceRecordSlopes(zeros(N), zeros(N), zeros(N), zeros(6), -1, NaN, false, 0)
end

"""
    DormandPrinceIntegrator(problem, method, first_stop_s=last(problem.t_span))

y′ = f(y,t)의 현재 상태, 단계 기울기, 마지막 걸음의 보간 계수를 보관한다.
시작 간격 h [s]는 첫 목표 시각까지의 거리와 방법의 걸음 상한을 넘지 않는다.
`problem.jacobian!`과 `problem.jacobian_pattern`은 명시 방법에서 사용하지 않는다.
`state_peak`는 pᵢ = max(|y₀ᵢ|, 받아들인 걸음 끝의 |yᵢ|)를 담으며
`method.auto_scale_absolute_tolerance`가 참일 때만 갱신하고 읽는다.
"""
mutable struct DormandPrinceIntegrator{Problem}
    problem::Problem
    method::DormandPrince
    state::Vector{Float64}
    stage_state::Vector{Float64}
    k1::Vector{Float64}
    k2::Vector{Float64}
    k3::Vector{Float64}
    k4::Vector{Float64}
    k5::Vector{Float64}
    k6::Vector{Float64}
    k7::Vector{Float64}
    dense::DormandPrinceDenseOutput
    time_s::Float64
    previous_time_s::Float64
    last_step_s::Float64
    step_s::Float64
    maximum_step_s::Float64
    facold::Float64
    rejected::Bool
    steps::Int
    failed_steps::Int
    state_peak::Vector{Float64}
    record::DormandPrinceRecordSlopes
end

function DormandPrinceIntegrator(problem::ODEProblem, method::DormandPrince, first_stop_s=last(problem.t_span))
    start_s, end_s = problem.t_span
    first_target_s = Float64(first_stop_s)
    if !isfinite(first_target_s) || first_target_s <= start_s || first_target_s > end_s
        throw(ArgumentError("first_stop_s must be in (t0, t_end]"))
    end
    N = length(problem.x0)
    state = copy(problem.x0)
    stage_state = zeros(N)
    k1 = zeros(N)
    k2 = zeros(N)
    k3 = zeros(N)
    k4 = zeros(N)
    k5 = zeros(N)
    k6 = zeros(N)
    k7 = zeros(N)
    dense = DormandPrinceDenseOutput(zeros(N), zeros(N), zeros(N), zeros(N), zeros(N))
    # 시작 간격을 고르는 Euler 시험에 두 번째 단계의 저장소를 빌려 쓴다.
    step_s = dopri5_starting_step!(k1, k2, stage_state, problem, method, first_target_s)
    if !isfinite(step_s)
        throw(NuriCore.ConvergenceError("DormandPrince could not determine a finite initial step at t = $start_s"))
    end
    maximum_step_s = min(end_s - start_s, method.maximum_step_s)
    return DormandPrinceIntegrator(problem, method, state, stage_state, k1, k2, k3, k4, k5, k6, k7,
        dense, start_s, start_s, 0.0, step_s, maximum_step_s, 1e-4, false, 0, 0, abs.(problem.x0),
        DormandPrinceRecordSlopes(N))
end

function dopri5_trial!(integrator, step_s, next_time_s)
    y = integrator.state
    stage_state = integrator.stage_state
    t = integrator.time_s
    rhs! = integrator.problem.rhs!
    k1 = integrator.k1
    k2 = integrator.k2
    k3 = integrator.k3
    k4 = integrator.k4
    k5 = integrator.k5
    k6 = integrator.k6
    k7 = integrator.k7
    c2, c3, c4, c5, c6 = DOPRI5_C

    # FSAL로 시작 기울기 k₁을 보관하므로 k₂부터 k₇까지만 새로 평가한다.
    a21 = only(DOPRI5_A2)
    for i in eachindex(y)
        stage_state[i] = y[i] + step_s * a21 * k1[i]
    end
    rhs!(k2, stage_state, t + c2 * step_s)

    # 세 번째 단계는 앞의 두 기울기를 써서 t + c₃ h의 상태를 만든다.
    a31, a32 = DOPRI5_A3
    for i in eachindex(y)
        stage_state[i] = y[i] + step_s * (a31 * k1[i] + a32 * k2[i])
    end
    rhs!(k3, stage_state, t + c3 * step_s)

    # 네 번째 단계는 A의 넷째 행으로 t + c₄ h의 상태를 만든다.
    a41, a42, a43 = DOPRI5_A4
    for i in eachindex(y)
        stage_state[i] = y[i] + step_s * (a41 * k1[i] + a42 * k2[i] + a43 * k3[i])
    end
    rhs!(k4, stage_state, t + c4 * step_s)

    # 다섯 번째 단계는 A의 다섯째 행으로 t + c₅ h의 상태를 만든다.
    a51, a52, a53, a54 = DOPRI5_A5
    for i in eachindex(y)
        stage_state[i] = y[i] + step_s * (a51 * k1[i] + a52 * k2[i] + a53 * k3[i] + a54 * k4[i])
    end
    rhs!(k5, stage_state, t + c5 * step_s)

    # 여섯 번째 단계의 시각은 t + h이고 상태는 A의 여섯째 행으로 계산한다.
    a61, a62, a63, a64, a65 = DOPRI5_A6
    for i in eachindex(y)
        stage_state[i] = y[i] + step_s * (a61 * k1[i] + a62 * k2[i] + a63 * k3[i] +
            a64 * k4[i] + a65 * k5[i])
    end
    rhs!(k6, stage_state, t + c6 * step_s)

    # 국소 외삽으로 더 정확한 5차 해를 전진에 쓰고, 4차 해는 오차 추정에 쓴다.
    b1, _, b3, b4, b5, b6 = DOPRI5_B
    for i in eachindex(y)
        stage_state[i] = y[i] + step_s * (b1 * k1[i] + b3 * k3[i] + b4 * k4[i] +
            b5 * k5[i] + b6 * k6[i])
    end
    # k₇은 5차 해의 끝 기울기다. 끝 시각을 맞춘 걸음에서는 목표 시각 자체를 쓴다.
    rhs!(k7, stage_state, next_time_s)

    # 5차 해와 4차 해의 차이를 성분별로 정규화하고 RMS 노름을 구한다.
    e1, _, e3, e4, e5, e6, e7 = DOPRI5_E
    rtol = integrator.method.relative_tolerance
    squared_error = 0.0
    for i in eachindex(y)
        difference = step_s * (e1 * k1[i] + e3 * k3[i] + e4 * k4[i] +
            e5 * k5[i] + e6 * k6[i] + e7 * k7[i])
        # 성분 i의 절대 허용치 atolᵢ는 자동 크기 조절을 켜면 지금까지 본 최대 크기를 따른다.
        atol = component_absolute_tolerance(integrator.method, integrator.state_peak, i)
        scale = atol + rtol * max(abs(y[i]), abs(stage_state[i]))
        squared_error += (difference / scale)^2
    end
    # 상태가 없는 블록 시스템에서는 오차를 추정할 성분이 없다.
    if isempty(y)
        return 0.0
    end
    return sqrt(squared_error / length(y))
end

function advance_dopri5_step!(integrator::DormandPrinceIntegrator, stop_s, restarting=false)
    t = integrator.time_s
    safety = 0.9
    fac1 = 0.2
    fac2 = 10.0
    beta = 0.04
    exponent = 0.2 - 0.75 * beta
    while true
        proposed_step_s = integrator.step_s
        step_s = proposed_step_s
        next_time_s = t + step_s
        # 짧은 잔여 걸음이 남지 않도록 1% 안의 목표 시각에 바로 맞춘다.
        reaches_stop = t + 1.01 * step_s > stop_s || (restarting && step_s == stop_s - t)
        if reaches_stop
            remaining_s = stop_s - t
            if remaining_s > integrator.method.maximum_step_s
                # 상한을 넘는 종료 걸음은 나눠 반올림 크기의 잔여 간격을 피한다.
                reaches_stop = false
                step_s = min(step_s, remaining_s / 2)
                next_time_s = t + step_s
            else
                step_s = remaining_s
                next_time_s = stop_s
            end
        end
        # 사건 재시작 뒤에 몇 ulp만 남아도 목표에 정확히 닿는 마지막 시도는 오차를 검사한다.
        # 거부 직후나 실제로 시각이 늘지 않는 경우에는 최소 간격 검사를 유지한다.
        tiny = 0.1 * abs(step_s) <= abs(t) * 2.3e-16
        final_restart = restarting && reaches_stop && !integrator.rejected
        if next_time_s <= t || (tiny && !final_restart)
            throw(NuriCore.ConvergenceError("DormandPrince step size too small at t = $t"))
        end

        error_estimate = Inf
        try
            error_estimate = dopri5_trial!(integrator, step_s, next_time_s)
        catch exception
            # 시험 단계 상태에서 대수 풀이가 실패하면 (예: 물리 범위를 벗어난 단계 상태) 걸음을 거부한다.
            # 받아들인 상태의 기울기 k₁은 이 시도와 따로 있으므로 그대로 다시 쓴다.
            is_convergence_failure = exception isa NuriCore.ConvergenceError
            if !is_convergence_failure
                rethrow()
            end
        end
        # 유한한 오차를 구하지 못한 시험에는 거부 시 최대 축소율을 적용한다.
        if !isfinite(error_estimate)
            error_estimate = Inf
        end
        error_factor = error_estimate^exponent
        if error_estimate > 1
            # 거부한 걸음은 시작 상태와 k₁을 유지하고 간격만 줄여 다시 시도한다.
            integrator.failed_steps += 1
            integrator.rejected = true
            integrator.step_s = step_s / min(1 / fac1, error_factor / safety)
            continue
        end

        # 앞 걸음의 오차를 함께 쓰면 이번 오차에만 반응할 때보다 간격의 진동이 줄어든다.
        factor = error_factor / integrator.facold^beta
        factor = clamp(factor / safety, 1 / fac2, 1 / fac1)
        next_step_s = min(step_s / factor, integrator.maximum_step_s)
        if integrator.rejected
            # 방금 거부된 시도처럼 다시 너무 큰 간격을 고르지 않도록 증가를 막는다.
            next_step_s = min(next_step_s, step_s)
        end
        if reaches_stop
            # 기록 시각에 맞춘 간격은 일회성이므로 맞추기 전의 제안을 유지한다.
            next_step_s = proposed_step_s
        end
        integrator.step_s = next_step_s
        integrator.facold = max(error_estimate, 1e-4)
        integrator.rejected = false

        # 시작 상태와 양 끝 기울기를 덮어쓰기 전에 보간 계수를 저장한다.
        set_dopri5_dense!(integrator.dense, integrator.state, integrator.stage_state, step_s,
            integrator.k1, integrator.k3, integrator.k4, integrator.k5, integrator.k6, integrator.k7)
        copyto!(integrator.state, integrator.stage_state)
        if integrator.method.auto_scale_absolute_tolerance
            update_state_peak!(integrator.state_peak, integrator.state)
        end
        copyto!(integrator.k1, integrator.k7)
        integrator.previous_time_s = t
        integrator.time_s = next_time_s
        integrator.last_step_s = step_s
        integrator.steps += 1
        return nothing
    end
end

"""
    restart_dopri5_slope!(integrator)

현재 시각 t [s]와 상태 y에서 다음 걸음의 시작 기울기 k₁ = f(y, t)를 다시 계산한다.

    k₁ = f(y, t)

FSAL은 앞 걸음의 끝 기울기를 k₁로 다시 쓴다. 걸음 사이에 우변이 바뀌면
(예: 연동 해석의 매크로 경계에서 연동 출력이 갱신되면) 이 함수로 k₁을 새로 구한다.
이 호출은 `solve_ode`의 통계 식 2 + 6 × 시도 걸음에 들어가지 않는다.
"""
function restart_dopri5_slope!(integrator::DormandPrinceIntegrator)
    integrator.problem.rhs!(integrator.k1, integrator.state, integrator.time_s)
    return nothing
end

function dopri5_statistics(integrator)
    # HINIT은 두 번, 이후에는 거부 여부와 관계없이 시도마다 여섯 번 평가한다.
    rhs_evaluations = 2 + 6 * (integrator.steps + integrator.failed_steps) + integrator.record.rhs_evaluations
    return ODEStatistics(integrator.steps, integrator.failed_steps, rhs_evaluations, 0, 0, 0)
end

"""
    advance_dopri5_to!(integrator, stop_s)

y′ = f(y,t)를 목표 시각 `stop_s` [s]까지 적분하고 내부 상태 벡터를 반환한다.
t + 1.01 h > stop_s이면 h = stop_s − t로 맞춘다. 이 간격이 상한을 넘으면 나누어 걷는다.
"""
function advance_dopri5_to!(integrator::DormandPrinceIntegrator, stop_s)
    target_s = Float64(stop_s)
    if !isfinite(target_s) || target_s < integrator.time_s || target_s > last(integrator.problem.t_span)
        throw(ArgumentError("stop_s must be in [current time, t_end]"))
    end
    while integrator.time_s < target_s
        advance_dopri5_step!(integrator, target_s)
    end
    return integrator.state
end

"""
    solve_ode(problem::ODEProblem, method::DormandPrince) -> ODESolution

y′ = f(y,t)를 간격 h [s]로 적분한다. kᵢ = f(y + h Σⱼ aᵢⱼ kⱼ, t + cᵢ h)이며
5차 해 y₁ = y + h Σᵢ bᵢ kᵢ로 전진한다.
오차 벡터 δ = h Σᵢ eᵢ kᵢ는 5차 해와 4차 해의 차이이고,
err = √(Σᵢ (δᵢ/(atolᵢ + rtol max(|yᵢ|, |y₁ᵢ|)))²/N)로 걸음을 검사한다.
atolᵢ는 보통 atol이고, `auto_scale_absolute_tolerance`가 참이면 max(atol, rtol pᵢ)다.
PI 조절의 다음 간격은 h / clamp(err^0.17/(0.9 facold^0.04), 0.1, 5)이다.
밀집 출력은 θ = (t_query − t)/h에서
r₁ + θ(r₂ + (1 − θ)(r₃ + θ(r₄ + (1 − θ)r₅)))로 계산한다.
명시 방법이므로 야코비안 함수와 희소 구조는 사용하지 않는다.
초기 상태와 받아들인 모든 걸음을 반환하며 마지막 시각은 문제의 종료 시각과 같다.

출처는 Dormand와 Prince (1980), Hairer·Nørsett·Wanner (1993) 2장,
Hairer와 Wanner의 `dopri5.f`에 있는 CDOPRI, DOPCOR, HINIT, CONTD5다.
"""
function solve_ode(problem::ODEProblem, method::DormandPrince)
    integrator = DormandPrinceIntegrator(problem, method)
    stop_s = last(problem.t_span)
    times = [integrator.time_s]
    states = copy(integrator.state)
    # 받아들인 걸음의 상태를 연속 저장소에 기록한다.
    while integrator.time_s < stop_s
        advance_dopri5_step!(integrator, stop_s)
        push!(times, integrator.time_s)
        append!(states, integrator.state)
    end
    trajectory = reshape(states, length(problem.x0), length(times))
    return ODESolution(times, trajectory, dopri5_statistics(integrator))
end
