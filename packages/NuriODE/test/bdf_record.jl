# 강성 걸음의 기록 상태를 방정식에 맞추는 계산을 정확한 해와 비교한다.

using SparseArrays: sparse

const STIFF_RATE = 1e10

# x₁은 sin t를 시간 상수 1e-10 s로 따라가고 x₂는 천천히 준다. 출력 λ (sin t − x₁) = dx₁/dt는 거의 cos t다.
function tracking_rhs!(dx, x, t)
    dx[1] = STIFF_RATE * (sin(t) - x[1])
    dx[2] = -x[2]
    return nothing
end

tracking_output(x, t) = STIFF_RATE * (sin(t) - x[1])

# dx₁/dt = λ (sin t − x₁)의 느린 해 x₁ = (λ² sin t − λ cos t) / (λ² + 1)에서 시작한다.
tracking_start() = [-STIFF_RATE / (STIFF_RATE^2 + 1), 1.0]

function recorded_tracking_error(record!, integrator, end_s)
    state = zeros(2)
    fast_error = 0.0
    slow_error = 0.0
    while integrator_time(integrator) < end_s
        left_s = integrator_time(integrator)
        advance_step!(integrator)
        right_s = integrator_time(integrator)
        for fraction in (0.1, 0.4, 0.75, 1.0)
            t = fraction == 1.0 ? right_s : left_s + fraction * (right_s - left_s)
            record!(state, integrator, t)
            fast_error = max(fast_error, abs(tracking_output(state, t) - cos(t)))
            slow_error = max(slow_error, abs(state[2] - exp(-t)))
        end
    end
    return fast_error, slow_error
end

@testset "강성 걸음의 기록 상태" begin
    pattern = sparse([1, 2], [1, 2], [1.0, 1.0], 2, 2)
    events = StateEvents((values, x, t) -> (values[1] = 1.0; nothing), [0]; terminal=[false])
    for method_type in (BDF, NDF), jacobian_pattern in (nothing, pattern)
        method = method_type(; relative_tolerance=1e-8, absolute_tolerance=1e-8)
        problem = ODEProblem(tracking_rhs!, tracking_start(), (0.0, 3.0); jacobian_pattern)
        interpolated, _ = recorded_tracking_error(interpolate_state!, NuriODE.BDFIntegrator(problem, method), 3.0)
        recorded, slow = recorded_tracking_error(NuriODE.record_state!, NuriODE.BDFIntegrator(problem, method), 3.0)
        with_events, _ = recorded_tracking_error(NuriODE.record_state!,
            EventIntegrator(EventProblem(problem, events), method), 3.0)
        # 상태의 1e-8 오차가 출력에서 최대 100까지 커진다. 바로잡은 상태의 출력은 허용 오차 크기의 기울기 오차만 남는다.
        @test interpolated > 1
        @test recorded < 1e-5
        @test with_events < 1e-5
        @test slow < 1e-6
        println(method_type, " 강성 출력의 최대 오차 (보간 → 기록): ", interpolated, " → ", recorded)
    end
end

@testset "기록이 적분 걸음을 바꾸지 않음" begin
    problem = ODEProblem(tracking_rhs!, tracking_start(), (0.0, 3.0))
    plain = NuriODE.BDFIntegrator(problem, BDF())
    recorded = NuriODE.BDFIntegrator(problem, BDF())
    state = zeros(2)
    while integrator_time(plain) < 3.0
        advance_step!(plain)
        advance_step!(recorded)
        @test NuriODE.record_slopes_pending(recorded)
        NuriODE.record_state!(state, recorded, integrator_time(recorded))
        @test integrator_time(plain) === integrator_time(recorded)
        @test plain.work.x == recorded.work.x
    end
end

@testset "우변을 풀지 못하면 보간한 값을 기록" begin
    fails = Ref(false)
    function failing_rhs!(dx, x, t)
        if fails[]
            throw(ConvergenceError("no solution"))
        end
        return tracking_rhs!(dx, x, t)
    end
    integrator = NuriODE.BDFIntegrator(ODEProblem(failing_rhs!, tracking_start(), (0.0, 3.0)), BDF())
    foreach(_ -> advance_step!(integrator), 1:5)
    t = integrator_time(integrator)
    fails[] = true
    @test NuriODE.record_state!(zeros(2), integrator, t) == interpolate_state!(zeros(2), integrator, t)
end
