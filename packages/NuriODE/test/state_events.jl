# 감시 함수의 방향, 상태 재설정, 보간과 재시작 통계를 검증한다.

using NuriODE
using NuriCore: ConvergenceError
using Test

struct FixedEventTestMethod <: ODEMethod end

function event_unit_rhs!(dx, x, t)
    dx[1] = 1.0
    return nothing
end

function event_zero_rhs!(dx, x, t)
    fill!(dx, 0.0)
    return nothing
end

function sawtooth_problem(threshold=0.3; max_events=100_000)
    function guards!(g, x, t)
        g[1] = x[1] - threshold
        return nothing
    end
    function affect!(x, t, indices)
        x[1] = 0.0
        return nothing
    end
    problem = ODEProblem(event_unit_rhs!, [0.0], (0.0, 1.0))
    return EventProblem(problem, StateEvents(guards!, [1]; affect!, max_events))
end

@testset "톱니와 재시작 통계" begin
    for method in (DormandPrince(), BDF(), NDF())
        result = solve_events(sawtooth_problem(), method)
        @test length(result.events) == 3
        @test [event.time_s for event in result.events] ≈ [0.3, 0.6, 0.9] atol=1e-13 rtol=0
        @test result.restarts == 3
        @test abs(result.x[1, end] - 0.1) < 1e-13
        @test result.t[end] == 1.0
        for event in result.events
            @test abs(event.state[1] - 0.3) < 1e-13
            @test result.x[1, findfirst(==(event.time_s), result.t)] == 0.0
        end
        @test result.statistics.steps > 0
        @test result.guard_evaluations > 0
        if method isa DormandPrince
            statistics = result.statistics
            @test statistics.rhs_evaluations == 2 * (result.restarts + 1) +
                6 * (statistics.steps + statistics.failed_steps)
        end
    end
end

function event_ball_problem(x0_m, v0_m_s, end_s)
    function rhs!(dx, x, t)
        dx[1] = x[2]
        dx[2] = -9.81
        return nothing
    end
    function guards!(g, x, t)
        g[1] = x[1]
        return nothing
    end
    function affect!(x, t, indices)
        x[1] = 0.0
        x[2] = -0.9 * x[2]
        return nothing
    end
    problem = ODEProblem(rhs!, [x0_m, v0_m_s], (0.0, end_s))
    return EventProblem(problem, StateEvents(guards!, [-1]; affect!))
end

@testset "튀는 공의 해석해와 짧은 비행" begin
    problem = event_ball_problem(10.0, 0.0, 20.0)
    method = DormandPrince(; relative_tolerance=1e-6, absolute_tolerance=1e-6)
    result = solve_events(problem, method)
    @test length(result.events) >= 10
    for n in 1:10
        # 첫 낙하 뒤에는 반발 계수 0.9의 등비급수로 비행 시간이 줄어든다.
        expected_s = sqrt(2 * 10.0 / 9.81) * (-1 + 2 * sum(0.9^i for i in 0:(n - 1)))
        @test abs(result.events[n].time_s - expected_s) < 1e-11
    end

    v0_m_s = 1e-9
    short_problem = event_ball_problem(0.0, v0_m_s, 1.0)
    method = DormandPrince(; relative_tolerance=1e-3, absolute_tolerance=1e-3)
    first_solver = DormandPrinceIntegrator(short_problem.problem, method)
    # 같은 높이로 돌아오는 비행 시간은 2v₀/g다.
    flight_s = 2 * v0_m_s / 9.81
    NuriODE.advance_dopri5_step!(first_solver, 1.0)
    @test first_solver.last_step_s > flight_s
    integrator = EventIntegrator(short_problem, method)
    NuriODE.advance_event_step!(integrator, 1.0)
    @test length(integrator.events) == 1
    @test abs(only(integrator.events).time_s - flight_s) / flight_s < 1e-6
end

@testset "방향과 초기 영점" begin
    function cosine_rhs!(dx, x, t)
        dx[1] = cos(t)
        return nothing
    end
    function same_guard!(g, x, t)
        fill!(g, x[1])
        return nothing
    end
    problem = ODEProblem(cosine_rhs!, [0.0], (0.0, 10.0))
    events = StateEvents(same_guard!, [1, -1, 0]; terminal=fill(false, 3))
    method = DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-10)
    result = solve_events(EventProblem(problem, events), method)
    for (index, expected) in enumerate(([2π], [π, 3π], [π, 2π, 3π]))
        actual = [event.time_s for event in result.events if event.index == index]
        @test actual ≈ expected atol=1e-8 rtol=0
    end
end

@testset "종료와 비종료 사건의 순서" begin
    function guards!(g, x, t)
        g[1] = t - 0.2
        g[2] = t - 0.4
        g[3] = t - 0.3
        return nothing
    end
    function ignore_event!(x, t, indices)
        return nothing
    end
    observed = Int[]
    function observe!(x, t, index)
        push!(observed, index)
        x[1] = -1.0
        return nothing
    end
    problem = ODEProblem(event_zero_rhs!, [1.0], (0.0, 1.0))
    events = StateEvents(guards!, [1, 1, 1]; terminal=[false, true, false],
        affect! = ignore_event!, observe!)
    result = solve_events(EventProblem(problem, events), DormandPrince())
    @test [event.index for event in result.events] == [1, 3, 2]
    @test [event.time_s for event in result.events] ≈ [0.2, 0.3, 0.4] atol=1e-14 rtol=0
    @test observed == [1, 3]
    @test all(==(1.0), result.x)
    @test all(event -> event.state == [1.0], result.events)
end

@testset "동시 사건과 목표 시각의 재설정" begin
    function guards!(g, x, t)
        g[1] = t - 0.5
        g[2] = 2 * (t - 0.5)
        return nothing
    end
    applied = Vector{Int}[]
    function affect!(x, t, indices)
        push!(applied, copy(indices))
        x[1] = 2.0
        return nothing
    end
    problem = ODEProblem(event_zero_rhs!, [1.0], (0.0, 1.0))
    events = StateEvents(guards!, [1, 1]; affect!)
    integrator = EventIntegrator(EventProblem(problem, events), DormandPrince(), 0.5)
    @test advance_events_to!(integrator, 0.5) == [2.0]
    @test integrator.time_s == 0.5
    @test applied == [[1, 2]]
    @test integrator.restarts == 1
    @test [event.index for event in integrator.events] == [1, 2]
    @test all(event -> event.state == [1.0], integrator.events)
    @test advance_events_to!(integrator, 1.0) == [2.0]
end

@testset "BDF 기록 보간" begin
    problem = ODEProblem(event_unit_rhs!, [0.0], (0.0, 1.0))
    integrator = NuriODE.BDFIntegrator(problem, BDF())
    result = zeros(1)
    @test_throws ArgumentError("BDF interpolation needs an accepted step") NuriODE.bdf_interpolate!(result, integrator, 0.0)
    NuriODE.advance_bdf_step!(integrator, 1.0)
    for t in range(0.0, integrator.time_s; length=11)
        NuriODE.bdf_interpolate!(result, integrator, t)
        @test abs(result[1] - t) < 1e-14
    end
    t = nextfloat(integrator.time_s)
    @test_throws ArgumentError("BDF interpolation time $t is outside the last step [t_prev, t_now]") NuriODE.bdf_interpolate!(result, integrator, t)
end

@testset "사건 상한과 잘못된 인자" begin
    problem = sawtooth_problem(1e-3; max_events=10)
    @test_throws ConvergenceError("too many events: more than 10 terminal events") solve_events(problem, DormandPrince())
    @test_throws ArgumentError("event directions must be -1, 0 or 1") StateEvents(nothing, [2])
    @test_throws ArgumentError("terminal must have one entry per guard") StateEvents(nothing, [1]; terminal=Bool[])
    @test_throws ArgumentError("terminal events need affect!") StateEvents(nothing, [1])
    @test_throws ArgumentError("events need at least one guard") StateEvents(nothing, Int[])
    @test_throws ArgumentError("state events need method DormandPrince, BDF or NDF; fixed-step methods handle events in NuriSystem.simulate") solve_events(problem, FixedEventTestMethod())
end

@testset "기록 격자의 목표 시각" begin
    method = DormandPrince()
    result = solve_events(sawtooth_problem(), method)
    integrator = EventIntegrator(sawtooth_problem(), method, 0.25)
    for stop_s in (0.25, 0.5, 0.75, 1.0)
        advance_events_to!(integrator, stop_s)
        @test integrator.time_s == stop_s
    end
    @test [event.time_s for event in integrator.events] ≈
        [event.time_s for event in result.events] atol=1e-13 rtol=0
end

@testset "정확히 0에서 커지는 감시 함수" begin
    @test NuriODE.before_crossing(0.0, 1) == -nextfloat(0.0)
    @test NuriODE.before_crossing(-0.0, -1) == nextfloat(0.0)
    @test NuriODE.before_crossing(0.0, 0) == 0
    @test NuriODE.before_crossing(-2.0, 1) == -2

    # x' = max(t − 0.5, 0): 감시 함수 x는 0.5 s까지 정확히 0이고 그 뒤 커진다. x = 1e-3이 되는 시각도 함께 찾는다.
    function late_start_rhs!(dx, x, t)
        dx[1] = max(t - 0.5, 0.0)
        return nothing
    end
    for (method, start_s) in ((DormandPrince, 0.0), (BDF, 0.0), (NDF, 0.0), (DormandPrince, 0.5), (BDF, 0.5), (NDF, 0.5))
        function late_start_guards!(g, x, t)
            g[1] = NuriODE.before_crossing(x[1], 1)
            g[2] = x[1] - 1e-3
            return nothing
        end
        problem = ODEProblem(late_start_rhs!, [0.0], (start_s, 1.0))
        events = StateEvents(late_start_guards!, [1, 1]; terminal=[false, false])
        result = solve_events(EventProblem(problem, events), method(; relative_tolerance=1e-9, absolute_tolerance=1e-12))
        @test [event.index for event in result.events] == [1, 2]
        @test abs(result.events[1].time_s - 0.5) <= 1e-3
        @test result.events[2].time_s ≈ 0.5 + sqrt(2e-3) atol=1e-7
    end

    # x' = ∓1: 0에서 떨어지거나 커지는 감시 함수의 사건 시각은 출발 시각이다.
    for method in (DormandPrince(), BDF(), NDF()), direction in (-1, 1)
        function leaving_rhs!(dx, x, t)
            dx[1] = direction
            return nothing
        end
        leaving_guards!(g, x, t) = (g[1] = NuriODE.before_crossing(x[1], direction); nothing)
        events = StateEvents(leaving_guards!, [direction]; terminal=[false])
        result = solve_events(EventProblem(ODEProblem(leaving_rhs!, [0.0], (0.0, 1.0)), events), method)
        @test length(result.events) == 1
        @test result.events[1].time_s <= 1e-12
    end
end
