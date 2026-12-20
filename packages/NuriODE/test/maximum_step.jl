# 걸음 상한이 적응 간격과 방법 복사에 적용되는지 검증한다.

@testset "027a. 가변 간격 방법의 걸음 상한" begin
    @test_throws ArgumentError DormandPrince(; maximum_step_s=0)
    @test_throws ArgumentError BDF(; maximum_step_s=NaN)
    @test_throws ArgumentError NDF(; maximum_step_s=-1)

    problem = ODEProblem(exponential_decay_rhs!, [1.0], (0.0, 1.0))
    for method_type in (DormandPrince, BDF, NDF)
        result = solve_ode(problem, method_type(; maximum_step_s=0.05))
        @test result.statistics.steps >= 20
        @test maximum(diff(result.t)) <= 0.05 + eps(1.0)
        @test solve_ode(problem, method_type(; maximum_step_s=Inf)) == solve_ode(problem, method_type())
    end

    # 상한과 종료 시각의 차이가 1 ulp면 한 걸음으로는 상한을 지킬 수 없다.
    function constant_slope!(dx, x, t)
        dx[1] = 1.0
        return nothing
    end
    cap_s = 1e-6
    end_s = nextfloat(cap_s)
    short_problem = ODEProblem(constant_slope!, [0.0], (0.0, end_s))
    for method_type in (DormandPrince, BDF, NDF)
        result = solve_ode(short_problem, method_type(; maximum_step_s=cap_s))
        @test last(result.t) == end_s
        @test maximum(diff(result.t)) <= cap_s
    end

    explicit = DormandPrince(; relative_tolerance=1e-8, absolute_tolerance=1e-11, maximum_step_s=0.1)
    @test with_maximum_step(explicit, 0.2) == explicit
    @test with_maximum_step(explicit, 0.05) ==
        DormandPrince(; relative_tolerance=1e-8, absolute_tolerance=1e-11, maximum_step_s=0.05)
    for method_type in (BDF, NDF)
        method = method_type(; order=4, variable_order=false, relative_tolerance=1e-8,
            absolute_tolerance=1e-11, maximum_step_s=0.1)
        @test with_maximum_step(method, Inf) == method
        @test with_maximum_step(method, 0.05) ==
            method_type(; order=4, variable_order=false, relative_tolerance=1e-8,
                absolute_tolerance=1e-11, maximum_step_s=0.05)
    end
end

@testset "종료 직전 사건과 짧은 마지막 간격" begin
    function unit_rate!(dx, x, t)
        dx[1] = 1.0
        return nothing
    end
    # 사건 시각에 상태를 0으로 재설정한다. 남은 구간의 적분값을 직접 확인한다.
    function clear_state!(x, t, indices)
        x[1] = 0.0
        return nothing
    end
    problem = ODEProblem(unit_rate!, [0.0], (0.0, 1.0))
    for make in (DormandPrince, BDF, NDF)
        method = make()
        function midpoint!(g, x, t)
            g[1] = t - 0.5
            return nothing
        end
        midway = EventProblem(problem, StateEvents(midpoint!, [1]; affect! = clear_state!))
        for count in (1, 4, 9)
            goal = nextfloat(0.5, count)
            integrator = EventIntegrator(midway, method)
            advance_events_to!(integrator, 0.5)
            @test length(integrator.events) == 1
            @test integrator.pending_restart
            after = advance_events_to!(integrator, goal)
            @test integrator.time_s == goal
            @test only(after) ≈ goal - 0.5 rtol=1e-12 atol=0
            @test length(integrator.events) == 1
            short = ODEProblem(unit_rate!, [0.0], (0.5, goal))
            @test_throws ConvergenceError solve_ode(short, method)
        end
        # 끝에서 18 ulp 앞에 불연속이 있는 재시작에서도 상태를 건너뛰지 않는다.
        function guard!(g, x, t)
            g[1] = t - prevfloat(1.0, 18)
            return nothing
        end
        events = StateEvents(guard!, [1]; affect! = clear_state!)
        solution = solve_events(EventProblem(problem, events), method)
        @test length(solution.events) == 1
        @test solution.t[end] == 1.0
        @test solution.t[end - 1] == only(solution.events).time_s < 1.0
        @test solution.x[1, end - 1] == 0
        @test solution.x[1, end] ≈ 1.0 - solution.t[end - 1] rtol=1e-12 atol=0
        # 목표가 멀거나 걸음 상한이 더 작은 경우의 전진 불능 검사는 유지한다.
        ordinary = ODEProblem(unit_rate!, [0.0], (1.0, 2.0))
        @test_throws ConvergenceError solve_ode(ordinary, make(; maximum_step_s=eps(1.0) / 4))
        short = ODEProblem(unit_rate!, [0.0], (prevfloat(1.0, 4), 1.0))
        @test_throws ConvergenceError solve_ode(short, make(; maximum_step_s=eps(1.0) / 4))
    end
end
