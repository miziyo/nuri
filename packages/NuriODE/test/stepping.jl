# 한 걸음 API의 보간, 경계와 두 단계 종료 사건을 검증한다.

function check_decay_steps(problem, method, integrator, reference_interpolate!, tolerance)
    y = zeros(1)
    reference = similar(y)
    start_s, end_s = problem.t_span
    @test integrator_time(integrator) === start_s
    @test interpolate_state!(y, integrator, start_s) === y
    @test y == problem.x0
    @test_throws ArgumentError("interpolation time 0.1 is outside the last step [0.0, 0.0]") interpolate_state!(y, integrator, 0.1)

    # 걸음 수는 기록 시각을 따로 주지 않는 초기값 풀이와 비교한다.
    solution = solve_ode(problem, method)
    step_count = 0
    left_s = start_s
    while left_s < end_s
        @test advance_step!(integrator) === integrator
        right_s = integrator_time(integrator)
        step_count += 1

        # 중점에서는 기존 보간식, 끝점에서는 저장한 상태를 확인한다.
        midpoint_s = (left_s + right_s) / 2
        @test interpolate_state!(y, integrator, midpoint_s) === y
        @test y == reference_interpolate!(reference, integrator, midpoint_s)
        @test abs(only(y) - exp(-midpoint_s)) < tolerance
        interpolate_state!(y, integrator, right_s)
        @test right_s === solution.t[step_count + 1]
        @test y == solution.x[:, step_count + 1]
        @test abs(only(y) - exp(-right_s)) < tolerance
        left_s = right_s
    end
    @test integrator_time(integrator) === end_s
    @test step_count == solution.statistics.steps
    @test_throws ArgumentError("integrator is already at t_end") advance_step!(integrator)
    left_s = solution.t[end - 1]
    @test_throws ArgumentError("interpolation time 2.1 is outside the last step [$left_s, $end_s]") interpolate_state!(y, integrator, 2.1)
end

@testset "가변 간격 한 걸음과 보간" begin
    problem = ODEProblem(exponential_decay_rhs!, [1.0], (0.0, 2.0))
    dopri5 = DormandPrince(; relative_tolerance=1e-8, absolute_tolerance=1e-8)
    check_decay_steps(problem, dopri5, DormandPrinceIntegrator(problem, dopri5), dense_output!, 1e-7)
    bdf = BDF(; relative_tolerance=1e-8, absolute_tolerance=1e-8)
    check_decay_steps(problem, bdf, NuriODE.BDFIntegrator(problem, bdf), NuriODE.bdf_interpolate!, 1e-6)
    ndf = NDF(; relative_tolerance=1e-8, absolute_tolerance=1e-8)
    check_decay_steps(problem, ndf, NuriODE.BDFIntegrator(problem, ndf), NuriODE.bdf_interpolate!, 1e-6)
end

@testset "톱니의 사건 전 보간과 같은 시각의 재설정" begin
    for method in (DormandPrince(), BDF(), NDF())
        problem = sawtooth_problem()
        integrator = EventIntegrator(problem, method)
        solution = solve_events(problem, method)
        y = zeros(1)
        event_count = 0
        reset_s = 0.0
        @test !event_pending(integrator)
        @test interpolate_state!(y, integrator, reset_s) == [0.0]
        @test_throws ArgumentError("interpolation time 0.1 is outside the last step [0.0, 0.0]") interpolate_state!(y, integrator, 0.1)
        expected_times = (0.3, 0.6, 0.9)

        while integrator_time(integrator) < 1.0 || event_pending(integrator)
            left_s = integrator_time(integrator)
            @test advance_step!(integrator) === integrator
            if event_pending(integrator)
                event_count += 1
                event_s = integrator_time(integrator)
                @test abs(event_s - expected_times[event_count]) < 1e-13
                @test abs(only(interpolate_state!(y, integrator, event_s)) - 0.3) < 1e-12

                # 재설정 전의 해는 직전 재설정 시각부터 지난 시간이다.
                midpoint_s = (left_s + event_s) / 2
                interpolate_state!(y, integrator, midpoint_s)
                @test abs(only(y) - (midpoint_s - reset_s)) < 1e-12
                @test length(integrator.events) == event_count - 1
                @test_throws ArgumentError interpolate_state!(y, integrator, nextfloat(event_s))
                before_reset = integrator.statistics

                # 다음 호출은 상태만 바꾸므로 적분 걸음 통계도 그대로다.
                @test advance_step!(integrator) === integrator
                @test !event_pending(integrator)
                @test integrator_time(integrator) === event_s
                @test interpolate_state!(y, integrator, event_s) == [0.0]
                @test integrator.statistics == before_reset
                @test_throws ArgumentError interpolate_state!(y, integrator, prevfloat(event_s))
                reset_s = event_s
            end
        end
        @test event_count == 3
        @test length(integrator.events) == length(solution.events) == event_count
        for (record, reference) in zip(integrator.events, solution.events)
            @test record.time_s === reference.time_s
            @test record.index == reference.index
            @test record.terminal == reference.terminal
            @test record.state == reference.state
        end
        @test interpolate_state!(y, integrator, 1.0) == solution.x[:, end]
        @test integrator.statistics == solution.statistics
        @test integrator.restarts == solution.restarts
        @test integrator.guard_evaluations == solution.guard_evaluations
    end
end

@testset "끝 시각에 대기 중인 종료 사건" begin
    function end_guard!(guards, x, t)
        guards[1] = t - 1.0
        return nothing
    end
    function reset_at_end!(x, t, indices)
        x[1] = 2.0
        return nothing
    end
    problem = ODEProblem(event_zero_rhs!, [1.0], (0.0, 1.0))
    events = StateEvents(end_guard!, [1]; affect! = reset_at_end!)
    event_problem = EventProblem(problem, events)
    y = zeros(1)
    for method in (DormandPrince(), BDF(), NDF())
        integrator = EventIntegrator(event_problem, method)
        while integrator_time(integrator) < 1.0
            advance_step!(integrator)
        end
        @test event_pending(integrator)
        @test interpolate_state!(y, integrator, 1.0) == [1.0]
        @test advance_step!(integrator) === integrator
        @test integrator_time(integrator) === 1.0
        @test !event_pending(integrator)
        @test interpolate_state!(y, integrator, 1.0) == [2.0]
        @test_throws ArgumentError("integrator is already at t_end") advance_step!(integrator)
    end

    # 목표 시각 API도 한 걸음 API가 남긴 사건을 같은 시각에서 적용한다.
    integrator = EventIntegrator(event_problem, DormandPrince(), 1.0)
    while integrator_time(integrator) < 1.0
        advance_step!(integrator)
    end
    @test event_pending(integrator)
    @test advance_events_to!(integrator, 1.0) == [2.0]
    @test !event_pending(integrator)
end

@testset "같은 시각의 종료·관찰 사건과 다음 걸음의 사건" begin
    function separate_guards!(guards, x, t)
        guards[1] = t - 0.25
        guards[2] = t - 0.25
        guards[3] = t - 0.75
        return nothing
    end

    function mark_event!(x, t, indices)
        x[1] += length(indices)
        return nothing
    end

    problem = ODEProblem(event_zero_rhs!, [0.0], (0.0, 1.0))
    events = StateEvents(separate_guards!, [1, 1, 1]; terminal=[true, false, true], affect! = mark_event!)
    for method in (DormandPrince(), BDF(), NDF())
        integrator = EventIntegrator(EventProblem(problem, events), method)
        for expected in (1, 3)
            while !event_pending(integrator)
                advance_step!(integrator)
            end
            @test [event_pending(integrator, i) for i in 1:3] == [i == expected for i in 1:3]
            advance_step!(integrator)
            @test !event_pending(integrator)
            @test !any(i -> event_pending(integrator, i), 1:3)
        end
        @test integrator.state == [2.0]
    end
end
