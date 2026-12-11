# 조화 진동자와 사건 문제에서 기록 보간의 정확도와 호출을 검증한다.

function record_oscillator_problem(rhs_calls, end_s)
    function oscillator!(dx, x, t)
        rhs_calls[] += 1
        dx[1] = x[2]
        dx[2] = -x[1]
        return nothing
    end
    return ODEProblem(oscillator!, [1.0, 0.0], (0.0, end_s))
end

function record_interpolation_allocations(y, integrator, t)
    NuriODE.record_state!(y, integrator, t)
    return @allocated NuriODE.record_state!(y, integrator, t)
end

@testset "DOPRI5 기록 보간" begin
    @testset "한 걸음의 관측 차수" begin
        problem = record_oscillator_problem(Ref(0), 1.0)
        dense_errors = Float64[]
        record_errors = Float64[]
        dense_state = zeros(2)
        record_state = zeros(2)
        for step_s in (0.1, 0.05, 0.025)
            method = DormandPrince(; relative_tolerance=1e-2, absolute_tolerance=1e-2, maximum_step_s=step_s)
            integrator = DormandPrinceIntegrator(problem, method)
            advance_step!(integrator)
            @test integrator.last_step_s == step_s
            dense_error = 0.0
            record_error = 0.0
            for sample_index in 1:99
                t = (sample_index / 100) * step_s
                exact_state = [cos(t), -sin(t)]
                dense_output!(dense_state, integrator, t)
                NuriODE.record_state!(record_state, integrator, t)
                dense_error = max(dense_error, maximum(abs, dense_state - exact_state))
                record_error = max(record_error, maximum(abs, record_state - exact_state))
            end
            @test record_error <= 0.1 * dense_error
            push!(dense_errors, dense_error)
            push!(record_errors, record_error)
        end
        dense_orders = log2.(dense_errors[1:2] ./ dense_errors[2:3])
        record_orders = log2.(record_errors[1:2] ./ record_errors[2:3])
        @test all(order -> 4.8 <= order <= 5.2, dense_orders)
        @test all(order -> order >= 5.8, record_orders)
        println("DOPRI5 한 걸음 보간 최대 오차 (4차): ", dense_errors, ", 관측 차수: ", dense_orders)
        println("DOPRI5 한 걸음 보간 최대 오차 (5차): ", record_errors, ", 관측 차수: ", record_orders)
    end

    @testset "걸음당 호출, 할당과 통계" begin
        rhs_calls = Ref(0)
        problem = record_oscillator_problem(rhs_calls, 1.0)
        step_s = 0.2
        method = DormandPrince(; relative_tolerance=1e-1, absolute_tolerance=1e-1, maximum_step_s=step_s)
        integrator = DormandPrinceIntegrator(problem, method)
        @test !NuriODE.record_slopes_pending(integrator)
        advance_step!(integrator)
        @test integrator.last_step_s == step_s
        @test NuriODE.record_slopes_pending(integrator)
        calls_before_recording = rhs_calls[]
        statistics_before_recording = NuriODE.dopri5_statistics(integrator)
        y = zeros(2)
        for sample_index in 1:10
            NuriODE.record_state!(y, integrator, (sample_index / 11) * step_s)
        end
        @test rhs_calls[] == calls_before_recording + 2
        statistics = NuriODE.dopri5_statistics(integrator)
        @test statistics.rhs_evaluations == statistics_before_recording.rhs_evaluations + 2
        @test !NuriODE.record_slopes_pending(integrator)
        @test record_interpolation_allocations(y, integrator, step_s / 2) == 0
        advance_step!(integrator)
        @test NuriODE.record_slopes_pending(integrator)
    end

    @testset "강성 걸음의 4차 보간" begin
        function stiff_decay!(dx, x, t)
            dx[1] = -1000.0 * (x[1] - cos(t))
            return nothing
        end
        problem = ODEProblem(stiff_decay!, [1.0], (0.0, 1.0))
        method = DormandPrince(; relative_tolerance=1e-3, absolute_tolerance=1e-6)
        integrator = DormandPrinceIntegrator(problem, method)
        dense_state = zeros(1)
        record_state = zeros(1)
        for step_index in 1:30
            advance_step!(integrator)
            estimate = NuriODE.dopri5_stiffness_estimate(integrator)
            t = integrator.previous_time_s + integrator.last_step_s / 2
            dense_output!(dense_state, integrator, t)
            NuriODE.record_state!(record_state, integrator, t)
            if step_index >= 10
                @test estimate > 0.5
            end
            if estimate > 0.5
                @test reinterpret(UInt64, record_state) == reinterpret(UInt64, dense_state)
            end
        end

        step_s = 0.1
        oscillator = record_oscillator_problem(Ref(0), 1.0)
        method = DormandPrince(; relative_tolerance=1e-2, absolute_tolerance=1e-2, maximum_step_s=step_s)
        integrator = DormandPrinceIntegrator(oscillator, method)
        advance_step!(integrator)
        # 회전 행렬 A는 ‖A v‖₂ = ‖v‖₂를 만족하므로 hρ = h다.
        @test integrator.last_step_s == step_s
        @test NuriODE.dopri5_stiffness_estimate(integrator) ≈ step_s rtol=1e-10 atol=0
    end

    @testset "기록이 걸음과 끝 상태에 미치는 영향" begin
        method = DormandPrince(; relative_tolerance=1e-8)
        recorded = DormandPrinceIntegrator(record_oscillator_problem(Ref(0), 10.0), method)
        unrecorded = DormandPrinceIntegrator(record_oscillator_problem(Ref(0), 10.0), method)
        y = zeros(2)
        while integrator_time(recorded) < 10.0
            left_s = integrator_time(recorded)
            advance_step!(recorded)
            advance_step!(unrecorded)
            right_s = integrator_time(recorded)
            for sample_index in 1:5
                t = left_s + (sample_index / 6) * (right_s - left_s)
                NuriODE.record_state!(y, recorded, t)
            end
            @test right_s === integrator_time(unrecorded)
            @test reinterpret(UInt64, recorded.state) == reinterpret(UInt64, unrecorded.state)
        end
        @test integrator_time(unrecorded) === 10.0
        @test recorded.steps == unrecorded.steps
    end

    @testset "기록 시각의 경계" begin
        problem = record_oscillator_problem(Ref(0), 1.0)
        integrator = DormandPrinceIntegrator(problem, DormandPrince())
        y = zeros(2)
        @test NuriODE.record_state!(y, integrator, first(problem.t_span)) === y
        @test y == problem.x0
        advance_step!(integrator)
        right_s = integrator_time(integrator)
        @test NuriODE.record_state!(y, integrator, right_s) == integrator.state
        outside_s = nextfloat(right_s)
        expected_error = ArgumentError("interpolation time $outside_s is outside the last step [0.0, $right_s]")
        @test_throws expected_error interpolate_state!(y, integrator, outside_s)
        @test_throws expected_error NuriODE.record_state!(y, integrator, outside_s)
    end

    @testset "사건 적분기의 기록" begin
        function noncrossing_guard!(guards, x, t)
            guards[1] = x[1] + 1.0
            return nothing
        end
        ode_problem = ODEProblem(exponential_decay_rhs!, [1.0], (0.0, 3.0))
        problem = EventProblem(ode_problem, StateEvents(noncrossing_guard!, [0]; terminal=[false]))
        dopri5 = DormandPrince(; relative_tolerance=1e-8, absolute_tolerance=1e-8)
        bdf = BDF(; relative_tolerance=1e-8, absolute_tolerance=1e-8)
        for method in (dopri5, bdf)
            integrator = EventIntegrator(problem, method)
            interpolated = zeros(1)
            recorded = zeros(1)
            interpolated_error = 0.0
            recorded_error = 0.0
            same_bits = true
            while integrator_time(integrator) < 3.0
                left_s = integrator_time(integrator)
                advance_step!(integrator)
                right_s = integrator_time(integrator)
                for sample_index in 1:19
                    t = left_s + (sample_index / 20) * (right_s - left_s)
                    interpolate_state!(interpolated, integrator, t)
                    NuriODE.record_state!(recorded, integrator, t)
                    exact = exp(-t)
                    interpolated_error = max(interpolated_error, abs(only(interpolated) - exact))
                    recorded_error = max(recorded_error, abs(only(recorded) - exact))
                    if only(interpolated) !== only(recorded)
                        same_bits = false
                    end
                end
            end
            @test isempty(integrator.events)
            if method isa DormandPrince
                @test recorded_error <= interpolated_error
                @test !same_bits
            else
                @test same_bits
            end
            println(typeof(method), " 사건 적분기 최대 보간 오차 (기존 → 기록): ",
                interpolated_error, " → ", recorded_error)
        end

        sawtooth = EventIntegrator(sawtooth_problem(), DormandPrince())
        while !event_pending(sawtooth)
            advance_step!(sawtooth)
        end
        event_s = integrator_time(sawtooth)
        advance_step!(sawtooth)
        @test !event_pending(sawtooth)
        @test integrator_time(sawtooth) === event_s
        @test NuriODE.record_state!(zeros(1), sawtooth, event_s) == interpolate_state!(zeros(1), sawtooth, event_s)
    end
end
