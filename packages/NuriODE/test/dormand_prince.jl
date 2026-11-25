# 5차 전진식, 밀집 출력, 목표 시각, 호출 및 메모리 통계를 검증한다.

@testset "DOPRI5 계수" begin
    @test abs(sum(NuriODE.DOPRI5_B) - 1) < 1e-14
    rows = (NuriODE.DOPRI5_A2, NuriODE.DOPRI5_A3, NuriODE.DOPRI5_A4,
        NuriODE.DOPRI5_A5, NuriODE.DOPRI5_A6)
    for (row, stage_fraction) in zip(rows, NuriODE.DOPRI5_C)
        @test abs(sum(row) - stage_fraction) / abs(stage_fraction) < 1e-14
    end
    # 기준이 0인 오차 가중치 합은 절대 차이로 검사한다.
    @test abs(sum(NuriODE.DOPRI5_E)) < 1e-14
end

function dopri5_decay_rhs!(dy, y, t)
    dy[1] = -y[1]
    return nothing
end

function dopri5_single_step(problem, step_s)
    # 느슨한 허용 오차를 써서 지정한 간격의 한 걸음을 받아들이게 한다.
    method = DormandPrince(; relative_tolerance=1.0, absolute_tolerance=1.0)
    integrator = DormandPrinceIntegrator(problem, method)
    integrator.step_s = step_s
    NuriODE.advance_dopri5_step!(integrator, last(problem.t_span))
    return integrator
end

@testset "DOPRI5 안정성 다항식" begin
    for lambda in (-0.5, -1.0, -2.0)
        function rhs!(dy, y, t)
            dy[1] = lambda * y[1]
            return nothing
        end
        problem = ODEProblem(rhs!, [1.0], (0.0, 1.0))
        integrator = dopri5_single_step(problem, 1.0)
        # z = λh에서 DOPRI5의 5차 가중합은 안정성 다항식 R(z)다.
        scaled_eigenvalue = lambda * 1.0
        reference = 1 + scaled_eigenvalue + scaled_eigenvalue^2 / 2 + scaled_eigenvalue^3 / 6 +
            scaled_eigenvalue^4 / 24 + scaled_eigenvalue^5 / 120 + scaled_eigenvalue^6 / 600
        @test integrator.time_s == 1.0
        @test abs(only(integrator.state) - reference) < 1e-14
    end
end

@testset "DOPRI5 밀집 출력의 다항식과 차수" begin
    function polynomial_rhs!(dy, y, t)
        dy[1] = 4 * t^3
        return nothing
    end
    problem = ODEProblem(polynomial_rhs!, [0.3^4], (0.3, 1.0))
    integrator = dopri5_single_step(problem, 0.7)
    @test integrator.time_s == 1.0
    @test abs(only(integrator.state) - 1.0) < 1e-14
    y = zeros(1)
    for theta in 0.0:0.05:1.0
        # θ = 0과 θ = 1도 포함하여 y(t) = t⁴와 비교한다.
        t = 0.3 + theta * 0.7
        @test dense_output!(y, integrator, t) === y
        @test abs(only(y) - t^4) < 1e-14
    end

    errors = Float64[]
    for step_s in (0.4, 0.2, 0.1, 0.05)
        problem = ODEProblem(dopri5_decay_rhs!, [1.0], (0.0, step_s))
        integrator = dopri5_single_step(problem, step_s)
        maximum_error = 0.0
        for theta in 0.0:0.01:1.0
            t = theta * step_s
            dense_output!(y, integrator, t)
            maximum_error = max(maximum_error, abs(only(y) - exp(-t)))
        end
        push!(errors, maximum_error)
    end
    # 간격을 반으로 줄였을 때의 최대 보간 오차 비를 검사한다.
    for i in 1:(length(errors) - 1)
        @test errors[i] / errors[i + 1] >= 24
    end
end

@testset "DOPRI5 재현성과 통계" begin
    calls = Ref(0)
    function counted_decay_rhs!(dy, y, t)
        calls[] += 1
        return dopri5_decay_rhs!(dy, y, t)
    end
    function unused_jacobian!(jacobian, y, t)
        error("DormandPrince must not evaluate the Jacobian")
    end
    problem = ODEProblem(counted_decay_rhs!, [1.0], (0.0, 10.0); jacobian! = unused_jacobian!)
    method = DormandPrince(; relative_tolerance=1e-8, absolute_tolerance=1e-10)
    solution = solve_ode(problem, method)
    @test solution.t[end] == 10.0
    @test abs(solution.x[1, end] - exp(-10.0)) < 1e-7
    @test solution.t[1] == 0.0
    @test solution.x[1, 1] == 1.0
    @test length(solution.t) == solution.statistics.steps + 1
    statistics = solution.statistics
    @test statistics.rhs_evaluations == 2 + 6 * (statistics.steps + statistics.failed_steps)
    @test statistics.rhs_evaluations == calls[]
    @test statistics.jacobian_evaluations == 0
    @test statistics.lu_factorizations == 0
    @test statistics.linear_solves == 0
    @test solution == solve_ode(problem, method)
end

@testset "DOPRI5 목표 시각과 밀집 출력 범위" begin
    problem = ODEProblem(dopri5_decay_rhs!, [1.0], (0.0, 10.0))
    method = DormandPrince(; relative_tolerance=1e-8, absolute_tolerance=1e-10)
    integrator = DormandPrinceIntegrator(problem, method, 1.0)
    y = zeros(1)
    @test_throws ArgumentError("dense output needs an accepted step") dense_output!(y, integrator, 0.0)
    for target_s in 1.0:10.0
        state = advance_dopri5_to!(integrator, target_s)
        @test integrator.time_s == target_s
        @test abs(only(state) - exp(-target_s)) < 1e-7
    end
    previous_s = integrator.previous_time_s
    current_s = integrator.time_s
    for outside_s in (prevfloat(previous_s), nextfloat(current_s))
        message = "dense output time $outside_s is outside the last step [$previous_s, $current_s]"
        @test_throws ArgumentError(message) dense_output!(y, integrator, outside_s)
    end
end

@testset "DOPRI5 끝 시각 반올림과 간격 제안" begin
    last_rhs_time_s = Ref(0.0)
    function zero_rhs!(dy, y, t)
        last_rhs_time_s[] = t
        dy[1] = 0.0
        return nothing
    end
    start_s = -0.1
    target_s = 0.2
    problem = ODEProblem(zero_rhs!, [1.0], (start_s, 1.0))
    # 뺄셈으로 구한 간격의 합이 목표를 1 ulp 넘는 사례에서 제안을 늘리거나 줄인다.
    @test start_s + (target_s - start_s) == nextfloat(target_s)
    for proposal_s in (0.299, 0.4)
        integrator = DormandPrinceIntegrator(problem, DormandPrince(), target_s)
        integrator.step_s = proposal_s
        advance_dopri5_to!(integrator, target_s)
        @test integrator.steps == 1
        @test integrator.last_step_s == target_s - start_s
        @test integrator.time_s == target_s
        @test last_rhs_time_s[] == target_s
        @test integrator.step_s == proposal_s
    end
end

@testset "DOPRI5 오류" begin
    for invalid in (0, -1, Inf, NaN, [1e-6])
        @test_throws ArgumentError("relative_tolerance must be a positive finite scalar") DormandPrince(;
            relative_tolerance=invalid)
        @test_throws ArgumentError("absolute_tolerance must be a positive finite scalar") DormandPrince(;
            absolute_tolerance=invalid)
    end
    problem = ODEProblem(dopri5_decay_rhs!, [1.0], (1.0, nextfloat(1.0)))
    @test_throws ConvergenceError("DormandPrince step size too small at t = 1.0") solve_ode(
        problem, DormandPrince())
end

function dopri5_advance_allocations()
    problem = ODEProblem(dopri5_decay_rhs!, [1.0], (0.0, 10.0))
    integrator = DormandPrinceIntegrator(problem, DormandPrince(), 1.0)
    advance_dopri5_to!(integrator, 1.0)
    return @allocated advance_dopri5_to!(integrator, 2.0)
end

@testset "DOPRI5 걸음의 메모리 할당" begin
    @test dopri5_advance_allocations() == 0
end
