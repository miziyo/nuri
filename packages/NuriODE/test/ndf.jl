# NDF의 보정 계수, 한 걸음, 가변 차수 풀이와 인자 검사를 확인한다.

@testset "BDF·NDF의 Newton 계수와 오차 상수" begin
    harmonics = (1, 3 / 2, 11 / 6, 25 / 12, 137 / 60)
    ndf_kappas = (-0.1850, -1 / 9, -0.0823, -0.0415, 0.0)
    problem = ODEProblem(exponential_decay_rhs!, [1.0], (0.0, 1.0))
    for method in (BDF(), NDF())
        integrator = NuriODE.BDFIntegrator(problem, method)
        for q in 1:5
            gamma = harmonics[q]
            kappa = method isa NDF ? ndf_kappas[q] : 0.0
            @test NuriODE.bdf_kappa(method, q) == kappa
            leading = NuriODE.bdf_leading_coefficient(integrator.coefficients[q][1],
                integrator.kappa_gamma[q])
            expected_leading = (1 - kappa) * gamma
            @test abs(leading - expected_leading) / expected_leading < 1e-14
            error_constant = integrator.error_scales[q] / (q + 1)
            expected_constant = kappa * gamma + 1 / (q + 1)
            @test abs(error_constant - expected_constant) / expected_constant < 1e-14
        end
    end
end

@testset "NDF 한 걸음의 닫힌 식" begin
    lambda_per_s = -3.0
    function linear_rhs!(dx, x, t)
        dx[1] = lambda_per_s * x[1]
        return nothing
    end
    function linear_jacobian!(jacobian, x, t)
        jacobian[1, 1] = lambda_per_s
        return nothing
    end
    problem = ODEProblem(linear_rhs!, [1.0], (0.0, 10.0); jacobian! = linear_jacobian!)
    method = NDF(; relative_tolerance=0.1, absolute_tolerance=0.1)
    integrator = NuriODE.BDFIntegrator(problem, method)
    integrator.history[1, 1] = 1.0
    integrator.history[1, 2] = 1.2
    integrator.step_s = 0.1
    integrator.q = 1

    NuriODE.advance_bdf_step!(integrator, last(problem.t_span))
    predictor = 2 * 1.0 - 1.2
    kappa = -0.1850
    expected = (1.0 - kappa * predictor) / (1 - kappa - 0.1 * lambda_per_s)
    @test abs(integrator.history[1, 1] - expected) / abs(expected) < 1e-12
    @test integrator.time_s == 0.1
    @test integrator.steps == 1
    @test integrator.failed_steps == 0
end

@testset "NDF 수렴과 가변 차수" begin
    problem = ODEProblem(exponential_decay_rhs!, [1.0], (0.0, 5.0))
    method = NDF(; relative_tolerance=1e-8, absolute_tolerance=1e-10)
    result = solve_ode(problem, method)
    @test abs(result.x[1, end] - exp(-5.0)) < 1e-6
    @test result == solve_ode(problem, method)

    integrator = NuriODE.BDFIntegrator(problem, method)
    reached_order = integrator.q
    while integrator.time_s < last(problem.t_span)
        NuriODE.advance_bdf_step!(integrator, last(problem.t_span))
        reached_order = max(reached_order, integrator.q)
    end
    @test reached_order == 5
end

@testset "NDF와 BDF의 인자 오류 메시지" begin
    for method_type in (BDF, NDF)
        for order in (0, 6, 2.5)
            @test_throws ArgumentError("order must be an integer from 1 to 5") method_type(; order)
        end
        @test_throws ArgumentError("variable_order must be true or false") method_type(; variable_order=1)
        for tolerance in (0.0, -1.0, Inf, NaN, [1e-6])
            @test_throws ArgumentError("relative_tolerance must be a positive finite scalar") method_type(;
                relative_tolerance=tolerance)
            @test_throws ArgumentError("absolute_tolerance must be a positive finite scalar") method_type(;
                absolute_tolerance=tolerance)
        end
    end
end
