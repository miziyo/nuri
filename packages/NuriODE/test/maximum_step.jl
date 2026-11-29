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
