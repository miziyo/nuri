# BDF의 계수, 재보간, 초기값 풀이와 오류 경로를 검증한다.

using Test
using NuriCore: ConvergenceError
using NuriODE

@testset "BDF 미분·예측 계수와 재보간" begin
    exact_coefficients = ([1, -1], [3/2, -2, 1/2], [11/6, -3, 3/2, -1/3],
        [25/12, -4, 3, -4/3, 1/4], [137/60, -5, 5, -10/3, 5/4, -1/5])
    for q in eachindex(exact_coefficients)
        exact = exact_coefficients[q]
        numerical = NuriODE.bdf_coefficients(q)
        @test maximum(abs, (numerical - exact) ./ exact) < 1e-14
        prediction = [(-1)^i * binomial(q + 1, i + 1) for i in 0:q]
        @test maximum(abs, (NuriODE.predictor_coefficients(q) - prediction) ./ prediction) < 1e-14

        # 차수 q인 두 다항식을 간격 1의 마디에서 작은 간격과 큰 간격으로 옮긴다.
        first_polynomial(t) = 2 + t + (-t)^q
        second_polynomial(t) = 1 + (1 - t)^q
        old_nodes = 0.0:-1.0:-q
        history = [first_polynomial.(old_nodes)'; second_polynomial.(old_nodes)']
        for ratio in (0.3, 1.75)
            shifted = copy(history)
            NuriODE.reinterpolate_history!(shifted, similar(history), q + 1, ratio)
            nodes = -(0:q) .* ratio
            exact_history = [first_polynomial.(nodes)'; second_polynomial.(nodes)']
            @test maximum(abs, (shifted - exact_history) ./ exact_history) < 1e-12
            @test shifted[:, 1] == history[:, 1]
        end
    end
end

function exponential_decay_rhs!(dx, x, t)
    dx[1] = -x[1]
    return nothing
end

function exponential_decay_jacobian!(jacobian, x, t)
    jacobian[1, 1] = -1.0
    return nothing
end

@testset "BDF 초기값 해와 통계" begin
    x0 = [1.0]
    method = BDF(; relative_tolerance=1e-8, absolute_tolerance=1e-10)
    problem = ODEProblem(exponential_decay_rhs!, x0, (0.0, 1.0))
    result = solve_ode(problem, method)
    repeated = solve_ode(problem, method)
    @test result == repeated
    @test hash(result) == hash(repeated)
    @test result.t[1] == 0.0
    @test result.t[end] == 1.0
    @test all(>(0.0), diff(result.t))
    @test size(result.x) == (1, length(result.t))
    @test result.x[:, 1] == x0 == problem.x0 == [1.0]
    @test result.statistics.steps == length(result.t) - 1
    @test abs(result.x[1, end] - exp(-1.0)) < 1e-6

    exact_jacobian = ODEProblem(exponential_decay_rhs!, x0, (0.0, 1.0);
        jacobian! = exponential_decay_jacobian!)
    analytical = solve_ode(exact_jacobian, method)
    @test abs(analytical.x[1, end] - exp(-1.0)) < 1e-6
    @test analytical.statistics.rhs_evaluations < result.statistics.rhs_evaluations
    @test analytical.statistics.rhs_evaluations == analytical.statistics.linear_solves + 2
end

@testset "BDF 잘못된 입력과 간격 하한" begin
    for order in (0, 6, 2.5)
        @test_throws ArgumentError BDF(; order)
    end
    for tolerance in (0.0, -1.0, Inf, NaN, [1e-6])
        @test_throws ArgumentError BDF(; relative_tolerance=tolerance)
        @test_throws ArgumentError BDF(; absolute_tolerance=tolerance)
    end
    for t_span in ((1.0, 1.0), (1.0, 0.0), (0.0, Inf), (-Inf, 1.0), (0.0, NaN))
        @test_throws ArgumentError ODEProblem(exponential_decay_rhs!, [1.0], t_span)
    end
    function oversized_jacobian!(jacobian, x, t)
        jacobian .= [1.0 2.0; 3.0 4.0]
        return nothing
    end
    wrong_dimensions = ODEProblem(exponential_decay_rhs!, [1.0], (0.0, 1.0);
        jacobian! = oversized_jacobian!)
    @test_throws ArgumentError solve_ode(wrong_dimensions, BDF())

    function diverging_rhs!(dx, x, t)
        dx[1] = x[1]^2
        return nothing
    end
    diverging = ODEProblem(diverging_rhs!, [1.0], (0.0, 2.0))
    @test_throws ConvergenceError solve_ode(diverging, BDF())
end

include("sparse_bdf.jl")
include("ndf.jl")
include("bdf_difference_form.jl")
include("dormand_prince.jl")
include("state_events.jl")
include("event_location.jl")
include("stepping.jl")
include("dormand_prince_record.jl")
include("bdf_record.jl")
include("maximum_step.jl")
include("auto_scale_tolerance.jl")
include("state_constraints.jl")
include("stiff_start.jl")
