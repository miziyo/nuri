# BDF의 차수 선택, 구조에 따른 Newton 풀이와 재보간을 검증한다.

using SparseArrays: SparseMatrixCSC, nzrange, rowvals, nonzeros, spzeros

include(joinpath(@__DIR__, "..", "..", "..", "benchmarks", "large_stiff_problems.jl"))

@testset "BDF 가변 차수" begin
    problem = ODEProblem(exponential_decay_rhs!, [1.0], (0.0, 5.0))
    for max_order in (5, 2)
        method = BDF(; order=max_order, relative_tolerance=1e-8)
        integrator = NuriODE.BDFIntegrator(problem, method)
        reached_order = integrator.q
        while integrator.time_s < last(problem.t_span)
            NuriODE.advance_bdf_step!(integrator, last(problem.t_span))
            reached_order = max(reached_order, integrator.q)
        end
        @test reached_order == max_order
        @test solve_ode(problem, method) == solve_ode(problem, method)
    end
end

@testset "BDF 최근 점만 쓰는 재보간" begin
    for q in 1:5
        polynomial(t) = 2 + (1 - t)^q
        nodes = 0.0:-1.0:-(q + 1)
        history = reshape(polynomial.(nodes), 1, :)
        # q+2번째 저장점에 오차를 넣어도 최근 q+1개의 보간에는 영향이 없다.
        history[end] += 100.0
        for ratio in (0.3, 2.5, 10.0)
            shifted = copy(history)
            NuriODE.reinterpolate_history!(shifted, similar(history), length(nodes), ratio, q)
            expected = reshape(polynomial.(nodes .* ratio), 1, :)
            @test maximum(abs, (shifted - expected) ./ expected) < 1e-12
        end
    end
end

@testset "BDF 희소 차분과 해석 야코비안" begin
    n = 10
    sparse_problem = heat2d_benchmark(n).problem
    dense_problem = ODEProblem(sparse_problem.rhs!, sparse_problem.x0, sparse_problem.t_span)
    method = BDF(; relative_tolerance=1e-6)
    banded = solve_ode(sparse_problem, method)
    dense = solve_ode(dense_problem, method)
    @test maximum(abs, (banded.x[:, end] - dense.x[:, end]) ./ dense.x[:, end]) < 1e-8
    @test banded.statistics.rhs_evaluations < dense.statistics.rhs_evaluations

    inverse_spacing_squared = 1 / (1 / (n + 1))^2
    function heat_jacobian!(jacobian::SparseMatrixCSC{Float64, Int}, x, t)
        @test all(iszero, nonzeros(jacobian))
        for column in axes(jacobian, 2)
            for index in nzrange(jacobian, column)
                row = rowvals(jacobian)[index]
                nonzeros(jacobian)[index] = row == column ? -4 * inverse_spacing_squared : inverse_spacing_squared
            end
        end
        return nothing
    end
    analytical_problem = ODEProblem(sparse_problem.rhs!, sparse_problem.x0, sparse_problem.t_span;
        jacobian! = heat_jacobian!, jacobian_pattern=sparse_problem.jacobian_pattern)
    analytical = solve_ode(analytical_problem, method)
    @test maximum(abs, (analytical.x[:, end] - banded.x[:, end]) ./ banded.x[:, end]) < 1e-8

    function changes_structure!(jacobian, x, t)
        jacobian[1, end] = 1.0
        return nothing
    end
    invalid_problem = ODEProblem(sparse_problem.rhs!, sparse_problem.x0, sparse_problem.t_span;
        jacobian! = changes_structure!, jacobian_pattern=sparse_problem.jacobian_pattern)
    @test_throws ArgumentError("jacobian! must keep the jacobian_pattern structure") solve_ode(invalid_problem, method)
end

@testset "BDF 희소 구조의 대각 자동 추가와 오류" begin
    @test_throws ArgumentError("variable_order must be true or false") BDF(; variable_order=1)
    message = "jacobian_pattern must be an N×N sparse matrix"
    @test_throws ArgumentError(message) ODEProblem(exponential_decay_rhs!, [1.0], (0.0, 1.0);
        jacobian_pattern=spzeros(2, 2))
    @test_throws ArgumentError(message) ODEProblem(exponential_decay_rhs!, [1.0], (0.0, 1.0);
        jacobian_pattern=zeros(1, 1))

    # 상태가 하나면 띠 배열의 높이도 1이므로 희소 J와 밀집 Newton 행렬을 쓴다.
    pattern = spzeros(1, 1)
    problem = ODEProblem(exponential_decay_rhs!, [1.0], (0.0, 1.0); jacobian_pattern=pattern)
    method = BDF()
    integrator = NuriODE.BDFIntegrator(problem, method)
    @test size(integrator.work.linear_system.coefficients) == (1, 1)
    @test nonzeros(integrator.work.jacobian.matrix) == [-1.0]
    @test isempty(nonzeros(pattern))
    dense_problem = ODEProblem(exponential_decay_rhs!, [1.0], (0.0, 1.0))
    @test solve_ode(problem, method) == solve_ode(dense_problem, method)
end
