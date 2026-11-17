# 해석 가능한 비선형식과 선 탐색 경계로 Newton 알고리즘의 순서를 검사한다.

function nonlinear_exception(callback)
    try
        callback()
    catch exception
        return exception
    end
    return nothing
end

@testset "Newton 생성자" begin
    solver = NewtonSolver()
    @test solver isa NonlinearSolver
    @test solver.absolute_tolerance == 1e-10
    @test solver.relative_tolerance == 1e-12
    @test solver.max_iterations == 50
    @test solver.max_halvings == 40
    for value in [-1.0, Inf, -Inf, NaN]
        @test_throws ArgumentError NewtonSolver(; absolute_tolerance=value)
        @test_throws ArgumentError NewtonSolver(; relative_tolerance=value)
    end
    @test_throws ArgumentError NewtonSolver(; absolute_tolerance=0, relative_tolerance=0)
    @test_throws ArgumentError NewtonSolver(; max_iterations=0)
    @test_throws ArgumentError NewtonSolver(; max_iterations=-1)
    @test_throws ArgumentError NewtonSolver(; max_halvings=-1)
    @test NewtonSolver(; absolute_tolerance=0).absolute_tolerance == 0
    @test NewtonSolver(; relative_tolerance=0).relative_tolerance == 0
    @test NewtonSolver(; max_halvings=0).max_halvings == 0
end

@testset "Newton 해와 입력 보존" begin
    residual = x -> [x[1]^2 - 2]
    jacobian = x -> reshape([2 * x[1]], 1, 1)
    x0 = [1.0]
    solution = solve_nonlinear(NewtonSolver(), residual, jacobian, x0)
    @test solution isa NonlinearSolution
    @test abs(solution.x[1] - sqrt(2)) <= 1e-15
    @test solution.iterations <= 6
    @test x0 == [1.0]
    solution = solve_nonlinear(NewtonSolver(), x -> [atan(x[1])],
        x -> reshape([1 / (1 + x[1]^2)], 1, 1), [10.0])
    @test abs(solution.x[1]) <= 1e-12
    @test solution.iterations <= 20
    solution = solve_nonlinear(NewtonSolver(),
        x -> [x[1]^2 + x[2]^2 - 4, x[1] - x[2]],
        x -> [2 * x[1] 2 * x[2]; 1.0 -1.0], [1.0, 0.5])
    @test maximum(abs.(solution.x .- sqrt(2))) <= 1e-14

    exception = nonlinear_exception() do
        solve_nonlinear(NewtonSolver(; max_iterations=3), residual, jacobian, x0)
    end
    @test exception isa ConvergenceError
    @test sprint(showerror, exception) == "Newton did not converge in 3 iterations"
    exception = nonlinear_exception() do
        solve_nonlinear(NewtonSolver(), x -> [x[1]^2 + 1],
            x -> reshape([-2 * x[1]], 1, 1), [1.0])
    end
    @test exception isa ConvergenceError
    @test sprint(showerror, exception) == "Newton line search failed after 40 halvings"
    exception = nonlinear_exception() do
        solve_nonlinear(NewtonSolver(), residual, jacobian, [-1.0]; admissible=x -> x[1] > 0)
    end
    @test exception isa ArgumentError
    @test exception.msg == "initial guess is not admissible"
    for value in [NaN, Inf, -Inf]
        exception = nonlinear_exception() do
            solve_nonlinear(NewtonSolver(), x -> [value], jacobian, x0)
        end
        @test exception isa ArgumentError
        @test exception.msg == "initial residual is not finite"
    end
    exception = nonlinear_exception() do
        solve_nonlinear(NewtonSolver(), residual, x -> zeros(1, 1), x0)
    end
    @test exception isa ArgumentError
    @test exception.msg == "singular matrix at pivot column 1"
end

@testset "Newton 수렴 검사와 선 탐색 경계" begin
    # 초기 잔차가 0이어도 일차방정식을 한 번 풀어 반복 횟수를 센다.
    solution = solve_nonlinear(NewtonSolver(), x -> copy(x), x -> ones(1, 1), [0.0])
    @test solution.iterations == 1
    @test solution.x == [0.0]
    # 작은 단계라도 x + Δ를 반환해야 한다. 이 경우 선 탐색 조건은 만족하지 않는다.
    solution = solve_nonlinear(NewtonSolver(; absolute_tolerance=1e-6),
        x -> [1e-7], x -> ones(1, 1), [1.0])
    @test solution.x == [1.0 - 1e-7]
    @test solution.iterations == 1
    solution = solve_nonlinear(NewtonSolver(; absolute_tolerance=0, relative_tolerance=1e-3),
        x -> [0.1], x -> ones(1, 1), [1000.0])
    @test solution.x == [999.9]
    @test solution.iterations == 1

    # Δ=-4이면 λ=1, 1/2는 Armijo 조건에 실패하고 λ=1/4에서 해 0에 닿는다.
    exception = nonlinear_exception() do
        solve_nonlinear(NewtonSolver(; max_halvings=1), x -> copy(x),
            x -> fill(0.25, 1, 1), [1.0])
    end
    @test exception isa ConvergenceError
    @test exception.msg == "Newton line search failed after 1 halvings"
    solution = solve_nonlinear(NewtonSolver(; max_halvings=2), x -> copy(x),
        x -> fill(0.25, 1, 1), [1.0])
    @test solution.x == [0.0]
    @test solution.iterations == 2
    solution = solve_nonlinear(NewtonSolver(; max_halvings=0), x -> copy(x),
        x -> ones(1, 1), [1.0])
    @test solution.x == [0.0]
    @test solution.iterations == 2

    # 잔차가 조금 줄어도 λ=1에서 1e-4 비율만큼 줄지 않으면 받아들이지 않는다.
    exception = nonlinear_exception() do
        solve_nonlinear(NewtonSolver(; max_halvings=0), x -> [1.0 - 5e-5 * x[1]],
            x -> fill(-1.0, 1, 1), [0.0])
    end
    @test exception isa ConvergenceError
    @test exception.msg == "Newton line search failed after 0 halvings"

    # 허용되지 않는 음수 시험점에서는 잔차를 평가하면 안 된다.
    evaluated_points = Float64[]
    function admissible_residual(x)
        @test x[1] >= 0
        push!(evaluated_points, x[1])
        return copy(x)
    end
    solution = solve_nonlinear(NewtonSolver(; max_halvings=2), admissible_residual,
        x -> fill(0.25, 1, 1), [1.0]; admissible=x -> x[1] >= 0)
    @test solution.x == [0.0]
    @test evaluated_points == [1.0, 0.0, 0.0]
    # 유한하지 않은 시험 잔차는 초기 잔차 오류 대신 단계 감소로 처리한다.
    solution = solve_nonlinear(NewtonSolver(; max_halvings=2),
        x -> [x[1] < 0 ? NaN : x[1]], x -> fill(0.25, 1, 1), [1.0])
    @test solution.x == [0.0]
end
