# 시간 상수가 아주 짧은 문제의 첫 걸음과 걸음의 하한을 검증한다.

@testset "시간 상수가 짧은 문제의 시작" begin
    # 빠른 증폭기 x' = λ (g − x)와 느린 상태 y' = k (x − y)
    gain, slow_rate_1_s = 0.5, 1e3
    exact_fast(rate, t) = -gain * expm1(-rate * t)
    exact_slow(rate, t) = gain * (-expm1(-slow_rate_1_s * t) - slow_rate_1_s * (exp(-slow_rate_1_s * t) - exp(-rate * t)) / (rate - slow_rate_1_s))
    function amplifier(rate, start_s, duration_s)
        function rhs!(derivative, state, t)
            derivative[1] = rate * (gain - state[1])
            derivative[2] = slow_rate_1_s * (state[1] - state[2])
            return nothing
        end
        return ODEProblem(rhs!, [0.0, 0.0], (start_s, start_s + duration_s))
    end
    function solution_first_step(problem, method, rtol)
        solution = solve_ode(problem, method(; relative_tolerance=rtol, absolute_tolerance=rtol))
        return solution.t[2] - solution.t[1]
    end
    for method in (BDF, NDF), rate in (2pi * 1.5e9, 1e12, 1e15), rtol in (1e-7, 1e-9, 1e-11)
        # 빠른 변화가 한창일 때와, 그보다 훨씬 뒤
        for duration_s in (1 / rate, 1e-3)
            solution = solve_ode(amplifier(rate, 0.0, duration_s), method(; relative_tolerance=rtol, absolute_tolerance=rtol))
            @test solution.x[1, end] ≈ exact_fast(rate, duration_s) atol = 100 * rtol
            @test solution.x[2, end] ≈ exact_slow(rate, duration_s) atol = 100 * rtol
        end
        @test solution_first_step(amplifier(rate, 0.0, 1e-3), method, rtol) ≈ sqrt(0.01 * rtol / gain) / rate rtol = 1e-6
    end
    # t > 0에서 시작하면 첫 걸음이 시각의 반올림보다 작아지지 않는다.
    for start_s in (1e-6, 1e-3, 1.0)
        solution = solve_ode(amplifier(1e10, start_s, 1e-3), BDF(; relative_tolerance=1e-9, absolute_tolerance=1e-9))
        @test solution.t[2] - solution.t[1] >= 15 * eps(start_s)
        @test solution.x[1, end] ≈ gain atol = 1e-8
        @test solution.x[2, end] ≈ exact_slow(1e10, 1e-3) atol = 1e-7
    end
end

@testset "풀 수 없는 문제는 여전히 멈춘다" begin
    # x' = x², x(0) = 1은 t = 1에서 무한대가 된다.
    growing!(derivative, state, t) = (derivative[1] = state[1]^2; nothing)
    for method in (BDF, NDF)
        @test_throws ConvergenceError solve_ode(ODEProblem(growing!, [1.0], (0.0, 2.0)), method(; relative_tolerance=1e-7, absolute_tolerance=1e-7))
    end
    # 우변이 처음 상태에서만 정의되면 Newton이 어떤 걸음에서도 수렴하지 않는다. 걸음이 0에 가까워져도 끝없이 돌지 않는다.
    jumping!(derivative, state, t) = (derivative[1] = t == 0 ? 1.0 : NaN; nothing)
    @test_throws ConvergenceError solve_ode(ODEProblem(jumping!, [0.0], (0.0, 1.0)), BDF())
end

@testset "시작 시험점에서 우변이 실패해도 간격을 줄여 시작한다" begin
    # x' = λ (1 − x). 물리 범위 |x| ≤ 2 밖에서는 회로망의 대수 풀이처럼 우변이 실패한다.
    rate = 1e12
    function limited!(derivative, state, t)
        if abs(state[1]) > 2
            throw(ConvergenceError("state outside the physical range"))
        end
        derivative[1] = rate * (1 - state[1])
        return nothing
    end
    # 범위 밖에서 오류 대신 유한하지 않은 값을 주는 우변
    function overflowing!(derivative, state, t)
        derivative[1] = abs(state[1]) > 2 ? NaN : rate * (1 - state[1])
        return nothing
    end
    for method in (BDF, NDF, DormandPrince), rhs! in (limited!, overflowing!), start_s in (0.0, 1e-3)
        problem = ODEProblem(rhs!, [0.0], (start_s, start_s + 2e-12))
        solution = solve_ode(problem, method(; relative_tolerance=1e-8, absolute_tolerance=1e-10))
        @test solution.x[1, end] ≈ -expm1(-rate * (solution.t[end] - start_s)) atol = 1e-6
    end
    # 어떤 간격에서도 실패하면 우변의 오류를 그대로 알린다.
    failing!(derivative, state, t) = t == 0 ? (derivative[1] = 1.0; nothing) : throw(ConvergenceError("always fails"))
    for method in (BDF, NDF, DormandPrince)
        @test_throws ConvergenceError("always fails") solve_ode(ODEProblem(failing!, [0.0], (0.0, 1.0)), method())
    end
end

@testset "걸음 안의 Newton에서 우변이 실패하면 걸음을 줄인다" begin
    # 입력이 t = 0.5에서 갑자기 커진다. 큰 걸음의 예측값은 범위 |x| ≤ 2를 벗어날 수 있다.
    failures = Ref(0)
    function jump_input!(derivative, state, t)
        if abs(state[1]) > 2
            failures[] += 1
            throw(ConvergenceError("state outside the physical range"))
        end
        input = t < 0.5 ? 0.0 : 1e3 * (1 - state[1]) + 1e3 * (1 - state[1]^3)
        derivative[1] = input
        return nothing
    end
    for method in (BDF, NDF)
        failures[] = 0
        solution = solve_ode(ODEProblem(jump_input!, [0.0], (0.0, 1.0)), method(; relative_tolerance=1e-6, absolute_tolerance=1e-8))
        @test failures[] > 0
        @test solution.x[1, end] ≈ 1 atol = 1e-5
    end
end
