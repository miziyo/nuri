# 전진 차분의 야코비안, 평가점, 입력 보존을 검증한다.

@testset "전진 차분 야코비안" begin
    x = [2.0, -0.5]
    original_x = copy(x)
    exact_linear = [2.0 -3.0; -4.0 5.0; 1.0 2.0]
    linear_at_x = exact_linear * x
    trials = Vector{Float64}[]
    function linear_residual(trial)
        push!(trials, copy(trial))
        return exact_linear * trial
    end
    linear = finite_difference_jacobian(linear_residual, x, linear_at_x)
    @test linear isa Matrix{Float64}
    relative_linear_error = maximum(abs, linear - exact_linear) / maximum(abs, exact_linear)
    @test relative_linear_error < 1e-7
    step_scale = sqrt(eps(Float64))
    @test trials == [[x[1] + 2 * step_scale, x[2]], [x[1], x[2] + step_scale]]
    @test x == original_x

    # 두 성분을 각각 미분하여 기준 야코비안을 구한다.
    function quadratic_residual(trial)
        first = trial[1]^2 + 3 * trial[2]
        second = trial[1] * trial[2] - trial[2]^2
        return [first, second]
    end
    exact_quadratic = [4.0 3.0; -0.5 3.0]
    quadratic = finite_difference_jacobian(quadratic_residual, x, quadratic_residual(x))
    relative_quadratic_error = maximum(abs, quadratic - exact_quadratic) / maximum(abs, exact_quadratic)
    @test relative_quadratic_error < 1e-6
    @test x == original_x
end

@testset "전진 차분의 기본 하한과 성분별 하한" begin
    x = [2.0, -1e-13, -0.5]
    original_x = copy(x)
    function residual_at_point(state)
        return [state[1]^2 + state[2], state[2] - state[3]^2]
    end
    base = residual_at_point(x)
    # 변경 전의 간격과 연산 순서로 얻은 결과를 원소의 비트까지 비교한다.
    step_scale = sqrt(eps(Float64))
    baseline = zeros(2, 3)
    for column in eachindex(x)
        trial = copy(x)
        step = step_scale * max(abs(trial[column]), 1)
        trial[column] += step
        perturbed = residual_at_point(trial)
        for row in eachindex(base)
            baseline[row, column] = (perturbed[row] - base[row]) / step
        end
    end
    default_jacobian = finite_difference_jacobian(residual_at_point, x, base)
    @test default_jacobian == baseline
    @test reinterpret(UInt64, vec(default_jacobian)) == reinterpret(UInt64, vec(baseline))

    floor = [0.25, 1e-12, 0.75]
    trials = Vector{Float64}[]
    function record_trial(trial)
        push!(trials, copy(trial))
        return residual_at_point(trial)
    end
    finite_difference_jacobian(record_trial, x, base; floor)
    @test length(trials) == length(x)
    for column in eachindex(x)
        expected_trial = copy(x)
        expected_trial[column] += step_scale * max(abs(x[column]), floor[column])
        @test trials[column] == expected_trial
    end
    @test x == original_x
    @test_throws ArgumentError finite_difference_jacobian(residual_at_point, x, base; floor=[1.0])
end
