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
