# 차이 형태와 기존 가중합을 비교하고 엄격한 허용치에서 반올림 오차를 검사한다.

function old_bdf_interpolation(history, count, target)
    y = zeros(size(history, 1))
    for source in 1:count
        weight = 1.0
        for other in 1:count
            if other != source
                weight *= (target + (other - 1)) / (other - source)
            end
        end
        for i in eachindex(y)
            y[i] += weight * history[i, source]
        end
    end
    return y
end

function bdf_roundoff_rhs!(dx, x, t)
    dx[1] = cos(t)
    dx[2] = -0.35 * x[2]
    return nothing
end

@testset "BDF 차이 형태와 기존 가중합" begin
    history = [1e6 1e6+0.25 1e6-0.7 1e6+0.8 1e6+0.1 1e6+0.4;
               1.0 1.1 0.8 1.4 0.95 1.2;
               -1e6 -1e6+0.2 -1e6+0.5 -1e6-0.5 -1e6+0.9 -1e6-0.25]
    scale = maximum(abs, history)
    zero_rhs!(dx, x, t) = fill!(dx, 0.0)
    problem = ODEProblem(zero_rhs!, [1.0, 1.0, 1.0], (0.0, 2.0))
    integrator = NuriODE.BDFIntegrator(problem, BDF(; order=5))
    integrator.history[:, 1:size(history, 2)] = history
    work = integrator.work
    for q in 1:5
        @testset "차수 $q" begin
            coefficients = NuriODE.bdf_coefficients(q)
            NuriODE.known_history!(work, coefficients, history)
            old_known = history[:, 1:q] * coefficients[2:end]
            @test work.base == history[:, 1]
            @test maximum(abs, work.known - coefficients[1] * work.base - old_known) <= 1e-9 * scale

            NuriODE.predict_state!(integrator, q)
            old_predictor = history[:, 1:(q + 1)] * NuriODE.predictor_coefficients(q)
            @test maximum(abs, integrator.predictor - old_predictor) <= 1e-12 * scale

            for ratio in (0.3, 1.75)
                shifted = copy(history)
                NuriODE.reinterpolate_history!(shifted, similar(history), q + 1, ratio, q)
                for column in 1:(q + 1)
                    target = -(column - 1) * ratio
                    old_value = old_bdf_interpolation(history, q + 1, target)
                    @test maximum(abs, shifted[:, column] - old_value) <= 1e-12 * scale
                end
            end

            NuriODE.save_bdf_interpolation!(integrator, q, 0.5, 0.5, 1.0)
            y = zeros(size(history, 1))
            for t in (0.5, 0.625, 0.875, 1.0)
                old_value = old_bdf_interpolation(history, q + 1, (t - 1.0) / 0.5)
                NuriODE.bdf_interpolate!(y, integrator, t)
                @test maximum(abs, y - old_value) <= 1e-12 * scale
            end
        end
    end
end

@testset "BDF·NDF의 큰 상태와 작은 상태의 반올림 오차" begin
    problem = ODEProblem(bdf_roundoff_rhs!, [1e6, 1.0], (0.0, 2.0))
    exact_first = 1e6 + sin(2.0)
    exact_second = exp(-0.7)
    for method_type in (BDF, NDF)
        @testset "$method_type" begin
            method = method_type(; relative_tolerance=1e-14, absolute_tolerance=1e-17)
            result = solve_ode(problem, method)
            @test abs(result.x[1, end] - exact_first) <= 2e-8
            @test abs(result.x[2, end] - exact_second) / exact_second <= 2e-12
        end
    end
end
