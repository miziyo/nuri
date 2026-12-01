# 자동 절대 허용치 atolᵢ = max(atol, rtol pᵢ)의 기본값, 걸음 수, 정확도, 사건 재시작의 이어 가기를 검증한다.
# pᵢ = max(|x₀ᵢ|, 지금까지 받아들인 걸음 끝의 |xᵢ|)이다. 케이스 파일 키는 NuriSystem 시험에서 검증한다.

@testset "033. 자동 절대 허용치" begin
    @testset "기본값은 꺼짐이고 걸음 상한 복사에서 유지된다" begin
        for method_type in (DormandPrince, BDF, NDF)
            @test !method_type().auto_scale_absolute_tolerance
            enabled = method_type(; auto_scale_absolute_tolerance=true)
            @test enabled.auto_scale_absolute_tolerance
            capped = with_maximum_step(enabled, 0.05)
            @test capped.auto_scale_absolute_tolerance
            @test capped.maximum_step_s == 0.05
        end
    end

    @testset "감쇠 x′ = −x에서 걸음 수와 정확도" begin
        problem = ODEProblem(exponential_decay_rhs!, [1.0], (0.0, 10.0))
        for method_type in (DormandPrince, BDF, NDF)
            previous_error = Inf
            for rtol in (1e-6, 1e-8, 1e-10)
                disabled_method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-15)
                enabled_method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-15,
                    auto_scale_absolute_tolerance=true)
                disabled = solve_ode(problem, disabled_method)
                enabled = solve_ode(problem, enabled_method)
                @test enabled.statistics.steps < disabled.statistics.steps
                # 기록점 최대 절대 오차는 10 rtol 안이고 rtol을 줄이면 줄어든다.
                maximum_error = maximum(abs, enabled.x[1, :] .- exp.(-enabled.t))
                @test maximum_error <= 10 * rtol
                @test maximum_error < previous_error
                previous_error = maximum_error
            end
        end
    end

    @testset "사건 재시작에서 최대 크기를 이어 간다" begin
        # x′ = 1, 재설정 x = 0, 감시 함수 x − 0.3: t = 0.3에서 재시작하고 t = 0.35에서 x = 0.05다.
        for method_type in (DormandPrince, BDF, NDF)
            method = method_type(; auto_scale_absolute_tolerance=true)
            integrator = EventIntegrator(sawtooth_problem(), method)
            advance_events_to!(integrator, 0.35)
            # 이어 가지 않으면 재시작 뒤의 최대는 약 0.05다.
            @test integrator.solver.state_peak[1] >= 0.3
            @test abs(integrator.state[1] - 0.05) < 1e-12
            # 끄면 최대 크기를 갱신하지도 이어 가지도 않는다.
            disabled = EventIntegrator(sawtooth_problem(), method_type())
            advance_events_to!(disabled, 0.35)
            @test disabled.solver.state_peak == [0.0]
        end
    end
end
