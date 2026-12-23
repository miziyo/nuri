# 구간마다 멈추는 적분: 한 번에 푼 결과와 비교, 사건, 고정한 시각, 처음 상태, 잘못된 입력.

using NuriODE: BDF, DormandPrince

@testset "구간마다 멈추는 적분" begin
    # 2초부터 오르는 입력을 받는 1차 지연: dx/dt = −x/τ + u(t)/τ
    function ramp_system(; zero_crossing=true)
        system = BlockSystem()
        add_block!(system, "ramp", Ramp(; slope=3.0, start_time_s=2.0, initial_output=1.0, zero_crossing))
        add_block!(system, "difference", Sum([1, -1]))
        add_block!(system, "gain", Gain(2.0))
        add_block!(system, "lag", Integrator(0.0))
        connect!(system, ("ramp", 1), ("difference", 1))
        connect!(system, ("lag", 1), ("difference", 2))
        connect!(system, ("difference", 1), ("gain", 1))
        connect!(system, ("gain", 1), ("lag", 1))
        return system
    end
    # 2초 뒤: x = 1 + 3 (s − (1 − e^(−2s))/2) + (x(2) − 1) e^(−2s), s = t − 2
    exact(t) = t <= 2 ? 1 - exp(-2t) : 1 + 3 * ((t - 2) - (1 - exp(-2(t - 2))) / 2) - exp(-2t)

    for method in (BDF(; relative_tolerance=1e-9, absolute_tolerance=1e-12), DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-12)),
        zero_crossing in (true, false)
        system = ramp_system(; zero_crossing)
        stepper = SystemStepper(system, method; t_end=5.0, first_stop_s=0.7)
        times, samples = [0.0], [system_outputs(stepper)]
        for stop in (0.7, 1.9, 2.4, 5.0)
            advance_system!(stepper, stop)
            @test only(stepper.state) ≈ exact(stop) atol = 1e-6
            push!(times, stop)
            push!(samples, system_outputs(stepper))
        end
        result = collect_outputs(system, times, samples, stepper.events)
        @test result.t == times
        @test signal(result, "lag") ≈ exact.(times) atol = 1e-6
        @test signal(result, "ramp") ≈ [1, 1, 1, 2.2, 10]
        @test event_times(result, "ramp") ≈ (zero_crossing ? [2.0] : Float64[])
        @test_throws ArgumentError advance_system!(stepper, 5.0)

        # 시각 3의 입력 (4)을 고정하면 그 값의 정상 상태에 닿는다.
        frozen = SystemStepper(system, method; t_end=40.0, first_stop_s=40.0, frozen_time_s=3.0)
        advance_system!(frozen, 40.0)
        @test only(frozen.state) ≈ 4 atol = 1e-6
        @test system_outputs(frozen)[1] == [4.0]
        # 다른 처음 상태에서 시작한다.
        started = advance_system!(SystemStepper(system, method; t_end=1.0, first_stop_s=1.0, initial_state=[1.0]), 1.0)
        @test only(started.state) ≈ 1 atol = 1e-9
    end

    system = ramp_system()
    method = BDF()
    @test_throws ArgumentError SystemStepper(system, RK4(); t_end=1.0, first_stop_s=1.0)
    @test_throws ArgumentError SystemStepper(system, method; t_end=1.0, first_stop_s=2.0)
    @test_throws ArgumentError SystemStepper(system, method; t_end=1.0, first_stop_s=1.0, initial_state=[1.0, 2.0])
    delayed = BlockSystem()
    add_block!(delayed, "source", Constant(1.0))
    add_block!(delayed, "delay", ConstantDelay(; delay_s=1.0))
    connect!(delayed, ("source", 1), ("delay", 1))
    @test_throws ArgumentError SystemStepper(delayed, method; t_end=1.0, first_stop_s=1.0)
end
