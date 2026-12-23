# 작업 311n: Timer의 목표 논리, 출력 원천, 모드 비트, 입력 검사, 등록, 기준해를 검증한다.

include(joinpath(REPO, "benchmarks", "lib_electrical", "timer_fixtures.jl"))

@testset "311n Electrical Timer" begin
    @testset "1. 목표 논리 우선순위" begin
        latch = NuriNetwork.EE_TIMER_LATCH_BIT
        threshold = NuriNetwork.EE_TIMER_THRESHOLD_BIT
        trigger = NuriNetwork.EE_TIMER_TRIGGER_BIT
        reset = NuriNetwork.EE_TIMER_RESET_BIT
        @test NuriNetwork.timer_target(0) == 0.0
        @test NuriNetwork.timer_target(latch) == 1.0
        @test NuriNetwork.timer_target(trigger) == 1.0
        # THRES와 TRIG가 함께 걸리면 낮음, RESET은 모두를 이긴다.
        @test NuriNetwork.timer_target(threshold | trigger | latch) == 0.0
        @test NuriNetwork.timer_target(reset | trigger | latch) == 0.0
        @test NuriNetwork.next_mode(ElectricalTimer(), 0, 4) == latch
        @test NuriNetwork.next_mode(ElectricalTimer(), latch | trigger, 2) == latch
    end

    @testset "2. 출력 원천 (1차 지연 뒤 3u − 1 경사)" begin
        timer = ElectricalTimer()
        @test NuriNetwork.timer_output_source_V(timer, 0.2) == 0.0
        @test NuriNetwork.timer_output_source_V(timer, 0.5) ≈ 7.05
        @test NuriNetwork.timer_output_source_V(timer, 0.9) == 14.1
        # 10 Ω 부하의 높음 출력은 14.1·10/18 V (PC 측정 7.833 V).
        @test NuriNetwork.timer_output_source_V(timer, 1.0) * 10 / 18 ≈ 7.8333 atol = 1e-4
    end

    @testset "3. 입력 검사" begin
        @test_throws ArgumentError ElectricalTimer(; low_output_V=5, high_output_V=5)
        @test_throws ArgumentError ElectricalTimer(; propagation_delay_s=0)
        @test_throws ArgumentError ElectricalTimer(; supply_voltage_V=-1)
    end

    @testset "4. 케이스 파일 등록" begin
        timer = NuriNetwork.network_component_from_params(Dict{String, Any}("name" => "t", "type" => "timer",
            "nodes" => ["a", "b", "c", "d", "e", "f"], "supply_voltage_V" => 5))
        @test timer.supply_voltage_V == 5.0
    end

    @testset "5. 기준해 비교 (BDF)" begin
        for name in ElectricalTimerFixtures.TIMER_CASE_NAMES
            case = ElectricalTimerFixtures.TIMER_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = ElectricalTimerFixtures.timer_reference_outputs(name, times_s)
            system = ElectricalTimerFixtures.timer_case_system(name)
            result = simulate(system, BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-12);
                t_end=case.stop_s, n_steps=case.steps)
            @test ElectricalTimerFixtures.timer_relative_error(result.outputs["net"], reference) <= 1e-6
        end
    end
end
