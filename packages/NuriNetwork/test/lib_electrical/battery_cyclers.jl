# 작업 320b: Battery Cyclers (Charger, Discharger, Cycler)의 모드 논리, 등록, 기준해를 검증한다.

include(joinpath(REPO, "benchmarks", "lib_electrical", "battery_cyclers_fixtures.jl"))

@testset "320b Battery Cyclers" begin
    @testset "1. 모드 논리와 검사" begin
        charger = BatteryCharger()
        @test component_guards(charger) == 3
        @test guard_directions(charger) == (0, 1, 1)
        # 정전류 중 v ≥ V_th → 정전압, 정전압 중 −i ≤ I_end → 꺼짐 (트리거 기억은 유지).
        @test NuriNetwork.next_mode(charger, 4, 2, nothing, nothing) == 5
        @test NuriNetwork.next_mode(charger, 5, 3, nothing, nothing) == 3
        @test NuriNetwork.next_mode(charger, 3, 2, nothing, nothing) == 3
        discharger = BatteryDischarger()
        @test NuriNetwork.next_mode(discharger, 1, 2, nothing, nothing) == 0
        @test component_inputs(BatteryCycler()) == 3
        @test component_inputs(BatteryCycler(; configuration=:galvanostat)) == 1
        @test BatteryCycler(; current_option=:charge).current_sign == -1
        @test_throws ArgumentError BatteryCharger(; charging_current_A=0)
        @test_throws ArgumentError BatteryCycler(; configuration=:auto)
        @test_throws ArgumentError BatteryCycler(; current_option=:both)
    end

    @testset "2. 케이스 파일 등록" begin
        params = Dict{String, Any}("name" => "c", "type" => "battery_charger", "nodes" => ["p", "n"],
            "charging_current" => 2, "voltage_threshold" => 4.2, "charging_voltage" => 4.2)
        component = NuriNetwork.network_component_from_params(params)
        @test component.charging_current_A == 2
        @test component.charging_voltage_V == 4.2
        cycler = Dict{String, Any}("name" => "y", "type" => "battery_cycler", "nodes" => ["p", "n"],
            "current_option" => "charge", "configuration_option" => "potentiostat")
        @test NuriNetwork.network_component_from_params(cycler).configuration == :potentiostat
    end

    @testset "3. 닫힌 꼴 비교 (DOPRI5)" begin
        for name in ElectricalBatteryCyclersFixtures.CYCLER_CASE_NAMES
            case = ElectricalBatteryCyclersFixtures.CYCLER_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = ElectricalBatteryCyclersFixtures.cycler_reference_outputs(name, times_s)
            system = ElectricalBatteryCyclersFixtures.cycler_case_system(name)
            result = simulate(system, DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-12);
                t_end=case.stop_s, n_steps=case.steps)
            outputs = result.outputs["net"][1:size(reference, 1), :]
            @test ElectricalBatteryCyclersFixtures.cycler_relative_error(outputs, reference) <= 5e-8
        end
    end
end
