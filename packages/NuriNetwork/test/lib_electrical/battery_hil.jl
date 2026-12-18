# 작업 320c: Battery HIL 인터페이스 (Active, Passive, Passive Balancing)의 포트, 모드, 등록, 기준해를 검증한다.

include(joinpath(REPO, "benchmarks", "lib_electrical", "battery_hil_fixtures.jl"))

@testset "320c Battery HIL" begin
    @testset "1. 포트와 입출력 수" begin
        active = BatteryActiveInterface(; soc_port=true, thermal_port=true)
        @test port_domains(active) == (Electrical, Electrical, Thermal)
        @test component_inputs(active) == 3
        # [V_bat, I_csc, IsCharging, SOC_out, T]
        @test component_outputs(active) == 5
        @test guard_directions(active) == (0,)
        passive = BatteryPassiveInterface(; current_port=false)
        @test component_inputs(passive) == 1
        @test component_outputs(passive) == 1
        @test component_guards(passive) == 0
        balancing = BatteryPassiveBalancingInterface(; circuit_count=3)
        @test length(port_domains(balancing)) == 6
        @test component_inputs(balancing) == 3
        @test_throws ArgumentError BatteryActiveInterface(; csc_resistance_Ohm=0)
        @test_throws ArgumentError BatteryPassiveBalancingInterface(; circuit_count=0)
        @test_throws ArgumentError BatteryPassiveBalancingInterface(; circuit_count=1.5)
    end

    @testset "2. 케이스 파일 등록" begin
        params = Dict{String, Any}("name" => "a", "type" => "battery_active_interface", "nodes" => ["p", "n"],
            "Rcsc" => 1e-3, "SOC_in_port" => true)
        component = NuriNetwork.network_component_from_params(params)
        @test component.active
        @test component.csc_resistance_Ohm == 1e-3
        @test component.soc_port
        passive = Dict{String, Any}("name" => "b", "type" => "battery_passive_interface", "nodes" => ["p", "n"],
            "current_port" => false)
        @test NuriNetwork.network_component_from_params(passive).current_port == false
        balancing = Dict{String, Any}("name" => "c", "type" => "battery_passive_balancing_interface",
            "nodes" => ["p1", "p2", "n1", "n2"], "balancingCircuitCount" => 2)
        @test NuriNetwork.network_component_from_params(balancing).circuit_count == 2
    end

    @testset "3. 닫힌 꼴 비교 (DOPRI5)" begin
        for name in ElectricalBatteryHILFixtures.HIL_CASE_NAMES
            case = ElectricalBatteryHILFixtures.HIL_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = ElectricalBatteryHILFixtures.hil_reference_outputs(name, times_s)
            system = ElectricalBatteryHILFixtures.hil_case_system(name)
            result = simulate(system, DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-12);
                t_end=case.stop_s, n_steps=case.steps)
            outputs = result.outputs["net"][1:size(reference, 1), :]
            @test ElectricalBatteryHILFixtures.hil_relative_error(outputs, reference) <= 2e-8
        end
    end
end
