# 작업 311j: Constant Power Load·Dynamic Load (Three-Phase)의 크기, 시작값, 입력 검사, 등록, 기준해를 검증한다.

include(joinpath(REPO, "benchmarks", "lib_electrical", "power_loads_three_phase_fixtures.jl"))

@testset "311j Electrical Power Loads (Three-Phase)" begin
    @testset "1. 포트와 상태" begin
        constant = ConstantPowerLoadThreePhase()
        @test length(NuriNetwork.port_domains(constant)) == 3
        @test NuriNetwork.component_inputs(constant) == 0
        @test NuriNetwork.component_states(constant) == 2
        @test NuriNetwork.initial_states(constant) ≈ [200 * sqrt(2 / 3), 0.0]
        dynamic = DynamicLoadThreePhase(; initial_voltage_V=300, initial_angle_deg=30)
        @test NuriNetwork.component_inputs(dynamic) == 2
        @test NuriNetwork.initial_states(dynamic) ≈ 300 * sqrt(2 / 3) .* [cosd(30), sind(30)]
        @test dynamic.parasitic_conductance_S == 0
    end

    @testset "2. 입력 검사" begin
        @test_throws ArgumentError ConstantPowerLoadThreePhase(; minimum_voltage_V=0)
        @test_throws ArgumentError ConstantPowerLoadThreePhase(; active_power_W=Inf)
        @test_throws ArgumentError DynamicLoadThreePhase(; voltage_time_constant_s=-1)
        @test_throws ArgumentError DynamicLoadThreePhase(; parasitic_conductance_S=-1)
    end

    @testset "3. 케이스 파일 등록" begin
        load = NuriNetwork.network_component_from_params(Dict{String, Any}("name" => "l",
            "type" => "constant_power_load_three_phase", "nodes" => ["a", "b", "c"], "active_power_W" => 5e3))
        @test load.active_power_W == 5e3
        dynamic = NuriNetwork.network_component_from_params(Dict{String, Any}("name" => "d",
            "type" => "dynamic_load_three_phase", "nodes" => ["a", "b", "c"], "minimum_voltage_V" => 50))
        @test dynamic.minimum_peak_squared_V2 ≈ 2 / 3 * 50^2
    end

    @testset "4. 기준해 비교 (BDF)" begin
        for name in ElectricalPowerLoadsThreePhaseFixtures.POWER_LOAD_CASE_NAMES
            case = ElectricalPowerLoadsThreePhaseFixtures.POWER_LOAD_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = ElectricalPowerLoadsThreePhaseFixtures.power_load_reference_outputs(name, times_s)
            system = ElectricalPowerLoadsThreePhaseFixtures.power_load_case_system(name)
            result = simulate(system, BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-12);
                t_end=case.stop_s, n_steps=case.steps)
            error = ElectricalPowerLoadsThreePhaseFixtures.power_load_relative_error(result.outputs["net"], reference)
            @test error <= 1.7e-9
        end
    end
end
