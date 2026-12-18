# 작업 310l: Fault, Fault (Three-Phase)의 고장 조건, 회로, 등록, 기준해를 검증한다.

include(joinpath(REPO, "benchmarks", "lib_electrical", "faults_fixtures.jl"))

@testset "310l Electrical Fault" begin
    @testset "1. 고장 조건" begin
        temporal = FaultTrigger(; temporal=true, start_time_s=1, duration_s=0.5)
        @test fault_trigger_mode(temporal, 0.9, 0.0, 0) == 0
        @test fault_trigger_mode(temporal, 1.2, 0.0, 0) == 2
        @test fault_trigger_mode(temporal, 1.6, 0.0, 2) == 0
        # 외부 조건: 풀림 없음은 걸린 뒤 유지, 풀림 있음은 조건을 따른다.
        latched = FaultTrigger(; external=true, threshold=0.5)
        @test fault_trigger_mode(latched, 0.0, 0.7, 0) == 1
        @test fault_trigger_mode(latched, 0.0, 0.2, 1) == 1
        resetting = FaultTrigger(; external=true, threshold=0.5, resets=true)
        @test fault_trigger_mode(resetting, 0.0, 0.2, 1) == 0
        below = FaultTrigger(; external=true, threshold=0.5, fault_above=false)
        @test fault_trigger_mode(below, 0.0, 0.2, 0) == 1
        @test_throws ArgumentError FaultTrigger(; duration_s=0)
    end

    @testset "2. 회로와 검사" begin
        fault = Fault()
        @test fault.unfaulted_conductance_S == 0
        @test fault.faulted_conductance_S ≈ 1e3
        @test component_inputs(fault) == 0
        @test component_inputs(Fault(; external=true)) == 1
        three = FaultThreePhase(; failure_mode=:cag, phase_neutral_resistance_Ohm=0.1, neutral_ground_resistance_Ohm=0.2)
        @test three.faulted_phases == (true, false, true)
        @test three.to_ground
        @test fault_three_phase_conductances(three, 1) ≈ [10, 1e-6, 10, 5]
        @test fault_three_phase_conductances(three, 0) ≈ [1e-6, 1e-6, 1e-6, 0]
        @test FaultThreePhase(; failure_mode=:bc).to_ground == false
        @test FaultThreePhase().faulted_phases == (false, false, false)
        @test_throws ArgumentError FaultThreePhase(; failure_mode=:ad)
        @test_throws ArgumentError Fault(; faulted_resistance_Ohm=0)
    end

    @testset "3. 케이스 파일 등록" begin
        params = Dict{String, Any}("name" => "f", "type" => "fault_three_phase", "nodes" => ["a", "b", "c", "ground"],
            "failure_mode" => "abg", "external" => true, "resets" => true)
        component = NuriNetwork.network_component_from_params(params)
        @test component.faulted_phases == (true, true, false)
        @test component.trigger.resets
        single = Dict{String, Any}("name" => "g", "type" => "fault", "nodes" => ["p", "n"], "R_faulted" => 0.5,
            "temporal" => true, "t_fault" => 0.02)
        @test NuriNetwork.network_component_from_params(single).trigger.start_time_s == 0.02
    end

    @testset "4. 기준해 비교 (DOPRI5)" begin
        for name in ElectricalFaultsFixtures.FAULT_CASE_NAMES
            case = ElectricalFaultsFixtures.FAULT_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = ElectricalFaultsFixtures.fault_reference_outputs(name, times_s)
            system = ElectricalFaultsFixtures.fault_case_system(name)
            result = simulate(system, DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-12);
                t_end=case.stop_s, n_steps=case.steps)
            outputs = result.outputs["net"][1:size(reference, 1), :]
            @test ElectricalFaultsFixtures.fault_relative_error(outputs, reference) <= 1e-8
        end
    end
end
