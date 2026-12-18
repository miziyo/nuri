# 작업 310c: Induction Machine Squirrel Cage, Wound Rotor의 매개변수, 포트, 검사, 등록, 기준해를 검증한다.

include(joinpath(REPO, "benchmarks", "lib_electrical", "induction_machines_fixtures.jl"))

@testset "310c Electrical Induction Machine" begin
    @testset "1. 매개변수와 포트" begin
        # 한 축 자속 행렬: 대각 L_l + L_m, 나머지 L_m.
        @test induction_machine_axis_inductance(1.0, [2.0, 3.0], 10.0) == [11 10 10; 10 12 10; 10 10 13]
        single = InductionMachineSquirrelCage()
        base = 2pi * 60
        @test inv(single.inverse_inductance) ≈ [17.4 17; 17 17.41] ./ base
        @test single.zero_inductance_H ≈ 0.4 / base
        double = InductionMachineSquirrelCage(; cage=:double)
        @test double.rotor_resistances_Ohm == [0.28, 0.28]
        @test length(port_domains(single)) == 8
        @test component_states(single) == 5
        @test component_states(double) == 7
        @test component_states(InductionMachineSquirrelCage(; zero_sequence=:exclude)) == 4
        wound = InductionMachineWoundRotor(; initial_angle_rad=0.4)
        @test length(port_domains(wound)) == 14
        @test component_states(wound) == 7
        @test initial_states(wound)[end] == 0.4
        @test wound.rotor_zero_inductance_H ≈ 17.41 / base
        @test_throws ArgumentError InductionMachineSquirrelCage(; cage=:triple)
        @test_throws ArgumentError InductionMachineSquirrelCage(; pole_pairs=0)
        @test_throws ArgumentError InductionMachineWoundRotor(; magnetizing_reactance_Ohm=0)
    end

    @testset "2. 케이스 파일 등록" begin
        cage = Dict{String, Any}("name" => "m", "type" => "induction_machine_squirrel_cage",
            "nodes" => ["a", "b", "c", "x", "y", "z", "r", "g"], "cage" => "double", "nPolePairs" => 2)
        component = NuriNetwork.network_component_from_params(cage)
        @test component.cages == 2
        @test component.pole_pairs == 2
        wound = Dict{String, Any}("name" => "w", "type" => "induction_machine_wound_rotor",
            "nodes" => [string(k) for k in 1:14], "Rs" => 0.3, "zero_sequence" => "exclude")
        component = NuriNetwork.network_component_from_params(wound)
        @test component.stator_resistance_Ohm == 0.3
        @test component_states(component) == 5
    end

    @testset "3. 기준해 비교 (DOPRI5)" begin
        for name in ElectricalInductionMachinesFixtures.INDUCTION_CASE_NAMES
            case = ElectricalInductionMachinesFixtures.INDUCTION_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = ElectricalInductionMachinesFixtures.induction_reference_outputs(name, times_s)
            system = ElectricalInductionMachinesFixtures.induction_case_system(name)
            result = simulate(system, DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-12);
                t_end=case.stop_s, n_steps=case.steps)
            outputs = result.outputs["net"][1:size(reference, 1), :]
            @test ElectricalInductionMachinesFixtures.induction_relative_error(outputs, reference) <= 1e-8
        end
    end
end
