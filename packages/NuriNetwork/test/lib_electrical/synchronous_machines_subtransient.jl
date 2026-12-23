# 작업 312a: Synchronous Machine Model 2.1, GENTPJ의 표준 매개변수, 입력 검사, 등록, 기준해를 검증한다.

include(joinpath(REPO, "benchmarks", "lib_electrical", "synchronous_machines_subtransient_fixtures.jl"))

@testset "312a Electrical 과도·차과도 동기 기계" begin
    @testset "1. 표준 매개변수" begin
        # Round Rotor 문서 기본 기본 매개변수에서 문서 표준 기본값이 나온다.
        standard = NuriNetwork.synchronous_standard_parameters(; frequency_Hz=60, Ladu=1.66, Laqu=1.61, Ll=0.15,
            Lfd=0.165, L1d=0.1713, L1q=0.7252, Rfd=0.0006, R1d=0.0284, R1q=0.00619)
        @test standard.Xd ≈ 1.81
        @test standard.Xd1 ≈ 0.3 atol = 1e-3
        @test standard.Xd2 ≈ 0.23 atol = 1e-3
        @test standard.Td01 ≈ 8 rtol = 0.01
        @test standard.Td02 ≈ 0.03 rtol = 0.01
        # Model 2.1 기본 L_1q, R_1q에서 X''_q 0.25, T''_q0 0.07.
        machine = SynchronousMachineModel21()
        @test machine.q_subtransient_reactance ≈ 0.25 atol = 1e-3
        @test machine.q_subtransient_time_s ≈ 0.07 rtol = 0.01
        # 표준 매개변수화는 같은 계자 저항을 되돌린다.
        standard_machine = SynchronousMachineModel21(; parameterization=:standard, Xd=machine.d_reactance,
            Xd1=machine.d_transient_reactance, Td01=machine.d_transient_time_s)
        @test standard_machine.field_resistance_Ohm ≈ machine.field_resistance_Ohm rtol = 1e-10
        @test NuriNetwork.component_states(machine) == 4
        @test NuriNetwork.component_states(SynchronousMachineGENTPJ()) == 5
        @test NuriNetwork.component_inputs(SynchronousMachineGENTPJ()) == 1
    end

    @testset "2. 입력 검사" begin
        @test_throws ArgumentError SynchronousMachineModel21(; parameterization=:other)
        @test_throws ArgumentError SynchronousMachineGENTPJ(; Xd1=2.0)
        @test_throws ArgumentError SynchronousMachineGENTPJ(; Xq1=0.2)
        @test_throws ArgumentError SynchronousMachineGENTPJ(; Tq01=0.01)
        @test_throws ArgumentError SynchronousMachineGENTPJ(; Xl=0.3)
        @test_throws ArgumentError SynchronousMachineGENTPJ(; initial_voltages_pu=[1.0])
    end

    @testset "3. 케이스 파일 등록" begin
        machine = NuriNetwork.network_component_from_params(Dict{String, Any}("name" => "m",
            "type" => "synchronous_machine_gentpj", "nodes" => ["a", "b", "c", "r", "s"], "pole_pairs" => 3))
        @test machine.pole_pairs == 3
        model21 = NuriNetwork.network_component_from_params(Dict{String, Any}("name" => "m",
            "type" => "synchronous_machine_model_2_1", "nodes" => ["a", "b", "c", "f", "g", "r", "s"],
            "parameterization" => "standard"))
        @test model21.d_reactance == 1.81
    end

    @testset "4. 기준해 비교" begin
        for name in ElectricalSynchronousSubtransientFixtures.SUBTRANSIENT_CASE_NAMES
            case = ElectricalSynchronousSubtransientFixtures.SUBTRANSIENT_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = ElectricalSynchronousSubtransientFixtures.subtransient_reference(name, times_s)
            result = simulate(ElectricalSynchronousSubtransientFixtures.subtransient_case_system(name),
                BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-12); t_end=case.stop_s, n_steps=case.steps)
            @test ElectricalSynchronousSubtransientFixtures.subtransient_relative_error(result.outputs["net"],
                reference) <= 1e-8
        end
    end
end
