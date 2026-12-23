# 작업 312i: Synchronous Machine (Six-Phase)의 구조, 입력 검사, 등록, 기준해를 검증한다.

include(joinpath(REPO, "benchmarks", "lib_electrical", "synchronous_machine_six_phase_fixtures.jl"))

@testset "312i Electrical Synchronous Machine (Six-Phase)" begin
    @testset "1. 구조와 기준값" begin
        machine = SynchronousMachineSixPhase()
        # 포트 a, b, c, x, y, z, n1, n2, fd+, fd−, R, C. 상태 자속 9개 + 회전자 각.
        @test length(NuriNetwork.port_domains(machine)) == 12
        @test NuriNetwork.component_states(machine) == 10
        excluded = SynchronousMachineSixPhase(; zero_sequence=:exclude, rotor_angle=:q_axis)
        @test length(NuriNetwork.port_domains(excluded)) == 10
        @test NuriNetwork.component_states(excluded) == 8
        @test excluded.angle_offset_rad ≈ -pi / 2
        @test machine.base_voltage_V ≈ sqrt(2 / 3) * 240
        # 묶음마다 기준 전력 S/2 (PC 측정: 170.103 A, 265.258 N·m).
        @test machine.base_current_A ≈ 170.103 rtol = 1e-5
        @test machine.base_torque_N_m ≈ 265.258 rtol = 1e-5
    end

    @testset "2. 입력 검사" begin
        @test_throws ArgumentError SynchronousMachineSixPhase(; zero_sequence=:other)
        @test_throws ArgumentError SynchronousMachineSixPhase(; rotor_angle=:other)
        @test_throws ArgumentError SynchronousMachineSixPhase(; pole_pairs=0)
        @test_throws ArgumentError SynchronousMachineSixPhase(; initial_fluxes_pu=[1.0])
    end

    @testset "3. 케이스 파일 등록" begin
        machine = NuriNetwork.network_component_from_params(Dict{String, Any}("name" => "m",
            "type" => "synchronous_machine_six_phase",
            "nodes" => ["a", "b", "c", "x", "y", "z", "f", "g", "r", "s"], "zero_sequence" => "exclude",
            "pole_pairs" => 3))
        @test machine.pole_pairs == 3
        @test !machine.zero_sequence
    end

    @testset "4. 기준해 비교 (BDF, 앞 20 ms)" begin
        for name in ElectricalSynchronousSixPhaseFixtures.SIX_PHASE_CASE_NAMES
            times_s = collect(range(0.0, 0.02; length=201))
            reference = ElectricalSynchronousSixPhaseFixtures.six_phase_reference(name, times_s)
            system = ElectricalSynchronousSixPhaseFixtures.six_phase_case_system(name)
            result = simulate(system, BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-12); t_end=0.02,
                n_steps=200)
            @test ElectricalSynchronousSixPhaseFixtures.six_phase_relative_error(result.outputs["net"], reference) <=
                1e-7
        end
    end
end
