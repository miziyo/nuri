# 작업 312b: Induction Machine (Single-Phase)의 형식, 입력 검사, 등록, 기준해를 검증한다.

include(joinpath(REPO, "benchmarks", "lib_electrical", "induction_machine_single_phase_fixtures.jl"))

@testset "312b Electrical Induction Machine (Single-Phase)" begin
    @testset "1. 형식과 포트" begin
        @test length(NuriNetwork.port_domains(InductionMachineSinglePhase())) == 4
        @test length(NuriNetwork.port_domains(InductionMachineSinglePhase(; winding_type=:main_auxiliary))) == 6
        @test NuriNetwork.component_states(InductionMachineSinglePhase(; winding_type=:capacitor_start)) == 6
        @test NuriNetwork.component_guards(InductionMachineSinglePhase(; winding_type=:main_auxiliary)) == 0
        machine = InductionMachineSinglePhase()
        # 전환 속도 = 0.8 × 2π 60/2.
        @test machine.switching_speed_rad_s ≈ 0.8 * 2pi * 30
        # 끊긴 보조 권선 자속 추종 비 L_ms/(L'_lar + L_ms).
        @test NuriNetwork.ee_single_phase_auxiliary_follow(machine) ≈ 0.1595 / (0.005 + 0.1595)
        # 312h: 감시 함수 2 (0 지남)는 끊긴 모드 1로, 예전 방식은 속도 문턱 (감시 함수 1)에서 바로 1로 간다.
        @test NuriNetwork.component_guards(machine) == 2
        @test NuriNetwork.next_mode(machine, 2, 2, nothing, nothing) == 1
        @test NuriNetwork.next_mode(machine, 3, 2, nothing, nothing) == 1
        old = InductionMachineSinglePhase(; zero_crossing_switch=false)
        @test NuriNetwork.next_mode(old, 0, 1, nothing, nothing) == 1
    end

    @testset "2. 입력 검사" begin
        @test_throws ArgumentError InductionMachineSinglePhase(; winding_type=:shaded_pole)
        @test_throws ArgumentError InductionMachineSinglePhase(; pole_pairs=0)
        @test_throws ArgumentError InductionMachineSinglePhase(; turns_ratio=0)
        @test_throws ArgumentError InductionMachineSinglePhase(; start_capacitance_F=0)
    end

    @testset "3. 케이스 파일 등록" begin
        machine = NuriNetwork.network_component_from_params(Dict{String, Any}("name" => "m",
            "type" => "induction_machine_single_phase", "nodes" => ["a1", "a2", "r", "c"],
            "winding_type" => "capacitor_start", "turns_ratio" => 1.2))
        @test machine.winding_type == :capacitor_start
        @test machine.turns_ratio == 1.2
    end

    @testset "4. 기준해 비교" begin
        for name in ElectricalSinglePhaseInductionFixtures.SINGLE_PHASE_CASE_NAMES
            case = ElectricalSinglePhaseInductionFixtures.SINGLE_PHASE_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = ElectricalSinglePhaseInductionFixtures.single_phase_reference(name, times_s)
            result = simulate(ElectricalSinglePhaseInductionFixtures.single_phase_case_system(name),
                DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-12); t_end=case.stop_s,
                n_steps=case.steps)
            @test ElectricalSinglePhaseInductionFixtures.single_phase_relative_error(result.outputs["net"][1:2, :],
                reference) <= 1e-7
        end
    end
end
