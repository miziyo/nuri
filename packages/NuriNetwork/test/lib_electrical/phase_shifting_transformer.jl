# 작업 311u: Phase-Shifting Transformer의 포트, 무부하 전압비와 위상, 입력 검사, 등록, 기준해를 검증한다.

include(joinpath(REPO, "benchmarks", "lib_electrical", "phase_shifting_transformer_fixtures.jl"))

@testset "311u Electrical Phase-Shifting Transformer" begin
    @testset "1. 포트" begin
        for (pulses, ports) in ((12, 9), (18, 12), (24, 15), (48, 27))
            @test length(NuriNetwork.composite_port_domains(PhaseShiftingTransformer(; pulses=pulses))) == ports
        end
    end

    @testset "2. 권선 전압 (무부하, 이상)" begin
        # 정상분 1차 상전압으로 각 출력 단자 전압을 권선 전압 합으로 다시 세운다.
        for (pulses, ratio) in ((12, 1 / cosd(15)), (18, 1 - 4sind(10)^2), (24, 1.0), (48, 1.0))
            transformer = PhaseShiftingTransformer(; pulses=pulses, primary_voltage_V=400)
            windings, main_turns = NuriNetwork.phase_shift_windings(transformer)
            phase_V = [cis(-2pi / 3 * (k - 1)) for k in 1:3]
            # 다리 k 전압 / 권수: Δ는 상 k − 상 k+1, Y는 상 k.
            per_turn = [pulses == 18 ? phase_V[k] / main_turns : (phase_V[k] - phase_V[mod1(k + 1, 3)]) / main_turns
                for k in 1:3]
            potentials = Dict{Any, ComplexF64}(k => phase_V[k] for k in 1:3)
            if pulses == 18
                potentials["neutral"] = 0
            end
            for _ in 1:length(windings), (_, start, finish, turns, limb, _) in windings
                if haskey(potentials, start) && !haskey(potentials, finish)
                    potentials[finish] = potentials[start] - turns * per_turn[limb]
                end
            end
            angles = NuriNetwork.phase_shift_angles_deg(pulses)
            for (port, angle) in enumerate(angles)
                @test potentials[3port + 1] ≈ ratio * cis(deg2rad(angle))
            end
        end
    end

    @testset "3. 입력 검사" begin
        @test_throws ArgumentError PhaseShiftingTransformer(; pulses=6)
        @test_throws ArgumentError PhaseShiftingTransformer(; primary_leakage_pu=0)
        @test_throws ArgumentError PhaseShiftingTransformer(; rated_power_VA=-1)
    end

    @testset "4. 케이스 파일 등록" begin
        transformer = NuriNetwork.network_component_from_params(Dict{String, Any}("name" => "t",
            "type" => "phase_shifting_transformer", "nodes" => [string(k) for k in 1:12], "pulses" => 18))
        @test transformer.pulses == 18
    end

    @testset "5. 기준해 비교 (BDF)" begin
        for name in ElectricalPhaseShiftingTransformerFixtures.PHASE_SHIFTING_CASE_NAMES
            case = ElectricalPhaseShiftingTransformerFixtures.PHASE_SHIFTING_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = ElectricalPhaseShiftingTransformerFixtures.phase_shifting_reference_outputs(name, times_s)
            system = ElectricalPhaseShiftingTransformerFixtures.phase_shifting_case_system(name)
            result = simulate(system, BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-12);
                t_end=case.stop_s, n_steps=case.steps)
            @test ElectricalPhaseShiftingTransformerFixtures.phase_shifting_relative_error(result.outputs["net"],
                reference) <= 1e-7
        end
    end
end
