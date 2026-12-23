# 작업 311s: Zigzag-Delta-Wye Transformer의 권수, 포트, 반권선 배치, 입력 검사, 등록, 기준해를 검증한다.

include(joinpath(REPO, "benchmarks", "lib_electrical", "zigzag_transformer_fixtures.jl"))

@testset "311s Electrical Zigzag-Delta-Wye Transformer" begin
    @testset "1. 권수와 포트" begin
        transformer = ZigzagDeltaWyeTransformer(; primary_voltage_V=400, phase_shift_deg=-7.5)
        turns1, turns2, magnetizing = NuriNetwork.zigzag_turns(transformer)
        # N₁ (+)과 옆 다리 N₂ (−, 120° 차이)의 합이 상 전압이다.
        @test abs(turns1 - turns2 * cis(-2pi / 3)) ≈ 400 / sqrt(3)
        @test magnetizing == turns1
        @test NuriNetwork.zigzag_turns(ZigzagDeltaWyeTransformer(; phase_shift_deg=7.5))[3] ≈ turns1 * 24e3 / 400 +
            turns2 * 24e3 / 400
        @test ZigzagDeltaWyeTransformer(; phase_shift_deg=-60).phase_shift_deg == -59.9
        @test length(NuriNetwork.composite_port_domains(transformer)) == 10
        @test length(NuriNetwork.composite_port_domains(ZigzagDeltaWyeTransformer(; secondary=:delta))) == 6
        @test length(NuriNetwork.composite_port_domains(ZigzagDeltaWyeTransformer(; secondary=:wye))) == 7
        @test length(NuriNetwork.composite_port_domains(ZigzagDeltaWyeTransformer(; interconnects=:accessible))) == 13
    end

    @testset "2. 반권선 배치" begin
        node(parts, name) = parts[findfirst(part -> part[1] == name, parts)][3]
        lagging = NuriNetwork.composite_parts(ZigzagDeltaWyeTransformer(; primary_resistance_pu=0))
        # φ < 0: 상 a의 N₂는 다리 b (사슬 둘째), 중성점 → p_a 방향.
        @test node(lagging, "zigzag_a") == ("neutral", "pa", "mb1", "mb2")
        leading = NuriNetwork.composite_parts(ZigzagDeltaWyeTransformer(; primary_resistance_pu=0,
            phase_shift_deg=7.5, interconnects=:accessible))
        @test node(leading, "zigzag_a")[[1, 3]] == (4, "mc1")
        # Δ1: a2 → b2 (포트 7 → 8), Y: a3 → n3 (포트 10 → 13).
        @test node(lagging, "delta_a_resistor")[1] == 4
        @test node(lagging, "delta_a")[2] == 5
        @test node(lagging, "wye_c")[2] == 10
    end

    @testset "3. 입력 검사" begin
        @test_throws ArgumentError ZigzagDeltaWyeTransformer(; secondary=:zigzag)
        @test_throws ArgumentError ZigzagDeltaWyeTransformer(; interconnects=:open)
        @test_throws ArgumentError ZigzagDeltaWyeTransformer(; delta_connection=:delta5)
        @test_throws ArgumentError ZigzagDeltaWyeTransformer(; phase_shift_deg=75)
    end

    @testset "4. 케이스 파일 등록" begin
        transformer = NuriNetwork.network_component_from_params(Dict{String, Any}("name" => "t",
            "type" => "zigzag_delta_wye_transformer", "nodes" => ["a", "b", "c", "x", "y", "z"],
            "secondary" => "delta", "phase_shift_deg" => 15))
        @test transformer.secondary === :delta
        @test transformer.phase_shift_deg == 15
    end

    @testset "5. 기준해 비교 (BDF)" begin
        for name in ElectricalZigzagTransformerFixtures.ZIGZAG_CASE_NAMES
            case = ElectricalZigzagTransformerFixtures.ZIGZAG_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = ElectricalZigzagTransformerFixtures.zigzag_reference_outputs(name, times_s)
            system = ElectricalZigzagTransformerFixtures.zigzag_case_system(name)
            result = simulate(system, BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-12);
                t_end=case.stop_s, n_steps=case.steps)
            @test ElectricalZigzagTransformerFixtures.zigzag_relative_error(result.outputs["net"], reference) <= 1e-7
        end
    end
end
