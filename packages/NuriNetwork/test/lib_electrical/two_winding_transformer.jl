# 작업 311p: Two-Winding Transformer (Three-Phase)의 기준 임피던스, 자기 회로 부품, 입력 검사, 등록, 기준해를 검증한다.

include(joinpath(REPO, "benchmarks", "lib_electrical", "two_winding_transformer_fixtures.jl"))

@testset "311p Electrical Two-Winding Transformer (Three-Phase)" begin
    @testset "1. 권선 기준값" begin
        transformer = TwoWindingTransformerThreePhase(; rated_power_VA=10e3, primary_voltage_V=400,
            winding2=:delta11, secondary_voltage_V=200)
        @test NuriNetwork.transformer_base_impedance_Ohm(transformer, 1) ≈ (400 / sqrt(3))^2 / (10e3 / 3)
        @test NuriNetwork.transformer_base_impedance_Ohm(transformer, 2) ≈ 200^2 / (10e3 / 3)
        @test NuriNetwork.composite_port_domains(transformer) == ntuple(_ -> NuriNetwork.Electrical, 6)
        neutral = TwoWindingTransformerThreePhase(; winding1=:wye_neutral, winding2=:wye_neutral)
        @test length(NuriNetwork.composite_port_domains(neutral)) == 8
    end

    @testset "2. 자기 회로 부품" begin
        # 기본값 (모두 제외): 다리 릴럭턴스 0, 누설·맴돌이 없음.
        parts = NuriNetwork.composite_parts(TwoWindingTransformerThreePhase())
        names = first.(parts)
        @test count(in(("winding1_a", "winding2_a", "winding1_resistor_a", "winding2_resistor_a")), names) == 4
        @test !any(name -> startswith(name, "leakage") || startswith(name, "eddy"), names)
        limb = parts[findfirst(==("limb_a"), names)]
        @test limb[2].reluctance_1_H == 0
        # Δ1: 권선 a는 a → b, Δ11: a → c.
        delta1 = NuriNetwork.composite_parts(TwoWindingTransformerThreePhase(; winding1=:delta1,
            primary_resistance_pu=0))
        @test delta1[findfirst(part -> part[1] == "winding1_a", delta1)][3][1:2] == (1, 2)
        delta11 = NuriNetwork.composite_parts(TwoWindingTransformerThreePhase(; winding1=:delta11,
            primary_resistance_pu=0))
        @test delta11[findfirst(part -> part[1] == "winding1_a", delta11)][3][1:2] == (1, 3)
        # 5다리 + R_m: 귀환 다리에도 맴돌이 고리 (T → R_0 → e0 → 고리 → core).
        five = NuriNetwork.composite_parts(TwoWindingTransformerThreePhase(; core=:five_limb,
            magnetizing_resistance=true))
        @test five[findfirst(part -> part[1] == "zero_sequence", five)][3] == ("T", "e0")
        @test five[findfirst(part -> part[1] == "eddy_zero_sequence", five)][3] == ("e0", "core")
    end

    @testset "3. 입력 검사" begin
        @test_throws ArgumentError TwoWindingTransformerThreePhase(; winding1=:zigzag)
        @test_throws ArgumentError TwoWindingTransformerThreePhase(; core=:shell)
        @test_throws ArgumentError TwoWindingTransformerThreePhase(; leakage=true, primary_leakage_pu=0.6)
    end

    @testset "4. 케이스 파일 등록" begin
        transformer = NuriNetwork.network_component_from_params(Dict{String, Any}("name" => "t",
            "type" => "two_winding_transformer_three_phase", "nodes" => ["a", "b", "c", "x", "y", "z"],
            "winding1" => "delta1", "core" => "five_limb"))
        @test transformer.winding1 === :delta1
        @test transformer.core === :five_limb
    end

    @testset "5. 기준해 비교 (BDF)" begin
        for name in ElectricalTwoWindingTransformerFixtures.TWO_WINDING_CASE_NAMES
            case = ElectricalTwoWindingTransformerFixtures.TWO_WINDING_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = ElectricalTwoWindingTransformerFixtures.two_winding_reference_outputs(name, times_s)
            system = ElectricalTwoWindingTransformerFixtures.two_winding_case_system(name)
            result = simulate(system, BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-12);
                t_end=case.stop_s, n_steps=case.steps)
            @test ElectricalTwoWindingTransformerFixtures.two_winding_relative_error(result.outputs["net"],
                reference) <= 1e-7
        end
    end
end
