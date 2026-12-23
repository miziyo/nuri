# 작업 311q: Three-Winding Transformer (Three-Phase)의 포트, 자기 회로 사슬, 입력 검사, 등록, 기준해를 검증한다.

include(joinpath(REPO, "benchmarks", "lib_electrical", "three_winding_transformer_fixtures.jl"))

@testset "311q Electrical Three-Winding Transformer (Three-Phase)" begin
    @testset "1. 포트와 권선 기준값" begin
        transformer = ThreeWindingTransformerThreePhase(; rated_power_VA=10e3, primary_voltage_V=400,
            secondary_voltage_V=200, winding3=:delta1, tertiary_voltage_V=100)
        @test NuriNetwork.transformer_base_impedance_Ohm(transformer, 1) ≈ (400 / sqrt(3))^2 / (10e3 / 3)
        @test NuriNetwork.transformer_base_impedance_Ohm(transformer, 3) ≈ 100^2 / (10e3 / 3)
        @test NuriNetwork.composite_port_domains(transformer) == ntuple(_ -> NuriNetwork.Electrical, 9)
        neutral = ThreeWindingTransformerThreePhase(; winding2=:wye_neutral, winding3=:wye_neutral)
        @test length(NuriNetwork.composite_port_domains(neutral)) == 11
        # 중성점 포트는 자기 상 포트 바로 뒤: 2차 중성점 7, 3차 상 a 8, 중성점 11.
        parts = NuriNetwork.composite_parts(neutral)
        @test parts[findfirst(part -> part[1] == "winding2_a", parts)][3][2] == 7
        @test parts[findfirst(part -> part[1] == "winding3_resistor_a", parts)][3][1] == 8
        @test parts[findfirst(part -> part[1] == "winding3_c", parts)][3][2] == 11
    end

    @testset "2. 자기 회로 사슬" begin
        parts = NuriNetwork.composite_parts(ThreeWindingTransformerThreePhase(; leakage=true,
            magnetizing_resistance=true, magnetizing_reactance=true))
        node(name) = parts[findfirst(part -> part[1] == name, parts)][3]
        @test node("winding1_a")[3:4] == ("T", "ma")
        @test node("winding2_a")[3:4] == ("ma", "la")
        @test node("winding3_a")[3:4] == ("la", "sa")
        @test node("leakage3_a") == ("sa", "la")
        @test node("limb_a") == ("sa", "ea")
        @test count(part -> startswith(part[1], "leakage"), parts) == 9
    end

    @testset "3. 입력 검사" begin
        @test_throws ArgumentError ThreeWindingTransformerThreePhase(; winding3=:zigzag)
        @test_throws ArgumentError ThreeWindingTransformerThreePhase(; core=:shell)
        @test_throws ArgumentError ThreeWindingTransformerThreePhase(; tertiary_voltage_V=0)
        @test_throws ArgumentError ThreeWindingTransformerThreePhase(; leakage=true, primary_leakage_pu=0.6)
    end

    @testset "4. 케이스 파일 등록" begin
        transformer = NuriNetwork.network_component_from_params(Dict{String, Any}("name" => "t",
            "type" => "three_winding_transformer_three_phase",
            "nodes" => ["a", "b", "c", "x", "y", "z", "u", "v", "w"], "winding3" => "delta11", "core" => "five_limb"))
        @test transformer.winding3 === :delta11
        @test transformer.core === :five_limb
    end

    @testset "5. 기준해 비교 (BDF)" begin
        for name in ElectricalThreeWindingTransformerFixtures.THREE_WINDING_CASE_NAMES
            case = ElectricalThreeWindingTransformerFixtures.THREE_WINDING_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = ElectricalThreeWindingTransformerFixtures.three_winding_reference_outputs(name, times_s)
            system = ElectricalThreeWindingTransformerFixtures.three_winding_case_system(name)
            result = simulate(system, BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-12);
                t_end=case.stop_s, n_steps=case.steps)
            @test ElectricalThreeWindingTransformerFixtures.three_winding_relative_error(result.outputs["net"],
                reference) <= 1e-7
        end
    end
end
