# 작업 311r: Earthing Transformer의 pu 변환, 자기 회로 부품, 입력 검사, 등록, 기준해를 검증한다.

include(joinpath(REPO, "benchmarks", "lib_electrical", "earthing_transformer_fixtures.jl"))

@testset "311r Electrical Earthing Transformer" begin
    @testset "1. pu 변환" begin
        transformer = EarthingTransformer(; rated_power_VA=10e3, rated_voltage_V=400, rated_frequency_Hz=50)
        base_Ohm = 400^2 / 10e3
        @test transformer.winding_resistance_Ohm ≈ 0.01base_Ohm
        @test transformer.leakage_inductance_H ≈ 0.3base_Ohm / (2pi * 50)
        @test transformer.magnetizing_resistance_Ohm ≈ 500base_Ohm
        si = EarthingTransformer(; units=:si)
        @test si.magnetizing_inductance_H == 2880
        @test NuriNetwork.composite_port_domains(si) == ntuple(_ -> NuriNetwork.Electrical, 4)
    end

    @testset "2. 반권선 배치" begin
        parts = NuriNetwork.composite_parts(EarthingTransformer())
        node(name) = parts[findfirst(part -> part[1] == name, parts)][3]
        # 상 a: 단자 → 다리 a (+) → 다리 b (−) → 중성점 (포트 4).
        @test node("winding_positive_a") == ("wa", "ha", "ta", "xa")
        @test node("winding_negative_a") == (4, "ha", "xb", "core")
        @test node("eddy_c") == ("dc", "ta")
        # 단자 어드미턴스: 영상 전류는 자화 가지를 안 본다 (Z₀ = R_w + jωL_l).
        values = ElectricalEarthingTransformerFixtures.EARTHING_ADMITTANCE_CASES["pu"]
        Y = ElectricalEarthingTransformerFixtures.earthing_admittance(values, 60)
        zero_A = Y[1:3, 1:3] * ones(3)
        @test zero_A ≈ fill(1 / (values[1] + im * 2pi * 60 * values[2]), 3)
    end

    @testset "3. 입력 검사" begin
        @test_throws ArgumentError EarthingTransformer(; units=:ohm)
        @test_throws ArgumentError EarthingTransformer(; rated_voltage_V=0)
        @test_throws ArgumentError EarthingTransformer(; units=:si, magnetizing_inductance_H=-1)
    end

    @testset "4. 케이스 파일 등록" begin
        transformer = NuriNetwork.network_component_from_params(Dict{String, Any}("name" => "t",
            "type" => "earthing_transformer", "nodes" => ["a", "b", "c", "n"], "units" => "si",
            "zero_sequence_resistance_Ohm" => 0.2))
        @test transformer.winding_resistance_Ohm == 0.2
    end

    @testset "5. 기준해 비교 (BDF)" begin
        for name in ElectricalEarthingTransformerFixtures.EARTHING_CASE_NAMES
            case = ElectricalEarthingTransformerFixtures.EARTHING_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = ElectricalEarthingTransformerFixtures.earthing_reference_outputs(name, times_s)
            system = ElectricalEarthingTransformerFixtures.earthing_case_system(name)
            result = simulate(system, BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-12);
                t_end=case.stop_s, n_steps=case.steps)
            @test ElectricalEarthingTransformerFixtures.earthing_relative_error(result.outputs["net"], reference) <= 2e-7
        end
    end
end
