# 작업 311x: 3상 변압기 포화 선택지의 구성, 입력 검사, 등록, 기준해를 검증한다.

include(joinpath(REPO, "benchmarks", "lib_electrical", "transformer_saturation_fixtures.jl"))

@testset "311x Electrical Transformer Saturation (Three-Phase)" begin
    @testset "1. 구성" begin
        transformer = TwoWindingTransformerThreePhase(; rated_power_VA=10e3, primary_voltage_V=400,
            secondary_voltage_V=200, winding1=:wye_grounded, magnetizing_resistance=true, saturation=true)
        parts = NuriNetwork.composite_parts(transformer)
        limb = parts[findfirst(part -> part[1] == "limb_a", parts)][2]
        @test limb isa NuriNetwork.EESaturableEddyLimb
        # φ_b = √2 V_w1/(ω n₁) = √2/ω, F_b = n₁ i_b = √2 S/3.
        @test limb.flux_table_Wb[end] ≈ 1.51 * sqrt(2) / (2pi * 60)
        @test limb.mmf_table_A[end] ≈ 2 * sqrt(2) * 10e3 / 3
        @test parts[findfirst(part -> part[1] == "zero_sequence", parts)][2] isa FundamentalReluctance
        dry = TwoWindingTransformerThreePhase(; core=:five_limb, saturation=true)
        dry_parts = NuriNetwork.composite_parts(dry)
        @test dry_parts[findfirst(part -> part[1] == "zero_sequence", dry_parts)][2] isa NonlinearReluctance
        linear = TwoWindingTransformerThreePhase()
        @test isempty(linear.saturation_currents_pu)
    end

    @testset "2. 입력 검사" begin
        @test_throws ArgumentError TwoWindingTransformerThreePhase(; saturation=true, saturation_currents_pu=[0, 1, 0.5],
            saturation_fluxes_pu=[0, 1, 2])
        @test_throws ArgumentError ThreeWindingTransformerThreePhase(; saturation=true, saturation_currents_pu=[0.1, 1],
            saturation_fluxes_pu=[0, 1])
    end

    @testset "3. 케이스 파일 등록" begin
        transformer = NuriNetwork.network_component_from_params(Dict{String, Any}("name" => "t",
            "type" => "two_winding_transformer_three_phase", "nodes" => ["a", "b", "c", "d", "e", "f"],
            "saturation" => true, "saturation_fluxes_pu" => [0, 1.1, 1.4, 1.45]))
        @test transformer.saturation_fluxes_pu == [0, 1.1, 1.4, 1.45]
    end

    @testset "4. 기준해 비교 (BDF)" begin
        name = "S2"
        case = ElectricalTransformerSaturationFixtures.SATURATION_CASES[name]
        times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
        reference = ElectricalTransformerSaturationFixtures.saturation_reference(name, times_s)[1:6, :]
        result = simulate(ElectricalTransformerSaturationFixtures.saturation_case_system(name),
            BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-12); t_end=case.stop_s, n_steps=case.steps)
        @test ElectricalTransformerSaturationFixtures.saturation_relative_error(result.outputs["net"], reference) <= 1e-5
    end
end
