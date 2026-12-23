# 작업 311v: Nonlinear Transformer (2권선·3권선)의 구성, 입력 검사, 등록, 기준해를 검증한다.

include(joinpath(REPO, "benchmarks", "lib_electrical", "nonlinear_transformer_fixtures.jl"))

@testset "311v Electrical Nonlinear Transformer" begin
    @testset "1. 구성" begin
        combined = NonlinearTransformer(; primary_turns=100, secondary_turns=250)
        @test combined.turns_ratio ≈ 0.4
        @test isnothing(combined.secondary)
        @test length(NuriNetwork.composite_parts(combined)) == 5
        separate = NonlinearTransformer(; winding_parameterization=:separate, secondary_resistance_Ohm=1.1)
        @test separate.secondary.resistance_Ohm == 1.1
        @test length(NuriNetwork.composite_parts(separate)) == 7
        three = ThreeWindingNonlinearTransformer(; tertiary_turns=40)
        @test three.tertiary_ratio ≈ 2.5
        @test length(NuriNetwork.composite_port_domains(three)) == 6
    end

    @testset "2. 입력 검사" begin
        @test_throws ArgumentError NonlinearTransformer(; winding_parameterization=:split)
        @test_throws ArgumentError NonlinearTransformer(; primary_turns=0)
        @test_throws ArgumentError NonlinearTransformer(; magnetizing_resistance_Ohm=0)
        @test_throws ArgumentError ThreeWindingNonlinearTransformer(; tertiary_leakage_inductance_H=-1)
    end

    @testset "3. 케이스 파일 등록" begin
        transformer = NuriNetwork.network_component_from_params(Dict{String, Any}("name" => "t",
            "type" => "nonlinear_transformer", "nodes" => ["a", "b", "c", "d"], "winding_parameterization" => "separate",
            "parameterization" => "linear", "secondary_turns" => 300))
        @test transformer.turns_ratio ≈ 1 / 3
        @test transformer.secondary isa NuriNetwork.EEWindingSeries
        three = NuriNetwork.network_component_from_params(Dict{String, Any}("name" => "t",
            "type" => "three_winding_nonlinear_transformer", "nodes" => ["a", "b", "c", "d", "e", "f"],
            "tertiary_turns" => 50))
        @test three.tertiary_ratio ≈ 2
    end

    @testset "4. 기준해 비교 (BDF)" begin
        for name in ("saturation_point", "loaded_three")
            case = ElectricalNonlinearTransformerFixtures.NONLINEAR_TRANSFORMER_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = ElectricalNonlinearTransformerFixtures.nonlinear_transformer_reference(name, times_s)[1:(end - 2), :]
            system = ElectricalNonlinearTransformerFixtures.nonlinear_transformer_case_system(name)
            result = simulate(system, BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-12);
                t_end=case.stop_s, n_steps=case.steps)
            @test ElectricalNonlinearTransformerFixtures.nonlinear_transformer_relative_error(result.outputs["net"],
                reference) <= 5e-7
        end
    end
end
