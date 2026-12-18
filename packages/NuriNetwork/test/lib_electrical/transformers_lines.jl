# 작업 309a: Center-Tapped Transformer, Transmission Line의 구조, 등록, 기준해를 검증한다.

include(joinpath(REPO, "benchmarks", "lib_electrical", "transformers_lines_fixtures.jl"))

@testset "309a Electrical Center-Tapped Transformer·Transmission Line" begin
    @testset "1. 구조" begin
        ideal = CenterTappedTransformer()
        @test [part[1] for part in NuriNetwork.composite_parts(ideal)] == ["core"]
        real = CenterTappedTransformer(; modeling=:non_ideal, center_tap=0.25, secondary_leakage_H=1e-3)
        parts = Dict(part[1] => part[2] for part in NuriNetwork.composite_parts(real))
        # 누설 L₂를 (1 − T)²: T² 비로 나눈다.
        share = 0.75^2 + 0.25^2
        @test parts["l2p"].inductance_H ≈ 1e-3 * 0.75^2 / share
        @test parts["l2n"].inductance_H ≈ 1e-3 * 0.25^2 / share
        @test parts["rw2p"].resistance_Ohm ≈ 0.01 * 0.75
        @test IdealMultiWindingTransformer(; turns=(2, 1)).turns == [2.0, 1.0]
        @test_throws ArgumentError CenterTappedTransformer(; center_tap=1)
        line = TransmissionLine(; segments=4, length_m=2)
        # L = C Z₀² (문서 식 3), 구간 값은 LEN/N 배.
        @test line.segment_inductance_H ≈ 90e-12 * 50^2 * 0.5
        @test line.segment_capacitance_F ≈ 90e-12 * 0.5
        names = [part[1] for part in NuriNetwork.composite_parts(line)]
        @test count(startswith("shunt_"), names) == 5
        l_section = TransmissionLine(; model=:l_section, segments=4)
        @test count(startswith("shunt_"), [part[1] for part in NuriNetwork.composite_parts(l_section)]) == 4
        @test_throws ArgumentError TransmissionLine(; model=:delay_lossless)
    end

    @testset "2. 케이스 파일 등록" begin
        transformer = Dict{String, Any}("name" => "t", "type" => "center_tapped_transformer",
            "nodes" => ["a", "b", "c", "d", "e"], "modeling" => "non_ideal", "n" => 3)
        @test NuriNetwork.network_component_from_params(transformer).winding_ratio == 3
        line = Dict{String, Any}("name" => "l", "type" => "transmission_line", "nodes" => ["a", "b", "c", "d"],
            "model" => "l_section", "parameterization" => "inductance", "L" => 1e-3, "N" => 2)
        @test NuriNetwork.network_component_from_params(line).segments == 2
    end

    @testset "3. 기준해 비교 (DOPRI5)" begin
        for name in ElectricalTransformersLinesFixtures.TRANSFORMER_LINE_CASE_NAMES
            case = ElectricalTransformersLinesFixtures.TRANSFORMER_LINE_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = ElectricalTransformersLinesFixtures.transformer_line_reference_outputs(name, times_s)
            system = ElectricalTransformersLinesFixtures.transformer_line_case_system(name)
            result = simulate(system, DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-12);
                t_end=case.stop_s, n_steps=case.steps)
            outputs = result.outputs["net"][1:size(reference, 1), :]
            @test ElectricalTransformersLinesFixtures.transformer_line_relative_error(outputs, reference) <= 1e-8
        end
    end
end
