# 작업 311f: Converter (Three-Phase), Rectifier (Three-Phase)의 배치, 등록, 기준해를 검증한다.

include(joinpath(REPO, "benchmarks", "lib_electrical", "three_phase_converters_fixtures.jl"))

bridge_part(bridge, name) = only(filter(part -> part[1] == name, NuriNetwork.composite_parts(bridge)))

@testset "311f Electrical Converter (Three-Phase), Rectifier (Three-Phase)" begin
    @testset "1. 회로 배치" begin
        converter = ConverterThreePhase()
        parts = NuriNetwork.composite_parts(converter)
        # 문서 기본은 보호 다이오드 없음: 소자 6개뿐이다. 부품 순서가 게이트 순서 (aH, aL, bH, bL, cH, cL)다.
        @test [part[1] for part in parts] == ["upper_a", "lower_a", "upper_b", "lower_b", "upper_c", "lower_c"]
        @test bridge_part(converter, "upper_a")[2].off_conductance_S == 1e-6
        @test bridge_part(converter, "upper_b")[3] == (4, 2)
        @test bridge_part(converter, "lower_c")[3] == (3, 5)
        @test length(NuriNetwork.composite_port_domains(converter)) == 5
        with_diodes = ConverterThreePhase(; protection_diode=true, snubber=:rc)
        @test bridge_part(with_diodes, "upper_a_diode")[3] == (1, 4)
        @test length(NuriNetwork.composite_parts(with_diodes)) == 18
        rectifier = RectifierThreePhase(; forward_voltage_V=0.7)
        @test bridge_part(rectifier, "upper_c")[3] == (3, 4)
        @test bridge_part(rectifier, "lower_a")[3] == (5, 1)
        @test bridge_part(rectifier, "lower_a")[2].forward_voltage_V == 0.7
        @test length(NuriNetwork.composite_port_domains(rectifier)) == 5
        @test_throws ArgumentError ConverterThreePhase(; switching_device=:triac)
        @test_throws ArgumentError RectifierThreePhase(; on_resistance_Ohm=-1)
    end

    @testset "2. 케이스 파일 등록" begin
        converter = NuriNetwork.network_component_from_params(Dict{String, Any}("name" => "v",
            "type" => "converter_three_phase", "nodes" => ["a", "b", "c", "p", "n"], "switching_device" => "igbt"))
        @test converter.topology === :converter_three_phase
        rectifier = NuriNetwork.network_component_from_params(Dict{String, Any}("name" => "r",
            "type" => "rectifier_three_phase", "nodes" => ["a", "b", "c", "p", "n"], "forward_voltage_V" => 0.6))
        @test rectifier.topology === :rectifier_three_phase
    end

    @testset "3. 기준해 비교 (BDF)" begin
        limits = Dict("R1" => 3.2e-6, "V2" => 3.2e-6, "V1" => 1.2e-9)
        for name in ElectricalThreePhaseConverterFixtures.BRIDGE_CASE_NAMES
            case = ElectricalThreePhaseConverterFixtures.BRIDGE_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = ElectricalThreePhaseConverterFixtures.bridge_reference_outputs(name, times_s)
            system = ElectricalThreePhaseConverterFixtures.bridge_case_system(name)
            result = simulate(system, BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-12);
                t_end=case.stop_s, n_steps=case.steps)
            error = ElectricalThreePhaseConverterFixtures.bridge_relative_error(name, result.outputs["net"], reference)
            @test error <= limits[name]
        end
    end
end
