# 작업 311g: Three-Level Converter (Three-Phase)의 배치, 등록, 기준해를 검증한다.

include(joinpath(REPO, "benchmarks", "lib_electrical", "three_level_converter_fixtures.jl"))

level_part(converter, name) = only(filter(part -> part[1] == name, NuriNetwork.composite_parts(converter)))

@testset "311g Electrical Three-Level Converter (Three-Phase)" begin
    @testset "1. 회로 배치" begin
        converter = ThreeLevelConverterThreePhase()
        parts = NuriNetwork.composite_parts(converter)
        # 상마다 스위치 4 + 보호 다이오드 4 + 클램프 2 = 10, 세 상 30.
        @test length(parts) == 30
        @test length(NuriNetwork.composite_port_domains(converter)) == 6
        @test level_part(converter, "switch_b_1")[3] == (4, "upper_b")
        @test level_part(converter, "switch_b_4")[3] == ("lower_b", 6)
        @test level_part(converter, "clamp_c_upper")[3] == (5, "upper_c")
        @test level_part(converter, "clamp_c_lower")[3] == ("lower_c", 5)
        @test level_part(converter, "switch_a_2_diode")[3] == (1, "upper_a")
        # 게이트 순서 = 스위치 부품 순서 (a1~a4, b1~b4, c1~c4).
        switches = [part[1] for part in parts if part[2] isa NuriNetwork.SwitchingDevice]
        @test switches[5] == "switch_b_1"
        @test level_part(converter, "switch_a_1")[2].off_conductance_S == 1e-6
        @test length(NuriNetwork.composite_parts(ThreeLevelConverterThreePhase(; protection_diode=false))) == 18
        @test_throws ArgumentError ThreeLevelConverterThreePhase(; snubber=:rcd)
    end

    @testset "2. 케이스 파일 등록" begin
        converter = NuriNetwork.network_component_from_params(Dict{String, Any}("name" => "t",
            "type" => "three_level_converter_three_phase", "nodes" => ["a", "b", "c", "p", "z", "n"],
            "switching_device" => "mosfet"))
        @test converter.topology === :three_level_converter
    end

    @testset "3. 기준해 비교 (BDF)" begin
        for name in ElectricalThreeLevelConverterFixtures.LEVEL_CASE_NAMES
            case = ElectricalThreeLevelConverterFixtures.LEVEL_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = ElectricalThreeLevelConverterFixtures.level_reference_outputs(name, times_s)
            system = ElectricalThreeLevelConverterFixtures.level_case_system(name)
            result = simulate(system, BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-12);
                t_end=case.stop_s, n_steps=case.steps)
            @test ElectricalThreeLevelConverterFixtures.level_relative_error(result.outputs["net"], reference) <= 8.5e-10
        end
    end
end
