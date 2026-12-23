# 작업 311h: Bidirectional DC-DC Converter의 배치, 입력 검사, 등록, 기준해를 검증한다.

include(joinpath(REPO, "benchmarks", "lib_electrical", "bidirectional_dc_dc_fixtures.jl"))

bidirectional_part(converter, name) = only(filter(part -> part[1] == name, NuriNetwork.composite_parts(converter)))

@testset "311h Electrical Bidirectional DC-DC Converter" begin
    @testset "1. 회로 배치" begin
        nonisolated = BidirectionalDCDCConverter()
        @test bidirectional_part(nonisolated, "switch_1")[3] == (1, "a")
        @test bidirectional_part(nonisolated, "switch_2_diode")[3] == (2, "a")
        @test bidirectional_part(nonisolated, "inductor")[3] == ("a", 3)
        @test bidirectional_part(nonisolated, "capacitor_2")[3] == (3, 4)
        @test length(NuriNetwork.composite_port_domains(nonisolated)) == 4
        bridge = BidirectionalDCDCConverter(; modeling=:dual_active_bridge, coupling=0.8, protection_diode=false)
        # 2차는 d → c. 기본 직렬 L 1 µH는 L₁에 더하고 M은 그대로다.
        @test bidirectional_part(bridge, "transformer")[3] == ("a", "b", "d", "c")
        @test bidirectional_part(bridge, "transformer")[2].L1_H ≈ 0.03 + 1e-6
        @test bidirectional_part(bridge, "transformer")[2].coupling ≈ 0.8 * sqrt(0.03 / (0.03 + 1e-6))
        resistive = BidirectionalDCDCConverter(; modeling=:dual_active_bridge, inductor_resistance_Ohm=0.05)
        @test bidirectional_part(resistive, "series_resistor")[3] == ("a", "t")
        @test bidirectional_part(resistive, "transformer")[3] == ("t", "b", "d", "c")
        @test bidirectional_part(bridge, "switch_8")[3] == ("d", 4)
        # 두 쪽은 떨어져 있다 (공통 마디 short 없음). 스위치 8 + 변압기 + 용량 2.
        @test length(NuriNetwork.composite_parts(bridge)) == 11
    end

    @testset "2. 입력 검사" begin
        @test_throws ArgumentError BidirectionalDCDCConverter(; modeling=:isolated)
        @test_throws ArgumentError BidirectionalDCDCConverter(; capacitance_2_F=0)
        @test_throws ArgumentError BidirectionalDCDCConverter(; modeling=:dual_active_bridge, coupling=1)
    end

    @testset "3. 케이스 파일 등록" begin
        converter = NuriNetwork.network_component_from_params(Dict{String, Any}("name" => "d",
            "type" => "bidirectional_dc_dc_converter", "nodes" => ["a", "b", "c", "d"],
            "modeling" => "dual_active_bridge", "L1_H" => 2e-3))
        @test converter.modeling === :dual_active_bridge
    end

    @testset "4. 기준해 비교 (BDF)" begin
        for name in ElectricalBidirectionalDCDCFixtures.BIDIRECTIONAL_CASE_NAMES
            case = ElectricalBidirectionalDCDCFixtures.BIDIRECTIONAL_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = ElectricalBidirectionalDCDCFixtures.bidirectional_reference_outputs(name, times_s)
            system = ElectricalBidirectionalDCDCFixtures.bidirectional_case_system(name)
            result = simulate(system, BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-12);
                t_end=case.stop_s, n_steps=case.steps)
            error = ElectricalBidirectionalDCDCFixtures.bidirectional_relative_error(result.outputs["net"], reference)
            @test error <= 8e-9
        end
    end
end
