# 작업 311d: Buck·Boost·Buck-Boost Converter의 배치, 입력 검사, 등록, 기준해를 검증한다.

include(joinpath(REPO, "benchmarks", "lib_electrical", "dc_dc_converters_fixtures.jl"))

part_names(converter) = [part[1] for part in NuriNetwork.composite_parts(converter)]

@testset "311d Electrical Buck, Boost, Buck-Boost Converter" begin
    @testset "1. 회로 배치" begin
        buck = BuckConverter()
        @test part_names(buck) == ["switch", "switch_diode", "diode", "inductor", "capacitor", "common"]
        @test NuriNetwork.composite_parts(buck)[3][3] == (2, "a")
        @test length(part_names(BuckConverter(; protection_diode=false))) == 5
        @test length(NuriNetwork.composite_port_domains(buck)) == 4
        synchronous = BuckConverter(; modeling=:synchronous, snubber=:rc)
        @test part_names(synchronous)[1:3] == ["switch_1", "switch_1_diode", "switch_1_snubber"]
        @test length(part_names(BuckConverter(; modeling=:synchronous, protection_diode=false))) == 5
        boost = BoostConverter()
        @test NuriNetwork.composite_parts(boost)[4][3] == ("a", 3)
        inverting = BuckBoostConverter()
        @test NuriNetwork.composite_parts(inverting)[4][3] == (3, "a")
        four = BuckBoostConverter(; modeling=:four_switch)
        @test count(name -> startswith(name, "switch_") && !endswith(name, "diode"), part_names(four)) == 4
        # GTO·사이리스터는 켜는 문턱으로 V_gt를 쓴다.
        gto = BuckConverter(; switching_device=:gto, gate_trigger_voltage_V=2)
        device = NuriNetwork.composite_parts(gto)[1][2]
        @test device.kind === :gto
        @test device.threshold_V == 2
        @test NuriNetwork.composite_parts(BoostConverter(; switching_device=:igbt))[2][2].forward_voltage_V == 0.8
    end

    @testset "2. 입력 검사" begin
        @test_throws ArgumentError BuckConverter(; modeling=:four_switch)
        @test_throws ArgumentError BuckBoostConverter(; modeling=:synchronous)
        @test_throws ArgumentError BoostConverter(; switching_device=:triac)
        @test_throws ArgumentError BuckConverter(; snubber=:rcd)
        @test_throws ArgumentError BuckConverter(; on_resistance_Ohm=1, off_conductance_S=1)
        @test_throws ArgumentError BuckConverter(; inductance_H=0)
    end

    @testset "3. 케이스 파일 등록" begin
        params = Dict{String, Any}("name" => "k", "type" => "buck_boost_converter", "nodes" => ["a", "b", "c", "d"],
            "modeling" => "four_switch", "switching_device" => "mosfet")
        converter = NuriNetwork.network_component_from_params(params)
        @test converter.modeling === :four_switch
        boost = NuriNetwork.network_component_from_params(Dict{String, Any}("name" => "b", "type" => "boost_converter",
            "nodes" => ["a", "b", "c", "d"], "inductance_H" => 1e-3))
        @test boost.topology === :boost
    end

    @testset "4. 기준해 비교 (BDF)" begin
        for name in ElectricalDCDCConverterFixtures.CONVERTER_CASE_NAMES
            case = ElectricalDCDCConverterFixtures.CONVERTER_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = ElectricalDCDCConverterFixtures.converter_reference_outputs(name, times_s)
            system = ElectricalDCDCConverterFixtures.converter_case_system(name)
            result = simulate(system, BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-12);
                t_end=case.stop_s, n_steps=case.steps)
            @test ElectricalDCDCConverterFixtures.converter_relative_error(result.outputs["net"], reference) <= 1e-8
        end
    end
end
