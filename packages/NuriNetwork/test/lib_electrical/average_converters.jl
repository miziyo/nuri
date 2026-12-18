# 작업 310a: Average-Value DC-DC Converter, Average-Value Rectifier·Inverter의 식, 검사, 등록, 기준해를 검증한다.

include(joinpath(REPO, "benchmarks", "lib_electrical", "average_converters_fixtures.jl"))

@testset "310a Electrical Average-Value DC-DC·Rectifier·Inverter" begin
    @testset "1. 식과 검사" begin
        @test dcdc_voltage_ratio(AverageValueDCDCConverter(), 0.3) == 0.3
        @test dcdc_voltage_ratio(AverageValueDCDCConverter(; converter_type=:boost), 0.5) == 2.0
        @test dcdc_voltage_ratio(AverageValueDCDCConverter(; converter_type=:buck_boost), 0.6) ≈ 1.5
        table = AverageValueDCDCConverter(; efficiency=:tabulated)
        # 표 밖은 가장 가까운 값, 안은 선형 보간.
        @test NuriNetwork.ee_dcdc_efficiency(table, 10.0) == (0.98, 0.0)
        @test NuriNetwork.ee_dcdc_efficiency(table, -1.0)[1] ≈ 0.925
        @test component_internals(AverageValueDCDCConverter(; control=:current_reference)) == 0
        @test_throws ArgumentError AverageValueDCDCConverter(; efficiency_percent=120)
        @test_throws ArgumentError AverageValueDCDCConverter(; converter_type=:cuk)
        inverter = AverageValueInverter()
        @test inverter.peak_gain ≈ sqrt(2 / 3) * sqrt(6) / pi
        @test NuriNetwork.next_mode(inverter, 0, 1) == 1
        @test NuriNetwork.next_mode(inverter, 1, 2) == 0
        @test_throws ArgumentError AverageValueInverter(; turn_on_V=50, turn_off_V=75)
        @test AverageValueRectifier(; rated_voltage_V=100, fixed_loss_W=50).fixed_conductance_S ≈ 0.005
    end

    @testset "2. 케이스 파일 등록" begin
        dcdc = Dict{String, Any}("name" => "d", "type" => "average_value_dcdc_converter", "nodes" => ["a", "b", "c", "d"],
            "converter_type" => "boost", "control" => "voltage_reference")
        @test NuriNetwork.network_component_from_params(dcdc).control == :voltage_reference
        rectifier = Dict{String, Any}("name" => "r", "type" => "average_value_rectifier",
            "nodes" => ["a", "b", "c", "p", "n"], "V_rated" => 400)
        @test NuriNetwork.network_component_from_params(rectifier).fixed_conductance_S ≈ 1e3 / 400^2
        inverter = Dict{String, Any}("name" => "i", "type" => "average_value_inverter",
            "nodes" => ["p", "n", "a", "b", "c"], "V_on" => 200, "V_off" => 150)
        @test NuriNetwork.network_component_from_params(inverter).turn_on_V == 200
    end

    @testset "3. 기준해 비교 (DOPRI5)" begin
        for name in ElectricalAverageConvertersFixtures.AVERAGE_CONVERTER_CASE_NAMES
            case = ElectricalAverageConvertersFixtures.AVERAGE_CONVERTER_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = ElectricalAverageConvertersFixtures.average_converter_reference_outputs(name, times_s)
            if name == "I2"
                # 15 ms 뒤 꺼져 상 전류가 0이 되는지 확인한다.
                @test reference[2, end] == 0
                @test maximum(abs, reference[2, 1:300]) > 1
            end
            system = ElectricalAverageConvertersFixtures.average_converter_case_system(name)
            result = simulate(system, DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-12);
                t_end=case.stop_s, n_steps=case.steps)
            outputs = result.outputs["net"][1:size(reference, 1), :]
            @test ElectricalAverageConvertersFixtures.average_converter_relative_error(outputs, reference) <= 1e-8
        end
    end
end
