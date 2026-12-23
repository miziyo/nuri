# 작업 311x: Average-Value Voltage Source Converter (Three-Phase)의 손실 식, 입력 검사, 등록, 기준해를 검증한다.

include(joinpath(REPO, "benchmarks", "lib_electrical", "average_value_vsc_fixtures.jl"))

@testset "311x Electrical Average-Value Voltage Source Converter (Three-Phase)" begin
    @testset "1. 손실" begin
        fixed = AverageValueVoltageSourceConverterThreePhase()
        @test NuriNetwork.average_vsc_loss(fixed, 400.0, [1.0, 2.0, -3.0])[1] == 1.0
        model = AverageValueVoltageSourceConverterThreePhase(; losses=:coefficients)
        currents = [3.0, -1.0, -2.0]
        rms = sqrt(sum(currents .^ 2) / 3)
        loss, voltage_slope, current_slope = NuriNetwork.average_vsc_loss(model, 400.0, currents)
        @test loss ≈ 1 + 0.01 * 400 * rms + 1.7 * rms + 0.01 * rms^2
        @test voltage_slope ≈ 0.01 * rms
        step = 1e-6
        shifted = NuriNetwork.average_vsc_loss(model, 400.0, currents .+ [step, 0, 0])[1]
        @test (shifted - loss) / step ≈ current_slope[1] rtol = 1e-5
        @test NuriNetwork.average_vsc_loss(model, 400.0, zeros(3))[3] == zeros(3)
    end

    @testset "2. 입력 검사" begin
        @test_throws ArgumentError AverageValueVoltageSourceConverterThreePhase(; losses=:profile)
        @test_throws ArgumentError AverageValueVoltageSourceConverterThreePhase(; neutral_conductance_S=0)
        @test_throws ArgumentError AverageValueVoltageSourceConverterThreePhase(; fixed_loss_W=-1)
    end

    @testset "3. 케이스 파일 등록" begin
        converter = NuriNetwork.network_component_from_params(Dict{String, Any}("name" => "v",
            "type" => "average_value_voltage_source_converter_three_phase", "nodes" => ["a", "b", "c", "p", "n"],
            "losses" => "coefficients", "switching_coefficient" => 0.02))
        @test converter.coefficients
        @test converter.switching_coefficient == 0.02
    end

    @testset "4. 기준해 비교 (BDF)" begin
        name = "V2"
        case = ElectricalAverageValueVSCFixtures.AVERAGE_VSC_CASES[name]
        times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
        result = simulate(ElectricalAverageValueVSCFixtures.average_vsc_case_system(name),
            BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-12); t_end=case.stop_s, n_steps=case.steps)
        @test ElectricalAverageValueVSCFixtures.average_vsc_relative_error(result.outputs["net"],
            ElectricalAverageValueVSCFixtures.average_vsc_reference(name, times_s)) <= 1e-4
    end
end
