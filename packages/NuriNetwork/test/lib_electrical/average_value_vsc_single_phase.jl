# 작업 312z: Average-Value Voltage Source Converter (단상)를 PC 측정 식과 Simscape 기록 (docs/problems/312z-pc-probe.md
# 1절)에 비교한다. 전체 3사례는 benchmarks/lib_electrical/bench_single_phase_vsc.jl.

include(joinpath(REPO, "benchmarks", "lib_electrical", "single_phase_vsc_fixtures.jl"))

function single_vsc_local_jacobian(component, z, x, u, t)
    count = length(z)
    view = NuriNetwork.LocalView([1, 2, 3, 4], 5:5, 1:1, 1:length(u), 1:0, 1:1)
    function residual_at(values)
        residual = zeros(count)
        jacobian = zeros(count, count)
        NuriNetwork.evaluate!(residual, jacobian, component, view, NuriNetwork.NetworkPoint(values, x, u, t), 1)
        return residual, jacobian
    end
    residual, jacobian = residual_at(z)
    difference = zeros(count, count)
    step = 1e-6
    for j in 1:count
        upper = copy(z)
        lower = copy(z)
        upper[j] += step
        lower[j] -= step
        difference[:, j] = (residual_at(upper)[1] .- residual_at(lower)[1]) ./ (2step)
    end
    return residual, jacobian, difference
end

@testset "312z single-phase average-value VSC" begin
    solver = BDF(; relative_tolerance=1e-8, absolute_tolerance=1e-10)

    @testset "1. 매개변수" begin
        converter = AverageValueVoltageSourceConverter()
        @test converter.period_s ≈ 1 / 60
        @test converter.averaging_start_s ≈ 1 / 60
        @test NuriNetwork.component_inputs(converter) == 1
        @test NuriNetwork.component_inputs(AverageValueVoltageSourceConverter(; input=:magnitude_angle)) == 2
        @test length(NuriNetwork.port_domains(converter)) == 4
        @test_throws ArgumentError AverageValueVoltageSourceConverter(; input=:pwm)
        @test_throws ArgumentError AverageValueVoltageSourceConverter(; rated_frequency_Hz=0)
        @test_throws ArgumentError AverageValueVoltageSourceConverter(; window_samples=4)
        @test_throws ArgumentError AverageValueVoltageSourceConverter(; averaging_start_s=-1)
    end

    @testset "2. 야코비안 = 차분, 전하 보존" begin
        z = [120.0, -15.0, 310.0, 4.0, 7.5]
        for (converter, u, t) in ((AverageValueVoltageSourceConverter(), [0.4], 0.02),
                (AverageValueVoltageSourceConverter(), [0.4], 0.001),
                (AverageValueVoltageSourceConverter(; input=:magnitude_angle), [100.0, 0.3], 0.02))
            residual, jacobian, difference = single_vsc_local_jacobian(converter, z, [250.0], u, t)
            @test isapprox(jacobian, difference; rtol=1e-6, atol=1e-8)
            # 교류 쪽: a로 들어간 전류가 b로 나온다 (Simscape 변조파 방식과 다르다).
            @test residual[1] + residual[2] ≈ 0 atol = 1e-12
            @test residual[3] + residual[4] ≈ 0 atol = 1e-12
        end
        # 평균 구간: i_dc = −Y/(T V_dc) (기록이 시작 표본뿐이면 Y(t − T) = 0).
        residual, _, _ = single_vsc_local_jacobian(AverageValueVoltageSourceConverter(), z, [250.0], [0.4], 0.02)
        @test residual[3] ≈ -250.0 * 60 / (310.0 - 4.0)
        # 평균 전: I_dc0.
        residual, _, _ = single_vsc_local_jacobian(AverageValueVoltageSourceConverter(; initial_dc_current_A=5), z,
            [250.0], [0.4], 0.001)
        @test residual[3] ≈ 5.0
    end

    @testset "3. Simscape 기록: $name" for name in ("av_single", "av_single_angle")
        errors = ElectricalSinglePhaseVSCFixtures.single_vsc_errors(name, solver)[1]
        limit = name == "av_single" ? 2e-2 : 2e-5
        for column in keys(errors)
            @test errors[column] <= limit
        end
    end
end

@testset "312z single-phase average-value VSC case file keys" begin
    converter = NuriNetwork.lane_component_from_params(Dict{String, Any}("name" => "vsc",
        "type" => "average_value_voltage_source_converter", "nodes" => ["a", "b", "p", "n"],
        "input" => "magnitude_angle", "rated_frequency_Hz" => 50, "initial_dc_current_A" => 2),
        "average_value_voltage_source_converter")
    @test converter isa AverageValueVoltageSourceConverter
    @test converter.magnitude_angle
    @test converter.period_s ≈ 0.02
    @test converter.initial_dc_current_A == 2
end
