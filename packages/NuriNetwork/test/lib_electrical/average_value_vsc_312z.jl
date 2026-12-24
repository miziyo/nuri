# 작업 312z: Average-Value Voltage Source Converter (Three-Phase)의 크기·각 입력과 손실 표 방식을 PC 측정 식과 Simscape 기록
# (docs/problems/312z-pc-probe.md 1절)에 비교한다. 전체 5사례는 benchmarks/lib_electrical/bench_three_phase_vsc_312z.jl.

include(joinpath(REPO, "benchmarks", "lib_electrical", "three_phase_vsc_312z_fixtures.jl"))

@testset "312z three-phase average-value VSC (input, losses)" begin
    solver = BDF(; relative_tolerance=1e-8, absolute_tolerance=1e-10)

    @testset "1. 손실 표 맞춤" begin
        # 정확한 2차식 표는 그 계수를 그대로 돌려준다.
        currents = [2.0, 5.0, 9.0, 14.0]
        fitted = NuriNetwork.average_vsc_loss_fit(currents, 3.0 .+ 1.5 .* currents .+ 0.2 .* currents .^ 2)
        @test collect(fitted) ≈ [3.0, 1.5, 0.2]
        table = AverageValueVoltageSourceConverterThreePhase(; losses=:table, nominal_dc_voltage_V=300)
        @test table.table
        @test NuriNetwork.component_inputs(table) == 3
        c0, c1, c2 = table.table_coefficients
        # V_dc = 2 V_nom이면 1차 항이 두 배다.
        loss, voltage_slope, _ = NuriNetwork.average_vsc_loss(table, 600.0, [6.0, -3.0, -3.0])
        rms = sqrt(sum([6.0, -3.0, -3.0] .^ 2) / 3)
        @test loss ≈ c0 + c1 * 2 * rms + c2 * rms^2
        @test voltage_slope ≈ c1 * rms / 300
        @test_throws ArgumentError AverageValueVoltageSourceConverterThreePhase(; losses=:table,
            loss_table_W=[1, 2], loss_table_currents_A=[1, 2])
        # c₀ ≤ 0 또는 c₁ < 0이면 오류 (PC 측정).
        @test_throws ArgumentError AverageValueVoltageSourceConverterThreePhase(; losses=:table,
            loss_table_W=[0, 3, 8], loss_table_currents_A=[1, 2, 3])
        @test_throws ArgumentError AverageValueVoltageSourceConverterThreePhase(; losses=:table,
            loss_table_W=[5, 4, 5], loss_table_currents_A=[1, 2, 3])
        @test_throws ArgumentError AverageValueVoltageSourceConverterThreePhase(; input=:pwm)
        @test NuriNetwork.component_inputs(AverageValueVoltageSourceConverterThreePhase(; input=:magnitude_angle)) == 2
    end

    @testset "2. 야코비안 = 차분" begin
        view = NuriNetwork.LocalView([1, 2, 3, 4, 5], 6:9, 1:0, 1:3, 1:0, 1:0)
        z = [80.0, -30.0, -45.0, 310.0, 2.0, 4.0, -1.5, -2.0, 0.3]
        for (converter, u) in ((AverageValueVoltageSourceConverterThreePhase(; losses=:table), [0.5, -0.2, 0.7]),
                (AverageValueVoltageSourceConverterThreePhase(; input=:magnitude_angle, losses=:coefficients),
                    [100.0, 0.3, 0.0]))
            function residual_at(values)
                residual = zeros(9)
                jacobian = zeros(9, 9)
                NuriNetwork.evaluate!(residual, jacobian, converter, view,
                    NuriNetwork.NetworkPoint(values, Float64[], u, 0.004), 0)
                return residual, jacobian
            end
            residual, jacobian = residual_at(z)
            for j in 1:9
                step = 1e-6
                upper = copy(z)
                lower = copy(z)
                upper[j] += step
                lower[j] -= step
                @test (residual_at(upper)[1] .- residual_at(lower)[1]) ./ (2step) ≈ jacobian[:, j] rtol = 1e-6 atol = 1e-8
            end
        end
        # 크기·각: v_k − v_0 = √(2/3) V_t sin(ωt + φ − (k − 1)2π/3).
        converter = AverageValueVoltageSourceConverterThreePhase(; input=:magnitude_angle)
        residual = zeros(9)
        NuriNetwork.evaluate!(residual, zeros(9, 9), converter, view,
            NuriNetwork.NetworkPoint(z, Float64[], [100.0, 0.3, 0.0], 0.004), 0)
        @test residual[6] ≈ z[1] - z[9] - sqrt(2 / 3) * 100 * sin(120pi * 0.004 + 0.3)
    end

    @testset "3. Simscape 기록: $name" for name in ("av_three_angle", "av_three_profile")
        errors = ElectricalThreePhaseVSC312zFixtures.three_vsc_errors(name, solver)[1]
        for column in keys(errors)
            @test errors[column] <= (startswith(column, "i") ? 2e-5 : 1e-6)
        end
    end
end

@testset "312z three-phase average-value VSC case file keys" begin
    converter = NuriNetwork.lane_component_from_params(Dict{String, Any}("name" => "v",
        "type" => "average_value_voltage_source_converter_three_phase", "nodes" => ["a", "b", "c", "p", "n"],
        "input" => "magnitude_angle", "losses" => "table", "loss_table_W" => Any[10, 20, 40],
        "loss_table_currents_A" => Any[1, 4, 8], "nominal_dc_voltage_V" => 400),
        "average_value_voltage_source_converter_three_phase")
    @test converter.magnitude_angle
    @test converter.table
    @test converter.nominal_dc_voltage_V == 400
end
