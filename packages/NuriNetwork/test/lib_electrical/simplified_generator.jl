# 작업 312z: Simplified Generator를 PC 측정 식과 Simscape 기록 (docs/problems/312z-pc-probe.md 2절)에 비교한다.
# 전체 4사례는 benchmarks/lib_electrical/bench_simplified_generator.jl.

include(joinpath(REPO, "benchmarks", "lib_electrical", "simplified_generator_fixtures.jl"))

@testset "312z Simplified Generator" begin
    solver = BDF(; relative_tolerance=1e-8, absolute_tolerance=1e-10)

    @testset "1. 매개변수" begin
        generator = SimplifiedGenerator()
        # X/R 방식: Z = 480²/1e6, R = Z/√226, L = 15 R/(2π 60) (측정 문서 2절의 0.61 mH, 0.0153 Ω).
        @test generator.resistance_Ohm ≈ 0.2304 / sqrt(226)
        @test generator.inductance_H ≈ 15 * 0.2304 / sqrt(226) / (120pi)
        @test isapprox(generator.inductance_H, 0.61e-3; rtol=1e-3)
        @test generator.peak_phase_V ≈ sqrt(2 / 3) * 480
        rl = SimplifiedGenerator(; impedance=:series_rl, resistance_Ohm=0.02, inductance_H=1e-3)
        @test rl.resistance_Ohm == 0.02
        @test rl.inductance_H == 1e-3
        @test NuriNetwork.component_outputs(generator) == 0
        @test NuriNetwork.component_outputs(SimplifiedGenerator(; instrumented=true)) == 10
        @test_throws ArgumentError SimplifiedGenerator(; impedance=:table)
        @test_throws ArgumentError SimplifiedGenerator(; efficiency=1.2)
        @test_throws ArgumentError SimplifiedGenerator(; x_r_ratio=0)
        @test_throws ArgumentError SimplifiedGenerator(; initial_currents_A=[1, 2])
    end

    @testset "2. 야코비안 = 차분, 상태 미분" begin
        generator = SimplifiedGenerator(; instrumented=true)
        view = NuriNetwork.LocalView([1, 2, 3, 4, 5, 6], 7:7, 1:7, 1:1, 1:10, 1:0)
        z = [190.0, 1.5, 300.0, -120.0, -170.0, 2.0, 40.0]
        x = [10.0, -4.0, -6.0, 5000.0, 0.02, 1.3, 188.0]
        u = [0.5]
        residual = zeros(7)
        jacobian = zeros(7, 7)
        NuriNetwork.evaluate!(residual, jacobian, generator, view, NuriNetwork.NetworkPoint(z, x, u, 0.0), 0)
        for j in 1:7
            step = 1e-6
            shifted = copy(z)
            shifted[j] += step
            upper = zeros(7)
            NuriNetwork.evaluate!(upper, zeros(7, 7), generator, view, NuriNetwork.NetworkPoint(shifted, x, u, 0.0), 0)
            @test (upper .- residual) ./ step ≈ jacobian[:, j] atol = 1e-6
        end
        # 상 전류는 단자에서 나가고 중성점으로 돌아온다.
        @test residual[3] ≈ -10.0
        @test residual[6] ≈ 0.0 atol = 1e-12
        dx = zeros(7)
        point = NuriNetwork.NetworkPoint(z, x, u, 0.0)
        NuriNetwork.state_derivatives!(dx, generator, view, point, 0)
        phase_V = z[3:5] .- z[6]
        @test dx[4] ≈ (sum(phase_V .* x[1:3]) - x[4]) / 1e-3
        @test dx[5] ≈ (0.1 * (0.5 - z[7] * x[7] / 1e5) - x[5]) / 0.01
        @test dx[6] ≈ 120pi * 1.02
        @test dx[7] ≈ z[7] - x[4] / (0.95 * (x[7] + 0.01))
        e_a = sqrt(2 / 3) * 480 * cos(1.3)
        @test dx[1] ≈ (e_a - phase_V[1] - generator.resistance_Ohm * x[1]) / generator.inductance_H
    end

    @testset "3. Simscape 기록: $name" for name in ("gn_no_load", "gn_shaft")
        errors = ElectricalSimplifiedGeneratorFixtures.generator_errors(name, solver)[1]
        for column in keys(errors)
            @test errors[column] <= (column in ("shaft_torque_Nm", "mechanical_power_pu") ? 5e-5 : 1e-5)
        end
    end
end

@testset "312z Simplified Generator case file keys" begin
    generator = NuriNetwork.lane_component_from_params(Dict{String, Any}("name" => "g", "type" => "simplified_generator",
        "nodes" => ["r", "c", "a", "b", "c", "n"], "impedance" => "series_rl", "resistance_Ohm" => 0.05,
        "inductance_H" => 2e-3, "line_voltage_V" => 400), "simplified_generator")
    @test generator isa SimplifiedGenerator
    @test generator.resistance_Ohm == 0.05
    @test generator.peak_phase_V ≈ sqrt(2 / 3) * 400
end
