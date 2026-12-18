# 작업 305a: 연산 증폭기, Multiplier, Comparator의 식, 야코비안, 등록을 검증한다.

@testset "305a Electrical 연산 증폭기·Multiplier·Comparator" begin
    @testset "1. 자르기와 요구 값" begin
        @test NuriNetwork.ee_clamp_with_slope(3.0, -1.0, 2.0) == (2.0, 0.0)
        @test NuriNetwork.ee_clamp_with_slope(0.5, -1.0, 2.0) == (0.5, 1.0)
        multiplier = EEMultiplier()
        # X, Y는 ±10 V로 잘린다: (10 · 3)/10 − 1 = 2, A 3000배.
        @test multiplier_demand_V(multiplier, 12.0, 3.0, 1.0) ≈ 6000
        amp = BandLimitedOpAmp(; slew_rate_V_s=10, bandwidth_Hz=1)
        @test NuriNetwork.ee_band_limited_rate(amp, 1.0, 0.0) ≈ 2pi
        @test NuriNetwork.ee_band_limited_rate(amp, 1000.0, 0.0) == 10
        @test_throws ArgumentError FiniteGainOpAmp(; minimum_output_V=5, maximum_output_V=5)
        @test_throws ArgumentError EEComparator(; low_output_V=5, high_output_V=0)
    end

    @testset "2. 정적 회로" begin
        # 비반전 증폭기 (R1 1 kΩ, R2 9 kΩ): v_out = A v_s/(1 + A/10) (R_in·R_out 영향은 작다), 포화 15 V.
        for (source_V, expected_V) in ((0.5, 5.0), (3.0, 15.0))
            network = PhysicalNetwork()
            add_component!(network, "source", DCVoltageSource(; voltage_V=source_V), "s", "ground")
            add_component!(network, "amp", FiniteGainOpAmp(; gain=1e6, output_resistance_Ohm=0), "s", "m", "out")
            add_component!(network, "r1", Resistor(; resistance_Ohm=1e3), "m", "ground")
            add_component!(network, "r2", Resistor(; resistance_Ohm=9e3), "out", "m")
            add_component!(network, "voltage", VoltageSensor(), "out", "ground")
            system = BlockSystem()
            add_block!(system, "net", NetworkBlock(network))
            result = simulate(system, DormandPrince(); t_end=1e-3, n_steps=1)
            @test result.outputs["net"][1, end] ≈ expected_V rtol = 1e-4
        end
        # Comparator: 1 V > 0.5 V이면 V_OH, 부하 1 kΩ과 R_out 50 Ω 분압.
        network = PhysicalNetwork()
        add_component!(network, "plus", DCVoltageSource(; voltage_V=1), "p", "ground")
        add_component!(network, "minus", DCVoltageSource(; voltage_V=0.5), "m", "ground")
        add_component!(network, "comparator", EEComparator(), "p", "m", "out")
        add_component!(network, "load", Resistor(; resistance_Ohm=1e3), "out", "ground")
        add_component!(network, "voltage", VoltageSensor(), "out", "ground")
        system = BlockSystem()
        add_block!(system, "net", NetworkBlock(network))
        result = simulate(system, DormandPrince(); t_end=1e-3, n_steps=1)
        @test result.outputs["net"][1, end] ≈ 5 * 1000 / 1050
    end

    @testset "3. 케이스 파일 등록" begin
        params = Dict{String, Any}("name" => "a", "type" => "band_limited_op_amp", "nodes" => ["p", "m", "out"],
            "f" => 1e4, "Vdot" => 1e6)
        amp = NuriNetwork.network_component_from_params(params)
        @test amp.angular_bandwidth_rad_s ≈ 2pi * 1e4
        @test amp.slew_rate_V_s == 1e6
        comparator = Dict{String, Any}("name" => "c", "type" => "comparator_electrical", "nodes" => ["p", "m", "out"],
            "VOH" => 3.3)
        @test NuriNetwork.network_component_from_params(comparator).high_output_V == 3.3
        multiplier = Dict{String, Any}("name" => "x", "type" => "multiplier_electrical",
            "nodes" => ["x1", "x2", "y1", "y2", "z1", "z2", "out"], "K" => 5)
        @test NuriNetwork.network_component_from_params(multiplier).scaling_V == 5
        @test FiniteGainOpAmp(; gain=10).gain == 10
    end
end
