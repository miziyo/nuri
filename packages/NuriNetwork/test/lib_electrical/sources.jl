# 작업 301: 파형, 파형 원천, 공급 레일의 식, 시간 미분, 매개변수 검사, 케이스 파일 등록을 검증한다.

@testset "301 Electrical 파형 원천" begin
    @testset "1. 파형 값" begin
        pulse = PulseWaveform(; initial=1, pulsed=3, delay_s=1, rise_s=1, fall_s=2, width_s=1, period_s=10)
        # 지연 전 1, 오름 중간 2, 꼭대기 3, 내림 중간 2, 끝난 뒤 1, 다음 주기 오름 중간 2.
        @test waveform_value(pulse, 0.5) == 1.0
        @test waveform_value(pulse, 1.5) == 2.0
        @test waveform_value(pulse, 2.5) == 3.0
        @test waveform_value(pulse, 4.0) == 2.0
        @test waveform_value(pulse, 6.0) == 1.0
        @test waveform_value(pulse, 11.5) ≈ 2.0
        @test waveform_rate(pulse, 1.5) == 2.0
        @test waveform_rate(pulse, 4.0) == -1.0

        pwl = PiecewiseLinearWaveform([0.0, 1.0, 3.0], [0.0, 2.0, 1.0])
        @test waveform_value(pwl, -1.0) == 0.0
        @test waveform_value(pwl, 0.5) == 1.0
        @test waveform_value(pwl, 2.0) == 1.5
        @test waveform_value(pwl, 4.0) == 1.0
        repeated = PiecewiseLinearWaveform([0.0, 1.0, 3.0], [0.0, 2.0, 1.0]; repeat=true)
        @test waveform_value(repeated, 3.5) ≈ 1.0

        sine = SineWaveform(; offset=1, amplitude=2, frequency_Hz=1, phase_rad=pi / 2, delay_s=1, damping_1_s=0.5)
        @test waveform_value(sine, 0.5) == 3.0
        @test waveform_value(sine, 2.0) ≈ 1 + 2 * exp(-0.5)
        exponential = ExponentialWaveform(; initial=0, pulsed=1, rise_delay_s=0, rise_time_constant_s=1,
            fall_delay_s=2, fall_time_constant_s=1)
        @test waveform_value(exponential, 1.0) ≈ 1 - exp(-1)
        @test waveform_value(exponential, 3.0) ≈ (1 - exp(-3)) - (1 - exp(-1))
        sffm = SFFMWaveform(; offset=0, amplitude=1, carrier_frequency_Hz=1, modulation_index=0, signal_frequency_Hz=1)
        @test waveform_value(sffm, 0.25) ≈ 1.0
    end

    @testset "2. 시간 미분은 중심 차분과 맞는다" begin
        waveforms = (
            SineWaveform(; offset=0.5, amplitude=2, frequency_Hz=3, phase_rad=0.3, delay_s=0.1, damping_1_s=2),
            ExponentialWaveform(; rise_delay_s=0.1, rise_time_constant_s=0.2, fall_delay_s=0.4, fall_time_constant_s=0.3),
            SFFMWaveform(; carrier_frequency_Hz=5, modulation_index=2, signal_frequency_Hz=1),
            SumWaveform(ConstantWaveform(2.0), SineWaveform(; frequency_Hz=2)),
        )
        step_s = 1e-6
        for waveform in waveforms, time_s in (0.27, 0.53, 0.81)
            central = (waveform_value(waveform, time_s + step_s) - waveform_value(waveform, time_s - step_s)) / (2 * step_s)
            @test isapprox(waveform_rate(waveform, time_s), central; rtol=1e-6, atol=1e-8)
        end
    end

    @testset "3. 원천 부품" begin
        @test port_domains(SupplyRail()) == (Electrical,)
        @test component_internals(PulseVoltageSource()) == 1
        @test component_internals(PulseCurrentSource()) == 0
        @test PositiveSupplyRail(; voltage_V=5).voltage_V == 5.0
        @test_throws ArgumentError PositiveSupplyRail(; voltage_V=-5)
        @test_throws ArgumentError NegativeSupplyRail(; voltage_V=5)
        @test_throws ArgumentError PulseWaveform(; rise_s=1, width_s=1, fall_s=1, period_s=2)
        @test_throws ArgumentError PiecewiseLinearWaveform([0.0, 0.0], [1.0, 2.0])
        @test_throws ArgumentError PiecewiseLinearWaveform([0.0], [1.0])
        @test_throws ArgumentError ExponentialWaveform(; rise_delay_s=1, fall_delay_s=1)
        @test_throws ArgumentError SineWaveform(; frequency_Hz=0)
    end

    @testset "4. 케이스 파일 등록" begin
        params = Dict{String, Any}("name" => "v", "type" => "pulse_voltage_source", "nodes" => ["a", "ground"],
            "V1" => 0.0, "V2" => 5.0, "TR" => 1e-3, "TF" => 1e-3, "PW" => 2e-3, "PER" => 10e-3)
        source = NuriNetwork.network_component_from_params(params)
        @test source isa WaveformVoltageSource
        @test waveform_value(source.waveform, 2e-3) == 5.0
        pwl = Dict{String, Any}("name" => "i", "type" => "piecewise_linear_current_source", "nodes" => ["a", "ground"],
            "t" => [0.0, 1.0], "i" => [0.0, 4.0])
        @test waveform_value(NuriNetwork.network_component_from_params(pwl).waveform, 0.5) == 2.0
    end
end
