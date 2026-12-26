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

    @testset "5. 펄스의 순간 전환과 무한한 폭 또는 주기" begin
        # 계단은 지연까지 초기값, 이후에는 끝값이다. 양쪽 전이 시간이 0이어도 나누지 않는다.
        level = PulseWaveform(; initial=2, pulsed=-1, delay_s=1, rise_s=0, fall_s=0, width_s=Inf, period_s=Inf)
        @test waveform_value(level, prevfloat(1.0)) == 2
        @test waveform_value(level, 1.0) == -1
        @test waveform_value(level, 1e9) == -1
        @test waveform_rate(level, 1.0) == 0
        rectangle = PulseWaveform(; delay_s=0.125, rise_s=0, fall_s=0, width_s=0.25, period_s=0.5)
        @test waveform_value(rectangle, 0.125) == 1
        @test waveform_value(rectangle, prevfloat(0.375)) == 1
        @test waveform_value(rectangle, 0.375) == 0
        @test waveform_value(rectangle, 0.625) == 1
        @test waveform_rate(rectangle, 0.375) == 0

        # 폭은 유한하고 주기만 무한한 경우 상승과 하강을 각각 한 번 지난다.
        single = PulseWaveform(; initial=-2, pulsed=3, rise_s=0.5, fall_s=0.25, width_s=1, period_s=Inf)
        @test waveform_value(single, 0.25) == 0.5
        @test waveform_rate(single, 0.25) == 10
        @test waveform_value(single, 1.5) == 3
        @test waveform_rate(single, 1.625) == -20
        @test waveform_value(single, 1.75) == -2
        @test waveform_value(single, 10.5) == -2
        @test waveform_rate(single, 10.5) == 0
        repeating = PulseWaveform(; rise_s=0.125, width_s=Inf, period_s=1)
        @test waveform_value(repeating, prevfloat(1.0)) == 1
        @test waveform_value(repeating, 1.0) == 0
        @test waveform_value(repeating, 1.0625) == 0.5

        # 전압과 전류 모두 케이스 입력의 Inf를 같은 파형으로 읽는다.
        voltage = Dict{String, Any}("name" => "drive", "type" => "pulse_voltage_source",
            "nodes" => ["x", "ground"], "TR" => 1.0, "TF" => 0.0, "PW" => Inf, "PER" => Inf)
        ramp = NuriNetwork.network_component_from_params(voltage)
        @test waveform_value(ramp.waveform, 0.5) == 0.5
        @test waveform_rate(ramp.waveform, 0.5) == 1
        @test waveform_value(ramp.waveform, 2.0) == 1
        current = Dict{String, Any}("name" => "drive", "type" => "pulse_current_source",
            "nodes" => ["x", "ground"], "TR" => 0.0, "TF" => 0.0, "PW" => 1.0, "PER" => Inf)
        once = NuriNetwork.network_component_from_params(current)
        @test waveform_value(once.waveform, 0.0) == 1
        @test waveform_value(once.waveform, 1.0) == 0
        @test_throws ArgumentError PulseWaveform(; rise_s=-1)
        @test_throws ArgumentError PulseWaveform(; fall_s=-1)
        @test_throws ArgumentError PulseWaveform(; fall_s=Inf)
        @test_throws ArgumentError PulseWaveform(; rise_s=NaN)
        @test_throws ArgumentError PulseWaveform(; delay_s=Inf)
        @test_throws ArgumentError PulseWaveform(; width_s=NaN)
        @test_throws ArgumentError PulseWaveform(; width_s=-Inf)
        @test_throws ArgumentError PulseWaveform(; period_s=-Inf)
        @test_throws ArgumentError PulseWaveform(; period_s=0)
        @test_throws ArgumentError PulseWaveform(; width_s=1.25, period_s=1)
        @test_throws ArgumentError PulseWaveform(; rise_s=2, width_s=Inf, period_s=1)
    end
end

@testset "301 직선 외삽과 전류원의 병렬 전도" begin
    times = [0.25, 0.5, 1.0]
    values = [1.0, 0.5, 2.0]
    extended = PiecewiseLinearWaveform(times, values; linear_extrapolation=true)
    clamped = PiecewiseLinearWaveform(times, values)
    @test waveform_value(extended, 0.0) == 1.5
    @test waveform_value(extended, 1.5) == 3.5
    @test waveform_value(clamped, 0.0) == 1.0
    @test waveform_value(clamped, 1.5) == 2.0
    @test waveform_value(extended, 1.0) == 2.0
    @test waveform_value(extended, 0.25) == 1.0
    @test waveform_rate(extended, 0.1) == -2.0
    @test waveform_rate(extended, 1.1) == 3.0
    @test_throws ArgumentError PiecewiseLinearWaveform(times, values; linear_extrapolation=true, repeat=true)
    for t in (0.125, 0.375, 0.625, 1.25)
        dt = 1e-6
        derivative = (waveform_value(extended, t + dt) - waveform_value(extended, t - dt)) / (2 * dt)
        @test waveform_rate(extended, t) ≈ derivative rtol=1e-6
    end
    @test PulseCurrentSource() isa WaveformCurrentSource
    shunted = PulseCurrentSource(; initial_A=0.25, delay_s=1, minimum_conductance=true)
    @test shunted.minimum_conductance_S == 1e-12
    @test waveform_value(shunted.waveform, 0.5) == 0.25
    environment = (temperature_K=300.15, minimum_conductance_S=0.02)
    connected = NuriNetwork.with_domain_parameters(shunted, (environment, environment))
    @test connected.minimum_conductance_S == 0.02
    @test connected.waveform === shunted.waveform
    @test NuriNetwork.with_domain_parameters(shunted, (nothing, nothing)) === shunted
end

@testset "301 직사각파의 10진 전환 시각" begin
    rectangle = PulseWaveform(; initial=0, pulsed=5, rise_s=0, fall_s=0, width_s=10e-6, period_s=20e-6)
    # 15 µs 간격의 401시점. 4표본마다 켜지고 2표본 뒤에는 이미 꺼져 있다.
    samples = [waveform_value(rectangle, n * 15 / 1e6) for n in 0:400]
    @test samples == [mod(n, 4) in (0, 3) ? 5 : 0 for n in 0:400]
    for n in (1, 3, 7, 39, 300, 100003)
        rising = 20 * n / 1e6
        falling = (20 * n + 10) / 1e6
        @test waveform_value(rectangle, prevfloat(rising)) == 0
        @test waveform_value(rectangle, rising) == 5
        @test waveform_value(rectangle, nextfloat(rising)) == 5
        @test waveform_value(rectangle, prevfloat(falling)) == 5
        @test waveform_value(rectangle, falling) == 0
        @test waveform_value(rectangle, nextfloat(falling)) == 0
    end
    shifted = PulseWaveform(; delay_s=0.33e-6, rise_s=0, fall_s=0, width_s=4e-6, period_s=16.667e-6)
    @test waveform_value(shifted, prevfloat(4333.75e-6)) == 0
    @test waveform_value(shifted, 4333.75e-6) == 1
    @test waveform_value(shifted, 4337.75e-6) == 0
    @test waveform_rate(shifted, 4337.75e-6) == 0
    @test waveform_value(shifted, 1e11) in (0, 1)
    nondecimal = PulseWaveform(; rise_s=0, fall_s=0, width_s=1/7, period_s=1/3)
    @test waveform_value(nondecimal, 1/3) == 1
    @test waveform_value(nondecimal, 1/7) == 0
end
