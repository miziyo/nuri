# 작업 201: Driveline 사인·잡음 원천과 일률 센서의 포트, 신호 값, 매개변수 검사를 검증한다.

@testset "201 Driveline 원천·일률 센서" begin
    @testset "1. 포트, 내부 미지수, 감시 함수" begin
        rotational = (MechanicalRotational, MechanicalRotational)
        translational = (MechanicalTranslational, MechanicalTranslational)
        # 부품, 포트 분야, 내부 미지수 수, 출력 수, 감시 함수 수.
        components = (
            (SinusoidalTorqueSource(), rotational, 0, 0, 0),
            (SinusoidalForceSource(), translational, 0, 0, 0),
            (SinusoidalRotationalVelocitySource(), rotational, 1, 0, 0),
            (SinusoidalTranslationalVelocitySource(), translational, 1, 0, 0),
            (TorqueNoiseSource(), rotational, 0, 0, 1),
            (ForceNoiseSource(), translational, 0, 0, 1),
            (RotationalVelocityNoiseSource(), rotational, 1, 0, 1),
            (TranslationalVelocityNoiseSource(), translational, 1, 0, 1),
            (RotationalPowerSensor(), rotational, 1, 1, 0),
            (TranslationalPowerSensor(), translational, 1, 1, 0),
        )
        for (component, domains, internals, outputs, guards) in components
            @test port_domains(component) == domains
            @test component_internals(component) == internals
            @test component_outputs(component) == outputs
            @test component_guards(component) == guards
        end
        noise = TorqueNoiseSource()
        @test guard_directions(noise) == (1,)
        @test initial_mode(noise) == 0
        @test next_mode(noise, 4, 1) == 5
    end

    @testset "2. 잡음 열" begin
        sequence = NoiseSequence(; mean=1.0, standard_deviation=2.0, sample_time_s=0.1, seed=3)
        # 같은 (씨앗, k)는 같은 값, 다른 씨앗은 다른 값이다.
        @test noise_value(sequence, 5) == noise_value(sequence, 5)
        other = NoiseSequence(; mean=1.0, standard_deviation=2.0, sample_time_s=0.1, seed=4)
        @test noise_value(sequence, 5) != noise_value(other, 5)
        @test noise_at_time(sequence, 0.55) == noise_value(sequence, 5)
        # 표본 2만 개의 평균과 표준편차가 (1, 2)에 가깝다.
        values = [noise_value(sequence, k) for k in 0:19999]
        sample_mean = sum(values) / length(values)
        sample_deviation = sqrt(sum(abs2, values .- sample_mean) / length(values))
        @test abs(sample_mean - 1.0) < 0.05
        @test abs(sample_deviation - 2.0) < 0.05
        uniform = NoiseSequence(; distribution=:uniform, minimum=-1.0, maximum=3.0)
        uniform_values = [noise_value(uniform, k) for k in 0:19999]
        @test all(value -> -1.0 <= value <= 3.0, uniform_values)
        @test abs(sum(uniform_values) / length(uniform_values) - 1.0) < 0.05
    end

    @testset "3. 매개변수 검사" begin
        @test_throws ArgumentError SinusoidalTorqueSource(; frequency_Hz=-1)
        @test_throws ArgumentError SinusoidalForceSource(; amplitude_N=Inf)
        @test_throws ArgumentError NoiseSequence(; distribution=:pink)
        @test_throws ArgumentError NoiseSequence(; standard_deviation=-1)
        @test_throws ArgumentError NoiseSequence(; minimum=2, maximum=1)
        @test_throws ArgumentError NoiseSequence(; sample_time_s=0)
        @test_throws ArgumentError NoiseSequence(; seed=-1)
        @test_throws ArgumentError NoiseSequence(; seed=1.5)
    end
end
