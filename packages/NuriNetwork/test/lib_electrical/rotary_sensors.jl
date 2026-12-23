# 작업 303d: 회전 위치 센서의 포트, 신호 식, 매개변수 검사, 등록을 검증한다.

@testset "303d Electrical 회전 위치 센서" begin
    @testset "1. 포트와 상태" begin
        @test length(port_domains(Resolver())) == 8
        @test component_states(Resolver()) == 1
        @test component_internals(Resolver()) == 2
        @test component_states(Resolver(; parameterization=:direct)) == 4
        @test component_internals(Resolver(; parameterization=:direct)) == 0
        @test length(port_domains(IncrementalShaftEncoder())) == 6
        @test component_guards(IncrementalShaftEncoder()) == 3
        @test length(port_domains(HallEffectRotaryEncoder())) == 6
        @test length(port_domains(HallEffectRotaryEncoder(; output=:angle))) == 2
        @test component_outputs(InductiveRotorPositionSensor(; output=:angle)) == 1
    end

    @testset "2. 신호 식" begin
        # 엔코더: θ = 0에서 A 경계, B 낮음. 색인 오프셋 0이면 Z도 경계다.
        encoder = IncrementalShaftEncoder(; pulses_per_revolution=4)
        signal_a, signal_b, signal_z = encoder_signals(encoder, 0.1)
        @test signal_a > 0
        @test signal_b < 0
        @test signal_z > 0
        # Z는 φ ∈ (0, π/N)에서만 높다.
        @test encoder_signals(encoder, pi / 4 + 0.01)[3] < 0
        @test encoder_signals(encoder, 2pi - 0.01)[3] < 0
        @test initial_mode(encoder) == 0
        # 기본 (Simscape): 축은 θ_off에서 시작하고 Z도 θ를 쓴다. θ = 0.1이면 A와 Z가 높다.
        @test initial_states(IncrementalShaftEncoder(; index_offset_rad=0.1)) == [0.1]
        @test initial_mode(IncrementalShaftEncoder(; index_offset_rad=0.1)) == 5
        # 예전 방식: 축은 0에서 시작하고 Z만 θ − θ_off를 쓴다.
        @test initial_mode(IncrementalShaftEncoder(; index_offset_rad=-0.1, offset_is_initial_angle=false)) == 4
        # Hall: v_x = V_x0 + A_x cos θ, v_y = V_y0 + A_y cos(θ − π/2 + β).
        hall = HallEffectRotaryEncoder(; x_offset_V=0.2, quadrature_error_rad=0.1)
        x_V, y_V = magnetic_sensor_voltages(hall, 0.7)
        @test x_V ≈ 0.2 + 2.5 * cos(0.7)
        @test y_V ≈ 2.5 * cos(0.7 - pi / 2 + 0.1)
        inductive = InductiveRotorPositionSensor(; tumbling_V=0.3)
        @test magnetic_sensor_voltages(inductive, 0.7)[1] ≈ 2.5 * cos(1.4) + 0.3 * sin(0.7)
    end

    @testset "3. Resolver 매개변수" begin
        direct = Resolver(; parameterization=:direct)
        @test direct.mutual_inductance_H ≈ 0.35 * sqrt(0.0016 * 0.0048)
        # 측정 임피던스: L = X/ω, M = r |R_p + jX_p|/ω.
        impedance = Resolver(; parameterization=:impedance)
        omega = 2pi * 10e3
        @test impedance.rotor_inductance_H ≈ 100 / omega
        @test impedance.mutual_inductance_H ≈ 0.5 * hypot(70, 100) / omega
    end

    @testset "4. 매개변수 검사" begin
        @test_throws ArgumentError Resolver(; parameterization=:table)
        @test_throws ArgumentError Resolver(; parameterization=:direct, coupling=1)
        @test_throws ArgumentError Resolver(; transformation_ratio=0)
        @test_throws ArgumentError IncrementalShaftEncoder(; pulses_per_revolution=0)
        @test_throws ArgumentError MagneticAngleSensor(; output=:digital)
    end

    @testset "5. 케이스 파일 등록" begin
        params = Dict{String, Any}("name" => "res", "type" => "resolver",
            "nodes" => ["p", "ground", "r", "ground", "x", "ground", "y", "ground"], "parameterization" => "direct")
        @test NuriNetwork.network_component_from_params(params).dynamic
        hall = Dict{String, Any}("name" => "h", "type" => "hall_effect_rotary_encoder", "nodes" => ["r", "ground"],
            "output" => "angle")
        @test !NuriNetwork.network_component_from_params(hall).electrical
    end
end
