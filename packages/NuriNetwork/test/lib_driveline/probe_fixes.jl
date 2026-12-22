# 작업 210: MATLAB 탐침 (2026-12-22)으로 확인한 두 모드 토크 컨버터를 시험한다.

@testset "210 두 모드 토크 컨버터" begin
    converter = TwoModeTorqueConverter()
    rpm = pi / 30
    @test port_domains(converter) == (MechanicalRotational, MechanicalRotational)
    @test initial_mode(converter) == 1
    @test component_guards(converter) == 1
    # 탐침 값: ω_I = 1000 rpm, ω_T = 300 rpm (구동), 1200 rpm (역구동).
    impeller, turbine, _ = two_mode_converter_torques(converter, 1, 1000rpm, 300rpm)
    @test impeller ≈ 68.816 atol = 1e-3
    @test turbine ≈ -125.282 atol = 1e-3
    impeller, turbine, _ = two_mode_converter_torques(converter, 2, 1000rpm, 1200rpm)
    @test impeller ≈ -46.994 atol = 1e-3
    @test turbine ≈ -impeller
    # 편미분을 중앙 차분과 비교한다.
    for mode in (1, 2)
        speeds = (1000rpm, mode == 1 ? 730rpm : 1130rpm)
        _, _, slopes = two_mode_converter_torques(converter, mode, speeds...)
        step = 1e-6
        plus = two_mode_converter_torques(converter, mode, speeds[1] + step, speeds[2])
        minus = two_mode_converter_torques(converter, mode, speeds[1] - step, speeds[2])
        @test slopes[1] ≈ (plus[1] - minus[1]) / (2step) rtol = 1e-6
        @test slopes[3] ≈ (plus[2] - minus[2]) / (2step) rtol = 1e-6
        plus = two_mode_converter_torques(converter, mode, speeds[1], speeds[2] + step)
        minus = two_mode_converter_torques(converter, mode, speeds[1], speeds[2] - step)
        @test slopes[2] ≈ (plus[1] - minus[1]) / (2step) rtol = 1e-6
        @test slopes[4] ≈ (plus[2] - minus[2]) / (2step) rtol = 1e-6
    end
    @test next_mode(converter, 1, 1) == 2
    @test next_mode(converter, 2, 1) == 1
    @test_throws ArgumentError TwoModeTorqueConverter(; speed_band_rpm=0)
end

@testset "211 Belt Pulley, Motor & Drive 포화 순서" begin
    pulley = BeltPulley()
    @test port_domains(pulley) == (MechanicalRotational, MechanicalTranslational, MechanicalTranslational,
        MechanicalTranslational)
    @test component_internals(pulley) == 2
    @test component_internals(BeltPulley(; friction=:continuous)) == 3
    # 반대 방향 (β = −1), 큰 미끄럼: E = exp(μ θ) = e^(0.5 π) (탐침의 미끄럼 시작 비 4.8105).
    ratio, _ = belt_capstan_ratio(BeltPulley(; friction=:continuous), 1.0, 100.0)
    @test ratio ≈ exp(0.5 * pi)
    @test exp(0.5 * pi) ≈ 4.8105 atol = 1e-4
    # 미분을 중앙 차분과 비교한다.
    friction_pulley = BeltPulley(; friction=:continuous, velocity_threshold_m_s=0.1)
    _, slope = belt_capstan_ratio(friction_pulley, 0.01, 50.0)
    step = 1e-7
    difference = (belt_capstan_ratio(friction_pulley, 0.01 + step, 50.0)[1] -
                  belt_capstan_ratio(friction_pulley, 0.01 - step, 50.0)[1]) / (2step)
    @test slope ≈ difference rtol = 1e-6
    @test_throws ArgumentError BeltPulley(; direction=:up)
    @test_throws ArgumentError BeltPulley(; friction=:modal)
    # 탐침: 1000 rpm에서 한계 400 N·m, 6000 rpm에서 318.31 N·m. 지연 상태 410.9는 400으로 자른다.
    motor = MotorDrive()
    rpm = pi / 30
    @test motor_electric_torque(motor, 410.9, 1000rpm)[1] == 400
    @test motor_electric_torque(motor, 500.0, 6000rpm)[1] ≈ 318.31 atol = 0.01
    @test motor_electric_torque(motor, 100.0, 1000rpm) == (100.0, 0.0)
    torque, slope = motor_electric_torque(motor, 500.0, 6000rpm)
    step = 1e-4
    difference = (motor_electric_torque(motor, 500.0, 6000rpm + step)[1] -
                  motor_electric_torque(motor, 500.0, 6000rpm - step)[1]) / (2step)
    @test slope ≈ difference rtol = 1e-6
end
