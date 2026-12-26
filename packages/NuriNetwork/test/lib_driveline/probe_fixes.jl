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
    # 215 Modal 마찰: 고착 감시 = |T_A − T_B| − T_max (1 − e^(−μ_s θ)), 미끄럼 감시 = β s V_rel − 1e-10.
    modal = BeltPulley(; friction=:modal)
    @test component_internals(modal) == 3
    @test component_guards(modal) == 1
    @test rechecks_after_event(modal)
    @test !rechecks_after_event(pulley)
    capacity = 1 - exp(-0.5 * pi)
    # 반대 방향 (β = −1): T_A = F_A. 한계에 장력의 1e-10배만큼 여유가 있다.
    @test belt_modal_guard(modal, 1, 20.0, 5.0, 0.0) ≈ 15.0 - 20.0 * capacity
    @test belt_modal_guard(modal, 1, 5.0, 20.0, 0.0) ≈ 15.0 - 20.0 * capacity
    @test belt_modal_guard(modal, 2, 20.0, 5.0, 0.3) ≈ -0.3 - 1e-10
    @test belt_modal_guard(modal, 3, 5.0, 20.0, -0.3) ≈ -0.3 - 1e-10
    @test_throws ArgumentError BeltPulley(; friction=:modal, static_coefficient=0.3, kinetic_coefficient=0.4)
    @test_throws ArgumentError BeltPulley(; friction=:sticky)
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

@testset "212 Transmission (기어 선택), 9단 변속기" begin
    transmission = GearTransmission()
    @test port_domains(transmission) == (MechanicalRotational, MechanicalRotational)
    @test component_inputs(transmission) == 1
    @test component_internals(transmission) == 1
    # 기어 k = round(clamp(G, −1, 6)): 0은 중립, −1은 후진.
    @test selected_gear(transmission, 1.4) == 1
    @test selected_gear(transmission, 1.6) == 2
    @test selected_gear(transmission, 9.0) == 6
    @test selected_gear(transmission, -4.0) == -1
    @test selected_gear(transmission, 0.2) == 0
    @test gear_transmission_ratio(transmission, 1) == 2.3
    @test gear_transmission_ratio(transmission, 6) == 0.6
    @test gear_transmission_ratio(transmission, -1) == -3.0
    @test_throws ArgumentError GearTransmission(; gear_ratios=[2.0, -1.0])
    @test_throws ArgumentError GearTransmission(; reverse_ratio=2)
    @test_throws ArgumentError GearTransmission(; slip_torque_N_m=3000)
    # 9단 도그 클러치 (PS 위치 연결): x = 0.01 y [m], tK = 1000 (x − 6 mm) / 7 mm. 완전히 들어가면 571.43 N·m.
    dog = NuriNetwork.scheduled_clutch_options(:dog; time_constant_s=0.05, load_gain=0.01)
    @test dog.threshold_load ≈ 0.006
    @test (0.01 - dog.threshold_load) * dog.torque_per_load_m ≈ 4000 / 7
    # PC 탐침: x = 6.356 mm에서 50.86 N·m.
    @test (0.006356 - dog.threshold_load) * dog.torque_per_load_m ≈ 50.86 atol = 0.01
    @test transmission_clutch_count(NineSpeedTransmission()) == 6
end

@testset "216 Transmission 손실" begin
    # PC 탐침 (1단 r 2.3, 출력 J 1 + 감쇠 0.1, B 1000 rpm, 정상 상태): τ_F = 4.55303 N·m를 받으면 τ_B는
    # 손실 없음 1.97958, 효율 0.95 2.08377. F가 구동 (외부 100 N·m)하면 τ_c = 95.44697, B가 받는 토크 39.42375.
    ratio = 2.3
    lossless = GearTransmission()
    @test gear_transmission_loss_factor(lossless, 1, 100.0) == (1.0, 0.0)
    @test 4.55303 / ratio ≈ 1.97958 atol = 1e-5
    constant = GearTransmission(; friction_model=:constant)
    factor, _ = gear_transmission_loss_factor(constant, 1, 207.3)
    @test factor * 4.55303 / ratio ≈ 2.08377 atol = 1e-5
    factor, _ = gear_transmission_loss_factor(constant, 1, -4346.0)
    @test factor * 95.44697 / ratio ≈ 39.42375 atol = 1e-5
    # constant는 후진에도 같은 효율, gear는 후진에 reverse_efficiency.
    @test gear_transmission_efficiency(constant, -1) == 0.95
    by_gear = GearTransmission(; friction_model=:gear, gear_efficiencies=[0.9, 0.8, 0.95, 0.95, 0.95, 0.95])
    @test gear_transmission_efficiency(by_gear, 1) == 0.9
    @test gear_transmission_efficiency(by_gear, 2) == 0.8
    @test gear_transmission_efficiency(by_gear, -1) == 0.9
    @test gear_transmission_efficiency(by_gear, 0) == 1.0
    # 일률 0에서는 손실이 없고, 계수와 미분이 양쪽에서 이어진다.
    @test gear_transmission_loss_factor(constant, 1, 0.0)[1] == 1.0
    small = 1e-9
    @test gear_transmission_loss_factor(constant, 1, small)[1] ≈ gear_transmission_loss_factor(constant, 1, -small)[1] atol = 1e-6
    for power in (2e-4, -2e-4, 5e-4)
        _, slope = gear_transmission_loss_factor(constant, 1, power)
        step = 1e-10
        difference = (gear_transmission_loss_factor(constant, 1, power + step)[1] -
                      gear_transmission_loss_factor(constant, 1, power - step)[1]) / (2step)
        @test slope ≈ difference rtol = 1e-5
    end
    @test_throws ArgumentError GearTransmission(; friction_model=:table)
    @test_throws ArgumentError GearTransmission(; friction_model=:constant, efficiency=1.2)
    @test_throws ArgumentError GearTransmission(; friction_model=:gear, gear_efficiencies=[0.9])
    @test_throws ArgumentError GearTransmission(; viscous_N_m_s_rad=(0.1,))
end

@testset "218 잡음 원천 스펙트럼 밀도 입력" begin
    # PC 탐침: σ = √(P / (2 T_s)). 토크 잡음을 감쇠기 b = 2에 물리면 ω = τ / b다.
    @test component_inputs(TorqueNoiseSource()) == 0
    source = TorqueNoiseSource(; spectral_density_input=true, sample_time_s=0.01, seed=7)
    @test component_inputs(source) == 1
    @test component_inputs(TranslationalVelocityNoiseSource(; spectral_density_input=true)) == 1
    @test_throws ArgumentError TorqueNoiseSource(; spectral_density_input=true, distribution=:uniform)
    @test_throws ArgumentError ForceNoiseSource(; spectral_density_input=true, standard_deviation=2)
    network = PhysicalNetwork()
    add_component!(network, "noise", source, "a", "ground")
    add_component!(network, "damper", RotationalDamper(; damping_N_m_s_rad=2.0), "a", "ground")
    add_component!(network, "sensor", RotationalMotionSensor(), "a", "ground")
    system = BlockSystem()
    add_block!(system, "density", Constant(4.0))
    add_block!(system, "net", NetworkBlock(network))
    connect!(system, ("density", 1), ("net", 1))
    result = simulate(system, DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-12);
        t_end=0.2, n_steps=40)
    sequence = NoiseSequence(; sample_time_s=0.01, seed=7)
    scale = sqrt(4.0 / (2 * 0.01))
    worst = 0.0
    for (column, time_s) in enumerate(result.t)
        # 기록 시각이 구간 경계와 겹치지 않는 점만 본다 (5 ms 간격 중 홀수 번째).
        if isodd(column)
            continue
        end
        expected = -scale * noise_at_time(sequence, time_s) / 2.0
        worst = max(worst, abs(abs(result.outputs["net"][1, column]) - abs(expected)))
    end
    @test worst <= 1e-9
    # CLI 등록: 기본 표본 시간 1 ms, 스펙트럼 입력.
    registered = NuriNetwork.lane_component_from_params(Dict{String, Any}("name" => "n", "type" => "torque_noise_source",
        "nodes" => ["a", "ground"], "user_seed" => 3), "torque_noise_source")
    @test registered.spectral_density_input
    @test registered.sequence.sample_time_s == 1e-3
end
