# 작업 245: Simscape Driveline 공식 예제를 풀며 더한 선택지 (엔진, 클러치의 열 포트, 변속기 손실, 타이어, 벨트)를 시험한다.

using NuriODE: NDF

const EXAMPLE_NDF = NDF(; relative_tolerance=1e-8, absolute_tolerance=1e-10)

# 회로망 하나와 상수 입력으로 시스템을 만든다.
function example_option_system(network, inputs)
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    for (index, value) in enumerate(inputs)
        add_block!(system, "u$index", Constant(value))
        connect!(system, ("u$index", 1), ("net", index))
    end
    return system
end

@testset "245 Driveline 예제의 선택지" begin
    @testset "1. 엔진의 최저 속도, 제어기, 관성" begin
        engine = GenericEngine(; maximum_power_W=100e3, speed_at_maximum_power_rad_s=500.0, maximum_speed_rad_s=700.0,
            stall_speed_rad_s=50.0, stall_threshold_rad_s=10.0)
        # 최저 속도에서 0, 문턱의 1/4 위에서 다항식 값의 tanh(1)배다.
        @test engine_maximum_torque(engine, 50.0)[1] == 0.0
        polynomial_N_m = 200 * (1 + 52.5 / 500 - (52.5 / 500)^2)
        @test engine_maximum_torque(engine, 52.5)[1] ≈ polynomial_N_m * tanh(1)
        @test NuriNetwork.component_states(engine) == 0
        controlled = GenericEngine(; idle_control=true, redline_control=true, throttle_lag=true, initial_throttle=0.3)
        @test NuriNetwork.initial_states(controlled) == [0.0, 1.0, 0.3]
        # 제어기는 기준 속도에서 0.5를 바라본다.
        controller = NuriNetwork.EngineSpeedController(; reference_rad_s=100, threshold_rad_s=2, time_constant_s=0.5)
        @test NuriNetwork.controller_rate(controller, 100.0, 0.1) ≈ 0.8
        @test NuriNetwork.controller_rate(controller, 200.0, 0.1) ≈ -0.2
        assembly = NuriNetwork.generic_engine_from_case(; inertia=true, inertia_kg_m2=0.4)
        @test assembly isa NuriNetwork.GenericEngineWithInertia
        @test assembly.shaft.inertia_kg_m2 == 0.4
        @test_throws ArgumentError GenericEngine(; stall_threshold_rad_s=0)
        @test_throws ArgumentError GenericEngine(; fuel_model=:unknown)
    end

    @testset "2. 엔진의 연료 모델" begin
        fuel(engine, speed, torque) = NuriNetwork.engine_fuel_rate(engine, speed, torque)
        @test fuel(GenericEngine(; fuel_model=:off), 100.0, 10.0) == 0.0
        @test fuel(GenericEngine(; fuel_consumption_kg_J=1e-7), 100.0, 10.0) ≈ 1e-4
        @test fuel(GenericEngine(; fuel_model=:per_revolution, fuel_per_revolution_kg=2pi * 1e-6), 100.0, 10.0) ≈ 1e-4
        table = (; fuel_speeds_rad_s=[100.0, 200.0], fuel_torques_N_m=[0.0, 50.0])
        rate = GenericEngine(; fuel_model=:speed_torque, fuel_rate_kg_s=[1.0 2.0; 3.0 6.0], table...)
        @test fuel(rate, 150.0, 25.0) ≈ 3.0
        @test fuel(rate, 500.0, 90.0) ≈ 6.0
        # b τ Ω를 점마다 구한 뒤 잇는다: (0 + 1e-8·50·100 + 0 + 2e-8·50·200) / 4.
        specific = GenericEngine(; fuel_model=:specific_torque, specific_fuel_kg_J=[1e-8 1e-8; 2e-8 2e-8], table...)
        @test fuel(specific, 150.0, 25.0) ≈ (1e-8 * 50 * 100 + 2e-8 * 50 * 200) / 4
        # 제동 평균 유효 압력 p = 2π n_c τ / V_d의 표는 같은 토크 표와 같다.
        scale = 2pi * 2 / 1e-3
        pressure = GenericEngine(; fuel_model=:specific_pressure, specific_fuel_kg_J=[1e-8 1e-8; 2e-8 2e-8],
            fuel_speeds_rad_s=[100.0, 200.0], fuel_pressures_Pa=[0.0, 50.0 * scale], displaced_volume_m3=1e-3)
        @test fuel(pressure, 150.0, 25.0) ≈ fuel(specific, 150.0, 25.0)
        @test_throws ArgumentError GenericEngine(; fuel_model=:speed_torque)
    end

    @testset "3. 클러치의 마찰열이 잃은 운동 에너지와 같다" begin
        clutch = NuriNetwork.fundamental_friction_clutch_from_case(; thermal_port=:model, heat_capacity_J_K=2.0,
            initial_temperature_K=300)
        @test clutch isa ThermalFrictionClutch
        @test NuriNetwork.fundamental_friction_clutch_from_case() isa FundamentalFrictionClutch
        @test_throws ArgumentError NuriNetwork.fundamental_friction_clutch_from_case(; thermal_port=:on)
        network = PhysicalNetwork()
        add_component!(network, "a", Inertia(; inertia_kg_m2=0.5, initial_velocity_rad_s=20.0), "a")
        add_component!(network, "b", Inertia(; inertia_kg_m2=1.0), "b")
        add_component!(network, "clutch", clutch, "a", "b", "heat")
        add_component!(network, "speed", RotationalMotionSensor(), "b", "ground")
        add_component!(network, "temperature", TemperatureSensor(), "heat", "ground")
        result = simulate(example_option_system(network, (5.0, 6.0, -6.0)), EXAMPLE_NDF; t_end=2.0, n_steps=40)
        # 함께 도는 속도 ω = J_a ω₀ / (J_a + J_b), 열 = ½ ω₀² J_a J_b / (J_a + J_b).
        @test result.outputs["net"][3, end] ≈ 20 * 0.5 / 1.5 rtol = 1e-6
        @test result.outputs["net"][5, end] ≈ 300 + 0.5 * 20^2 * (0.5 / 1.5) / 2.0 rtol = 1e-6
    end

    @testset "4. 가변 기어비 변속기의 손실" begin
        function follower_speed(efficiency, torque)
            network = PhysicalNetwork()
            add_component!(network, "source", ControlledTorqueSource(), "b", "ground")
            add_component!(network, "gear", VariableRatioTransmission(; efficiency), "b", "f")
            add_component!(network, "load", RotationalDamper(; damping_N_m_s_rad=2.0), "f", "ground")
            add_component!(network, "inertia", Inertia(; inertia_kg_m2=0.01), "f")
            add_component!(network, "speed", RotationalMotionSensor(), "f", "ground")
            result = simulate(example_option_system(network, (torque, 2.0)), EXAMPLE_NDF; t_end=1.0, n_steps=10)
            return result.outputs["net"][1, end]
        end
        ideal = follower_speed(1.0, 10.0)
        @test abs(ideal) ≈ 10.0 rtol = 1e-5
        @test follower_speed(0.8, 10.0) ≈ 0.8 * ideal rtol = 1e-5
        @test_throws ArgumentError VariableRatioTransmission(; efficiency=1.1)
        @test_throws ArgumentError VariableRatioTransmission(; power_threshold_W=0)
        @test_throws ArgumentError VariableRatioTransmission(; viscous_N_m_s_rad=[1, -1])
    end

    @testset "5. 타이어" begin
        # 하중에 따른 굴림 반지름의 편미분을 중앙 차분과 비교한다.
        wheel = NuriNetwork.LoadedWheelAxle(; growth=0.01)
        radius(speed) = NuriNetwork.loaded_rolling_radius(wheel, speed, 3000.0)
        step = 1e-4
        @test radius(40.0)[2] ≈ (radius(40.0 + step)[1] - radius(40.0 - step)[1]) / (2step) rtol = 1e-6
        @test radius(0.0)[1] < wheel.free_radius_m
        # 계수를 신호로 받는 트레드는 입력이 다섯이다.
        tire(; keywords...) = NuriNetwork.tire_magic_formula_from_case(; keywords...)
        inputs(assembly) = sum(NuriNetwork.component_inputs(part) for (_, part, _) in NuriNetwork.composite_parts(assembly))
        @test inputs(tire()) == 1
        @test inputs(tire(; parameterization=:signal)) == 5
        @test inputs(tire(; radius_model=:magic)) == 2
        # q₇ = 1, q₈ = 0이면 상수 구름 저항과 같다.
        @test NuriNetwork.magic_rolling_resistance([0.01, 0, 0, 0, 0, 0, 1, 0], 4000.0, 1.3) == (0.01, 1)
        @test_throws ArgumentError NuriNetwork.magic_rolling_resistance([0.01, 1, 0, 0, 0, 0, 1, 0], 4000.0, 1.0)
        @test_throws ArgumentError tire(; parameterization=:unknown)
        @test_throws ArgumentError tire(; radius_model=:unknown)
    end

    @testset "6. 벨트의 원심력과 반올림" begin
        pulley = BeltPulley(; friction=:modal, linear_density_kg_m=0.1)
        capacity = 1 - exp(-pulley.static_coefficient * pulley.wrap_angle_rad)
        # 고착 감시: 원심력 4 N이 풀리를 누르는 힘에서 빠진다.
        guard(centrifugal) = belt_modal_guard(pulley, 1, 20.0, 15.0, 0.0, centrifugal)
        @test guard(4.0) - guard(0.0) ≈ 4 * capacity
        # 한계와 꼭 같은 장력 차이는 반올림이 커도 미끄러지지 않는다.
        @test belt_modal_guard(pulley, 1, 1e4, 1e4 * (1 - capacity) - 1e-8, 0.0) < 0
        # 두 끝을 밀 때의 한계는 같은 크기로 당길 때와 같다.
        @test belt_modal_guard(pulley, 1, -20.0, -15.0, 0.0) == belt_modal_guard(pulley, 1, 20.0, 15.0, 0.0)
        @test_throws ArgumentError BeltPulley(; linear_density_kg_m=-1)
        moving = NuriNetwork.belt_pulley_from_case(; inertia=true, center_moves=true)
        @test length(NuriNetwork.composite_parts(moving)) == 3
    end

    @testset "7. 프로펠러의 다항식 계수" begin
        curve = NuriNetwork.PropellerPolynomial([-0.5, 0.4])
        @test curve.first_root ≈ 0.8
        @test NuriNetwork.curve_value_slope(curve, 0.2) == (-0.5 * 0.2 + 0.4, -0.5)
        @test NuriNetwork.curve_value_slope(curve, -1.0) == (0.4, 0.0)
        @test NuriNetwork.curve_value_slope(curve, 0.9) == (0.0, 0.0)
        # 추력은 멈춘 몸에서 K_T(0) ρ n² D⁴다.
        propeller = AerodynamicPropeller(; parameterization=:constant, thrust_constant=0.1, power_constant=0.05)
        thrust, torque, _ = propeller_loads(propeller, 2pi * 20, 0.0)
        @test thrust ≈ 0.1 * 1.225 * 20^2 * 1.5^4 rtol = 1e-8
        @test torque ≈ 0.05 / (2pi) * 1.225 * 20^2 * 1.5^5 rtol = 1e-8
    end

    @testset "8. 스위치가 바뀌는 순간 뒤 클러치가 풀린다" begin
        # 시계가 0.5를 지날 때 스위치가 압력을 0으로 바꾼다. 클러치는 그 순간 풀려 부하 관성이 자기 속도로 돈다.
        network = PhysicalNetwork()
        add_component!(network, "a", Inertia(; inertia_kg_m2=0.05), "a")
        add_component!(network, "b", Inertia(; inertia_kg_m2=0.1), "b")
        add_component!(network, "torque", ControlledTorqueSource(), "a", "ground")
        add_component!(network, "clutch", DiscFrictionClutch(; initial_state=:locked), "a", "b")
        add_component!(network, "speed", RotationalMotionSensor(), "b", "ground")
        system = example_option_system(network, (1.0,))
        add_block!(system, "clock", Ramp(; slope=1))
        add_block!(system, "zero", Constant(0.0))
        add_block!(system, "pressure", Constant(1e6))
        add_block!(system, "switch", Switch(0.5))
        connect!(system, ("zero", 1), ("switch", 1))
        connect!(system, ("clock", 1), ("switch", 2))
        connect!(system, ("pressure", 1), ("switch", 3))
        connect!(system, ("switch", 1), ("net", 2))
        result = simulate(system, EXAMPLE_NDF; t_end=1.0, n_steps=20)
        # 0.5 s까지 함께 1 / 0.15 rad/s²로 빨라지고 그 뒤에는 토크를 받지 않는다.
        @test result.outputs["net"][1, end] ≈ 0.5 / 0.15 rtol = 1e-5
    end

    @testset "9. 배터리의 열 포트" begin
        battery = NuriNetwork.system_level_battery_from_case(; thermal_port=:model, heat_capacity_J_K=100.0,
            initial_temperature_K=300, nominal_voltage_V=12, internal_resistance_Ohm=2)
        @test battery isa NuriNetwork.ThermalBattery
        @test NuriNetwork.system_level_battery_from_case() isa SystemLevelBattery
        @test_throws ArgumentError NuriNetwork.system_level_battery_from_case(; thermal_port=:on)
        network = PhysicalNetwork()
        add_component!(network, "battery", battery, "p", "ground", "heat")
        add_component!(network, "load", Resistor(4.0), "p", "ground")
        add_component!(network, "temperature", TemperatureSensor(), "heat", "ground")
        result = simulate(example_option_system(network, ()), EXAMPLE_NDF; t_end=10.0, n_steps=10)
        # 전류 12 / (2 + 4) = 2 A, 열 2 · 2² = 8 W, 온도 오름 8 · 10 / 100 K.
        @test result.outputs["net"][1, end] ≈ 300.8 rtol = 1e-9
    end

    @testset "10. 멈춘 부품의 모드가 되풀이되지 않는다" begin
        # 고착한 벨트에 남은 반올림 미끄럼은 미끄럼 모드로 들어간 뒤 바로 고착시키지 않는다.
        rounding = NuriNetwork.BELT_PULLEY_SLIP_ROUNDING_M_S
        @test 0 < rounding <= 1e-9
        # 힘이 없는 고착 클러치 두 개가 같은 두 축을 이어도 푼다.
        network = PhysicalNetwork()
        add_component!(network, "a", Inertia(; inertia_kg_m2=0.05), "a")
        add_component!(network, "torque", ControlledTorqueSource(), "a", "ground")
        add_component!(network, "first", DiscFrictionClutch(; initial_state=:locked), "a", "b")
        add_component!(network, "second", DiscFrictionClutch(; initial_state=:locked), "a", "b")
        add_component!(network, "b", Inertia(; inertia_kg_m2=0.1), "b")
        add_component!(network, "speed", RotationalMotionSensor(), "a", "ground")
        result = simulate(example_option_system(network, (1.0, 0.0, 0.0)), EXAMPLE_NDF; t_end=0.1, n_steps=4)
        @test result.outputs["net"][1, end] ≈ 0.1 / 0.05 rtol = 1e-6
        # 접촉한 채 멈춘 매끄러운 멈춤쇠는 1e-45의 속도로 방향을 바꾸지 않는다.
        network = PhysicalNetwork()
        stop = TranslationalHardStop(; initial_position_m=0.2)
        add_component!(network, "mass", Mass(; mass_kg=1.0), "a")
        add_component!(network, "stop", stop, "a", "ground")
        block = NetworkBlock(network)
        view = block.views[2]
        mode = NuriNetwork.initial_mode(stop)
        next_direction(velocity_m_s) = NuriNetwork.next_mode(stop, mode, 3, view,
            NuriNetwork.NetworkPoint([velocity_m_s], [velocity_m_s, 0.2], Float64[], 0.0))
        @test next_direction(1e-45) == mode
        @test next_direction(-1e-3) == mode + 1
    end
end
