# Band Brake, Double-Shoe Brake, Disc Friction Clutch의 부품 계약, 정적 토크, 시험 모델 D1~D4,
# 희소·조밀 일치, CLI와 회귀를 검증한다. 클러치 도우미 `two_inertia_system`은 friction_clutches.jl에서 온다.

include(joinpath(REPO, "benchmarks", "brake_fixtures.jl"))
using .BrakeFixtures

# 정적 토크 시험 회로: ControlledAngularVelocitySource (n − 기준), TorqueSensor (n − a), 브레이크 (a).
# 회로망 입력 순서는 각속도 원천 [rad/s], 브레이크 입력 F [N]이다. 센서 출력은 브레이크가 받는 토크 τ_b [N·m]다.
function static_brake_torque(brake, angular_velocity_rad_s, force_N, method)
    network = PhysicalNetwork()
    add_component!(network, "speed", ControlledAngularVelocitySource(), "n", "ground")
    add_component!(network, "sensor", TorqueSensor(), "n", "a")
    add_component!(network, "brake", brake, "a")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    add_block!(system, "omega", Constant(angular_velocity_rad_s))
    add_block!(system, "force", Constant(force_N))
    connect!(system, ("omega", 1), ("net", 1))
    connect!(system, ("force", 1), ("net", 2))
    result = simulate(system, method; t_end=0.1, n_steps=2)
    return result.outputs["net"][1, end]
end

# 시제품 D3: 디스크 클러치를 LoadedContactRotationalFriction과 압력 뒤의 Gain(nS A d_f)으로 흉내 낸 회로망이다.
function gain_disc_d3_system()
    network = PhysicalNetwork()
    add_component!(network, "sensB", RotationalMotionSensor(), "b", "ground")
    add_component!(network, "sensF", RotationalMotionSensor(), "f", "ground")
    add_component!(network, "JB", Inertia(; inertia_kg_m2=0.3, initial_velocity_rad_s=10.0), "b")
    add_component!(network, "JF", Inertia(; inertia_kg_m2=1.0), "f")
    clutch = LoadedContactRotationalFriction(; effective_radius_m=0.13, static_coefficient=0.35,
        kinetic_coefficient=0.3, threshold_force_N=100 * 4 * 0.001)
    add_component!(network, "clutch", clutch, "b", "f")
    add_component!(network, "d", RotationalDamper(; damping_N_m_s_rad=0.5), "f", "ground")
    add_component!(network, "k", RotationalSpring(; stiffness_N_m_rad=2.0), "f", "ground")
    add_component!(network, "src", ControlledTorqueSource(), "b", "ground")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    add_block!(system, "P", SineWave(; amplitude=10000.0, bias=10000.0, angular_frequency_rad_s=1.5,
        phase_rad=-pi / 2))
    add_block!(system, "P_gain", Gain(4 * 0.001))
    connect!(system, ("P", 1), ("P_gain", 1))
    connect!(system, ("P_gain", 1), ("net", 1))
    add_block!(system, "tau", SineWave(; amplitude=0.6, angular_frequency_rad_s=2.0))
    connect!(system, ("tau", 1), ("net", 2))
    return system
end

# 임시 파일에 케이스 TOML을 써서 읽는다.
function brake_case_from_text(text)
    return mktempdir() do directory
        path = joinpath(directory, "case.toml")
        write(path, text)
        return load_case(path)
    end
end

@testset "033. 브레이크와 디스크 클러치" begin
    accurate_method = DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
    example_path = joinpath(REPO, "examples", "system", "brake.toml")

    @testset "1. 부품 인터페이스" begin
        for brake in (BandBrake(), DoubleShoeBrake())
            @test length(port_domains(brake)) == 1
            @test port_domains(brake)[1] == MechanicalRotational
            @test component_inputs(brake) == 1
            @test component_internals(brake) == 0
            @test component_states(brake) == 0
            @test component_guards(brake) == 0
            @test !is_linear(brake)
        end
        # 기본 팔 L [m]과 자기 잠김 수준 λ (시제품 Float64 값).
        @test abs(BandBrake().lever_arm_m - 0.4666810714328029) <= 1e-14 * 0.4666810714328029
        @test abs(DoubleShoeBrake().lever_arm_m - 0.21250805419119653) <= 1e-14 * 0.21250805419119653
        @test abs(DoubleShoeBrake().locking_level - 0.338168068844005) <= 1e-14 * 0.338168068844005

        clutch = DiscFrictionClutch()
        @test clutch isa FrictionClutch
        @test component_inputs(clutch) == 1
        @test component_outputs(clutch) == 0
        @test component_guards(clutch) == 4
        @test resolves_after_reset(clutch)
        @test initial_mode(clutch) == 2
        @test initial_mode(DiscFrictionClutch(; initial_state=:locked)) == 0
    end

    @testset "2. 매개변수 검사" begin
        @test_throws ArgumentError BandBrake(; drum_radius_m=0)
        @test_throws ArgumentError BandBrake(; wrap_angle_rad=-1)
        @test_throws ArgumentError BandBrake(; friction_coefficient=0)
        @test_throws ArgumentError BandBrake(; viscous_N_m_s_rad=-1)
        @test_throws ArgumentError BandBrake(; threshold_velocity_rad_s=0)

        # μ = 1이면 λ = 1.127이라 자기 잠김 오류다.
        @test_throws ArgumentError("double-shoe brake is self-locking (locking level must be below 1)") DoubleShoeBrake(;
            friction_coefficient=1)
        @test_throws ArgumentError DoubleShoeBrake(; shoe_end_angle_rad=170 * pi / 180)
        @test_throws ArgumentError DoubleShoeBrake(; shoe_start_angle_rad=-0.1)
        @test_throws ArgumentError DoubleShoeBrake(; pin_angle_rad=3.5)
        @test_throws ArgumentError DoubleShoeBrake(; actuator_radius_m=0)

        @test_throws ArgumentError DiscFrictionClutch(; surface_count=0.5)
        @test_throws ArgumentError DiscFrictionClutch(; piston_area_m2=0)
        @test_throws ArgumentError DiscFrictionClutch(; derating_factor=1.5)
        @test_throws ArgumentError DiscFrictionClutch(; derating_factor=0)
        @test_throws ArgumentError DiscFrictionClutch(; threshold_pressure_Pa=-1)
        @test_throws ArgumentError DiscFrictionClutch(; geometry=:disk)

        @test_throws ArgumentError NuriNetwork.network_component_from_params(
            Dict("type" => "disc_friction_clutch", "unidirectional" => "oneway"))
    end

    @testset "3. 정적 토크" begin
        @test abs(static_brake_torque(BandBrake(), 0.002, 5.0, accurate_method) - 1.5494869570968888) <= 1e-12
        @test abs(static_brake_torque(BandBrake(), 0.002, -2.0, accurate_method) - 2.0e-5) <= 1e-12
        @test abs(static_brake_torque(DoubleShoeBrake(), -0.003, 7.0, accurate_method) -
            (-1.2401382288257581)) <= 1e-12
    end

    @testset "4. D1~D4 기준해와 사건 수" begin
        # DOPRI5 rtol 1e-10의 B1 한계와 사건 수.
        cases = (("D1", 2e-8, 0), ("D2", 2e-10, 0), ("D3", 8e-9, 5), ("D4", 2e-10, 2))
        for (name, reference_limit, expected_events) in cases
            result = simulate(build_brake_system(name), accurate_method; t_end=brake_end_s(name),
                n_steps=BRAKE_STEPS)
            reference_error = brake_relative_error(brake_outputs(result, name), brake_reference(name))
            @test reference_error <= reference_limit
            @test length(result.events) == expected_events
        end
    end

    @testset "5. 디스크와 하중 접촉의 같음" begin
        fixture = simulate(build_brake_system("D3"), accurate_method; t_end=brake_end_s("D3"), n_steps=BRAKE_STEPS)
        gain = simulate(gain_disc_d3_system(), accurate_method; t_end=brake_end_s("D3"), n_steps=BRAKE_STEPS)
        fixture_outputs = brake_outputs(fixture, "D3")
        gain_outputs = brake_outputs(gain, "D3")
        # 두 모델의 문턱 사건 시각은 같지만, 재시작 뒤 반올림만 다른 상태에서 걸음 크기가 다르게 정해져
        # 차이가 적분 오차 수준으로 커진다 (작업 035). 측정 최대 7.4e-9 (상대 7.2e-10)의 3배를 올린 값이다.
        @test maximum(abs, fixture_outputs .- gain_outputs) <= 3e-9 * max(1.0, maximum(abs, gain_outputs))
        @test length(fixture.events) == length(gain.events)

        # 한 방향: 두 관성 시험에서 DiscFrictionClutch와 같은 한계를 입력으로 받는 FundamentalFrictionClutch가 같다.
        pressure_Pa = 10000.0
        scale = (pressure_Pa - 100.0) * 0.13 * 4 * 0.001 * 1.0
        torque_step = Step(2.0, 1.0, -1.0; zero_crossing=true)

        disc_system = two_inertia_system(DiscFrictionClutch(; unidirectional=true); w_F0=1.0, with_torque=true)
        add_block!(disc_system, "P", Constant(pressure_Pa))
        connect!(disc_system, ("P", 1), ("net", 1))
        add_block!(disc_system, "tau", torque_step)
        connect!(disc_system, ("tau", 1), ("net", 2))
        disc_result = simulate(disc_system, accurate_method; t_end=3.0, n_steps=100)

        fundamental_system = two_inertia_system(FundamentalFrictionClutch(; unidirectional=true);
            w_F0=1.0, with_torque=true)
        add_block!(fundamental_system, "tK", Constant(0.3 * scale))
        add_block!(fundamental_system, "tP", Constant(0.35 * scale))
        add_block!(fundamental_system, "tM", Constant(-0.35 * scale))
        connect!(fundamental_system, ("tK", 1), ("net", 1))
        connect!(fundamental_system, ("tP", 1), ("net", 2))
        connect!(fundamental_system, ("tM", 1), ("net", 3))
        add_block!(fundamental_system, "tau", Step(2.0, 1.0, -1.0; zero_crossing=true))
        connect!(fundamental_system, ("tau", 1), ("net", 4))
        fundamental_result = simulate(fundamental_system, accurate_method; t_end=3.0, n_steps=100)

        # 디스크 클러치는 출력이 없으므로 두 센서의 네 행만 비교한다.
        disc_outputs = two_inertia_outputs(disc_result)[1:4, :]
        fundamental_outputs = two_inertia_outputs(fundamental_result)[1:4, :]
        @test maximum(abs, disc_outputs .- fundamental_outputs) <= 1e-12
        @test length(disc_result.events) == length(fundamental_result.events)
    end

    @testset "6. 희소와 조밀" begin
        for name in BRAKE_MODELS
            dense = simulate(build_brake_system(name; linear_solver=:dense), accurate_method;
                t_end=brake_end_s(name), n_steps=BRAKE_STEPS)
            sparse = simulate(build_brake_system(name; linear_solver=:sparse), accurate_method;
                t_end=brake_end_s(name), n_steps=BRAKE_STEPS)
            @test length(sparse.events) == length(dense.events)
            # 브레이크 모델은 비선형 Newton 반복이 풀이기마다 다른 점에서 멈추므로 허용치가 더 크다.
            tolerance = 1e-12
            if name == "D1" || name == "D2"
                tolerance = 1e-7
            end
            for output_name in dense.names
                dense_outputs = dense.outputs[output_name]
                sparse_outputs = sparse.outputs[output_name]
                @test maximum(abs, sparse_outputs - dense_outputs) <= tolerance * max(1.0, maximum(abs, dense_outputs))
            end
        end
    end

    @testset "7. CLI 예제와 키" begin
        example_method = DormandPrince(; relative_tolerance=1e-8, absolute_tolerance=1e-11)
        api_result = simulate(build_brake_system("D2"), example_method; t_end=6.0, n_steps=BRAKE_STEPS)
        case = load_case(example_path)
        @test run_case(case) == api_result

        band_params = Dict("type" => "band_brake", "r_drum" => 0.2, "phi_wrap" => 3.0, "mu" => 0.25,
            "mu_visc" => 0.02, "w_thr" => 0.05)
        @test NuriNetwork.network_component_from_params(band_params) ==
            BandBrake(; drum_radius_m=0.2, wrap_angle_rad=3.0, friction_coefficient=0.25,
                viscous_N_m_s_rad=0.02, threshold_velocity_rad_s=0.05)

        shoe_params = Dict("type" => "double_shoe_brake", "r_drum" => 0.16, "r_act" => 0.11, "r_pin" => 0.13,
            "theta_pin" => 0.2, "theta_0" => 0.1, "theta_shoe" => 1.9, "mu" => 0.25, "mu_visc" => 0.02,
            "w_thr" => 0.05)
        @test NuriNetwork.network_component_from_params(shoe_params) ==
            DoubleShoeBrake(; drum_radius_m=0.16, actuator_radius_m=0.11, pin_radius_m=0.13, pin_angle_rad=0.2,
                shoe_start_angle_rad=0.1, shoe_end_angle_rad=1.9, friction_coefficient=0.25,
                viscous_N_m_s_rad=0.02, threshold_velocity_rad_s=0.05)

        disc_params = Dict("type" => "disc_friction_clutch", "geometry_model" => "annular", "d_o" => 0.15,
            "d_i" => 0.1, "nS" => 2, "piston_area" => 0.002, "d_f" => 0.9, "pressure_min" => 50.0,
            "mu_static" => 0.4, "mu_coulomb" => 0.3, "mu_visc" => 0.01, "unidirectional" => "unidirectional",
            "initial_state_locked" => "locked")
        @test NuriNetwork.network_component_from_params(disc_params) ==
            DiscFrictionClutch(; geometry=:annular, outer_diameter_m=0.15, inner_diameter_m=0.1,
                surface_count=2, piston_area_m2=0.002, derating_factor=0.9, threshold_pressure_Pa=50.0,
                static_coefficient=0.4, kinetic_coefficient=0.3, viscous_N_m_s_rad=0.01, unidirectional=true,
                initial_state=:locked)
        bidirectional_params = Dict("type" => "disc_friction_clutch", "unidirectional" => "bidirectional")
        @test NuriNetwork.network_component_from_params(bidirectional_params) == DiscFrictionClutch()

        # 케이스 파일의 D1 (Band Brake)과 D4 (Disc Friction Clutch)가 API 모델과 같은 결과를 낸다.
        phi_wrap = 3 * pi / 2
        d1_text = """
        [case]
        name = "d1"
        solver = "system"

        [simulation]
        t_end = 6.0
        n_steps = 100
        method = "dopri5"
        relative_tolerance = 1e-8
        absolute_tolerance = 1e-11

        [[block]]
        name = "net"
        type = "physical_network"

        [[block.component]]
        name = "sens"
        type = "rotational_motion_sensor"
        nodes = ["a", "ground"]

        [[block.component]]
        name = "J"
        type = "inertia"
        nodes = ["a"]
        inertia = 0.2
        w = 8.0

        [[block.component]]
        name = "brake"
        type = "band_brake"
        nodes = ["a"]
        r_drum = 0.15
        phi_wrap = $phi_wrap
        mu = 0.3
        mu_visc = 0.01
        w_thr = 0.01

        [[block.component]]
        name = "src"
        type = "controlled_torque_source"
        nodes = ["a", "ground"]

        [[block]]
        name = "F"
        type = "sine_wave"
        amplitude = 4.0
        bias = 3.0
        frequency_angular = 1.2

        [[block]]
        name = "tau"
        type = "sine_wave"
        amplitude = 0.8
        bias = 1.0
        frequency_angular = 2.0

        [[connection]]
        from = "F:1"
        to = "net:1"

        [[connection]]
        from = "tau:1"
        to = "net:2"
        """
        dopri_method = DormandPrince(; relative_tolerance=1e-8, absolute_tolerance=1e-11)
        d1_api = simulate(build_brake_system("D1"), dopri_method; t_end=6.0, n_steps=BRAKE_STEPS)
        @test run_case(brake_case_from_text(d1_text)) == d1_api

        d4_text = """
        [case]
        name = "d4"
        solver = "system"

        [simulation]
        t_end = 5.0
        n_steps = 100
        method = "dopri5"
        relative_tolerance = 1e-8
        absolute_tolerance = 1e-11

        [[block]]
        name = "net"
        type = "physical_network"

        [[block.component]]
        name = "sensB"
        type = "rotational_motion_sensor"
        nodes = ["b", "ground"]

        [[block.component]]
        name = "sensF"
        type = "rotational_motion_sensor"
        nodes = ["f", "ground"]

        [[block.component]]
        name = "JB"
        type = "inertia"
        nodes = ["b"]
        inertia = 0.2

        [[block.component]]
        name = "JF"
        type = "inertia"
        nodes = ["f"]
        inertia = 0.5

        [[block.component]]
        name = "clutch"
        type = "disc_friction_clutch"
        nodes = ["b", "f"]
        geometry_model = "annular"
        d_o = 0.15
        d_i = 0.1
        nS = 2
        piston_area = 0.002
        d_f = 0.9
        mu_static = 0.4
        mu_coulomb = 0.3
        mu_visc = 0.01
        unidirectional = "bidirectional"
        initial_state_locked = "unlocked"

        [[block.component]]
        name = "k"
        type = "rotational_spring"
        nodes = ["f", "ground"]
        spr_rate = 5.0

        [[block.component]]
        name = "src"
        type = "controlled_torque_source"
        nodes = ["b", "ground"]

        [[block]]
        name = "P"
        type = "constant"
        value = 25000.0

        [[block]]
        name = "tau"
        type = "sine_wave"
        amplitude = 1.5
        bias = 1.0
        frequency_SI = 0.5

        [[connection]]
        from = "P:1"
        to = "net:1"

        [[connection]]
        from = "tau:1"
        to = "net:2"
        """
        d4_api = simulate(build_brake_system("D4"), dopri_method; t_end=5.0, n_steps=BRAKE_STEPS)
        @test run_case(brake_case_from_text(d4_text)) == d4_api

        cli = joinpath(REPO, "bin", "nuri.jl")
        command = `$(Base.julia_cmd()) --startup-file=no --project=$REPO $cli run $example_path`
        expected = "Case: brake (system)\n" * result_summary(case, api_result) * "\n"
        @test read(command, String) == expected
    end

    @testset "8. 회귀" begin
        # 자동 절대 허용치를 끈 방법 (기본값)은 032 CLUTCH와 031 IMPACT 모델의 결과를 바꾸지 않는다.
        # 032, 031 병합 출력의 줄과 같은지는 benchmarks/run.jl 출력의 CLUTCH, IMPACT 줄로 비교한다.
        for method_type in (DormandPrince, BDF, NDF)
            default_method = method_type(; relative_tolerance=1e-8, absolute_tolerance=1e-11)
            explicit_method = method_type(; relative_tolerance=1e-8, absolute_tolerance=1e-11,
                auto_scale_absolute_tolerance=false)
            clutch_default = simulate(build_clutch_system("C1"), default_method; t_end=clutch_end_s("C1"),
                n_steps=CLUTCH_STEPS)
            clutch_explicit = simulate(build_clutch_system("C1"), explicit_method; t_end=clutch_end_s("C1"),
                n_steps=CLUTCH_STEPS)
            @test clutch_default == clutch_explicit
            impact_default = simulate(build_impact_system("I2"), default_method; t_end=impact_end_s("I2"),
                n_steps=IMPACT_STEPS)
            impact_explicit = simulate(build_impact_system("I2"), explicit_method; t_end=impact_end_s("I2"),
                n_steps=IMPACT_STEPS)
            @test impact_default == impact_explicit
        end
    end
end
