# Disc Brake의 부품 계약, 정적 토크, 시험 모델 R1, R2, RotationalFriction과의 같음, 희소·조밀 일치와 CLI를 검증한다.
# 정적 토크 도우미 `static_brake_torque`는 drum_brakes.jl에서 온다 (입력 두 번째 칸이 힘 대신 압력 [Pa]다).

include(joinpath(REPO, "benchmarks", "disc_brake_fixtures.jl"))
using .DiscBrakeFixtures

# R2의 Disc Brake 매개변수 (R_m 0.12, D_b 0.015, N 4, μ_s 0.5, μ_k 0.4, ω_brk 0.25, k_v 0.3).
function r2_disc_brake()
    return DiscBrake(; mean_radius_m=0.12, bore_diameter_m=0.015, pad_count=4, static_coefficient=0.5,
        kinetic_coefficient=0.4, breakaway_velocity_rad_s=0.25, viscous_N_m_s_rad=0.3)
end

# 모델 R2의 상수 압력 P [Pa] 버전이다. `use_friction`이 거짓이면 Disc Brake (b)에 상수 압력 블록을 연결하고,
# 참이면 같은 힘의 RotationalFriction (b − 기준)을 쓴다 (정지 토크 μ_s P A R_m N, 쿨롱 토크 μ_k P A R_m N).
# 부품 추가 순서와 이름은 시험 모델 R2와 같다. 회로망 입력은 Disc Brake가 압력, 토크이고 마찰이 토크 하나다.
function constant_pressure_r2_system(use_friction, pressure_Pa)
    network = PhysicalNetwork()
    add_component!(network, "sensA", RotationalMotionSensor(), "a", "ground")
    add_component!(network, "sensB", RotationalMotionSensor(), "b", "ground")
    add_component!(network, "JA", Inertia(; inertia_kg_m2=0.5, initial_velocity_rad_s=6.0), "a")
    add_component!(network, "JB", Inertia(; inertia_kg_m2=0.3, initial_velocity_rad_s=6.0), "b")
    add_component!(network, "k", RotationalSpring(; stiffness_N_m_rad=3.0), "a", "b")
    if use_friction
        # A R_m N [m³]는 압력 1 Pa당 토크의 계수다.
        pressure_torque_m3 = pi * 0.015^2 / 4 * 0.12 * 4
        friction = RotationalFriction(; breakaway_torque_N_m=0.5 * pressure_Pa * pressure_torque_m3,
            coulomb_torque_N_m=0.4 * pressure_Pa * pressure_torque_m3, breakaway_velocity_rad_s=0.25,
            viscous_coefficient_N_m_s_rad=0.3)
        add_component!(network, "brake", friction, "b", "ground")
    else
        add_component!(network, "brake", r2_disc_brake(), "b")
    end
    add_component!(network, "src", ControlledTorqueSource(), "a", "ground")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    torque_port = 1
    if !use_friction
        add_block!(system, "P", Constant(pressure_Pa))
        connect!(system, ("P", 1), ("net", 1))
        torque_port = 2
    end
    add_block!(system, "tau", SineWave(; amplitude=0.5, angular_frequency_rad_s=3.0))
    connect!(system, ("tau", 1), ("net", torque_port))
    return system
end

# 임시 파일에 케이스 TOML을 써서 읽는다.
function disc_brake_case_from_text(text)
    return mktempdir() do directory
        path = joinpath(directory, "case.toml")
        write(path, text)
        return load_case(path)
    end
end

@testset "036. Disc Brake" begin
    accurate_method = DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
    example_method = DormandPrince(; relative_tolerance=1e-8, absolute_tolerance=1e-11)
    example_path = joinpath(REPO, "examples", "system", "disc_brake.toml")

    @testset "1. 부품 인터페이스" begin
        brake = DiscBrake()
        @test length(port_domains(brake)) == 1
        @test port_domains(brake)[1] == MechanicalRotational
        @test component_inputs(brake) == 1
        @test component_internals(brake) == 0
        @test component_states(brake) == 0
        @test component_guards(brake) == 0
        @test !is_linear(brake)
        # 기본값의 A R_m N [m³] (시제품 Float64 값).
        @test abs(brake.pressure_torque_m3 - 2.3561944901923446e-5) <= 1e-14 * 2.3561944901923446e-5
    end

    @testset "2. 매개변수 검사" begin
        @test_throws ArgumentError DiscBrake(; mean_radius_m=0)
        @test_throws ArgumentError DiscBrake(; bore_diameter_m=-0.01)
        @test_throws ArgumentError DiscBrake(; pad_count=0)
        @test_throws ArgumentError("pad_count must be an integer of at least 1") DiscBrake(; pad_count=2.5)
        @test_throws ArgumentError DiscBrake(; kinetic_coefficient=0)
        # μ_s = 0.6은 기본 μ_k = 0.7보다 작다.
        @test_throws ArgumentError DiscBrake(; static_coefficient=0.6)
        @test_throws ArgumentError DiscBrake(; breakaway_velocity_rad_s=0)
        @test_throws ArgumentError DiscBrake(; viscous_N_m_s_rad=-1)
        @test_throws ArgumentError DiscBrake(; mean_radius_m=Inf)

        @test_throws ArgumentError NuriNetwork.network_component_from_params(
            Dict("type" => "disc_brake", "n_pads" => 1.5))
    end

    @testset "3. 정적 토크" begin
        # 회로망 입력 순서는 각속도 원천 [rad/s], 브레이크 입력 P [Pa]다.
        @test abs(static_brake_torque(DiscBrake(), 0.05, 1e6, accurate_method) - 19.920106658833546) <=
            1e-12 * max(1.0, 19.920106658833546)
        @test abs(static_brake_torque(r2_disc_brake(), -0.3, 1e6, accurate_method) - (-42.18784705475911)) <=
            1e-12 * max(1.0, 42.18784705475911)
        # 압력이 음이면 마찰 토크는 0이고 점성 항 k_v ω = 0.3 · 0.2만 남는다.
        viscous_brake = DiscBrake(; viscous_N_m_s_rad=0.3)
        @test abs(static_brake_torque(viscous_brake, 0.2, -2e5, accurate_method) - 0.06) <= 1e-12
    end

    @testset "4. R1, R2 기준해와 사건 수" begin
        # DOPRI5 rtol 1e-10의 B1 한계.
        cases = (("R1", 7e-9, 0), ("R2", 2e-9, 0))
        for (name, reference_limit, expected_events) in cases
            result = simulate(build_disc_brake_system(name), accurate_method; t_end=disc_brake_end_s(name),
                n_steps=DISC_BRAKE_STEPS)
            reference_error = disc_brake_relative_error(disc_brake_outputs(result, name), disc_brake_reference(name))
            @test reference_error <= reference_limit
            @test length(result.events) == expected_events
        end
    end

    @testset "5. RotationalFriction과의 같음" begin
        pressure_Pa = 2e5
        disc = simulate(constant_pressure_r2_system(false, pressure_Pa), accurate_method; t_end=3.0,
            n_steps=DISC_BRAKE_STEPS)
        friction = simulate(constant_pressure_r2_system(true, pressure_Pa), accurate_method; t_end=3.0,
            n_steps=DISC_BRAKE_STEPS)
        disc_outputs = disc.outputs["net"]
        friction_outputs = friction.outputs["net"]
        @test size(disc_outputs) == size(friction_outputs)
        @test maximum(abs, disc_outputs .- friction_outputs) <= 1e-10 * max(1.0, maximum(abs, friction_outputs))
        @test length(disc.events) == length(friction.events)
    end

    @testset "6. 희소와 조밀" begin
        # R2는 반올림 수준이고, R1은 비선형 Newton 반복이 풀이기마다 다른 점에서 멈추므로 허용치가 더 크다.
        for (name, tolerance) in (("R1", 1e-6), ("R2", 1e-11))
            dense = simulate(build_disc_brake_system(name; linear_solver=:dense), accurate_method;
                t_end=disc_brake_end_s(name), n_steps=DISC_BRAKE_STEPS)
            sparse = simulate(build_disc_brake_system(name; linear_solver=:sparse), accurate_method;
                t_end=disc_brake_end_s(name), n_steps=DISC_BRAKE_STEPS)
            @test length(sparse.events) == length(dense.events)
            for output_name in dense.names
                dense_outputs = dense.outputs[output_name]
                sparse_outputs = sparse.outputs[output_name]
                @test maximum(abs, sparse_outputs - dense_outputs) <= tolerance * max(1.0, maximum(abs, dense_outputs))
            end
        end
    end

    @testset "7. CLI 예제와 키" begin
        api_result = simulate(build_disc_brake_system("R2"), example_method; t_end=6.0, n_steps=DISC_BRAKE_STEPS)
        case = load_case(example_path)
        @test run_case(case) == api_result

        @test NuriNetwork.network_component_from_params(Dict("type" => "disc_brake")) == DiscBrake()
        params = Dict("type" => "disc_brake", "r_mean" => 0.12, "bore" => 0.015, "n_pads" => 4,
            "mu_static" => 0.5, "mu_coulomb" => 0.4, "brkwy_vel" => 0.25, "visc_coef" => 0.3)
        @test NuriNetwork.network_component_from_params(params) == r2_disc_brake()

        # 케이스 파일의 R1 (기본값 Disc Brake)이 API 모델과 같은 결과를 낸다.
        r1_text = """
        [case]
        name = "r1"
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
        type = "disc_brake"
        nodes = ["a"]

        [[block.component]]
        name = "src"
        type = "controlled_torque_source"
        nodes = ["a", "ground"]

        [[block]]
        name = "P"
        type = "sine_wave"
        amplitude = 400000.0
        bias = 200000.0
        frequency_angular = 1.2

        [[block]]
        name = "tau"
        type = "sine_wave"
        amplitude = 0.8
        bias = 1.0
        frequency_angular = 2.0

        [[connection]]
        from = "P:1"
        to = "net:1"

        [[connection]]
        from = "tau:1"
        to = "net:2"
        """
        r1_api = simulate(build_disc_brake_system("R1"), example_method; t_end=6.0, n_steps=DISC_BRAKE_STEPS)
        @test run_case(disc_brake_case_from_text(r1_text)) == r1_api
    end
end
