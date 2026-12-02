# Rotational Detent와 Translational Detent의 부품 계약, 매개변수 검사, 정적 토크·힘, 마찰, 시험 모델 N1~N3,
# 구간 모드, 희소·조밀 일치와 CLI를 검증한다.

include(joinpath(REPO, "benchmarks", "detent_fixtures.jl"))
using .DetentFixtures

# 정적 시험 회로: 속도 원천 (n − 기준), 센서 (n − a), Detent (a − 기준). 원천 입력은 상수다.
# 회전은 ControlledAngularVelocitySource와 TorqueSensor, 직선은 ControlledVelocitySource와 ForceSensor를 쓴다.
# 첫 기록 (t = 0)의 센서 출력은 Detent가 받는 토크 [N·m] 또는 힘 [N]이다.
function static_detent_flow(detent, source_value, method)
    network = PhysicalNetwork()
    if detent isa RotationalDetent
        add_component!(network, "speed", ControlledAngularVelocitySource(), "n", "ground")
        add_component!(network, "sensor", TorqueSensor(), "n", "a")
    else
        add_component!(network, "speed", ControlledVelocitySource(), "n", "ground")
        add_component!(network, "sensor", ForceSensor(), "n", "a")
    end
    add_component!(network, "detent", detent, "a", "ground")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    add_block!(system, "omega", Constant(source_value))
    connect!(system, ("omega", 1), ("net", 1))
    result = simulate(system, method; t_end=0.1, n_steps=2)
    return result.outputs["net"][1, 1]
end

# 시험 모델 N1에서 관성의 처음 각속도 [rad/s]만 바꾼 모델이다 (거울 시험용). 부품 순서와 이름은 N1과 같다.
function detent_n1_with_velocity(initial_velocity_rad_s)
    network = PhysicalNetwork()
    add_component!(network, "sens", RotationalMotionSensor(), "r", "ground")
    add_component!(network, "J", Inertia(; inertia_kg_m2=0.001, initial_velocity_rad_s), "r")
    detent = RotationalDetent(; peak_torque_N_m=0.05, notch_width_rad=20 * pi / 180, spacing=:regular,
        detent_count=3, viscous_N_m_s_rad=0.0005, friction_ratio=0.05)
    add_component!(network, "detent", detent, "r", "ground")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    return system
end

# ±π에 걸친 노치 하나를 가진 회전 모델이다: 관성 0.001 (처음 5 rad/s), peak 0.02, W 20°, `:regular` K 2.
function detent_crossing_system()
    network = PhysicalNetwork()
    add_component!(network, "sens", RotationalMotionSensor(), "r", "ground")
    add_component!(network, "J", Inertia(; inertia_kg_m2=0.001, initial_velocity_rad_s=5.0), "r")
    detent = RotationalDetent(; peak_torque_N_m=0.02, notch_width_rad=20 * (pi / 180), spacing=:regular,
        detent_count=2, viscous_N_m_s_rad=0.0001, friction_ratio=0.01)
    add_component!(network, "detent", detent, "r", "ground")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    return system
end

# 임시 파일에 케이스 TOML을 써서 읽는다.
function detent_case_from_text(text)
    return mktempdir() do directory
        path = joinpath(directory, "case.toml")
        write(path, text)
        return load_case(path)
    end
end

# 두 출력 행렬의 차이를 1e-12 같은 상대 한계로 비교하기 위한 최대 크기 max(1, max|값|)이다.
detent_output_scale(outputs) = max(1.0, maximum(abs, outputs))

@testset "037. Detent" begin
    accurate_method = DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
    example_method = DormandPrince(; relative_tolerance=1e-8, absolute_tolerance=1e-11)
    example_path = joinpath(REPO, "examples", "system", "detent.toml")
    # 표 h: 상대각 [−5, −3, 3, 5]°, 값 [−0.3, −0.1, 0.1, 0.4].
    table_h_angles = [-5, -3, 3, 5] .* (pi / 180)
    table_h_torques = [-0.3, -0.1, 0.1, 0.4]

    @testset "1. 부품 인터페이스" begin
        rotational = RotationalDetent()
        translational = TranslationalDetent()
        @test port_domains(rotational) == (MechanicalRotational, MechanicalRotational)
        @test port_domains(translational) == (MechanicalTranslational, MechanicalTranslational)
        for detent in (rotational, translational)
            @test length(port_domains(detent)) == 2
            @test component_inputs(detent) == 0
            @test component_internals(detent) == 0
            @test component_states(detent) == 1
            @test initial_states(detent) == [0.0]
            @test component_guards(detent) == 2
            @test guard_directions(detent) == (1, 1)
            @test !is_linear(detent)
        end
        @test initial_states(RotationalDetent(; initial_angle_rad=0.3)) == [0.3]
        @test initial_states(TranslationalDetent(; initial_position_m=-0.02)) == [-0.02]

        # 기본값은 노치 하나의 13점 표다. 구간은 14개이고 φ0 = 0은 중앙 표 점 (경계 8번)에서 시작한다.
        # 회전 모드는 s + S n (S = 14)이라 감시 2가 s = 14에서 (1, n + 1) = 15로, 감시 1이 s = 1에서 (14, n − 1) = 0으로 간다.
        # 직선 모드는 구간 번호뿐이다.
        for detent in (rotational, translational)
            @test length(detent.table.positions) == 13
            @test length(detent.table.boundaries) == 15
            @test initial_mode(detent) == 8
            @test next_mode(detent, 5, 1) == 4
            @test next_mode(detent, 5, 2) == 6
        end
        @test next_mode(rotational, 14, 2) == 15
        @test next_mode(translational, 14, 2) == 1
        @test next_mode(rotational, 1, 1) == 0
        @test initial_mode(TranslationalDetent(; initial_position_m=1.0)) == 14
        @test initial_mode(TranslationalDetent(; initial_position_m=-1.0)) == 1
        # 마찰 기준 q_pk: peak 방식은 peak, 표 방식은 max |값|이다.
        @test abs(rotational.kinetic - 0.01 * 0.25) <= 1e-15
        @test abs(TranslationalDetent(; parameterization=:tlu).kinetic - 0.01 * 8.365) <= 1e-15
    end

    @testset "2. 매개변수 검사" begin
        degrees = pi / 180
        @test_throws ArgumentError RotationalDetent(; peak_torque_N_m=0)
        @test_throws ArgumentError RotationalDetent(; notch_width_rad=0)
        @test_throws ArgumentError RotationalDetent(; detent_count=0)
        @test_throws ArgumentError RotationalDetent(; detent_count=2.5)
        # 중심 [0.5, −0.7]은 내림차순, [3.2]는 π 이상, []는 빈 벡터다.
        @test_throws ArgumentError RotationalDetent(; spacing=:vector, centers_rad=[0.5, -0.7])
        @test_throws ArgumentError RotationalDetent(; spacing=:vector, centers_rad=[3.2])
        @test_throws ArgumentError RotationalDetent(; spacing=:vector, centers_rad=[])
        # W 5°와 중심 [−178°, 178°]의 감은 간격은 4°다.
        @test_throws ArgumentError RotationalDetent(; spacing=:vector, centers_rad=[-178, 178] .* degrees)
        # W 5°와 K 80의 간격은 4.5°다. 기본 표 (범위 10°)와 K 40의 간격은 9°다.
        @test_throws ArgumentError RotationalDetent(; detent_count=80)
        @test_throws ArgumentError RotationalDetent(; parameterization=:tlu, detent_count=40)
        @test_throws ArgumentError RotationalDetent(; parameterization=:tlu, relative_angles_rad=[-5, 5] .* degrees,
            torques_N_m=[0.0, 0.0])
        @test_throws ArgumentError RotationalDetent(; parameterization=:tlu,
            relative_angles_rad=[-5, -3, -3, 5] .* degrees, torques_N_m=[0.0, 0.1, 0.2, 0.3])
        @test_throws ArgumentError RotationalDetent(; parameterization=:tlu,
            relative_angles_rad=[-5, -3, 3, 5] .* degrees, torques_N_m=[0.0, 0.1, 0.2])
        @test_throws ArgumentError RotationalDetent(; viscous_N_m_s_rad=-0.1)
        @test_throws ArgumentError RotationalDetent(; friction_ratio=-0.1)
        @test_throws ArgumentError RotationalDetent(; threshold_velocity_rad_s=0)
        @test_throws ArgumentError RotationalDetent(; interpolation=:pchip)
        @test_throws ArgumentError RotationalDetent(; spacing=:other)
        @test_throws ArgumentError RotationalDetent(; parameterization=:foo)
        @test_throws ArgumentError RotationalDetent(; peak_torque_N_m=NaN)

        @test_throws ArgumentError TranslationalDetent(; notch_width_m=0)
        @test_throws ArgumentError TranslationalDetent(; peak_force_N=-1)
        @test_throws ArgumentError TranslationalDetent(; threshold_velocity_m_s=0)
        @test_throws ArgumentError TranslationalDetent(; parameterization=:tlu,
            relative_positions_m=[-0.01, 0.02, 0.01, 0.03], forces_N=[0.0, 1.0, 2.0, 3.0])
        @test_throws ArgumentError TranslationalDetent(; viscous_N_s_m=-1)
        @test_throws ArgumentError("geometry parameterization is not supported") TranslationalDetent(;
            parameterization=:geometry)

        # 쓰지 않는 방식의 매개변수는 검사하지 않고 무시한다.
        @test RotationalDetent(; relative_angles_rad=[0.0], torques_N_m=[1.0, 2.0]) isa RotationalDetent
        @test RotationalDetent(; spacing=:regular, centers_rad=[0.5, -0.7]) isa RotationalDetent
        @test RotationalDetent(; spacing=:vector, detent_count=0) isa RotationalDetent
        @test RotationalDetent(; parameterization=:tlu, peak_torque_N_m=0, notch_width_rad=0) isa RotationalDetent
        @test TranslationalDetent(; relative_positions_m=[0.0], forces_N=[1.0]) isa TranslationalDetent

        @test_throws ArgumentError NuriNetwork.network_component_from_params(
            Dict("type" => "rotational_detent", "num_detents" => 1.5))
    end

    @testset "3. 정적 토크·힘" begin
        # μ_v = r_f = 0이라 첫 기록은 노치 곡선 q_d(φ0)이다.
        degrees = pi / 180
        function check_rotational(expected_values; kwargs...)
            for (angle_deg, expected) in expected_values
                detent = RotationalDetent(; viscous_N_m_s_rad=0, friction_ratio=0,
                    initial_angle_rad=angle_deg * degrees, kwargs...)
                flow = static_detent_flow(detent, 0.0, accurate_method)
                @test abs(flow - expected) <= 1e-12 * max(1.0, abs(expected))
            end
        end
        # 표 h, :linear, :regular K 3.
        check_rotational(((60, 0.050000000000000044), (-100, 0.30454545454545445), (150, 0.4),
            (124, 0.25000000000000766)); parameterization=:tlu, relative_angles_rad=table_h_angles,
            torques_N_m=table_h_torques, interpolation=:linear, spacing=:regular, detent_count=3)
        # 기본 표, :smooth, :vector 기본 중심.
        check_rotational(((3.48, 0.13249599999999453), (2, 0.19866071428571588), (-4.48, 0.0));
            parameterization=:tlu, interpolation=:smooth, spacing=:vector)
        # 표 h, :smooth, :vector 기본 중심.
        check_rotational(((-10, -0.4046588254921597), (6, 0.43527366962306019), (60, -0.090085572561824978));
            parameterization=:tlu, relative_angles_rad=table_h_angles, torques_N_m=table_h_torques,
            interpolation=:smooth, spacing=:vector)
        # peak 1, W 20°, :regular K 2 (노치 하나가 ±π에 걸친다).
        check_rotational(((179, -0.25), (-179, 0.14999999999999541), (175, -1.0), (4, 0.85000000000000231),
            (539, -0.25)); peak_torque_N_m=1.0, notch_width_rad=20 * degrees, spacing=:regular, detent_count=2)
        # 표 h, :linear, :vector [−40°, 178°].
        check_rotational(((-175, 0.38939393939393951), (178, -0.1), (160, -0.25624999999999998));
            parameterization=:tlu, relative_angles_rad=table_h_angles, torques_N_m=table_h_torques,
            interpolation=:linear, spacing=:vector, centers_rad=[-40, 178] .* degrees)

        # 직선 표: 상대 위치 [−15, −10, 10, 15] mm, 값 [−3, −1, 1, 4], :smooth.
        for (position_m, expected) in ((-0.03, -3.0), (-0.012, -1.6454117647058821), (0.005, 0.23355263157894735),
                (0.0125, 2.1795808966861605), (0.02, 4.0))
            detent = TranslationalDetent(; parameterization=:tlu, relative_positions_m=[-15, -10, 10, 15] .* 1e-3,
                forces_N=[-3, -1, 1, 4], interpolation=:smooth, viscous_N_s_m=0, friction_ratio=0,
                initial_position_m=position_m)
            flow = static_detent_flow(detent, 0.0, accurate_method)
            @test abs(flow - expected) <= 1e-12 * max(1.0, abs(expected))
        end
    end

    @testset "4. 마찰" begin
        degrees = pi / 180
        # 기본값 (μ_v 0.1, r_f 0.01, q_pk 0.25)의 회전 Detent.
        detent = RotationalDetent(; initial_angle_rad=90 * degrees)
        flow = static_detent_flow(detent, 0.05, accurate_method)
        @test abs(flow - 0.0054717430212134176) <= 1e-12
        # 표 h, :smooth, :vector 기본 중심, 기본 마찰 (q_pk = 0.4).
        detent = RotationalDetent(; parameterization=:tlu, relative_angles_rad=table_h_angles,
            torques_N_m=table_h_torques, interpolation=:smooth, spacing=:vector, initial_angle_rad=150 * degrees)
        flow = static_detent_flow(detent, -0.2, accurate_method)
        @test abs(flow - 0.37742642389448666) <= 1e-12
        detent = TranslationalDetent(; initial_position_m=0.1)
        flow = static_detent_flow(detent, 0.01, accurate_method)
        @test abs(flow - 0.067403677026784889) <= 1e-12
        # 기본 표 (q_pk = 8.365).
        detent = TranslationalDetent(; parameterization=:tlu, initial_position_m=0.005)
        flow = static_detent_flow(detent, -0.02, accurate_method)
        @test abs(flow - 7.2879024254238987) <= 1e-12 * 7.2879024254238987
    end

    @testset "5. N1~N3 기준해와 사건 수" begin
        # DOPRI5 rtol 1e-10의 B1 한계.
        cases = (("N1", 9e-10, 70), ("N2", 6e-10, 94), ("N3", 3e-8, 100))
        for (name, reference_limit, expected_events) in cases
            result = simulate(build_detent_system(name), accurate_method; t_end=detent_end_s(name),
                n_steps=DETENT_STEPS)
            reference_error = detent_relative_error(detent_outputs(result, name), detent_reference(name))
            @test reference_error <= reference_limit
            @test length(result.events) == expected_events
        end
    end

    @testset "6. 모드" begin
        fine_method = DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-15)

        # (a) N1의 φ0 = 0은 표 점 (구간 경계) 위다. 시작이 오류 없이 끝난다.
        result = simulate(build_detent_system("N1"), accurate_method; t_end=5.0, n_steps=DETENT_STEPS)
        @test size(detent_outputs(result, "N1")) == (2, DETENT_STEPS + 1)
        @test length(result.events) == 70

        # (b) ±π를 지나는 회전. 각이 803°까지 돈다.
        coarse = simulate(detent_crossing_system(), accurate_method; t_end=4.0, n_steps=DETENT_STEPS)
        fine = simulate(detent_crossing_system(), fine_method; t_end=4.0, n_steps=DETENT_STEPS)
        coarse_outputs = coarse.outputs["net"]
        fine_outputs = fine.outputs["net"]
        @test maximum(coarse_outputs[2, :]) > 2pi
        @test maximum(abs, coarse_outputs .- fine_outputs) <= 1e-8 * detent_output_scale(fine_outputs)
        @test length(coarse.events) == length(fine.events)

        # (c) N3: x가 표 범위 [−15, 15] mm 밖 (무한 구간)으로 나갔다 돌아온다. 센서 위치는 x − x0이다.
        result = simulate(build_detent_system("N3"), accurate_method; t_end=5.0, n_steps=DETENT_STEPS)
        detent_position_m = result.outputs["net"][2, :] .- 0.02
        inside_table = abs.(detent_position_m) .< 0.015
        @test !inside_table[1]
        @test maximum(detent_position_m) > 0.015
        @test minimum(detent_position_m) < -0.015
        changes = count(i -> inside_table[i] != inside_table[i + 1], 1:(length(inside_table) - 1))
        @test changes >= 4
        @test length(result.events) == 100

        # (d) 거울: N1을 처음 속도 −3 rad/s로 시작하면 N1 출력의 부호를 바꾼 값이다.
        positive = simulate(detent_n1_with_velocity(3.0), accurate_method; t_end=5.0, n_steps=DETENT_STEPS)
        negative = simulate(detent_n1_with_velocity(-3.0), accurate_method; t_end=5.0, n_steps=DETENT_STEPS)
        positive_outputs = positive.outputs["net"]
        negative_outputs = negative.outputs["net"]
        @test maximum(abs, negative_outputs .+ positive_outputs) <= 1e-12 * detent_output_scale(positive_outputs)
        @test length(negative.events) == 70
    end

    @testset "7. 희소와 조밀" begin
        # N1, N2는 반올림 수준이고 N3는 사건 뒤 Newton 반복이 풀이기마다 다른 점에서 멈추므로 허용치가 더 크다.
        for (name, tolerance) in (("N1", 1e-12), ("N2", 1e-12), ("N3", 1e-10))
            dense = simulate(build_detent_system(name; linear_solver=:dense), accurate_method;
                t_end=detent_end_s(name), n_steps=DETENT_STEPS)
            sparse = simulate(build_detent_system(name; linear_solver=:sparse), accurate_method;
                t_end=detent_end_s(name), n_steps=DETENT_STEPS)
            @test length(sparse.events) == length(dense.events)
            for output_name in dense.names
                dense_outputs = dense.outputs[output_name]
                sparse_outputs = sparse.outputs[output_name]
                @test maximum(abs, sparse_outputs - dense_outputs) <= tolerance * detent_output_scale(dense_outputs)
            end
        end
    end

    @testset "8. CLI 예제와 키" begin
        # 예제는 N3이다. N2 (makima 표)는 구간 밖으로 늘인 3차식이 커져 사건 없이 푸는 희소·조밀 BDF 검사
        # (system_speed.jl)가 멈추므로 예제로 쓰지 않고 케이스 글로 확인한다 (검수 037).
        api_result = simulate(build_detent_system("N3"), example_method; t_end=5.0, n_steps=DETENT_STEPS)
        @test run_case(load_case(example_path)) == api_result

        n2_text = """
        [case]
        name = "detent"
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
        name = "sens"
        type = "rotational_motion_sensor"
        nodes = ["r", "ground"]

        [[block.component]]
        name = "J"
        type = "inertia"
        nodes = ["r"]
        inertia = 0.002

        [[block.component]]
        name = "detent"
        type = "rotational_detent"
        nodes = ["r", "ground"]
        parameterization = "tlu"
        interp_method = "smooth"
        spacing_parameterization = "vector"
        mu_visc = 0.01
        friction_ratio = 0.02

        [[block.component]]
        name = "k"
        type = "rotational_spring"
        nodes = ["r", "ground"]
        spr_rate = 0.3

        [[block.component]]
        name = "src"
        type = "controlled_torque_source"
        nodes = ["r", "ground"]

        [[block]]
        name = "tau"
        type = "sine_wave"
        amplitude = 0.4
        frequency_angular = 2.0

        [[connection]]
        from = "tau:1"
        to = "net:1"
        """
        n2_api = simulate(build_detent_system("N2"), example_method; t_end=5.0, n_steps=DETENT_STEPS)
        @test run_case(detent_case_from_text(n2_text)) == n2_api

        # 케이스 파일의 N1 (폭은 API와 같은 Float64를 문자열로 옮긴다).
        n1_text = """
        [case]
        name = "n1"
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
        name = "sens"
        type = "rotational_motion_sensor"
        nodes = ["r", "ground"]

        [[block.component]]
        name = "J"
        type = "inertia"
        nodes = ["r"]
        inertia = 0.001
        w = 3.0

        [[block.component]]
        name = "detent"
        type = "rotational_detent"
        nodes = ["r", "ground"]
        peak_torque = 0.05
        width = $(20 * pi / 180)
        spacing_parameterization = "regular"
        num_detents = 3
        mu_visc = 0.0005
        friction_ratio = 0.05
        """
        n1_api = simulate(build_detent_system("N1"), example_method; t_end=5.0, n_steps=DETENT_STEPS)
        @test run_case(detent_case_from_text(n1_text)) == n1_api

        n3_text = """
        [case]
        name = "n3"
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
        name = "sens"
        type = "translational_motion_sensor"
        nodes = ["r", "ground"]

        [[block.component]]
        name = "M"
        type = "mass"
        nodes = ["r"]
        mass = 0.2

        [[block.component]]
        name = "detent"
        type = "translational_detent"
        nodes = ["r", "ground"]
        peak_force = 10.0
        width = 0.03
        mu_visc = 0.1
        friction_ratio = 0.01
        v_thr = 0.05
        init_pos = -0.02

        [[block.component]]
        name = "k"
        type = "translational_spring"
        nodes = ["r", "ground"]
        spr_rate = 100.0

        [[block.component]]
        name = "src"
        type = "controlled_force_source"
        nodes = ["r", "ground"]

        [[block]]
        name = "F"
        type = "sine_wave"
        amplitude = 12.0
        frequency_angular = 2.0

        [[connection]]
        from = "F:1"
        to = "net:1"
        """
        n3_api = simulate(build_detent_system("N3"), example_method; t_end=5.0, n_steps=DETENT_STEPS)
        @test run_case(detent_case_from_text(n3_text)) == n3_api

        # 키만 비교한다: CLI 키가 API 키워드로 옮겨져 같은 정적 힘을 낸다 (정수가 섞인 벡터도 받는다).
        params = Dict("type" => "translational_detent", "parameterization" => "tlu",
            "rel_x_vector" => [-0.015, -0.01, 0.01, 0.015], "force_vector" => [-3, -1, 1, 4],
            "interp_method" => "smooth", "mu_visc" => 0, "friction_ratio" => 0, "init_pos" => 0.0125)
        cli_detent = NuriNetwork.network_component_from_params(params)
        api_detent = TranslationalDetent(; parameterization=:tlu, relative_positions_m=[-0.015, -0.01, 0.01, 0.015],
            forces_N=[-3.0, -1.0, 1.0, 4.0], interpolation=:smooth, viscous_N_s_m=0, friction_ratio=0,
            initial_position_m=0.0125)
        @test static_detent_flow(cli_detent, 0.0, accurate_method) == static_detent_flow(api_detent, 0.0, accurate_method)

        rotational_params = Dict("type" => "rotational_detent", "parameterization" => "tlu", "interp_method" => "smooth",
            "spacing_parameterization" => "vector", "spacing_vector" => [-0.5, 0, 1.5], "phi0" => 0.3, "w_thr" => 1.0,
            "mu_visc" => 0.3)
        cli_rotational = NuriNetwork.network_component_from_params(rotational_params)
        api_rotational = RotationalDetent(; parameterization=:tlu, interpolation=:smooth, spacing=:vector,
            centers_rad=[-0.5, 0.0, 1.5], initial_angle_rad=0.3, threshold_velocity_rad_s=1.0, viscous_N_m_s_rad=0.3)
        @test static_detent_flow(cli_rotational, 0.2, accurate_method) ==
            static_detent_flow(api_rotational, 0.2, accurate_method)
        @test cli_rotational.viscous == 0.3
    end
end
