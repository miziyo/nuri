# Cone Clutch의 부품 계약, 매개변수 검사, PS와 하중 접촉의 같음, 시험 모델 K1~K4,
# 연결의 처음 상태, 방향 대칭, 희소·조밀 일치, CLI와 회귀를 검증한다.

include(joinpath(REPO, "benchmarks", "cone_fixtures.jl"))
using .ConeFixtures

# 단위 테스트 5의 모델: 센서 B, 센서 F, 관성 B (J 1), 관성 F (J 1), 직선 센서 s, 질량 0.5 (s),
# 클러치 (b, f, s), 힘 원천 (s − 기준), 토크 원천 (b − 기준). 회로망 입력은 힘 F_s [N]과 토크 [N·m] (상수)다.
function cone_linkage_system(force_N; initial_position_m=0.0, initial_state=:unlocked, direction=:positive)
    network = PhysicalNetwork()
    add_component!(network, "sensB", RotationalMotionSensor(), "b", "ground")
    add_component!(network, "sensF", RotationalMotionSensor(), "f", "ground")
    add_component!(network, "JB", Inertia(; inertia_kg_m2=1.0), "b")
    add_component!(network, "JF", Inertia(; inertia_kg_m2=1.0), "f")
    add_component!(network, "sensS", TranslationalMotionSensor(), "s", "ground")
    add_component!(network, "M", Mass(; mass_kg=0.5), "s")
    clutch = ConeClutch(; shift_linkage=:conserving, initial_position_m=initial_position_m,
        initial_state=initial_state, direction=direction)
    add_component!(network, "clutch", clutch, "b", "f", "s")
    add_component!(network, "push", ControlledForceSource(), "s", "ground")
    add_component!(network, "src", ControlledTorqueSource(), "b", "ground")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    add_block!(system, "Fs", Constant(force_N))
    connect!(system, ("Fs", 1), ("net", 1))
    add_block!(system, "tau", Constant(0.0))
    connect!(system, ("tau", 1), ("net", 2))
    return system
end

# 임시 파일에 케이스 TOML을 써서 읽는다.
function cone_case_from_text(text)
    return mktempdir() do directory
        path = joinpath(directory, "case.toml")
        write(path, text)
        return load_case(path)
    end
end

@testset "034. Cone Clutch" begin
    accurate_method = DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
    example_path = joinpath(REPO, "examples", "system", "cone_clutch.toml")

    @testset "1. 부품 인터페이스" begin
        clutch = ConeClutch()
        @test clutch isa ConeClutch{:ps}
        @test clutch isa FrictionClutch
        @test port_domains(clutch) == (MechanicalRotational, MechanicalRotational)
        @test component_inputs(clutch) == 1
        @test component_outputs(clutch) == 0
        @test component_states(clutch) == 0
        @test component_internals(clutch) == 1
        # PS는 문턱 입력 N_min이 있어 작업 035의 문턱 감시 함수 4를 가진다.
        @test component_guards(clutch) == 4
        @test guard_directions(clutch) == (1, 1, 0, 1)
        @test NuriNetwork.clutch_viscous_coefficient(clutch) == 0
        @test abs(clutch.effective_radius_m - 0.3046165085004616) <= 1e-14 * 0.3046165085004616
        @test initial_mode(clutch) == 2
        @test initial_mode(ConeClutch(; initial_state=:locked)) == 0

        linked = ConeClutch(; shift_linkage=:conserving)
        @test linked isa ConeClutch{:conserving}
        @test linked isa FrictionClutch
        @test port_domains(linked) == (MechanicalRotational, MechanicalRotational, MechanicalTranslational)
        @test component_inputs(linked) == 0
        @test component_states(linked) == 1
        @test component_internals(linked) == 1
        @test component_outputs(linked) == 1
        @test component_guards(linked) == 5
        @test guard_directions(linked) == (1, 1, 1, 1, 0)
        @test is_linear(linked)
        @test resolves_after_reset(linked)
        @test initial_states(linked) == [0.0]

        # 클러치 모드와 연결 모드의 묶음은 되돌릴 수 있다.
        for clutch_mode in -1:3
            for link_mode in -1:2
                bundled = NuriNetwork.cone_clutch_mode(clutch_mode, link_mode)
                @test NuriNetwork.clutch_mode_part(bundled) == clutch_mode
                @test NuriNetwork.link_mode_part(bundled) == link_mode
            end
        end

        # 처음 모드: 클러치는 처음 잠김이면 0, 아니면 2다. 연결은 s₀ ≥ gap이면 1, back_stop이고 s₀ < 0이면 −1, 아니면 0이다.
        @test initial_mode(linked) == NuriNetwork.cone_clutch_mode(2, 0)
        @test initial_mode(ConeClutch(; shift_linkage=:conserving, initial_position_m=-0.001)) ==
            NuriNetwork.cone_clutch_mode(2, -1)
        @test initial_mode(ConeClutch(; shift_linkage=:conserving, initial_position_m=-0.001, back_stop=false)) ==
            NuriNetwork.cone_clutch_mode(2, 0)
        @test initial_mode(ConeClutch(; shift_linkage=:conserving, initial_position_m=0.003)) ==
            NuriNetwork.cone_clutch_mode(2, 1)
        @test initial_mode(cone_clutch_component("K4")) == NuriNetwork.cone_clutch_mode(0, 1)

        # 전환: 연결 감시 함수 (1, 2)는 연결 모드만, 클러치 감시 함수 (3~5)는 클러치 모드만 바꾼다.
        # 045: 빈 구간 (l = 0)에서 뒤 멈춤에 닿는 감시 함수 (2)는 −s − ε (반올림 띠)이고, 이 감시 함수가 0을 지나면 뒤 접촉 (−1)으로 간다.
        # 점은 위치 −1e-6 m, v_S = −0.1 m/s이다.
        back_view = LocalView([1, 2, 3], 4:4, 1:1, 1:0, 1:1, 1:5)
        back_point = NetworkPoint([0.0, 0.0, -0.1, 0.0], [-1e-6], Float64[], 0.0)
        @test next_mode(linked, NuriNetwork.cone_clutch_mode(2, 0), 2, back_view, back_point) ==
            NuriNetwork.cone_clutch_mode(2, -1)
        @test next_mode(linked, NuriNetwork.cone_clutch_mode(0, -1), 1, nothing, nothing) ==
            NuriNetwork.cone_clutch_mode(0, 0)
        @test next_mode(linked, NuriNetwork.cone_clutch_mode(0, 1), 2, nothing, nothing) ==
            NuriNetwork.cone_clutch_mode(0, 2)
        @test next_mode(linked, NuriNetwork.cone_clutch_mode(0, 2), 2, nothing, nothing) ==
            NuriNetwork.cone_clutch_mode(0, 1)
        @test next_mode(linked, NuriNetwork.cone_clutch_mode(0, 2), 1, nothing, nothing) ==
            NuriNetwork.cone_clutch_mode(0, 0)
        @test next_mode(linked, NuriNetwork.cone_clutch_mode(0, 2), 3, nothing, nothing) ==
            NuriNetwork.cone_clutch_mode(1, 2)
        @test next_mode(linked, NuriNetwork.cone_clutch_mode(0, 2), 4, nothing, nothing) ==
            NuriNetwork.cone_clutch_mode(-1, 2)
        # 클러치 미끄럼 감시 함수 (3)는 점의 미끄럼을 본다: 포트 위치량 (ω_B, ω_F) = (1.0, 0.5)는 반올림 미끄럼이 아니다.
        slip_view = LocalView([1, 2, 3], 4:4, 1:1, 1:0, 1:1, 1:5)
        slip_point = NetworkPoint([1.0, 0.5, 0.0, 0.0], [0.0], Float64[], 0.0)
        @test next_mode(linked, NuriNetwork.cone_clutch_mode(1, 2), 3, slip_view, slip_point) ==
            NuriNetwork.cone_clutch_mode(-1, 2)

        # 되맞춤: 잠김 사건에서 클러치는 0으로 가고, 자유·시험 모드는 연결 모드를 지킨다.
        sliding = NuriNetwork.cone_clutch_mode(1, 2)
        @test velocity_reset(linked, sliding, 3, nothing, nothing) ==
            (NuriNetwork.cone_clutch_mode(0, 2), 0.0, nothing)
        @test velocity_reset(linked, sliding, 4, nothing, nothing) === nothing
        @test velocity_reset(linked, NuriNetwork.cone_clutch_mode(0, 2), 3, nothing, nothing) === nothing
        @test reset_free_mode(linked, sliding) == NuriNetwork.cone_clutch_mode(2, 2)
        @test reset_probe_mode(linked, sliding) == NuriNetwork.cone_clutch_mode(3, 2)
        @test reset_free_mode(linked, NuriNetwork.cone_clutch_mode(0, -1)) == NuriNetwork.cone_clutch_mode(2, -1)

        # 인터페이스 기본값: 감시 함수가 없는 부품에서 5인자 next_mode는 3인자와 같고, 2인자 되맞춤 모드는 1인자와 같다.
        inertia = Inertia()
        @test next_mode(inertia, 3, 1, nothing, nothing) == next_mode(inertia, 3, 1)
        @test reset_free_mode(inertia, 7) == reset_free_mode(inertia)
        @test reset_probe_mode(inertia, 7) == reset_probe_mode(inertia)
        friction_clutch = FundamentalFrictionClutch()
        @test next_mode(friction_clutch, 0, 1, nothing, nothing) == next_mode(friction_clutch, 0, 1)
        @test reset_free_mode(friction_clutch, 1) == 2
        @test reset_probe_mode(friction_clutch, 1) == 3
    end

    @testset "2. 매개변수 검사" begin
        for linkage in (:ps, :conserving)
            @test_throws ArgumentError ConeClutch(; shift_linkage=linkage, inner_diameter_m=0)
            @test_throws ArgumentError ConeClutch(; shift_linkage=linkage, outer_diameter_m=0.09)
            @test_throws ArgumentError ConeClutch(; shift_linkage=linkage, cone_half_angle_rad=0)
            @test_throws ArgumentError ConeClutch(; shift_linkage=linkage, cone_half_angle_rad=1.6)
            @test_throws ArgumentError ConeClutch(; shift_linkage=linkage, kinetic_coefficient=0)
            @test_throws ArgumentError ConeClutch(; shift_linkage=linkage, static_coefficient=0.2)
            @test_throws ArgumentError ConeClutch(; shift_linkage=linkage, threshold_force_N=-1)
            @test_throws ArgumentError ConeClutch(; shift_linkage=linkage, initial_state=:open)
        end
        @test_throws ArgumentError ConeClutch(; shift_linkage=:lever)

        @test_throws ArgumentError ConeClutch(; shift_linkage=:conserving, ring_hub_gap_m=0)
        @test_throws ArgumentError ConeClutch(; shift_linkage=:conserving, stop_stiffness_N_m=0)
        @test_throws ArgumentError ConeClutch(; shift_linkage=:conserving, stop_damping_N_s_m=0)
        @test_throws ArgumentError ConeClutch(; shift_linkage=:conserving, linkage_viscous_N_s_m=-1)
        @test_throws ArgumentError ConeClutch(; shift_linkage=:conserving, direction=:up)
        @test_throws ArgumentError ConeClutch(; shift_linkage=:conserving, initial_position_m=0.004)
        @test_throws ArgumentError ConeClutch(; shift_linkage=:conserving, initial_state=:locked,
            initial_position_m=0.001)
        @test_throws ArgumentError ConeClutch(; shift_linkage=:conserving, initial_state=:locked,
            initial_position_m=0.004, direction=:negative)

        # PS는 연결 매개변수와 처음 위치를 검사하지 않는다.
        @test ConeClutch(; initial_state=:locked) isa ConeClutch{:ps}
        @test ConeClutch(; ring_hub_gap_m=0) isa ConeClutch{:ps}

        @test_throws ArgumentError NuriNetwork.network_component_from_params(
            Dict("type" => "cone_clutch", "shift_linkage" => "lever"))
        # mu_visc는 블록이 쓰지 않는 값이라 받지 않는다.
        @test_throws ArgumentError NuriNetwork.network_component_from_params(
            Dict("type" => "cone_clutch", "mu_visc" => 0.05))
    end

    @testset "3. PS와 하중 접촉의 같음" begin
        loaded_clutches = (
            K1=LoadedContactRotationalFriction(;
                effective_radius_m=NuriNetwork.cone_effective_radius(0.15, 0.1, 12 * pi / 180),
                static_coefficient=0.35, kinetic_coefficient=0.3, threshold_force_N=1.0),
            K2=LoadedContactRotationalFriction(;
                effective_radius_m=NuriNetwork.cone_effective_radius(0.2, 0.12, 20 * pi / 180),
                static_coefficient=0.4, kinetic_coefficient=0.3, threshold_force_N=5.0, initial_state=:locked),
        )
        for name in ("K1", "K2")
            cone = simulate(build_cone_system(name), accurate_method; t_end=cone_end_s(name), n_steps=CONE_STEPS)
            loaded = simulate(build_cone_system(name; clutch=getproperty(loaded_clutches, Symbol(name))),
                accurate_method; t_end=cone_end_s(name), n_steps=CONE_STEPS)
            @test cone_outputs(cone, name) == cone_outputs(loaded, name)
            @test [event.time_s for event in cone.events] == [event.time_s for event in loaded.events]
        end
    end

    @testset "4. K1~K4 기준해와 사건 수" begin
        # DOPRI5 rtol 1e-10의 B1 한계와 사건 수.
        cases = (("K1", 4e-9, 5), ("K2", 5e-10, 5), ("K3", 2e-11, 9), ("K4", 6e-12, 5))
        for (name, reference_limit, expected_events) in cases
            result = simulate(build_cone_system(name), accurate_method; t_end=cone_end_s(name), n_steps=CONE_STEPS)
            reference_error = cone_relative_error(cone_outputs(result, name), cone_reference(name))
            @test reference_error <= reference_limit
            @test length(result.events) == expected_events
        end
    end

    @testset "5. 연결의 처음 상태" begin
        # 뒤 멈춤 들어감: x₀ = 0에서 시작 감시 함수 −s − ε는 띠 폭만큼 음수다. 밀면 띠를 지날 때 뒤 접촉으로 간다.
        linked = ConeClutch(; shift_linkage=:conserving)
        local_view = LocalView([1, 2, 3], 4:4, 1:1, 1:0, 1:1, 1:5)
        point = NetworkPoint(zeros(4), [0.0], Float64[], 0.0)
        guard_values = zeros(5)
        guards!(guard_values, linked, local_view, point, initial_mode(linked))
        @test guard_values[2] == -1e-12 * 0.003

        back_result = simulate(cone_linkage_system(-5.0), accurate_method; t_end=1.0, n_steps=10)
        back_position = back_result.outputs["net"][7, end]
        @test abs(back_position - (-5e-6)) <= 1e-6 * 5e-6

        # 앞으로 밀기: 링에 닿기 전에는 사건이 없다 (빈 구간 이동 3 mm에 약 0.03 s 이상).
        forward_result = simulate(cone_linkage_system(5.0), accurate_method; t_end=0.01, n_steps=10)
        @test forward_result.outputs["net"][7, end] > 0
        @test isempty(forward_result.events)

        # 링 경계의 처음 잠김: 마찰이 생기는 순간의 잠김 규칙이 없으면 ω가 ±1.74 rad/s로 벌어진다.
        ring_result = simulate(cone_linkage_system(20.0; initial_position_m=0.003, initial_state=:locked),
            accurate_method; t_end=1.0, n_steps=10)
        ring_outputs = ring_result.outputs["net"]
        @test abs(ring_outputs[1, end]) <= 1e-12
        @test abs(ring_outputs[3, end]) <= 1e-12
        @test abs(ring_outputs[7, end] - (0.003 + 2e-5)) <= 1e-9 * (0.003 + 2e-5)
        @test length(ring_result.events) == 1
    end

    @testset "6. 방향 대칭" begin
        base = simulate(build_cone_system("K3"), accurate_method; t_end=cone_end_s("K3"), n_steps=CONE_STEPS)
        mirrored_clutch = ConeClutch(; shift_linkage=:conserving, direction=:negative)
        mirrored_force = SineWave(; amplitude=-30.0, bias=-5.0, angular_frequency_rad_s=1.0)
        mirrored = simulate(build_cone_system("K3"; clutch=mirrored_clutch, linkage_force=mirrored_force),
            accurate_method; t_end=cone_end_s("K3"), n_steps=CONE_STEPS)
        base_outputs = cone_outputs(base, "K3")
        mirrored_outputs = cone_outputs(mirrored, "K3")
        tolerance = 1e-12 * max(1.0, maximum(abs, base_outputs))
        @test maximum(abs, mirrored_outputs[1:2, :] .- base_outputs[1:2, :]) <= tolerance
        @test maximum(abs, mirrored_outputs[3, :] .+ base_outputs[3, :]) <= tolerance
        @test length(mirrored.events) == 9
    end

    @testset "7. 희소와 조밀" begin
        for name in CONE_MODELS
            dense = simulate(build_cone_system(name; linear_solver=:dense), accurate_method;
                t_end=cone_end_s(name), n_steps=CONE_STEPS)
            sparse = simulate(build_cone_system(name; linear_solver=:sparse), accurate_method;
                t_end=cone_end_s(name), n_steps=CONE_STEPS)
            @test length(sparse.events) == length(dense.events)
            for output_name in dense.names
                dense_outputs = dense.outputs[output_name]
                sparse_outputs = sparse.outputs[output_name]
                @test maximum(abs, sparse_outputs - dense_outputs) <= 1e-12 * max(1.0, maximum(abs, dense_outputs))
            end
        end
    end

    @testset "8. CLI 예제와 키" begin
        example_method = DormandPrince(; relative_tolerance=1e-8, absolute_tolerance=1e-11)
        api_result = simulate(build_cone_system("K3"), example_method; t_end=8.0, n_steps=CONE_STEPS)
        case = load_case(example_path)
        @test run_case(case) == api_result

        ps_params = Dict("type" => "cone_clutch", "d_o" => 0.2, "d_i" => 0.12, "theta" => 0.3,
            "mu_static" => 0.45, "mu_coulomb" => 0.32, "force_min" => 3.0, "initial_state_locked" => "locked")
        @test NuriNetwork.network_component_from_params(ps_params) ==
            ConeClutch(; outer_diameter_m=0.2, inner_diameter_m=0.12, cone_half_angle_rad=0.3,
                static_coefficient=0.45, kinetic_coefficient=0.32, threshold_force_N=3.0, initial_state=:locked)
        @test NuriNetwork.network_component_from_params(Dict("type" => "cone_clutch")) == ConeClutch()

        linkage_params = Dict("type" => "cone_clutch", "shift_linkage" => "conserving", "back_stop" => false,
            "ring_hub_gap" => 0.004, "transl_stiffness" => 2e6, "transl_damping" => 500.0,
            "visc_fric_transl" => 50.0, "direction" => "negative", "initial_state_locked" => "locked",
            "init_pos" => -0.005)
        @test NuriNetwork.network_component_from_params(linkage_params) ==
            ConeClutch(; shift_linkage=:conserving, back_stop=false, ring_hub_gap_m=0.004,
                stop_stiffness_N_m=2e6, stop_damping_N_s_m=500.0, linkage_viscous_N_s_m=50.0,
                direction=:negative, initial_state=:locked, initial_position_m=-0.005)

        # 케이스 파일의 K2 (PS)와 K4 (conserving, 음수 방향)가 API 모델과 같은 결과를 낸다.
        k2_theta = 20 * pi / 180
        k2_text = """
        [case]
        name = "k2"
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
        type = "cone_clutch"
        nodes = ["b", "f"]
        shift_linkage = "ps"
        d_o = 0.2
        d_i = 0.12
        theta = $k2_theta
        mu_static = 0.4
        mu_coulomb = 0.3
        force_min = 5.0
        initial_state_locked = "locked"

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
        name = "N"
        type = "constant"
        value = 20.0

        [[block]]
        name = "tau"
        type = "sine_wave"
        amplitude = 1.5
        bias = 1.0
        frequency_SI = 0.5

        [[connection]]
        from = "N:1"
        to = "net:1"

        [[connection]]
        from = "tau:1"
        to = "net:2"
        """
        k2_api = simulate(build_cone_system("K2"), example_method; t_end=5.0, n_steps=CONE_STEPS)
        @test run_case(cone_case_from_text(k2_text)) == k2_api

        k4_phase = pi / 2
        k4_text = """
        [case]
        name = "k4"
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
        name = "sensS"
        type = "translational_motion_sensor"
        nodes = ["s", "ground"]

        [[block.component]]
        name = "M"
        type = "mass"
        nodes = ["s"]
        mass = 0.5

        [[block.component]]
        name = "clutch"
        type = "cone_clutch"
        nodes = ["b", "f", "s"]
        shift_linkage = "conserving"
        direction = "negative"
        back_stop = false
        init_pos = -0.00302
        mu_static = 0.4
        mu_coulomb = 0.3
        force_min = 2.0
        initial_state_locked = "locked"

        [[block.component]]
        name = "push"
        type = "controlled_force_source"
        nodes = ["s", "ground"]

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
        name = "Fs"
        type = "sine_wave"
        amplitude = -16.0
        bias = -14.0
        frequency_angular = 1.3
        phase = $k4_phase

        [[block]]
        name = "tau"
        type = "sine_wave"
        amplitude = 1.5
        bias = 1.0
        frequency_SI = 0.5

        [[connection]]
        from = "Fs:1"
        to = "net:1"

        [[connection]]
        from = "tau:1"
        to = "net:2"
        """
        k4_api = simulate(build_cone_system("K4"), example_method; t_end=6.0, n_steps=CONE_STEPS)
        @test run_case(cone_case_from_text(k4_text)) == k4_api

        cli = joinpath(REPO, "bin", "nuri.jl")
        command = `$(Base.julia_cmd()) --startup-file=no --project=$REPO $cli run $example_path`
        expected = "Case: cone_clutch (system)\n" * result_summary(case, api_result) * "\n"
        @test read(command, String) == expected
    end

    @testset "9. 회귀" begin
        # 인터페이스 변경 (5인자 next_mode, 2인자 되맞춤 모드)이 031 IMPACT, 032 CLUTCH, 033 BRAKE 모델의 결과를
        # 바꾸지 않는다. 벤치마크 줄이 033 병합 출력과 같은지는 benchmarks/run.jl 출력의 IMPACT, CLUTCH,
        # BRAKE 줄로 비교한다. 여기서는 각 벤치마크의 DOPRI5 rtol 1e-10 한계와 사건 수를 다시 확인한다.
        clutch_result = simulate(build_clutch_system("C1"), accurate_method; t_end=clutch_end_s("C1"),
            n_steps=CLUTCH_STEPS)
        @test clutch_relative_error(clutch_outputs(clutch_result, "C1"), clutch_reference("C1")) <= 2e-10
        @test length(clutch_result.events) == 8

        impact_result = simulate(build_impact_system("I2"), accurate_method; t_end=impact_end_s("I2"),
            n_steps=IMPACT_STEPS)
        @test impact_relative_error(impact_outputs(impact_result, "I2"), impact_reference("I2")) <= 1e-7
        @test length(impact_result.events) == 7

        brake_result = simulate(build_brake_system("D3"), accurate_method; t_end=brake_end_s("D3"),
            n_steps=BRAKE_STEPS)
        @test brake_relative_error(brake_outputs(brake_result, "D3"), brake_reference("D3")) <= 8e-9
        # D3은 작업 035의 문턱 사건 2개를 포함한다.
        @test length(brake_result.events) == 5
    end

    @testset "10. 한계 0의 미끄럼" begin
        clutch = ConeClutch(; shift_linkage=:conserving)
        local_view = LocalView([1, 2, 3], 4:4, 1:1, 1:0, 1:1, 1:5)
        guard_values = zeros(5)
        gap_m = clutch.ring_hub_gap_m
        for (link_mode, position_m) in ((-1, -gap_m / 2), (0, gap_m / 2), (1, gap_m))
            point = NetworkPoint([2.0, 1.0, 0.0, 0.25], [position_m], Float64[], 0.0)
            for clutch_mode in (1, -1)
                mode = NuriNetwork.cone_clutch_mode(clutch_mode, link_mode)
                guards!(guard_values, clutch, local_view, point, mode)
                @test guard_values[3:5] == [-1.0, -1.0, -1.0]
            end
        end

        # S = −1 rad/s, τ = 0.25 N·m. 한계가 0인 잠김에서는 tP = tM = 0이다.
        gap_point = NetworkPoint([2.0, 1.0, 0.0, 0.25], [gap_m / 2], Float64[], 0.0)
        guards!(guard_values, clutch, local_view, gap_point, NuriNetwork.cone_clutch_mode(0, 0))
        @test guard_values[3:5] == [0.25, -0.25, -1.0]

        contact_position_m = gap_m + 2 * clutch.threshold_force_N / clutch.stop_stiffness_N_m
        contact_point = NetworkPoint([2.0, 1.0, 0.0, 0.25], [contact_position_m], Float64[], 0.0)
        guards!(guard_values, clutch, local_view, contact_point, NuriNetwork.cone_clutch_mode(1, 2))
        @test guard_values[3] == 1.0

        # 링에 닿는 감시 1과 수직력 문턱을 넘는 감시 2에서 같은 부호 규칙을 쓴다.
        for (link_mode, guard) in ((0, 1), (1, 2))
            old_mode = NuriNetwork.cone_clutch_mode(1, link_mode)
            for (slip_rad_s, expected_clutch) in ((-1.0, -1), (1.0, 1), (-1e-12, 0))
                point = NetworkPoint([2.0, 2.0 + slip_rad_s, 0.0, 0.0], [contact_position_m], Float64[], 0.0)
                @test next_mode(clutch, old_mode, guard, local_view, point) ==
                    NuriNetwork.cone_clutch_mode(expected_clutch, 2)
            end
        end

        for name in ("K3", "K4")
            system = build_cone_system(name)
            network = system.blocks[findfirst(==("net"), system.names)]
            clutch_index = findfirst(==("clutch"), network.names)
            sensor_index = findfirst(==("sensS"), network.names)
            slip_guard = network.views[clutch_index].guards[3]
            position_output = only(network.views[clutch_index].outputs)
            velocity_output = first(network.views[sensor_index].outputs)
            component = network.components[clutch_index]
            result = simulate(system, accurate_method; t_end=cone_end_s(name), n_steps=CONE_STEPS)
            zero_limit_slip_times_s = Float64[]
            for event in result.events
                if event.block == "net" && event.index == slip_guard
                    # 사건 전 위치와 속도로 링이 접촉 중이고 N ≥ N_min인 상태인지 검사한다.
                    outputs = event.outputs["net"]
                    position_m = outputs[position_output]
                    velocity_m_s = outputs[velocity_output]
                    point = NetworkPoint([0.0, 0.0, velocity_m_s, 0.0], [position_m], Float64[], event.time_s)
                    ring_position_m = position_m * component.direction_sign
                    normal_force_N = NuriNetwork.cone_normal_force(component, point, local_view)
                    if ring_position_m < component.ring_hub_gap_m || normal_force_N < component.threshold_force_N
                        push!(zero_limit_slip_times_s, event.time_s)
                    end
                end
            end
            @test isempty(zero_limit_slip_times_s)
        end
    end
end
