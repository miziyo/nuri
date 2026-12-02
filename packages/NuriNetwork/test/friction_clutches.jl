# 다섯 클러치 블록의 부품 계약, 검은 상자 시험 재현, 사건 경로와 CLI를 검증한다.

using NuriODE: BDF, NDF

include(joinpath(REPO, "benchmarks", "clutch_fixtures.jl"))
using .ClutchFixtures

# "두 관성 시험" 회로: 센서 (b − 기준), 센서 (f − 기준), Inertia (b), Inertia (f), 클러치 (b − f),
# 필요하면 ControlledTorqueSource (b − 기준)를 이 순서로 더한다. 회로망 입력 순서는 클러치 입력,
# 토크 입력이다.
function two_inertia_system(clutch; J_B=1.0, J_F=1.0, w_B0=0.0, w_F0=0.0, with_torque=false)
    network = PhysicalNetwork()
    add_component!(network, "sensB", RotationalMotionSensor(), "b", "ground")
    add_component!(network, "sensF", RotationalMotionSensor(), "f", "ground")
    add_component!(network, "JB", Inertia(; inertia_kg_m2=J_B, initial_velocity_rad_s=w_B0), "b")
    add_component!(network, "JF", Inertia(; inertia_kg_m2=J_F, initial_velocity_rad_s=w_F0), "f")
    add_component!(network, "clutch", clutch, "b", "f")
    if with_torque
        add_component!(network, "src", ControlledTorqueSource(), "b", "ground")
    end
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    return system
end

function two_inertia_outputs(result)
    return result.outputs["net"]
end

@testset "032. Driveline 클러치" begin
    accurate_method = DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
    example_path = joinpath(REPO, "examples", "system", "clutch.toml")

    @testset "1. 부품 인터페이스" begin
        clutches = (
            FundamentalFrictionClutch(), LogicControlledClutch(), UnidirectionalClutch(),
            LoadedContactRotationalFriction(), LoadedContactTranslationalFriction(),
        )
        # 문턱 입력이 있는 두 하중 접촉 클러치는 문턱 감시 함수 4를 더 가진다 (작업 035).
        for clutch in clutches
            if clutch isa LoadedContactRotationalFriction || clutch isa LoadedContactTranslationalFriction
                @test component_guards(clutch) == 4
                @test guard_directions(clutch) == (1, 1, 0, 1)
            else
                @test component_guards(clutch) == 3
                @test guard_directions(clutch) == (1, 1, 0)
            end
        end
        for clutch in clutches
            @test component_internals(clutch) == 1
            @test is_linear(clutch)
            @test initial_mode(clutch) == 2
            @test reset_free_mode(clutch) == 2
            @test reset_probe_mode(clutch) == 3
            @test momentum_states(clutch) == ()
        end
        @test initial_mode(FundamentalFrictionClutch(; initial_state=:locked)) == 0
        @test initial_mode(LogicControlledClutch(; initial_state=:locked)) == 0
        @test initial_mode(UnidirectionalClutch(; initial_state=:locked)) == 0
        @test initial_mode(LoadedContactRotationalFriction(; initial_state=:locked)) == 0
        @test initial_mode(LoadedContactTranslationalFriction(; initial_state=:locked)) == 0

        @test component_inputs(FundamentalFrictionClutch()) == 3
        @test component_inputs(LogicControlledClutch()) == 1
        @test component_inputs(UnidirectionalClutch()) == 0
        @test component_inputs(LoadedContactRotationalFriction()) == 1
        @test component_inputs(LoadedContactTranslationalFriction()) == 1

        @test component_outputs(FundamentalFrictionClutch()) == 2
        @test component_outputs(LogicControlledClutch()) == 0
        @test component_outputs(UnidirectionalClutch()) == 0
        @test component_outputs(LoadedContactRotationalFriction()) == 0
        @test component_outputs(LoadedContactTranslationalFriction()) == 0

        @test component_states(LogicControlledClutch(; transition=:time_constant)) == 1
        @test initial_states(LogicControlledClutch(; transition=:time_constant)) == [0.0]
        @test initial_states(LogicControlledClutch(; transition=:time_constant, initial_state=:locked)) == [1.0]
        @test component_states(LogicControlledClutch(; transition=:instant)) == 0
        @test component_states(LogicControlledClutch(; transition=:scaled)) == 0
        @test component_states(FundamentalFrictionClutch()) == 0
        @test component_states(UnidirectionalClutch()) == 0
        @test component_states(LoadedContactRotationalFriction()) == 0
        @test component_states(LoadedContactTranslationalFriction()) == 0

        clutch = FundamentalFrictionClutch()
        @test next_mode(clutch, 0, 1) == 1
        @test next_mode(clutch, 0, 2) == -1
        @test next_mode(clutch, 0, 3) == 0
        @test next_mode(clutch, 1, 1) == -1
        @test next_mode(clutch, 1, 2) == 1
        @test next_mode(clutch, 1, 3) == 1
        @test next_mode(clutch, -1, 1) == 1
        @test next_mode(clutch, -1, 2) == -1
        @test next_mode(clutch, -1, 3) == -1
        @test next_mode(clutch, 2, 1) == 2
        @test next_mode(clutch, 2, 2) == 2
        @test next_mode(clutch, 2, 3) == 2
        @test next_mode(clutch, 3, 1) == 3
        @test next_mode(clutch, 3, 2) == 3
        @test next_mode(clutch, 3, 3) == 3

        view = LocalView([1, 2], 1:1, 1:0, 1:3, 1:0, 1:0)
        point = NetworkPoint([0.5], Float64[], [1.0, 2.0, -2.0], 0.0)
        @test mode_after_reset(clutch, 1, 0, view, point) == 0
        # 기본 mode_after_reset은 new_mode를 그대로 돌려준다 (클러치가 아닌 부품에서 확인).
        mass_view = LocalView([1], 1:1, 1:1, 1:0, 1:0, 1:0)
        @test mode_after_reset(Mass(), 1, 0, mass_view, point) == 0
        @test mode_after_reset(Mass(), -1, 1, mass_view, point) == 1
    end

    @testset "2. 매개변수 검사" begin
        @test_throws ArgumentError LogicControlledClutch(; kinetic_torque_N_m=-1)
        @test_throws ArgumentError LogicControlledClutch(; kinetic_torque_N_m=1, static_torque_N_m=0.5)
        @test_throws ArgumentError LogicControlledClutch(; transition=:time_constant, time_constant_s=0)
        @test_throws ArgumentError LoadedContactRotationalFriction(; kinetic_coefficient=0)
        @test_throws ArgumentError LoadedContactRotationalFriction(; static_coefficient=0.2, kinetic_coefficient=0.3)
        @test_throws ArgumentError LoadedContactRotationalFriction(; threshold_force_N=-1)
        @test_throws ArgumentError LoadedContactRotationalFriction(; viscous_N_m_s_rad=-1)
        @test_throws ArgumentError LoadedContactRotationalFriction(; geometry=:radius, effective_radius_m=0)
        @test_throws ArgumentError LoadedContactRotationalFriction(; geometry=:annular,
            outer_diameter_m=0.15, inner_diameter_m=0.2)
        @test_throws ArgumentError LoadedContactRotationalFriction(; geometry=:annular, inner_diameter_m=-0.1)
        @test_throws ArgumentError FundamentalFrictionClutch(; initial_state=:open)
        @test_throws ArgumentError UnidirectionalClutch(; direction=:forward)
        @test_throws ArgumentError LoadedContactRotationalFriction(; geometry=:disk)
        @test_throws ArgumentError LogicControlledClutch(; transition=:linear)
        @test_throws ArgumentError LogicControlledClutch(; kinetic_torque_N_m=NaN)

        case = load_case(example_path)
        network_params = first(case.params["block"])
        clutch_params = only(filter(params -> params["name"] == "clutch", network_params["component"]))
        clutch_params["transition_model"] = "linear"
        @test_throws ArgumentError run_case(case)

        case = load_case(example_path)
        network_params = first(case.params["block"])
        clutch_params = only(filter(params -> params["name"] == "clutch", network_params["component"]))
        clutch_params["w_tol"] = 0.001
        @test_throws ArgumentError run_case(case)

        case = load_case(example_path)
        network_params = first(case.params["block"])
        clutch_params = only(filter(params -> params["name"] == "clutch", network_params["component"]))
        clutch_params["initial_state_locked"] = 1
        @test_throws ArgumentError run_case(case)
    end

    @testset "3. 검은 상자 시험 재현" begin
        methods = (accurate_method, BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-13))
        for method in methods
            # P1: 사건 1개, 시각 20/3. t = 10에서 wB = wF = 10/3.
            system = two_inertia_system(LogicControlledClutch(; kinetic_torque_N_m=1.0, static_torque_N_m=2.0);
                J_F=2.0, w_B0=10.0)
            add_block!(system, "E", Constant(1.0))
            connect!(system, ("E", 1), ("net", 1))
            result = simulate(system, method; t_end=10.0, n_steps=100)
            @test length(result.events) == 1
            @test abs(only(result.events).time_s - 20 / 3) <= 1e-9
            y = two_inertia_outputs(result)
            @test abs(y[1, end] - 10 / 3) <= 1e-9
            @test abs(y[3, end] - 10 / 3) <= 1e-9

            # P3: 사건 1개 (t = 1), 잠기지 않는다. t = 2에서 wB = 6, wF = 5.
            system = two_inertia_system(LogicControlledClutch(; kinetic_torque_N_m=1.0, static_torque_N_m=1.2);
                w_F0=5.0, with_torque=true)
            add_block!(system, "E", Constant(1.0))
            connect!(system, ("E", 1), ("net", 1))
            add_block!(system, "tau", Constant(3.0))
            connect!(system, ("tau", 1), ("net", 2))
            result = simulate(system, method; t_end=2.0, n_steps=100)
            @test length(result.events) == 1
            @test abs(only(result.events).time_s - 1.0) <= 1e-9
            y = two_inertia_outputs(result)
            @test abs(y[1, end] - 6.0) <= 1e-9
            @test abs(y[3, end] - 5.0) <= 1e-9

            # P6: 사건 0개 (처음부터 잠김). t = 1에서 wB = wF = -0.5.
            system = two_inertia_system(LogicControlledClutch(; kinetic_torque_N_m=1.0, static_torque_N_m=2.0);
                with_torque=true)
            add_block!(system, "E", Constant(1.0))
            connect!(system, ("E", 1), ("net", 1))
            add_block!(system, "tau", Constant(-1.0))
            connect!(system, ("tau", 1), ("net", 2))
            result = simulate(system, method; t_end=1.0, n_steps=100)
            @test isempty(result.events)
            y = two_inertia_outputs(result)
            @test abs(y[1, end] - (-0.5)) <= 1e-9
            @test abs(y[3, end] - (-0.5)) <= 1e-9

            # P7: 처음 잠김, E가 t=1에 0, t=2에 1. 클러치 사건은 t = 3에 1개. t = 1.5에서 wB = -1, wF = -0.5.
            # t = 3.5에서 wB = wF = -1.75.
            system = two_inertia_system(
                LogicControlledClutch(; kinetic_torque_N_m=1.0, static_torque_N_m=2.0, initial_state=:locked);
                with_torque=true)
            add_block!(system, "E1", Step(1.0, 1.0, 0.0; zero_crossing=true))
            add_block!(system, "E2", Step(2.0, 0.0, 1.0; zero_crossing=true))
            add_block!(system, "E", Sum([1, 1]))
            connect!(system, ("E1", 1), ("E", 1))
            connect!(system, ("E2", 1), ("E", 2))
            connect!(system, ("E", 1), ("net", 1))
            add_block!(system, "tau", Constant(-1.0))
            connect!(system, ("tau", 1), ("net", 2))
            # 기록 간격 0.05 s: t = 1.5가 기록 시각에 들어간다.
            result = simulate(system, method; t_end=3.5, n_steps=70)
            clutch_events = [event for event in result.events if event.block == "net"]
            @test length(clutch_events) == 1
            @test abs(only(clutch_events).time_s - 3.0) <= 1e-9
            y = two_inertia_outputs(result)
            k15 = argmin(abs.(result.t .- 1.5))
            @test abs(y[1, k15] - (-1.0)) <= 1e-9
            @test abs(y[3, k15] - (-0.5)) <= 1e-9
            @test abs(y[1, end] - (-1.75)) <= 1e-9
            @test abs(y[3, end] - (-1.75)) <= 1e-9

            # P9: H = b, R = f. t = 1에 잠김, t = 2에 풀림. t = 3에서 wB = 0.5, wF = 1.5.
            system = two_inertia_system(UnidirectionalClutch(; direction=:positive); w_F0=1.0, with_torque=true)
            add_block!(system, "tau", Step(2.0, 1.0, -1.0; zero_crossing=true))
            connect!(system, ("tau", 1), ("net", 1))
            result = simulate(system, method; t_end=3.0, n_steps=100)
            y = two_inertia_outputs(result)
            @test abs(y[1, end] - 0.5) <= 1e-9
            @test abs(y[3, end] - 1.5) <= 1e-9

            # 같은 클러치를 :negative로, 노드 순서를 바꿔 (H = f, R = b) 더하면 같은 값이다.
            network = PhysicalNetwork()
            add_component!(network, "sensB", RotationalMotionSensor(), "b", "ground")
            add_component!(network, "sensF", RotationalMotionSensor(), "f", "ground")
            add_component!(network, "JB", Inertia(; inertia_kg_m2=1.0), "b")
            add_component!(network, "JF", Inertia(; inertia_kg_m2=1.0, initial_velocity_rad_s=1.0), "f")
            add_component!(network, "clutch", UnidirectionalClutch(; direction=:negative), "f", "b")
            add_component!(network, "src", ControlledTorqueSource(), "b", "ground")
            negative_system = BlockSystem()
            add_block!(negative_system, "net", NetworkBlock(network))
            add_block!(negative_system, "tau", Step(2.0, 1.0, -1.0; zero_crossing=true))
            connect!(negative_system, ("tau", 1), ("net", 1))
            negative_result = simulate(negative_system, method; t_end=3.0, n_steps=100)
            negative_y = two_inertia_outputs(negative_result)
            @test abs(negative_y[1, end] - 0.5) <= 1e-9
            @test abs(negative_y[3, end] - 1.5) <= 1e-9

            # P10: 입력 0, 2, -2, wF0 = 1, 토크 1. 사건 1개 (t = 1), 출력 M은 t > 1에서 -1. t = 2에서 wB = 2, wF = 1.
            system = two_inertia_system(FundamentalFrictionClutch(); w_F0=1.0, with_torque=true)
            add_block!(system, "tK", Constant(0.0))
            add_block!(system, "tP", Constant(2.0))
            add_block!(system, "tM", Constant(-2.0))
            connect!(system, ("tK", 1), ("net", 1))
            connect!(system, ("tP", 1), ("net", 2))
            connect!(system, ("tM", 1), ("net", 3))
            add_block!(system, "tau", Constant(1.0))
            connect!(system, ("tau", 1), ("net", 4))
            result = simulate(system, method; t_end=2.0, n_steps=100)
            @test length(result.events) == 1
            @test abs(only(result.events).time_s - 1.0) <= 1e-9
            y = two_inertia_outputs(result)
            after = findall(t -> t > 1.0 + 1e-6, result.t)
            @test all(y[6, k] == -1.0 for k in after)
            @test abs(y[1, end] - 2.0) <= 1e-9
            @test abs(y[3, end] - 1.0) <= 1e-9

            # P12: tK 0.3, tP 2, tM -0.4, 처음 S = 0, 토크 Ramp(slope=1). 사건 1개 (t=0.8).
            # t = 5에서 wB = 11.08, wF = 1.42. S = wF - wB, M은 t < 0.8에서 0, 뒤에서 -1.
            system = two_inertia_system(FundamentalFrictionClutch(); with_torque=true)
            add_block!(system, "tK", Constant(0.3))
            add_block!(system, "tP", Constant(2.0))
            add_block!(system, "tM", Constant(-0.4))
            connect!(system, ("tK", 1), ("net", 1))
            connect!(system, ("tP", 1), ("net", 2))
            connect!(system, ("tM", 1), ("net", 3))
            add_block!(system, "tau", Ramp(; slope=1.0))
            connect!(system, ("tau", 1), ("net", 4))
            result = simulate(system, method; t_end=5.0, n_steps=100)
            @test length(result.events) == 1
            @test abs(only(result.events).time_s - 0.8) <= 1e-9
            y = two_inertia_outputs(result)
            @test abs(y[1, end] - 11.08) <= 1e-7
            @test abs(y[3, end] - 1.42) <= 1e-7
            before = findall(t -> t < 0.8 - 1e-6, result.t)
            after = findall(t -> t > 0.8 + 1e-6, result.t)
            @test all(y[6, k] == 0.0 for k in before)
            @test all(y[6, k] == -1.0 for k in after)
        end
    end

    @testset "4. 즉시 맞물림과 연속 E" begin
        system = two_inertia_system(LogicControlledClutch(; kinetic_torque_N_m=1.0, static_torque_N_m=2.0);
            with_torque=true)
        add_block!(system, "E", Ramp(; slope=-0.5, initial_output=1.0))
        connect!(system, ("E", 1), ("net", 1))
        add_block!(system, "tau", Constant(-1.0))
        connect!(system, ("tau", 1), ("net", 2))
        result = simulate(system, accurate_method; t_end=2.0, n_steps=100)
        clutch_events = [event for event in result.events if event.block == "net"]
        @test !isempty(clutch_events)
        @test abs(first(clutch_events).time_s - 1.0) <= 1e-7
        y = two_inertia_outputs(result)
        @test abs(y[1, end] - (-1.5)) <= 1e-7
        @test abs(y[3, end] - (-0.5)) <= 1e-7
    end

    @testset "5. 처음 상태 오류" begin
        system = two_inertia_system(LogicControlledClutch(; initial_state=:locked); w_B0=1.0)
        add_block!(system, "E", Constant(1.0))
        connect!(system, ("E", 1), ("net", 1))
        @test_throws ArgumentError simulate(system, accurate_method; t_end=1.0, n_steps=10)

        system = two_inertia_system(UnidirectionalClutch(); w_B0=1.0)
        @test_throws ArgumentError("unidirectional clutch cannot start with negative slip") simulate(
            system, accurate_method; t_end=1.0, n_steps=10)
    end

    @testset "6. 사건 경로" begin
        reference = clutch_reference("C1")
        for method_type in (BDF, NDF)
            method = method_type(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
            result = simulate(build_clutch_system("C1"), method; t_end=clutch_end_s("C1"), n_steps=CLUTCH_STEPS)
            @test length(result.events) == 8
            # B1 한계: C1 BDF·NDF rtol 1e-10은 2e-8이다.
            @test clutch_relative_error(clutch_outputs(result, "C1"), reference) <= 2e-8
        end

        rk4_steps = 8000
        fixed = simulate(build_clutch_system("C1"), RK4(); t_end=clutch_end_s("C1"), n_steps=rk4_steps)
        stride = div(rk4_steps, CLUTCH_STEPS)
        fixed_outputs = clutch_outputs(fixed, "C1")[:, 1:stride:end]
        @test length(fixed.events) == 8
        @test clutch_relative_error(fixed_outputs, reference) <= 1e-12

        for name in CLUTCH_MODELS[1:5]
            dense = simulate(build_clutch_system(name; linear_solver=:dense), accurate_method;
                t_end=clutch_end_s(name), n_steps=CLUTCH_STEPS)
            sparse = simulate(build_clutch_system(name; linear_solver=:sparse), accurate_method;
                t_end=clutch_end_s(name), n_steps=CLUTCH_STEPS)
            @test length(sparse.events) == length(dense.events)
            for output_name in dense.names
                dense_outputs = dense.outputs[output_name]
                sparse_outputs = sparse.outputs[output_name]
                @test maximum(abs, sparse_outputs - dense_outputs) <= 1e-12 * max(1.0, maximum(abs, dense_outputs))
            end
        end
    end

    @testset "7. 기하와 즉시·비례 맞물림" begin
        radius_brake = LoadedContactRotationalFriction(; geometry=:radius,
            effective_radius_m=ClutchFixtures.CLUTCH_C5_RADIUS, kinetic_coefficient=0.3, static_coefficient=0.35,
            threshold_force_N=1.0)
        annular_brake = LoadedContactRotationalFriction(; geometry=:annular, outer_diameter_m=0.15,
            inner_diameter_m=0.1, kinetic_coefficient=0.3, static_coefficient=0.35, threshold_force_N=1.0)
        @test abs(radius_brake.effective_radius_m - annular_brake.effective_radius_m) <= 1e-12

        network_radius = PhysicalNetwork()
        add_component!(network_radius, "sensA", RotationalMotionSensor(), "a", "ground")
        add_component!(network_radius, "sensC", RotationalMotionSensor(), "c", "ground")
        add_component!(network_radius, "JA", Inertia(; inertia_kg_m2=0.5, initial_velocity_rad_s=3.0), "a")
        add_component!(network_radius, "JC", Inertia(; inertia_kg_m2=1.0), "c")
        add_component!(network_radius, "brake", radius_brake, "a", "c")
        add_component!(network_radius, "k", RotationalSpring(; stiffness_N_m_rad=10.0), "c", "ground")
        add_component!(network_radius, "d", RotationalDamper(; damping_N_m_s_rad=0.5), "c", "ground")
        add_component!(network_radius, "src", ControlledTorqueSource(), "a", "ground")
        radius_system = BlockSystem()
        add_block!(radius_system, "net", NetworkBlock(network_radius))
        add_block!(radius_system, "N", SineWave(; amplitude=50.0, bias=50.0, frequency_Hz=0.25, phase_rad=-pi / 2))
        add_block!(radius_system, "tau", SineWave(; amplitude=1.2, angular_frequency_rad_s=2.0))
        connect!(radius_system, ("N", 1), ("net", 1))
        connect!(radius_system, ("tau", 1), ("net", 2))

        radius_result = simulate(radius_system, accurate_method; t_end=clutch_end_s("C5"), n_steps=CLUTCH_STEPS)
        c5_result = simulate(build_clutch_system("C5"), accurate_method; t_end=clutch_end_s("C5"), n_steps=CLUTCH_STEPS)
        @test maximum(abs, clutch_outputs(radius_result, "C5") .- clutch_outputs(c5_result, "C5")) <= 1e-12

        # P1 모델: t_f 0.6, t_s 1.2, E = 1인 즉시 모델과 t_f 1, t_s 2, E = Constant(0.6)인 :scaled 모델이 같다.
        instant_system = two_inertia_system(LogicControlledClutch(; kinetic_torque_N_m=0.6, static_torque_N_m=1.2);
            J_F=2.0, w_B0=10.0)
        add_block!(instant_system, "E", Constant(1.0))
        connect!(instant_system, ("E", 1), ("net", 1))
        instant_result = simulate(instant_system, accurate_method; t_end=10.0, n_steps=100)

        scaled_system = two_inertia_system(
            LogicControlledClutch(; kinetic_torque_N_m=1.0, static_torque_N_m=2.0, transition=:scaled);
            J_F=2.0, w_B0=10.0)
        add_block!(scaled_system, "E", Constant(0.6))
        connect!(scaled_system, ("E", 1), ("net", 1))
        scaled_result = simulate(scaled_system, accurate_method; t_end=10.0, n_steps=100)

        @test maximum(abs, two_inertia_outputs(instant_result) .- two_inertia_outputs(scaled_result)) <= 1e-12
    end

    @testset "8. CLI와 API의 결과 일치" begin
        method = DormandPrince(; relative_tolerance=1e-8, absolute_tolerance=1e-11)
        api_result = simulate(build_clutch_system("C1"), method; t_end=clutch_end_s("C1"), n_steps=CLUTCH_STEPS)
        case = load_case(example_path)
        @test run_case(case) == api_result

        logic_params = Dict("type" => "logic_controlled_clutch", "t_friction" => 1.0, "t_locked" => 2.0)
        @test NuriNetwork.network_component_from_params(logic_params) ==
            LogicControlledClutch(; kinetic_torque_N_m=1.0, static_torque_N_m=2.0)

        fundamental_params = Dict("type" => "fundamental_friction_clutch")
        @test NuriNetwork.network_component_from_params(fundamental_params) == FundamentalFrictionClutch()

        unidirectional_params = Dict("type" => "unidirectional_clutch", "transmission_direction" => "positive")
        @test NuriNetwork.network_component_from_params(unidirectional_params) ==
            UnidirectionalClutch(; direction=:positive)

        translational_params = Dict("type" => "loaded_contact_translational_friction",
            "mu_static" => 0.3, "mu_coulomb" => 0.2, "force_min" => 1.0, "mu_visc" => 0.1)
        @test NuriNetwork.network_component_from_params(translational_params) ==
            LoadedContactTranslationalFriction(; static_coefficient=0.3, kinetic_coefficient=0.2,
                threshold_force_N=1.0, viscous_N_s_m=0.1)

        rotational_params = Dict("type" => "loaded_contact_rotational_friction", "geometry_model" => "annular",
            "d_o" => 0.15, "d_i" => 0.1, "mu_static" => 0.35, "mu_coulomb" => 0.3, "force_min" => 1.0)
        @test NuriNetwork.network_component_from_params(rotational_params) ==
            LoadedContactRotationalFriction(; geometry=:annular, outer_diameter_m=0.15, inner_diameter_m=0.1,
                static_coefficient=0.35, kinetic_coefficient=0.3, threshold_force_N=1.0)

        cli = joinpath(REPO, "bin", "nuri.jl")
        command = `$(Base.julia_cmd()) --startup-file=no --project=$REPO $cli run $example_path`
        expected = "Case: clutch (system)\n" * result_summary(case, api_result) * "\n"
        @test read(command, String) == expected
    end

    @testset "9. 031 회귀" begin
        impact_translational = TranslationalHardStop(; model=:impact)
        network = PhysicalNetwork()
        add_component!(network, "src", ControlledVelocitySource(), "a", "ground")
        add_component!(network, "stop", impact_translational, "a", "ground")
        system = BlockSystem()
        add_block!(system, "net", NetworkBlock(network))
        add_block!(system, "one", Constant(1.0))
        connect!(system, ("one", 1), ("net", 1))
        @test_throws ArgumentError("impulse reset needs inertia at the component ports") simulate(
            system, DormandPrince(); t_end=1.0, n_steps=100)
    end
end
