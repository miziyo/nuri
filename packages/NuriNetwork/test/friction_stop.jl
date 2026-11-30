# 마찰과 Hard Stop의 인터페이스, 닫힌 해, 시작 모드와 CLI를 검증한다.

include(joinpath(REPO, "benchmarks", "friction_stop_fixtures.jl"))
using .FrictionStopFixtures

function static_friction_output(source, sensor, friction, velocity)
    network = PhysicalNetwork()
    add_component!(network, "source", source, "a", "ground")
    add_component!(network, "sensor", sensor, "a", "b")
    add_component!(network, "friction", friction, "b", "ground")
    y = zeros(1)
    NuriSystem.outputs!(y, NetworkBlock(network), Float64[], [velocity], 0.0)
    return only(y)
end

function friction_stop_test_block(stop, initial_velocity_m_s)
    network = PhysicalNetwork()
    add_component!(network, "sensor", TranslationalMotionSensor(), "a", "ground")
    add_component!(network, "m", Mass(; mass_kg=1, initial_velocity_m_s), "a")
    add_component!(network, "stop", stop, "a", "ground")
    return NetworkBlock(network)
end

function friction_stop_test_system(block)
    system = BlockSystem()
    add_block!(system, "net", block)
    return system
end

@testset "030. 마찰과 Hard Stop" begin
    accurate_method = DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-13)

    @testset "1. 인터페이스와 초기 모드" begin
        for (friction, domain) in ((TranslationalFriction(), MechanicalTranslational),
                (RotationalFriction(), MechanicalRotational))
            @test port_domains(friction) == (domain, domain)
            @test component_states(friction) == 0
            @test component_internals(friction) == 0
            @test component_guards(friction) == 0
            @test !is_linear(friction)
        end
        for model in (:smooth, :full_undamped, :full_damped)
            if model == :smooth
                directions = (1, 1, 1)
            else
                directions = (1, 1)
            end
            for (stop, domain) in ((TranslationalHardStop(; model), MechanicalTranslational),
                    (RotationalHardStop(; model), MechanicalRotational))
                @test port_domains(stop) == (domain, domain)
                @test component_states(stop) == 1
                @test component_internals(stop) == 0
                @test component_outputs(stop) == 0
                @test component_guards(stop) == length(directions)
                @test guard_directions(stop) == directions
                @test is_linear(stop) == (model != :smooth)
                @test initial_states(stop) == [0.0]
                @test initial_mode(stop) == 0
            end
        end
        for (x, expected_mode) in ((0.1, 1), (0.10005, 1), (0.1002, 3), (-0.1, -1), (-0.2, -3))
            stop = TranslationalHardStop(; initial_position_m=x)
            @test initial_states(stop) == [x]
            @test initial_mode(stop) == expected_mode
        end
        for model in (:full_undamped, :full_damped)
            @test initial_mode(TranslationalHardStop(; model, initial_position_m=0.1)) == 1
            @test initial_mode(TranslationalHardStop(; model, initial_position_m=-0.1)) == -1
        end
    end

    @testset "2. 매개변수 검사" begin
        @test_throws ArgumentError TranslationalFriction(; coulomb_force_N=30)
        @test_throws ArgumentError TranslationalFriction(; breakaway_force_N=0)
        @test_throws ArgumentError TranslationalFriction(; breakaway_velocity_m_s=0)
        @test_throws ArgumentError TranslationalFriction(; coulomb_force_N=0)
        @test_throws ArgumentError TranslationalFriction(; viscous_coefficient_N_s_m=-1)
        @test_throws ArgumentError TranslationalFriction(; breakaway_force_N=NaN)
        @test_throws ArgumentError RotationalFriction(; coulomb_torque_N_m=30)
        @test_throws ArgumentError RotationalFriction(; breakaway_torque_N_m=0)
        @test_throws ArgumentError RotationalFriction(; breakaway_velocity_rad_s=0)
        @test_throws ArgumentError RotationalFriction(; coulomb_torque_N_m=0)
        @test_throws ArgumentError RotationalFriction(; viscous_coefficient_N_m_s_rad=-1)
        @test_throws ArgumentError RotationalFriction(; coulomb_torque_N_m=NaN)

        @test_throws ArgumentError TranslationalHardStop(; lower_bound_m=0.1)
        @test_throws ArgumentError TranslationalHardStop(; upper_stiffness_N_m=-1)
        @test_throws ArgumentError TranslationalHardStop(; lower_damping_N_s_m=-1)
        @test_throws ArgumentError TranslationalHardStop(; transition_m=0)
        @test_throws ArgumentError TranslationalHardStop(; model=:modechart)
        @test_throws ArgumentError TranslationalHardStop(; initial_position_m=NaN)
        @test_throws ArgumentError RotationalHardStop(; lower_bound_rad=0.1)
        @test_throws ArgumentError RotationalHardStop(; lower_stiffness_N_m_rad=-1)
        @test_throws ArgumentError RotationalHardStop(; upper_damping_N_m_s_rad=-1)
        @test_throws ArgumentError RotationalHardStop(; transition_rad=0)
        @test_throws ArgumentError RotationalHardStop(; model=:modechart)
        @test_throws ArgumentError RotationalHardStop(; model=:full_undamped, transition_rad=Inf)

        case = load_case(joinpath(REPO, "examples", "system", "hard_stop.toml"))
        network = only(filter(params -> params["type"] == "physical_network", case.params["block"]))
        stop = only(filter(params -> params["type"] == "translational_hard_stop", network["component"]))
        for model in ("modechart", "rigid")
            stop["model"] = model
            @test_throws ArgumentError("block net component stop: unknown hard stop model $model; available: smooth, fullundamped, fulldamped") run_case(case)
        end
    end

    @testset "3. 정적 마찰과 야코비안" begin
        for (velocity_m_s, expected_force_N) in ((0.05, 28.635662621797408), (-0.3, -50.27473458333101))
            force_N = static_friction_output(ControlledVelocitySource(), ForceSensor(),
                TranslationalFriction(), velocity_m_s)
            @test isapprox(force_N, expected_force_N; rtol=1e-12)
        end
        friction = RotationalFriction(; breakaway_torque_N_m=0.05, breakaway_velocity_rad_s=0.1,
            coulomb_torque_N_m=0.04, viscous_coefficient_N_m_s_rad=0.001)
        torque_N_m = static_friction_output(ControlledAngularVelocitySource(), TorqueSensor(), friction, 0.02)
        @test isapprox(torque_N_m, 0.041813252007418464; rtol=1e-12)

        # 명세의 편미분 식을 0.2 rad/s에 대입하면 Stribeck 구간의 기울기는 음수다.
        local_view = LocalView([1, 2], 1:0, 1:0, 1:0, 1:0, 1:0)
        point = NetworkPoint([0.2, 0.0], Float64[], Float64[], 0.0)
        jacobian = zeros(2, 2)
        evaluate!(zeros(2), jacobian, friction, local_view, point, 0)
        expected_slope_N_m_s_rad = -0.06593904804452895
        @test isapprox(jacobian, expected_slope_N_m_s_rad .* [1 -1; -1 1]; rtol=1e-12)
    end

    @testset "4. 두 full 모델의 닫힌 해" begin
        cases = (
            (:full_damped, [0.03244622940778889],
                [-0.36314465771780585, 0.005850002135966836], [-0.44434422508848875, -0.007799916591177146]),
            (:full_undamped, [0.013613444250345883, 0.02932140751829485],
                [-0.42415547991216007, 0.005712868643502278], [-0.7115311325013336, -0.014713462327041228]),
        )
        for (model, expected_times_s, expected_at_20ms, expected_at_50ms) in cases
            stop = TranslationalHardStop(; model, upper_stiffness_N_m=1e4, lower_stiffness_N_m=1e4,
                upper_damping_N_s_m=50, lower_damping_N_s_m=50, initial_position_m=0.1)
            block = friction_stop_test_block(stop, 1.0)
            result = simulate(friction_stop_test_system(block), accurate_method; t_end=0.05, n_steps=100)
            event_times_s = [event.time_s for event in result.events]
            @test length(event_times_s) == length(expected_times_s)
            for (actual_s, expected_s) in zip(event_times_s, expected_times_s)
                @test abs(actual_s - expected_s) <= 1e-11
            end
            outputs = friction_stop_outputs(result)
            @test maximum(abs, outputs[:, 41] .- expected_at_20ms) <= 1e-9
            @test maximum(abs, outputs[:, end] .- expected_at_50ms) <= 1e-9
        end
    end

    @testset "5. 시작 모드 맞추기" begin
        stop = TranslationalHardStop(; initial_position_m=0.1002)
        block = friction_stop_test_block(stop, -2.0)
        work = NuriSystem.simulation_internal_state(block)
        x = initial_state(block)
        u = Float64[]
        @test initial_mode(stop) == 3
        NuriSystem.start_mode!(work, block, x, u, 0.0, x, u, 0.0)
        @test work.modes[3] == 4

        result = simulate(friction_stop_test_system(block), accurate_method; t_end=1e-5, n_steps=10)
        @test isempty(result.events)
        @test maximum(abs, friction_stop_outputs(result)[1, :] .+ 2.0) / 2.0 <= 1e-12
    end

    @testset "6. CLI와 API의 결과 일치" begin
        method = DormandPrince(; relative_tolerance=1e-8, absolute_tolerance=1e-11)
        api_result = simulate(build_friction_stop_system("H3"), method;
            t_end=friction_stop_end_s("H3"), n_steps=FRICTION_STOP_STEPS)
        case_path = joinpath(REPO, "examples", "system", "hard_stop.toml")
        case = load_case(case_path)
        case_result = run_case(case)
        @test case_result.t == api_result.t
        @test case_result.names == api_result.names
        @test case_result.outputs == api_result.outputs
        @test case_result.events == api_result.events

        translational_friction = Dict("type" => "translational_friction", "brkwy_frc" => 22.0,
            "brkwy_vel" => 0.2, "Col_frc" => 18.0, "visc_coef" => 90.0)
        @test NuriNetwork.network_component_from_params(translational_friction) ==
            TranslationalFriction(; breakaway_force_N=22, breakaway_velocity_m_s=0.2,
                coulomb_force_N=18, viscous_coefficient_N_s_m=90)

        rotational_friction = Dict("type" => "rotational_friction", "brkwy_trq" => 0.06,
            "brkwy_vel" => 0.12, "Col_trq" => 0.03, "visc_coef" => 0.002)
        @test NuriNetwork.network_component_from_params(rotational_friction) ==
            RotationalFriction(; breakaway_torque_N_m=0.06, breakaway_velocity_rad_s=0.12,
                coulomb_torque_N_m=0.03, viscous_coefficient_N_m_s_rad=0.002)

        translational_stop = Dict("type" => "translational_hard_stop", "upper_bnd" => 0.15, "lower_bnd" => -0.12,
            "model" => "smooth", "stiff_up" => 9000.0, "stiff_low" => 7000.0, "D_up" => 30.0, "D_low" => 40.0,
            "transition" => 0.0003, "x" => 0.04)
        @test NuriNetwork.network_component_from_params(translational_stop) ==
            TranslationalHardStop(; upper_bound_m=0.15, lower_bound_m=-0.12, model=:smooth,
                upper_stiffness_N_m=9000, lower_stiffness_N_m=7000, upper_damping_N_s_m=30,
                lower_damping_N_s_m=40, transition_m=0.0003, initial_position_m=0.04)

        rotational_stop = Dict("type" => "rotational_hard_stop", "upper_bnd" => 0.18, "lower_bnd" => -0.2,
            "model" => "fullundamped", "stiff_up" => 900.0, "stiff_low" => 800.0, "D_up" => 0.03, "D_low" => 0.02,
            "transition" => 0.002, "phi" => -0.05)
        @test NuriNetwork.network_component_from_params(rotational_stop) ==
            RotationalHardStop(; upper_bound_rad=0.18, lower_bound_rad=-0.2, model=:full_undamped,
                upper_stiffness_N_m_rad=900, lower_stiffness_N_m_rad=800, upper_damping_N_m_s_rad=0.03,
                lower_damping_N_m_s_rad=0.02, transition_rad=0.002, initial_angle_rad=-0.05)

        cli = joinpath(REPO, "bin", "nuri.jl")
        command = `$(Base.julia_cmd()) --startup-file=no --project=$REPO $cli run $case_path`
        expected = "Case: hard_stop (system)\n" * result_summary(case, api_result) * "\n"
        @test read(command, String) == expected
    end
end
