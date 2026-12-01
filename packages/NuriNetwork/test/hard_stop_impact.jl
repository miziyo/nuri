# 충돌 모델의 부품 계약과 적분기·회로망·CLI의 사건 경로를 검증한다.

using NuriODE: BDF, NDF

include(joinpath(REPO, "benchmarks", "impact_fixtures.jl"))
using .ImpactFixtures

function impact_test_system(network)
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    return system
end

function simulate_impact_test(name, method; linear_solver=:auto, n_steps=IMPACT_STEPS)
    system = build_impact_system(name; linear_solver)
    return simulate(system, method; t_end=impact_end_s(name), n_steps)
end

@testset "031. Hard Stop 충돌" begin
    accurate_method = DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
    example_path = joinpath(REPO, "examples", "system", "hard_stop_impact.toml")

    @testset "1. 부품 인터페이스" begin
        for stop in (TranslationalHardStop(; model=:impact), RotationalHardStop(; model=:impact))
            @test component_internals(stop) == 1
            @test component_guards(stop) == 2
            @test guard_directions(stop) == (1, 1)
            @test is_linear(stop)
            @test initial_mode(stop) == 0
            @test reset_free_mode(stop) == 0
            @test reset_probe_mode(stop) == 2
            for mode in (-1, 0, 1, 2), guard in (1, 2)
                @test next_mode(stop, mode, guard) == mode
            end
        end
        @test initial_mode(TranslationalHardStop(; model=:impact, initial_position_m=0.05)) == 0
        @test initial_mode(RotationalHardStop(; model=:impact, initial_angle_rad=-0.05)) == 0
        @test momentum_states(Mass()) == (1,)
        @test momentum_states(Inertia()) == (1,)
        @test momentum_states(TranslationalInerter()) == (1,)
        @test momentum_states(RotationalInerter()) == (1,)
        @test momentum_states(SliderCrank()) == (2,)
        @test momentum_states(TranslationalSpring()) == ()
        @test component_internals(TranslationalHardStop()) == 0
        @test component_internals(RotationalHardStop()) == 0
    end

    @testset "2. 매개변수 검사" begin
        for stop_type in (TranslationalHardStop, RotationalHardStop)
            @test_throws ArgumentError stop_type(; model=:impact, restitution=1.5)
            @test_throws ArgumentError stop_type(; model=:impact, restitution=-0.1)
            @test_throws ArgumentError stop_type(; model=:impact, restitution=NaN)
        end
        @test_throws ArgumentError TranslationalHardStop(; model=:impact, velocity_tolerance_m_s=-1)
        @test_throws ArgumentError TranslationalHardStop(; model=:impact, force_tolerance_N=-1)
        @test_throws ArgumentError TranslationalHardStop(; model=:impact, force_tolerance_N=Inf)
        @test_throws ArgumentError TranslationalHardStop(; model=:impact, initial_position_m=0.2)
        # 경계 위의 처음 위치는 첫 충돌을 잡지 못하므로 받지 않는다 (문제 기록 031 1.8).
        @test_throws ArgumentError TranslationalHardStop(; model=:impact, initial_position_m=0.1)
        @test_throws ArgumentError RotationalHardStop(; model=:impact, initial_angle_rad=-0.1)
        @test_throws ArgumentError RotationalHardStop(; model=:impact, velocity_tolerance_rad_s=-1)
        @test_throws ArgumentError RotationalHardStop(; model=:impact, velocity_tolerance_rad_s=Inf)
        @test_throws ArgumentError RotationalHardStop(; model=:impact, torque_tolerance_N_m=-1)
        @test_throws ArgumentError RotationalHardStop(; model=:impact, initial_angle_rad=-0.2)
        case = load_case(example_path)
        network_params = first(case.params["block"])
        stop_params = only(filter(params -> params["name"] == "stop", network_params["component"]))
        @test NuriNetwork.network_component_from_params(stop_params) == TranslationalHardStop(; model=:impact)
        stop_params["coeff_rest"] = 2
        @test_throws ArgumentError run_case(case)
    end

    @testset "3. 두 질량의 닫힌 해" begin
        network = PhysicalNetwork()
        add_component!(network, "sensA", TranslationalMotionSensor(), "a", "ground")
        add_component!(network, "sensB", TranslationalMotionSensor(), "b", "ground")
        add_component!(network, "ma", Mass(; mass_kg=1.0, initial_velocity_m_s=1.0), "a")
        add_component!(network, "mb", Mass(; mass_kg=2.0), "b")
        stop = TranslationalHardStop(; model=:impact, restitution=0.6)
        add_component!(network, "stop", stop, "a", "b")
        result = simulate(impact_test_system(network), accurate_method; t_end=0.2, n_steps=2)
        @test length(result.events) == 1
        @test abs(only(result.events).time_s - 0.1) <= 1e-12
        @test abs(result.outputs["net"][1, end] - (-1 / 15)) <= 1e-12
        @test abs(result.outputs["net"][3, end] - 0.8 / 1.5) <= 1e-12
    end

    @testset "4. I1 접촉과 떨어짐" begin
        result = simulate_impact_test("I1", accurate_method)
        release = first(event for event in result.events if event.time_s > 3.9)
        expected_release_s = (8 / pi) * acos(-0.0005)
        @test abs(release.time_s - expected_release_s) <= 1e-9
        contact_times = findall(t -> 2.4 <= t <= 3.9, result.t)
        outputs = impact_outputs(result, "I1")
        @test maximum(abs, outputs[1, contact_times]) <= 1e-12
        @test maximum(abs, outputs[2, contact_times] .- 0.1) <= 1e-12
    end

    @testset "5. I3 기어와 접촉 제약" begin
        result = simulate_impact_test("I3", accurate_method)
        @test length(result.events) == 7
        @test maximum(abs, impact_outputs(result, "I3")[:, end] .- [0.0, -0.1, 0.0]) <= 1e-12
    end

    @testset "6. 지원하지 않는 회로망" begin
        stop = TranslationalHardStop(; model=:impact)
        network = PhysicalNetwork()
        add_component!(network, "src", ControlledVelocitySource(), "a", "ground")
        add_component!(network, "stop", stop, "a", "ground")
        system = impact_test_system(network)
        add_block!(system, "one", Constant(1.0))
        connect!(system, ("one", 1), ("net", 1))
        @test_throws ArgumentError("impulse reset needs inertia at the component ports") simulate(
            system, DormandPrince(); t_end=1.0, n_steps=100)

        network = PhysicalNetwork()
        add_component!(network, "stop", stop, "a", "ground")
        add_component!(network, "d", TranslationalDamper(; damping_N_s_m=10.0), "a", "b")
        add_component!(network, "m", Mass(; mass_kg=1.0, initial_velocity_m_s=1.0), "b")
        @test_throws ArgumentError("impulse reset would change non-inertial states") simulate(
            impact_test_system(network), DormandPrince(); t_end=1.0, n_steps=100)
    end

    @testset "7. 사건 처리 경로" begin
        reference = impact_reference("I1")
        for method_type in (BDF, NDF)
            method = method_type(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
            result = simulate_impact_test("I1", method)
            @test length(result.events) == 22
            @test impact_relative_error(impact_outputs(result, "I1"), reference) <= 6e-8
        end

        rk4_steps = 6000
        fixed = simulate_impact_test("I1", RK4(); n_steps=rk4_steps)
        # 기준해의 100개 기록 간격과 맞는 RK4 격자점을 골라 비교한다.
        stride = div(rk4_steps, IMPACT_STEPS)
        fixed_outputs = impact_outputs(fixed, "I1")[:, 1:stride:end]
        @test length(fixed.events) == 22
        @test impact_relative_error(fixed_outputs, reference) <= 3e-13

        dense = simulate_impact_test("I1", accurate_method; linear_solver=:dense)
        sparse = simulate_impact_test("I1", accurate_method; linear_solver=:sparse)
        @test length(sparse.events) == length(dense.events)
        for name in dense.names
            dense_outputs = dense.outputs[name]
            sparse_outputs = sparse.outputs[name]
            @test maximum(abs, sparse_outputs - dense_outputs) <= 1e-12 * max(1.0, maximum(abs, dense_outputs))
        end
    end

    @testset "8. CLI와 API의 결과 일치" begin
        method = DormandPrince(; relative_tolerance=1e-8, absolute_tolerance=1e-11)
        api_result = simulate_impact_test("I1", method)
        case = load_case(example_path)
        @test run_case(case) == api_result

        translational_params = Dict("type" => "translational_hard_stop", "model" => "modechart",
            "coeff_rest" => 0.4, "v_tol" => 0.03, "f_tol" => 0.02)
        @test NuriNetwork.network_component_from_params(translational_params) ==
            TranslationalHardStop(; model=:impact, restitution=0.4,
                velocity_tolerance_m_s=0.03, force_tolerance_N=0.02)

        rotational_params = Dict("type" => "rotational_hard_stop", "model" => "modechart",
            "coeff_rest" => 0.3, "w_tol" => 0.05, "trq_tol" => 0.04)
        @test NuriNetwork.network_component_from_params(rotational_params) ==
            RotationalHardStop(; model=:impact, restitution=0.3,
                velocity_tolerance_rad_s=0.05, torque_tolerance_N_m=0.04)

        cli = joinpath(REPO, "bin", "nuri.jl")
        command = `$(Base.julia_cmd()) --startup-file=no --project=$REPO $cli run $example_path`
        expected = "Case: hard_stop_impact (system)\n" * result_summary(case, api_result) * "\n"
        @test read(command, String) == expected
    end

    @testset "9. 반발 계수 0의 충돌 (검수 추가)" begin
        # 문제 기록 031 1.8: e = 0이면 충돌 뒤 접촉에 머문다. 힘이 계속 벽 쪽이므로 경계를 지나지 않는다.
        network = PhysicalNetwork()
        add_component!(network, "sensA", TranslationalMotionSensor(), "a", "ground")
        add_component!(network, "ma", Mass(; mass_kg=1.0, initial_velocity_m_s=1.0), "a")
        add_component!(network, "stop", TranslationalHardStop(; model=:impact, restitution=0.0), "a", "ground")
        add_component!(network, "src", ControlledForceSource(), "a", "ground")
        system = BlockSystem()
        add_block!(system, "net", NetworkBlock(network))
        add_block!(system, "force", Constant(1.0))
        connect!(system, ("force", 1), ("net", 1))
        result = simulate(system, accurate_method; t_end=0.2, n_steps=2)
        @test length(result.events) == 1
        @test result.outputs["net"][1, end] == 0.0
        @test abs(result.outputs["net"][2, end] - 0.1) <= 1e-12
    end
end
