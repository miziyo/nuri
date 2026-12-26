# Slider-Crank의 식, 종속 상태 계수 갱신, CLI를 검증한다.

include(joinpath(REPO, "benchmarks", "slider_crank_fixtures.jl"))
using .SliderCrankFixtures: slider_crank_block, slider_crank_system, traced_slider_crank,
    slider_crank_outputs, slider_crank_reference, slider_crank_relative_error

function slider_crank_test_method()
    return DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
end

function slider_crank_refresh_allocations(block)
    work = NuriSystem.simulation_internal_state(block)
    x = initial_state(block)
    shifted_x = copy(x)
    shifted_x[3] = 2.0
    dx = similar(x)
    u = [0.08]
    NuriSystem.simulation_derivatives!(dx, block, x, u, 0.0, work, nothing)
    NuriSystem.simulation_derivatives!(dx, block, shifted_x, u, 0.0, work, nothing)
    NuriSystem.simulation_derivatives!(dx, block, x, u, 0.0, work, nothing)
    # 시각과 입력은 그대로 두고 크랭크 각만 바꿔 갱신 경로를 잰다.
    factorization_count = work.factorization_count
    bytes = @allocated NuriSystem.simulation_derivatives!(dx, block, shifted_x, u, 0.0, work, nothing)
    return bytes, work.factorization_count - factorization_count
end

@testset "029. Slider-Crank와 자유단" begin
    @testset "1. 부품 인터페이스" begin
        crank = SliderCrank()
        @test port_domains(crank) == (MechanicalRotational, MechanicalTranslational)
        @test component_states(crank) == 4
        @test component_internals(crank) == 1
        @test component_outputs(crank) == 0
        @test component_guards(crank) == 0
        @test initial_states(crank) == [π / 2, 0.0, 0.0, 0.0]
        @test initial_states(SliderCrank(; initial_angle_rad=1.0, initial_velocity_rad_s=2.0)) == [1.0, 2.0, 0.0, 0.0]
        @test !is_linear(crank)
        @test has_state_dependent_coefficients(crank)
        @test !has_state_dependent_coefficients(Inertia())
        @test !has_state_dependent_coefficients(Mass())

        for (free_end, domain) in ((RotationalFreeEnd(), MechanicalRotational),
                (TranslationalFreeEnd(), MechanicalTranslational))
            @test port_domains(free_end) == (domain,)
            @test component_states(free_end) == 0
            @test component_internals(free_end) == 0
            @test component_outputs(free_end) == 0
        end
    end

    @testset "2. 매개변수 검사" begin
        @test_throws ArgumentError SliderCrank(; crank_radius_m=0)
        @test_throws ArgumentError SliderCrank(; rod_length_m=0.1)
        @test_throws ArgumentError SliderCrank(; crank_inertia_kg_m2=0)
        @test_throws ArgumentError SliderCrank(; slider_stiffness_N_m=0)
        @test_throws ArgumentError SliderCrank(; slider_damping_N_s_m=-1)
        @test_throws ArgumentError SliderCrank(; initial_angle_rad=NaN)
        @test_throws ArgumentError NuriNetwork.network_component_from_params(Dict("type" => "slider_crank", "rod" => 0.05))
    end

    @testset "3. 정적 상태 미분값" begin
        # 명세의 256비트 BigFloat 손 미분식 기준값을 상태 순서로 비교한다.
        cases = (
            ("SC1", [0.0, 0.0, 2.0, 1.5, -0.03, -0.0299, 0.4],
                [1.5, 0.4, 1.5, -383.3494859693808, -0.11202117105235593, 0.4, -106.00423421047118]),
            ("SC2", [0.0, 0.0, 2.0, 1.5, -0.03, -0.0299, 1.5, 0.4, -0.0299],
                [1.5, 0.4, 1.5, -127.78316198979358, -0.11202117105235593, 0.4,
                    -127.78316198979358, -154.07372368411865, 0.4]),
        )
        for (name, x, expected) in cases
            block = slider_crank_block(name)
            dx = similar(x)
            NuriSystem.derivatives!(dx, block, x, [0.08], 0.0)
            for i in eachindex(expected)
                @test abs(dx[i] - expected[i]) <= 1e-12 * max(1.0, abs(expected[i]))
            end
        end
    end

    @testset "3a. 각도가 바뀐 뒤의 상태 미분값" begin
        # v_S의 계수 −ratio(θ) b가 각도에 따라 바뀌므로, 앞의 각도에서 분해한 행렬을 다시 쓰면 안 된다.
        x = [0.0, 0.0, 2.0, 1.5, -0.03, -0.0299, 0.4]
        shifted_x = copy(x)
        shifted_x[3] = 1.0
        for linear_solver in (:dense, :sparse)
            block = slider_crank_block("SC1"; linear_solver)
            expected = similar(x)
            NuriSystem.derivatives!(expected, block, x, [0.08], 0.0)
            work = NuriSystem.simulation_internal_state(block)
            dx = similar(x)
            NuriSystem.simulation_derivatives!(dx, block, shifted_x, [0.08], 0.0, work, nothing)
            NuriSystem.simulation_derivatives!(dx, block, x, [0.08], 0.0, work, nothing)
            @test dx ≈ expected rtol = 1e-12
        end
    end

    @testset "3b. 관성이 거의 0인 크랭크의 각가속도" begin
        # 크랭크의 관성이 2.2e-16 kg·m²이어도 축에 묶인 관성과 각가속도가 같아야 한다. 토크를 관성으로 나누면 값이 뛴다.
        network = PhysicalNetwork()
        add_component!(network, "crank", SliderCrank(; crank_radius_m=0.02, rod_length_m=0.12, crank_inertia_kg_m2=eps(),
            slider_stiffness_N_m=1e7, slider_damping_N_s_m=1e3), "c", "s")
        add_component!(network, "flywheel", Inertia(; inertia_kg_m2=8e-5), "c")
        add_component!(network, "torque", ControlledTorqueSource(), "c", "ground")
        add_component!(network, "mass", Mass(; mass_kg=0.3), "s")
        block = NetworkBlock(network)
        # 상태: 크랭크 (θ, ω, x_int, x), 관성 ω, 질량 v.
        x = [1.0, 3.0, -0.01, -0.0100003, 3.0, -0.05]
        dx = similar(x)
        NuriSystem.derivatives!(dx, block, x, [0.07], 0.0)
        ratio = -0.02sin(1.0) - 0.02^2 * sin(1.0) * cos(1.0) / sqrt(0.12^2 - 0.02^2 * sin(1.0)^2)
        force = -1e3 * (3ratio + 0.05) - 1e7 * (x[3] - x[4])
        @test dx[5] ≈ (0.07 + ratio * force) / 8e-5 rtol = 1e-10
        @test dx[2] ≈ dx[5] rtol = 1e-12
    end

    @testset "4. SC2 기준해와 종속 상태" begin
        system, trace = traced_slider_crank("SC2")
        result = simulate(system, slider_crank_test_method(); t_end=2.0, n_steps=100)
        reference = slider_crank_reference("SC2")
        @test slider_crank_relative_error(slider_crank_outputs(result), reference) <= 2e-10
        @test SliderCrankFixtures.dependent_count(trace) == 1
        records = result.outputs["net"]
        crank_velocity_rad_s = view(records, 4, :)
        inertia_velocity_rad_s = view(records, 7, :)
        @test maximum(abs, crank_velocity_rad_s .- inertia_velocity_rad_s) <= 1e-12
    end

    @testset "5. 희소와 조밀 풀이" begin
        dense = slider_crank_system("SC2", slider_crank_block("SC2"; linear_solver=:dense))
        sparse = slider_crank_system("SC2", slider_crank_block("SC2"; linear_solver=:sparse))
        method = slider_crank_test_method()
        dense_outputs = slider_crank_outputs(simulate(dense, method; t_end=2.0, n_steps=100))
        sparse_outputs = slider_crank_outputs(simulate(sparse, method; t_end=2.0, n_steps=100))
        @test maximum(abs, sparse_outputs .- dense_outputs) <= 1e-12 * max(1.0, maximum(abs, dense_outputs))
    end

    @testset "6. 입력 구동 종속 상태 오류" begin
        network = PhysicalNetwork()
        add_component!(network, "source", ControlledAngularVelocitySource(), "c", "ground")
        add_component!(network, "sc", SliderCrank(), "c", "s")
        add_component!(network, "mass", Mass(; mass_kg=0.5), "s")
        system = BlockSystem()
        add_block!(system, "input", Constant(1.0))
        add_block!(system, "net", NetworkBlock(network))
        connect!(system, ("input", 1), ("net", 1))
        @test_throws ArgumentError("dependent states driven by inputs are not supported (input derivatives are unknown); " *
            "set input_filter on the component that receives the signal (for example 1e-3 s)") simulate(
            system, slider_crank_test_method(); t_end=2.0, n_steps=100)
    end

    @testset "7. 계수 갱신의 할당" begin
        @test slider_crank_refresh_allocations(slider_crank_block("SC2")) == (0, 1)
    end

    @testset "8. API와 CLI 결과 일치" begin
        method = DormandPrince(; relative_tolerance=1e-8, absolute_tolerance=1e-11)
        system = slider_crank_system("SC2", slider_crank_block("SC2"))
        api_result = simulate(system, method; t_end=2.0, n_steps=100)
        case_path = joinpath(REPO, "examples", "system", "slider_crank.toml")
        case = load_case(case_path)
        case_result = run_case(case)
        @test case_result.t == api_result.t
        @test case_result.names == api_result.names
        @test case_result.outputs == api_result.outputs
        @test case_result.events == api_result.events

        crank_params = Dict("type" => "slider_crank", "crank" => 0.12, "rod" => 0.3,
            "inertia" => 0.04, "k" => 2000.0, "b" => 300.0, "theta" => 1.2, "w" => 2.0)
        @test NuriNetwork.network_component_from_params(crank_params) ==
            SliderCrank(; crank_radius_m=0.12, rod_length_m=0.3, crank_inertia_kg_m2=0.04,
                slider_stiffness_N_m=2000.0, slider_damping_N_s_m=300.0,
                initial_angle_rad=1.2, initial_velocity_rad_s=2.0)
        @test NuriNetwork.network_component_from_params(Dict("type" => "rotational_free_end")) == RotationalFreeEnd()
        @test NuriNetwork.network_component_from_params(Dict("type" => "translational_free_end")) == TranslationalFreeEnd()

        cli = joinpath(REPO, "bin", "nuri.jl")
        command = `$(Base.julia_cmd()) --startup-file=no --project=$REPO $cli run $case_path`
        expected = "Case: slider_crank (system)\n" * result_summary(case, api_result) * "\n"
        @test read(command, String) == expected
    end
end
