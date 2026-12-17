# NuriMultibody: 관성, 동역학 일관성, 해석해, 보존량, 닫힌 고리 구속을 검증한다.
# 적분은 Dormand–Prince (상대 1e-10, 절대 1e-12)로 한다.

using Test
using LinearAlgebra
using NuriMultibody
using NuriODE: ODEProblem, DormandPrince, solve_ode
using NuriCore: load_case, run_case, result_summary
import NuriSystem

include(joinpath(@__DIR__, "fixtures.jl"))

const TIGHT_METHOD = DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-12)

"""
    simulate_model(model, state0, t_end_s; inputs=zeros(model.n_inputs)) -> ODESolution

일정 입력으로 기구를 적분한다.
"""
function simulate_model(model, state0, t_end_s; inputs=zeros(model.n_inputs))
    rhs! = (derivative, state, t) -> state_derivative!(derivative, model, state, inputs)
    problem = ODEProblem(rhs!, state0, (0.0, t_end_s))
    return solve_ode(problem, TIGHT_METHOD)
end

"""
    complete_elliptic_k(modulus) -> Float64

제1종 완전 타원 적분 K(k)를 산술-기하 평균으로 계산한다.

    K(k) = π / (2 AGM(1, √(1 − k²)))
"""
function complete_elliptic_k(modulus)
    arithmetic = 1.0
    geometric = sqrt(1 - modulus^2)
    for iteration in 1:60
        next_arithmetic = (arithmetic + geometric) / 2
        geometric = sqrt(arithmetic * geometric)
        arithmetic = next_arithmetic
    end
    return π / (2 * arithmetic)
end

function total_energy_J(model, state)
    return kinetic_energy_J(model, state) + potential_energy_J(model, state)
end

function relative_energy_drift(model, solution)
    energy0_J = total_energy_J(model, solution.x[:, 1])
    scale_J = max(abs(energy0_J), kinetic_energy_J(model, solution.x[:, 1]), 1.0)
    drift_J = maximum(abs(total_energy_J(model, solution.x[:, column]) - energy0_J)
        for column in axes(solution.x, 2))
    return drift_J / scale_J
end

@testset "NuriMultibody" begin
    @testset "U1 Solid 관성" begin
        brick = Solid(Brick([0.3, 0.2, 0.1]); density_kg_m3=2000.0)
        brick_mass_kg = 2000.0 * 0.3 * 0.2 * 0.1
        @test brick.mass_kg ≈ brick_mass_kg rtol=1e-14
        @test diag(brick.inertia_kg_m2) ≈ brick_mass_kg / 12 * [0.2^2 + 0.1^2, 0.3^2 + 0.1^2, 0.3^2 + 0.2^2] rtol=1e-14
        cylinder = Solid(Cylinder(0.05, 0.4); mass_kg=3.0)
        @test diag(cylinder.inertia_kg_m2) ≈ [3.0 * (3 * 0.05^2 + 0.4^2) / 12, 3.0 * (3 * 0.05^2 + 0.4^2) / 12,
            3.0 * 0.05^2 / 2] rtol=1e-14
        sphere = Solid(Sphere(0.1))
        @test sphere.mass_kg ≈ 1000.0 * 4π * 0.1^3 / 3 rtol=1e-14
        @test diag(sphere.inertia_kg_m2) ≈ fill(2 * sphere.mass_kg * 0.1^2 / 5, 3) rtol=1e-14
        custom = custom_solid(; mass_kg=2.0, moments_kg_m2=[3.0, 4.0, 5.0], products_kg_m2=[0.1, 0.2, 0.3])
        @test custom.inertia_kg_m2 == [3.0 0.3 0.2; 0.3 4.0 0.1; 0.2 0.1 5.0]
        @test_throws ArgumentError Brick([1.0, -1.0, 1.0])
        @test_throws ArgumentError custom_solid(; mass_kg=1.0, moments_kg_m2=[1.0, 1.0, -1.0])
    end

    @testset "U2 질량 행렬과 RNEA 일관성" begin
        model = slider_crank_3d()
        state = assemble!(model)
        positions = state[1:model.n_positions]
        velocities = state[(model.n_positions + 1):end]
        matrix = mass_matrix(model, positions)
        @test matrix ≈ transpose(matrix) rtol=1e-14
        @test isposdef(Symmetric(matrix))
        accelerations = [0.3, -1.2, 0.7, 2.1, -0.4]
        expected = matrix * accelerations + bias_forces(model, positions, velocities)
        @test inverse_dynamics(model, positions, velocities, accelerations) ≈ expected rtol=1e-12
    end

    @testset "U3 운동 에너지" begin
        model = double_pendulum_3d()
        state = [0.7, -0.4, 1.3, -2.2]
        poses = body_world_poses(model, state)
        # 물체마다 ½ m |v_c|² + ½ ωᵀ I_c ω를 중심 차분 속도로 계산한다.
        step_s = 1e-6
        forward_state = vcat(state[1:2] + step_s * state[3:4], state[3:4])
        backward_state = vcat(state[1:2] - step_s * state[3:4], state[3:4])
        forward = body_world_poses(model, forward_state)
        backward = body_world_poses(model, backward_state)
        energy_J = 0.0
        for body in 1:2
            center_body_m = model.body_centers_m[body]
            center_forward_m = forward[body].translation_m + forward[body].rotation * center_body_m
            center_backward_m = backward[body].translation_m + backward[body].rotation * center_body_m
            center_velocity_m_s = (center_forward_m - center_backward_m) / (2 * step_s)
            rotation_rate = (forward[body].rotation - backward[body].rotation) / (2 * step_s)
            angular_skew = transpose(poses[body].rotation) * rotation_rate
            body_rate_rad_s = [angular_skew[3, 2], angular_skew[1, 3], angular_skew[2, 1]]
            mass_kg = model.body_masses_kg[body]
            spatial = model.inertias[body]
            center_skew = skew(center_body_m)
            inertia_center_kg_m2 = spatial[1:3, 1:3] - mass_kg * center_skew * transpose(center_skew)
            energy_J += 0.5 * mass_kg * dot(center_velocity_m_s, center_velocity_m_s) +
                0.5 * dot(body_rate_rad_s, inertia_center_kg_m2 * body_rate_rad_s)
        end
        @test kinetic_energy_J(model, state) ≈ energy_J rtol=1e-8
    end

    @testset "T1 토크 없는 강체" begin
        # 축대칭 물체 (I₁ = I₂ = 2, I₃ = 1): ω₃ 일정, 가로 성분이 λ = (I₁ − I₃) ω₃ / I₁로 돈다.
        mechanism = Mechanism(; gravity_m_s2=zeros(3))
        ball = spherical!(mechanism, world_frame(mechanism); name="ball", rate0_rad_s=[0.5, 0.0, 3.0])
        add_solid!(mechanism, ball, custom_solid(; mass_kg=1.0, moments_kg_m2=[2.0, 2.0, 1.0]))
        model = compile_model(mechanism)
        state0 = assemble!(model)
        t_end_s = 4.0
        solution = simulate_model(model, state0, t_end_s)
        rate_rad_s = joint_velocity(model, solution.x[:, end], "ball")
        precession_rad_s = (2.0 - 1.0) * 3.0 / 2.0
        expected_rad_s = [0.5 * cos(precession_rad_s * t_end_s), -0.5 * sin(precession_rad_s * t_end_s), 3.0]
        @test maximum(abs.(rate_rad_s - expected_rad_s)) <= 1e-8

        # 비대칭 물체: 에너지와 World 좌표 각운동량 보존.
        mechanism = Mechanism(; gravity_m_s2=zeros(3))
        ball = spherical!(mechanism, world_frame(mechanism); name="ball", rate0_rad_s=[1.0, 0.1, 0.5])
        add_solid!(mechanism, ball, custom_solid(; mass_kg=1.0, moments_kg_m2=[1.0, 2.0, 3.0]))
        model = compile_model(mechanism)
        solution = simulate_model(model, assemble!(model), 10.0)
        inertia_kg_m2 = diagm([1.0, 2.0, 3.0])
        function world_momentum(state)
            quaternion = joint_position(model, state, "ball")
            rate = joint_velocity(model, state, "ball")
            return quaternion_rotation(quaternion) * (inertia_kg_m2 * rate)
        end
        momentum0 = world_momentum(solution.x[:, 1])
        momentum_drift = maximum(norm(world_momentum(solution.x[:, column]) - momentum0)
            for column in axes(solution.x, 2))
        @test momentum_drift / norm(momentum0) <= 1e-9
        @test relative_energy_drift(model, solution) <= 1e-9
    end

    @testset "T2 단진자 주기" begin
        angle0_rad = 1.0
        model = simple_pendulum(; angle0_rad=angle0_rad)
        # 각 0이 수평이므로 바닥 기준 진폭은 θ₀ + π/2이다.
        amplitude_rad = angle0_rad + π / 2
        period_s = 4 * sqrt(1.0 / 9.81) * complete_elliptic_k(sin(amplitude_rad / 2))
        solution = simulate_model(model, assemble!(model), period_s)
        final_state = solution.x[:, end]
        @test abs(final_state[1] - angle0_rad) <= 1e-8
        @test abs(final_state[2]) <= 1e-7
        @test relative_energy_drift(model, solution) <= 1e-9
    end

    @testset "T3 구면 진자" begin
        # 원뿔 진자: 기울기 θ, 세차 각속도 Ω² = g / (L cos θ).
        tilt_rad = 0.6
        precession_rad_s = sqrt(9.81 / cos(tilt_rad))
        quaternion0 = quaternion_from_axis_angle([1.0, 0.0, 0.0], tilt_rad)
        body_rate_rad_s = transpose(quaternion_rotation(quaternion0)) * [0.0, 0.0, precession_rad_s]
        # 막대 축 (F 좌표 z) 성분은 추의 운동에 영향이 없으므로 0으로 둔다.
        body_rate_rad_s[3] = 0.0
        model = spherical_pendulum(; quaternion0=quaternion0, rate0_rad_s=body_rate_rad_s)
        t_end_s = 3.0
        solution = simulate_model(model, assemble!(model), t_end_s)
        bob_height(state) = (quaternion_rotation(joint_position(model, state, "ball")) * [0.0, 0.0, -1.0])[3]
        height_error_m = maximum(abs(bob_height(solution.x[:, column]) + cos(tilt_rad)) for column in axes(solution.x, 2))
        @test height_error_m <= 1e-8
        bob_position = quaternion_rotation(joint_position(model, solution.x[:, end], "ball")) * [0.0, 0.0, -1.0]
        azimuth_rad = atan(bob_position[2], bob_position[1])
        expected_azimuth_rad = rem2pi(π / 2 + precession_rad_s * t_end_s, RoundNearest)
        @test abs(rem2pi(azimuth_rad - expected_azimuth_rad, RoundNearest)) <= 1e-8

        # 일반 처음값: 에너지와 수직 각운동량 보존.
        model = spherical_pendulum(; quaternion0=quaternion_from_axis_angle([1.0, 1.0, 0.0], 1.1),
            rate0_rad_s=[0.3, -1.0, 0.0])
        solution = simulate_model(model, assemble!(model), 5.0)
        function vertical_momentum(state)
            rotation = quaternion_rotation(joint_position(model, state, "ball"))
            bob_m = rotation * [0.0, 0.0, -1.0]
            velocity_m_s = rotation * cross(joint_velocity(model, state, "ball"), [0.0, 0.0, -1.0])
            return cross(bob_m, velocity_m_s)[3]
        end
        momentum0 = vertical_momentum(solution.x[:, 1])
        @test maximum(abs(vertical_momentum(solution.x[:, column]) - momentum0) for column in axes(solution.x, 2)) <= 1e-8
        @test relative_energy_drift(model, solution) <= 1e-9
    end

    @testset "T4 3D 이중 진자 에너지" begin
        model = double_pendulum_3d()
        solution = simulate_model(model, assemble!(model), 5.0)
        @test relative_energy_drift(model, solution) <= 1e-8
    end

    @testset "T5 4절 링크" begin
        model = four_bar()
        state0 = assemble!(model)
        @test length(model.active_rows) == 2
        @test constraint_residual(model, state0) <= 1e-12
        solution = simulate_model(model, state0, 5.0)
        residual_m = maximum(constraint_residual(model, solution.x[:, column]) for column in axes(solution.x, 2))
        @test residual_m <= 1e-8
        @test relative_energy_drift(model, solution) <= 1e-7
    end

    @testset "T6 3D 슬라이더-크랭크" begin
        crank_m = 0.1
        rod_m = 0.2
        model = slider_crank_3d(; crank_m=crank_m, rod_m=rod_m)
        state0 = assemble!(model)
        @test joint_position(model, state0, "slider")[1] ≈ sqrt(rod_m^2 - crank_m^2) atol=1e-12
        solution = simulate_model(model, state0, 1.0)
        kinematic_error_m = 0.0
        ratio_error_m = 0.0
        for column in axes(solution.x, 2)
            state = solution.x[:, column]
            angle_rad = joint_position(model, state, "crank")[1]
            rate_rad_s = joint_velocity(model, state, "crank")[1]
            # 슬라이더 위치: x = r cos θ + √(L² − r² sin² θ).
            expected_position_m = crank_m * cos(angle_rad) + sqrt(rod_m^2 - crank_m^2 * sin(angle_rad)^2)
            kinematic_error_m = max(kinematic_error_m, abs(joint_position(model, state, "slider")[1] - expected_position_m))
            # 1D Slider-Crank (029)의 운동학 비 dx/dθ.
            ratio_m = -crank_m * sin(angle_rad) -
                crank_m^2 * sin(angle_rad) * cos(angle_rad) / sqrt(rod_m^2 - crank_m^2 * sin(angle_rad)^2)
            slider_rate_m_s = joint_velocity(model, state, "slider")[1]
            ratio_error_m = max(ratio_error_m, abs(slider_rate_m_s - ratio_m * rate_rad_s))
        end
        @test kinematic_error_m <= 1e-8
        @test ratio_error_m <= 1e-7
        @test relative_energy_drift(model, solution) <= 1e-7
    end

    @testset "T7 관절 토크 입력" begin
        mechanism = Mechanism(; gravity_m_s2=zeros(3))
        motor = revolute!(mechanism, world_frame(mechanism); name="motor", torque_input=true)
        add_solid!(mechanism, motor, custom_solid(; mass_kg=2.0, moments_kg_m2=[0.1, 0.1, 0.25]))
        model = compile_model(mechanism)
        @test model.n_inputs == 1
        torque_N_m = 0.5
        t_end_s = 2.0
        solution = simulate_model(model, assemble!(model), t_end_s; inputs=[torque_N_m])
        @test joint_velocity(model, solution.x[:, end], "motor")[1] ≈ torque_N_m * t_end_s / 0.25 rtol=1e-12
        @test joint_position(model, solution.x[:, end], "motor")[1] ≈ torque_N_m * t_end_s^2 / (2 * 0.25) rtol=1e-10
    end

    @testset "자세 사원수 변환" begin
        for (axis, angle_rad) in [([1.0, 0.0, 0.0], 0.3), ([0.0, 1.0, 1.0], 3.0), ([1.0, -2.0, 0.5], π),
                ([0.0, 0.0, 1.0], -2.5)]
            quaternion = quaternion_from_axis_angle(axis, angle_rad)
            recovered = rotation_quaternion(quaternion_rotation(quaternion))
            @test minimum([norm(recovered - quaternion), norm(recovered + quaternion)]) <= 1e-14
        end
    end

    @testset "신호 블록: 토크 입력과 센서 출력" begin
        mechanism = Mechanism(; gravity_m_s2=zeros(3))
        motor = revolute!(mechanism, world_frame(mechanism); name="motor", torque_input=true)
        add_solid!(mechanism, motor, custom_solid(; mass_kg=2.0, moments_kg_m2=[0.1, 0.1, 0.25]))
        block = MultibodyMechanism(mechanism)
        @test output_names(block) == ["motor.q", "motor.w", "constraint_residual"]
        system = NuriSystem.BlockSystem()
        NuriSystem.add_block!(system, "torque", NuriSystem.Constant(0.5))
        NuriSystem.add_block!(system, "motor", block)
        NuriSystem.connect!(system, ("torque", 1), ("motor", 1))
        result = NuriSystem.simulate(system, TIGHT_METHOD; t_end=2.0, n_steps=20)
        @test last(NuriSystem.signal(result, "motor", 2)) ≈ 0.5 * 2.0 / 0.25 rtol=1e-12
        @test last(NuriSystem.signal(result, "motor", 1)) ≈ 0.5 * 2.0^2 / (2 * 0.25) rtol=1e-10
    end

    @testset "사례 파일과 viewer 내보내기" begin
        mktempdir() do directory
            case = load_case(joinpath(@__DIR__, "..", "..", "..", "examples", "multibody", "four_bar.toml"))
            motion_path = joinpath(directory, "four_bar_motion.csv")
            case.params["export"]["motion_csv"] = motion_path
            result = run_case(case)
            # 같은 기구를 Julia API로 풀어 마지막 상태를 비교한다.
            model = four_bar()
            solution = simulate_model(model, assemble!(model), 5.0)
            @test maximum(abs.(result.states[:, end] - solution.x[:, end])) <= 1e-7
            @test maximum(result.residuals) <= 1e-8
            lines = readlines(motion_path)
            @test first(lines) == "t,body,x,y,z,qw,qx,qy,qz"
            @test length(lines) == 1 + 251 * 3
            shapes = read(joinpath(directory, "four_bar_motion.shapes.json"), String)
            @test count("\"body\"", shapes) == 3
            summary = result_summary(case, result)
            @test occursin("Loop constraint rows: 2", summary)
        end
        @test_throws ArgumentError mechanism_from_elements([Dict("type" => "hinge", "name" => "x")])
        @test_throws ArgumentError mechanism_from_elements([Dict("type" => "revolute", "name" => "x",
            "base" => "world", "angle" => 1.0)])
        @test_throws ArgumentError mechanism_from_elements([Dict("type" => "revolute", "name" => "x",
            "base" => "nowhere")])
    end

    @testset "입력 오류" begin
        mechanism = Mechanism()
        @test_throws ArgumentError add_solid!(mechanism, world_frame(mechanism), Solid(Sphere(0.1)))
        massless = Mechanism()
        revolute!(massless, world_frame(massless); name="free")
        @test_throws ArgumentError assemble!(compile_model(massless))
        @test_throws ArgumentError Revolute(; priority=:medium)
    end
end
