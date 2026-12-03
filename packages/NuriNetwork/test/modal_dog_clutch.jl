# Dog Clutch Dynamic modal (ModalDogClutch)의 부품 계약, 매개변수 검사, 되맞춤 경로 기본값, 해석해,
# 사건과 막힘, 시험 모델 MD1~MD3, 희소·조밀 일치, Jacobian과 CLI를 검증한다.

using NuriODE: BDF, NDF

include(joinpath(REPO, "benchmarks", "modal_dog_clutch_fixtures.jl"))
using .ModalDogClutchFixtures

# 기록 시각 time_s [s]의 번호다 (기록 간격 step_s [s], 첫 기록은 t = 0).
modal_record(time_s, step_s) = round(Int, time_s / step_s) + 1

# 검은 상자 시험 모델 (`modal_probe_system`)을 푼다. 회로망 출력은 [T, X, ω_H, θ_H, ω_R, θ_R]다.
function modal_probe_solve(clutch, method; t_end, n_steps, keywords...)
    system = modal_probe_system(clutch; keywords...)
    return simulate(system, method; t_end, n_steps)
end

# 임시 파일에 케이스 TOML을 써서 읽는다.
function modal_case_from_text(text)
    return mktempdir() do directory
        path = joinpath(directory, "case.toml")
        write(path, text)
        return load_case(path)
    end
end

# 두 출력 행렬의 차이를 상대 한계로 비교하기 위한 최대 크기 max(1, max|값|)이다.
modal_output_scale(outputs) = max(1.0, maximum(abs, outputs))

# 국소 점 z = [ω_H, ω_R, v_S, τ, q], x = [X]에서 클러치의 (F, J)를 구한다.
function modal_local_evaluation(clutch, mode, z, x)
    local_view = LocalView([1, 2, 3], 4:5, 1:1, 1:0, 1:1, 1:7)
    residual = zeros(5)
    jacobian = zeros(5, 5)
    point = NetworkPoint(z, x, Float64[], 0.0)
    evaluate!(residual, jacobian, clutch, local_view, point, mode)
    return residual, jacobian
end

# z에 대한 중앙 차분 Jacobian이다 (간격 1e-7 max(1, |z_i|)).
function modal_difference_jacobian(clutch, mode, z, x)
    difference = zeros(5, 5)
    for i in 1:5
        step = 1e-7 * max(1.0, abs(z[i]))
        forward = copy(z)
        backward = copy(z)
        forward[i] += step
        backward[i] -= step
        forward_residual, _ = modal_local_evaluation(clutch, mode, forward, x)
        backward_residual, _ = modal_local_evaluation(clutch, mode, backward, x)
        difference[:, i] = (forward_residual .- backward_residual) ./ (2 * step)
    end
    return difference
end

@testset "040. Dog Clutch Dynamic modal" begin
    accurate_method = DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
    example_method = DormandPrince(; relative_tolerance=1e-8, absolute_tolerance=1e-11)
    example_path = joinpath(REPO, "examples", "system", "modal_dog_clutch.toml")

    @testset "1. 부품 인터페이스" begin
        dog = ModalDogClutch()
        @test port_domains(dog) == (MechanicalRotational, MechanicalRotational, MechanicalTranslational)
        @test component_inputs(dog) == 0
        @test component_outputs(dog) == 1
        @test component_states(dog) == 1
        @test component_internals(dog) == 2
        @test component_guards(dog) == 7
        @test guard_directions(dog) == (1, 1, 1, 1, 1, 1, 1)
        @test is_linear(dog)
        @test resets_while_settling(dog)
        @test !resolves_after_reset(dog)
        @test initial_states(dog) == [0.0]
        @test initial_states(ModalDogClutch(; initial_position_m=0.008)) == [0.008]

        # 처음 모드: 뒤 멈춤이 있고 dir X(0) ≤ 0이면 (풂, 뒤 접촉) = 5, 그 밖에는 (풂, 자유) = 2다.
        @test initial_mode(dog) == 5
        @test initial_mode(ModalDogClutch(; initial_position_m=0.008)) == 2
        @test initial_mode(ModalDogClutch(; back_stop=false)) == 2
        @test initial_mode(ModalDogClutch(; direction=:negative)) == 5
        @test initial_mode(ModalDogClutch(; direction=:negative, initial_position_m=-0.008)) == 2

        # 모드 인코드와 디코드: mode = rot + 3 (ring − 1).
        @test NuriNetwork.modal_dog_mode(1, 3) == 7
        @test NuriNetwork.modal_dog_mode(2, 5) == 14
        @test NuriNetwork.modal_dog_mode(3, 8) == 24
        @test NuriNetwork.modal_dog_mode_parts(7) == (1, 3)
        @test NuriNetwork.modal_dog_mode_parts(14) == (2, 5)
        @test NuriNetwork.modal_dog_mode_parts(24) == (3, 8)
        for rot in 1:3, ring in 1:8
            mode = NuriNetwork.modal_dog_mode(rot, ring)
            @test 1 <= mode <= 24
            @test NuriNetwork.modal_dog_mode_parts(mode) == (rot, ring)
        end
        for mode in 1:24
            rot, ring = NuriNetwork.modal_dog_mode_parts(mode)
            @test NuriNetwork.modal_dog_mode(rot, ring) == mode
        end
    end

    @testset "2. 매개변수 검사" begin
        @test_throws ArgumentError ModalDogClutch(; engagement_threshold_rad_s=0)
        @test_throws ArgumentError ModalDogClutch(; engagement_threshold_rad_s=-1)
        @test_throws ArgumentError ModalDogClutch(; engagement_threshold_rad_s=NaN)
        @test_throws ArgumentError ModalDogClutch(; ring_hub_gap_m=0)
        @test_throws ArgumentError ModalDogClutch(; engagement_overlap_m=0)
        @test_throws ArgumentError ModalDogClutch(; engagement_overlap_m=0.01)
        @test_throws ArgumentError ModalDogClutch(; engagement_overlap_m=0.012)
        @test_throws ArgumentError ModalDogClutch(; engaged_viscous_N_s_m=-1)
        @test_throws ArgumentError ModalDogClutch(; disengaged_viscous_N_s_m=-1)
        @test_throws ArgumentError ModalDogClutch(; velocity_tolerance_m_s=-0.1)
        @test_throws ArgumentError ModalDogClutch(; force_tolerance_N=-1)
        @test_throws ArgumentError ModalDogClutch(; block_stiffness_N_m=0)
        @test_throws ArgumentError ModalDogClutch(; block_damping_N_s_m=0)
        @test_throws ArgumentError ModalDogClutch(; initial_position_m=-0.001)
        @test_throws ArgumentError ModalDogClutch(; initial_position_m=0.0131)
        @test_throws ArgumentError ModalDogClutch(; direction=:negative, initial_position_m=0.008)
        @test_throws ArgumentError("direction must be :positive or :negative") ModalDogClutch(; direction=:up)
        @test_throws ArgumentError("back_stop must be true or false") ModalDogClutch(; back_stop=1)
        @test_throws ArgumentError ModalDogClutch(; ring_hub_gap_m=Inf)
        @test_throws ArgumentError ModalDogClutch(; block_stiffness_N_m=NaN)

        # 오류가 아닌 것.
        @test ModalDogClutch(; engagement_threshold_rad_s=Inf) isa ModalDogClutch
        @test ModalDogClutch(; engaged_viscous_N_s_m=0) isa ModalDogClutch
        @test ModalDogClutch(; disengaged_viscous_N_s_m=0) isa ModalDogClutch
        @test ModalDogClutch(; velocity_tolerance_m_s=0) isa ModalDogClutch
        @test ModalDogClutch(; force_tolerance_N=0) isa ModalDogClutch
        @test ModalDogClutch(; initial_position_m=0.013) isa ModalDogClutch
        @test ModalDogClutch(; direction=:negative, initial_position_m=-0.008) isa ModalDogClutch
    end

    @testset "3. 되맞춤 경로 기본값" begin
        # DogClutch는 경로를 쓰지 않으므로 경로 1의 값이 2인자 판과 같고 상대 속도는 ω_1 − ω_2다.
        dog = DogClutch()
        two_port_view = LocalView([1, 2], 3:3, 1:0, 1:1, 1:1, 1:3)
        two_port_point = NetworkPoint([0.4, 0.1, 0.0], Float64[], [1.0], 0.0)
        @test reset_free_mode(dog, 1, 1) == reset_free_mode(dog, 1)
        @test reset_probe_mode(dog, 1, 1) == reset_probe_mode(dog, 1)
        @test reset_channel_state(dog, 1) == 1
        @test reset_channel_velocity(dog, 1, two_port_view, two_port_point) == 0.4 - 0.1

        # ModalDogClutch: 모드 7 = (rot 1, ring 3). 경로 1은 (rot 2, ring 그대로), 경로 2는 (rot 그대로, ring 7 또는 8).
        modal = ModalDogClutch()
        @test reset_free_mode(modal, 7, 1) == 8
        @test reset_free_mode(modal, 7, 2) == 19
        @test reset_probe_mode(modal, 7, 1) == 9
        @test reset_probe_mode(modal, 7, 2) == 22
        @test reset_free_mode(modal, 7) == 8
        @test reset_probe_mode(modal, 7) == 9
        @test reset_channel_state(modal, 1) == 1
        @test reset_channel_state(modal, 2) == 1

        # 경로 1의 상대 속도는 Δω = ω_H − ω_R, 경로 2는 링 속도 v_S (포트 3의 위치량)다.
        modal_view = LocalView([1, 2, 3], 4:5, 1:1, 1:0, 1:1, 1:7)
        modal_point = NetworkPoint([0.7, 0.2, 3e-4, 0.3, 2.0], [0.008], Float64[], 0.0)
        @test reset_channel_velocity(modal, 1, modal_view, modal_point) == 0.7 - 0.2
        @test reset_channel_velocity(modal, 2, modal_view, modal_point) == 3e-4
    end

    @testset "4. 해석해" begin
        # Q1: 시작에서 v = 0.1로 떠나 m v′ = 50 − 50 v를 따른다. 앞 멈춤 13 mm에서 멈춘다. 기록 간격 0.005 s.
        result = modal_probe_solve(ModalDogClutch(), accurate_method; t_end=0.1, n_steps=20, first_force_N=50.0)
        position = result.outputs["net"][2, :]
        @test abs(result.t[modal_record(0.005, 0.005)] - 0.005) <= 1e-12
        @test abs(position[modal_record(0.005, 0.005)] - (0.005 - 0.009 * (1 - exp(-0.5)))) <= 1e-10
        @test abs(position[end] - 0.013) <= 1e-12

        # N3: 결합 충격으로 두 관성이 (0.01 0.3) / 0.03 = 0.1 rad/s가 된다.
        result = modal_probe_solve(ModalDogClutch(), accurate_method; t_end=0.3, n_steps=30,
            hub_velocity_rad_s=0.3, first_force_N=50.0)
        @test abs(result.outputs["net"][3, end] - 0.1) <= 1e-12
        @test abs(result.outputs["net"][5, end] - 0.1) <= 1e-12

        # N2: 속도 차 1 rad/s가 문턱보다 커서 막힌다. X = gap + ov + F / k_b이고 풂이라 T = 0이다.
        result = modal_probe_solve(ModalDogClutch(), accurate_method; t_end=0.3, n_steps=30,
            hub_velocity_rad_s=1.0, first_force_N=50.0)
        @test abs(result.outputs["net"][2, end] - (0.006 + 50 / 1e7)) <= 1e-10
        @test abs(result.outputs["net"][1, end]) <= 1e-12

        # S1: 막힘 힘은 양쪽 방향이다. −1000 N이면 X = 0.006 − 1000 / 1e7 = 5.9 mm다.
        result = modal_probe_solve(ModalDogClutch(), accurate_method; t_end=0.2, n_steps=20,
            hub_velocity_rad_s=1.0, first_force_N=50.0, second_force_N=-1050.0, second_step_s=0.1)
        @test abs(result.outputs["net"][2, end] - 0.0059) <= 1e-10

        # S6: 잠긴 동안 토크는 τ_H J_R / (J_H + J_R)이고, 힘이 −50 N이 되면 풀려 T = 0이다. 기록 간격 0.005 s.
        result = modal_probe_solve(ModalDogClutch(), accurate_method; t_end=0.2, n_steps=40,
            hub_velocity_rad_s=0.3, torque_N_m=0.01, first_force_N=50.0, second_force_N=-100.0, second_step_s=0.1)
        torque = result.outputs["net"][1, :]
        @test abs(result.t[modal_record(0.05, 0.005)] - 0.05) <= 1e-12
        @test abs(torque[modal_record(0.05, 0.005)] - 0.01 * 0.02 / 0.03) <= 1e-12
        @test abs(torque[end]) <= 1e-12

        # S5: 앞 멈춤을 −v_tol로 떠난 뒤 잠긴 채 m v′ = −50 − 100 v를 따른다. 기록 간격 0.001 s.
        result = modal_probe_solve(ModalDogClutch(), accurate_method; t_end=0.2, n_steps=200,
            hub_velocity_rad_s=0.3, first_force_N=50.0, second_force_N=-100.0, second_step_s=0.1)
        position = result.outputs["net"][2, :]
        @test abs(result.t[modal_record(0.101, 0.001)] - 0.101) <= 1e-12
        @test abs(position[modal_record(0.101, 0.001)] - (0.013 - 0.0005 + 0.002 * (1 - exp(-0.2)))) <= 1e-10

        # 뒤 멈춤이 없으면 링이 0 아래로 자유롭게 간다. v′ = (−50 − 50 v) / 0.5이므로 X = −(t − 0.01 (1 − e^(−100 t)))다.
        result = modal_probe_solve(ModalDogClutch(; back_stop=false), accurate_method; t_end=0.1, n_steps=20,
            first_force_N=-50.0)
        position = result.outputs["net"][2, :]
        @test abs(position[modal_record(0.05, 0.005)] - (-(0.05 - 0.01 * (1 - exp(-5))))) <= 1e-10

        # 거울: direction negative와 반대 부호의 힘이면 X는 부호만 반대이고 ω와 T는 같다 (Q1과 N3).
        mirror_cases = (
            (0.1, 100, 0.0, 50.0),
            (0.3, 30, 0.3, 50.0),
        )
        for (t_end, n_steps, hub_velocity_rad_s, force_N) in mirror_cases
            positive = modal_probe_solve(ModalDogClutch(), accurate_method; t_end, n_steps, hub_velocity_rad_s,
                first_force_N=force_N).outputs["net"]
            negative = modal_probe_solve(ModalDogClutch(; direction=:negative), accurate_method; t_end, n_steps,
                hub_velocity_rad_s, first_force_N=-force_N).outputs["net"]
            @test maximum(abs, negative[2, :] .+ positive[2, :]) <= 1e-12
            @test maximum(abs, negative[1, :] .- positive[1, :]) <= 1e-12
            @test maximum(abs, negative[3, :] .- positive[3, :]) <= 1e-12
            @test maximum(abs, negative[5, :] .- positive[5, :]) <= 1e-12
        end
    end

    @testset "5. 사건과 막힘" begin
        # B4 표의 사건 수다 (블록 사건 포함).
        expected_events = (N3=2, N6=2, Q1=2, Q4=1, Q6=1, S2=4, S4=3, S6=5,
            FA=2, FB=0, FC=0, FD=0, FE=0, FF=0, FG=0, FH=2)
        for name in MODAL_PROBE_NAMES
            result = simulate(build_modal_probe_system(name), accurate_method; t_end=modal_probe_end_s(name),
                n_steps=MODAL_PROBE_STEPS)
            @test length(result.events) == getproperty(expected_events, Symbol(name))
        end

        # Q6: 막힘에는 앞 멈춤 13 mm가 없어 링이 16.9 mm까지 가고, 풂이라 모든 기록의 T = 0이다.
        result = simulate(build_modal_probe_system("Q6"), accurate_method; t_end=modal_probe_end_s("Q6"),
            n_steps=MODAL_PROBE_STEPS)
        @test maximum(result.outputs["net"][2, :]) > 0.0135
        @test maximum(abs, result.outputs["net"][1, :]) <= 1e-12

        # S2: 막힘에서 힘이 −100 N이 되면 u < gap으로 풀려 뒤 멈춤으로 돌아가고 T = 0이다.
        result = simulate(build_modal_probe_system("S2"), accurate_method; t_end=modal_probe_end_s("S2"),
            n_steps=MODAL_PROBE_STEPS)
        @test result.outputs["net"][2, end] < 0.003
        @test abs(result.outputs["net"][1, end]) <= 1e-12
    end

    @testset "6. MD1~MD3 기준해와 사건 수" begin
        # DOPRI5 rtol 1e-10의 B1 한계.
        cases = (("MD1", 6e-11, 12), ("MD2", 6e-10, 6), ("MD3", 5e-12, 6))
        for (name, reference_limit, expected_event_count) in cases
            method = modal_dog_clutch_method(name, accurate_method)
            result = simulate(build_modal_dog_clutch_system(name), method; t_end=modal_dog_clutch_end_s(name),
                n_steps=MODAL_DOG_CLUTCH_STEPS)
            reference_error = modal_dog_clutch_relative_error(modal_dog_clutch_outputs(result),
                modal_dog_clutch_reference(name))
            @test reference_error <= reference_limit
            @test length(result.events) == expected_event_count
        end
    end

    @testset "7. 희소와 조밀" begin
        for name in MODAL_DOG_CLUTCH_FIXTURE_MODELS
            method = modal_dog_clutch_method(name, accurate_method)
            dense = simulate(build_modal_dog_clutch_system(name; linear_solver=:dense), method;
                t_end=modal_dog_clutch_end_s(name), n_steps=MODAL_DOG_CLUTCH_STEPS)
            sparse = simulate(build_modal_dog_clutch_system(name; linear_solver=:sparse), method;
                t_end=modal_dog_clutch_end_s(name), n_steps=MODAL_DOG_CLUTCH_STEPS)
            @test length(sparse.events) == length(dense.events)
            dense_outputs = dense.outputs["net"]
            sparse_outputs = sparse.outputs["net"]
            @test maximum(abs, sparse_outputs - dense_outputs) <= 1e-10 * modal_output_scale(dense_outputs)
        end
    end

    @testset "8. Jacobian" begin
        clutch = ModalDogClutch()
        negative_clutch = ModalDogClutch(; direction=:negative)
        z = [0.7, 0.2, 3e-4, 0.3, 2.0]
        # (이름, 클러치, (rot, ring), X [m]).
        cases = (
            ("(1, 1)", clutch, (1, 1), 0.008),
            ("(2, 1)", clutch, (2, 1), 0.008),
            ("(3, 1)", clutch, (3, 1), 0.008),
            ("(2, 2)", clutch, (2, 2), 0.008),
            ("(1, 3)", clutch, (1, 3), 0.008),
            ("(2, 4)", clutch, (2, 4), 0.008),
            ("(2, 5)", clutch, (2, 5), 0.008),
            ("(2, 7)", clutch, (2, 7), 0.008),
            ("(2, 8)", clutch, (2, 8), 0.008),
            ("negative (1, 1)", negative_clutch, (1, 1), -0.008),
            ("negative (2, 4)", negative_clutch, (2, 4), -0.008),
        )
        for (name, component, (rot, ring), position) in cases
            @testset "$name" begin
                mode = NuriNetwork.modal_dog_mode(rot, ring)
                _, jacobian = modal_local_evaluation(component, mode, z, [position])
                difference = modal_difference_jacobian(component, mode, z, [position])
                @test maximum(abs, jacobian .- difference) <= 1e-6 * max(1.0, maximum(abs, jacobian))
            end
        end
    end

    @testset "9. CLI 예제와 키" begin
        # 예제는 MD1이다.
        api_result = simulate(build_modal_dog_clutch_system("MD1"), example_method; t_end=4.0,
            n_steps=MODAL_DOG_CLUTCH_STEPS)
        @test run_case(load_case(example_path)) == api_result

        # model이 없거나 알 수 없으면 오류이고 dynamicmodal은 ModalDogClutch다.
        @test_throws ArgumentError("unknown Dog Clutch model rigid; available: twomode, backlash, dynamicmodal, clutch") NuriNetwork.network_component_from_params(
            Dict("type" => "dog_clutch", "model" => "rigid"))
        @test NuriNetwork.network_component_from_params(Dict("type" => "dog_clutch", "model" => "dynamicmodal")) ==
            ModalDogClutch()
        @test NuriNetwork.network_component_from_params(Dict("type" => "dog_clutch", "model" => "dynamicmodal",
            "w_threshold" => Inf)) == ModalDogClutch(; engagement_threshold_rad_s=Inf)
        # shift_linkage 키는 받지 않는다 (Simscape도 Dynamic modal에서 무시한다). 다른 모델의 키도 오류다.
        @test_throws ArgumentError NuriNetwork.network_component_from_params(
            Dict("type" => "dog_clutch", "model" => "dynamicmodal", "shift_linkage" => "conserving"))
        @test_throws ArgumentError NuriNetwork.network_component_from_params(
            Dict("type" => "dog_clutch", "model" => "dynamicmodal", "clutch_stiffness" => 100.0))
        @test_throws ArgumentError NuriNetwork.network_component_from_params(
            Dict("type" => "dog_clutch", "model" => "dynamicmodal", "w_threshold" => 0))
        @test_throws ArgumentError NuriNetwork.network_component_from_params(
            Dict("type" => "dog_clutch", "model" => "twomode", "engaged_fric_transl" => 100.0))

        # 모든 키는 API 키워드로 옮겨진다.
        params = Dict("type" => "dog_clutch", "model" => "dynamicmodal", "w_threshold" => 0.4,
            "ring_hub_gap" => 0.002, "tooth_height" => 0.02, "engagement_overlap" => 0.001, "back_stop" => false,
            "engaged_fric_transl" => 80.0, "disengaged_fric_transl" => 40.0, "v_tol" => 0.05, "f_tol" => 0.01,
            "direction" => "negative", "engagement_block_stiffness" => 2e7, "engagement_block_damping" => 400.0,
            "init_pos" => -0.005)
        @test NuriNetwork.network_component_from_params(params) == ModalDogClutch(;
            engagement_threshold_rad_s=0.4, ring_hub_gap_m=0.002, tooth_height_m=0.02, engagement_overlap_m=0.001,
            back_stop=false, engaged_viscous_N_s_m=80.0, disengaged_viscous_N_s_m=40.0, velocity_tolerance_m_s=0.05,
            force_tolerance_N=0.01, direction=:negative, block_stiffness_N_m=2e7, block_damping_N_s_m=400.0,
            initial_position_m=-0.005)

        # MD2 (direction negative, X(0) = −13 mm)는 모든 키를 적은 케이스 글로 API와 같은 결과를 낸다.
        md2_text = """
        [case]
        name = "md2"
        solver = "system"

        [simulation]
        t_end = 2.0
        n_steps = 100
        method = "dopri5"
        relative_tolerance = 1e-8
        absolute_tolerance = 1e-11

        [[block]]
        name = "net"
        type = "physical_network"

        [[block.component]]
        name = "sh"
        type = "rotational_motion_sensor"
        nodes = ["a", "ground"]

        [[block.component]]
        name = "sr"
        type = "rotational_motion_sensor"
        nodes = ["b", "ground"]

        [[block.component]]
        name = "jh"
        type = "inertia"
        nodes = ["a"]
        inertia = 0.02
        w = 5.0

        [[block.component]]
        name = "jr"
        type = "inertia"
        nodes = ["b"]
        inertia = 0.04
        w = 5.0

        [[block.component]]
        name = "dr"
        type = "rotational_damper"
        nodes = ["b", "ground"]
        D = 0.3

        [[block.component]]
        name = "th"
        type = "controlled_torque_source"
        nodes = ["a", "ground"]

        [[block.component]]
        name = "ts"
        type = "torque_sensor"
        nodes = ["a", "h"]

        [[block.component]]
        name = "dog"
        type = "dog_clutch"
        nodes = ["h", "b", "s"]
        model = "dynamicmodal"
        w_threshold = $(5 * 2pi / 60)
        ring_hub_gap = 0.003
        tooth_height = 0.01
        engagement_overlap = 0.003
        back_stop = true
        engaged_fric_transl = 100.0
        disengaged_fric_transl = 50.0
        v_tol = 0.1
        f_tol = 0.001
        direction = "negative"
        engagement_block_stiffness = 1e7
        engagement_block_damping = 300.0
        init_pos = -0.013

        [[block.component]]
        name = "m"
        type = "mass"
        nodes = ["s"]
        mass = 0.5

        [[block.component]]
        name = "fs"
        type = "controlled_force_source"
        nodes = ["s", "ground"]

        [[block]]
        name = "tau"
        type = "sine_wave"
        amplitude = 1.5
        frequency_angular = $(3pi)

        [[block]]
        name = "fstep"
        type = "sum"
        signs = [1, 1, 1]

        [[block]]
        name = "fstep_1"
        type = "step"
        t_step = 0.5
        before = 0.0
        after = 45.0
        zero_crossing = true

        [[block]]
        name = "fstep_2"
        type = "step"
        t_step = 0.56
        before = 0.0
        after = -45.0
        zero_crossing = true

        [[block]]
        name = "fstep_3"
        type = "step"
        t_step = 1.0
        before = 0.0
        after = 90.0
        zero_crossing = true

        [[block]]
        name = "fbase"
        type = "constant"
        value = -30.0

        [[block]]
        name = "f"
        type = "sum"
        signs = [1, 1]

        [[connection]]
        from = "fstep_1:1"
        to = "fstep:1"

        [[connection]]
        from = "fstep_2:1"
        to = "fstep:2"

        [[connection]]
        from = "fstep_3:1"
        to = "fstep:3"

        [[connection]]
        from = "fbase:1"
        to = "f:1"

        [[connection]]
        from = "fstep:1"
        to = "f:2"

        [[connection]]
        from = "tau:1"
        to = "net:1"

        [[connection]]
        from = "f:1"
        to = "net:2"
        """
        md2_api = simulate(build_modal_dog_clutch_system("MD2"), example_method; t_end=2.0,
            n_steps=MODAL_DOG_CLUTCH_STEPS)
        @test run_case(modal_case_from_text(md2_text)) == md2_api

        # MD3 (뒤 멈춤 없음, k_b 1e5, c_b 50, X(0) = 1 mm)은 최대 걸음 0.02 s (simulation 키 maximum_step)를 준다.
        md3_text = """
        [case]
        name = "md3"
        solver = "system"

        [simulation]
        t_end = 1.0
        n_steps = 100
        method = "dopri5"
        relative_tolerance = 1e-8
        absolute_tolerance = 1e-11
        maximum_step = 0.02

        [[block]]
        name = "net"
        type = "physical_network"

        [[block.component]]
        name = "sh"
        type = "rotational_motion_sensor"
        nodes = ["a", "ground"]

        [[block.component]]
        name = "sr"
        type = "rotational_motion_sensor"
        nodes = ["b", "ground"]

        [[block.component]]
        name = "jh"
        type = "inertia"
        nodes = ["a"]
        inertia = 0.01
        w = 3.0

        [[block.component]]
        name = "jr"
        type = "inertia"
        nodes = ["b"]
        inertia = 0.01

        [[block.component]]
        name = "dc"
        type = "rotational_damper"
        nodes = ["a", "b"]
        D = 0.05

        [[block.component]]
        name = "th"
        type = "controlled_torque_source"
        nodes = ["a", "ground"]

        [[block.component]]
        name = "ts"
        type = "torque_sensor"
        nodes = ["a", "h"]

        [[block.component]]
        name = "dog"
        type = "dog_clutch"
        nodes = ["h", "b", "s"]
        model = "dynamicmodal"
        back_stop = false
        engagement_block_stiffness = 1e5
        engagement_block_damping = 50.0
        init_pos = 0.001

        [[block.component]]
        name = "m"
        type = "mass"
        nodes = ["s"]
        mass = 0.2

        [[block.component]]
        name = "fs"
        type = "controlled_force_source"
        nodes = ["s", "ground"]

        [[block]]
        name = "tau"
        type = "constant"
        value = 0.04

        [[block]]
        name = "f"
        type = "sine_wave"
        amplitude = 30.0
        frequency_angular = $(4pi)

        [[connection]]
        from = "tau:1"
        to = "net:1"

        [[connection]]
        from = "f:1"
        to = "net:2"
        """
        md3_method = modal_dog_clutch_method("MD3", example_method)
        md3_api = simulate(build_modal_dog_clutch_system("MD3"), md3_method; t_end=1.0,
            n_steps=MODAL_DOG_CLUTCH_STEPS)
        @test run_case(modal_case_from_text(md3_text)) == md3_api
    end

    @testset "10. 앞 멈춤에서 시작" begin
        front_m = 0.003 + 0.01
        method = DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-15)

        # 회로망 출력 순서는 X [m], ω_H [rad/s], θ_H [rad], ω_R [rad/s], θ_R [rad]다.
        function solve_front(clutch; hub_velocity_rad_s=0.0, ring_velocity_m_s=0.0, force_N=0.0,
                linear_solver=:auto, t_end=0.005)
            network = PhysicalNetwork()
            add_component!(network, "jh", Inertia(; inertia_kg_m2=0.01,
                initial_velocity_rad_s=hub_velocity_rad_s), "h")
            add_component!(network, "jr", Inertia(; inertia_kg_m2=0.02), "r")
            add_component!(network, "dog", clutch, "h", "r", "s")
            add_component!(network, "m", Mass(; mass_kg=0.5, initial_velocity_m_s=ring_velocity_m_s), "s")
            add_component!(network, "fs", ControlledForceSource(), "s", "ground")
            add_component!(network, "sh", RotationalMotionSensor(), "h", "ground")
            add_component!(network, "sr", RotationalMotionSensor(), "r", "ground")
            system = BlockSystem()
            add_block!(system, "net", NetworkBlock(network; linear_solver))
            add_block!(system, "f", Constant(force_N))
            connect!(system, ("f", 1), ("net", 1))
            return simulate(system, method; t_end, n_steps=100)
        end

        # 잠긴 자유 링의 운동 방정식 m v′ = F − b_e v를 적분한 위치 [m]다.
        function front_solution_m(t, initial_position_m, initial_velocity_m_s, force_N)
            mass_kg = 0.5
            damping_N_s_m = 100.0
            steady_velocity_m_s = force_N / damping_N_s_m
            decay_time_s = mass_kg / damping_N_s_m
            return initial_position_m + steady_velocity_m_s * t +
                (initial_velocity_m_s - steady_velocity_m_s) * decay_time_s * (1 - exp(-t / decay_time_s))
        end

        ring_positions(result) = view(result.outputs["net"], 1, :)
        clutch = ModalDogClutch(; initial_position_m=0.013)
        released = solve_front(clutch; force_N=-50.0)

        @testset "1. 떼는 속도" begin
            expected_m = front_solution_m.(released.t, front_m, -0.1, -50.0)
            @test maximum(abs, ring_positions(released) .- expected_m) <= 1e-12
            zero_speed_m = front_solution_m(5e-5, front_m, 0.0, -50.0)
            @test zero_speed_m - ring_positions(released)[2] > 4e-6
        end

        @testset "2. 접촉에 머묾" begin
            result = solve_front(clutch; force_N=50.0, t_end=0.05)
            @test all(==(0.013), ring_positions(result))
            @test isempty(result.events)
        end

        @testset "3. 힘 허용치 문턱" begin
            tight_contact = ModalDogClutch(; initial_position_m=0.013, force_tolerance_N=100.0)
            result = solve_front(tight_contact; force_N=-50.0)
            @test all(==(0.013), ring_positions(result))

            released_contact = ModalDogClutch(; initial_position_m=0.013, force_tolerance_N=40.0)
            result = solve_front(released_contact; force_N=-50.0)
            expected_m = front_solution_m(0.005, front_m, -0.1, -50.0)
            @test abs(ring_positions(result)[end] - expected_m) <= 1e-12
        end

        @testset "4. 속도 허용치 0" begin
            zero_kick = ModalDogClutch(; initial_position_m=0.013, velocity_tolerance_m_s=0.0)
            result = solve_front(zero_kick; force_N=-50.0)
            expected_m = front_solution_m.(result.t, front_m, 0.0, -50.0)
            @test maximum(abs, ring_positions(result) .- expected_m) <= 1e-12
        end

        @testset "5. 음의 결합 방향" begin
            negative_clutch = ModalDogClutch(; direction=:negative, initial_position_m=-0.013)
            result = solve_front(negative_clutch; force_N=50.0)
            positive_m = front_solution_m.(result.t, front_m, -0.1, -50.0)
            @test maximum(abs, ring_positions(result) .+ positive_m) <= 1e-12
        end

        @testset "6. 위치 허용 범위" begin
            near_clutch = ModalDogClutch(; initial_position_m=prevfloat(front_m, 2))
            result = solve_front(near_clutch; force_N=-50.0)
            expected_m = front_solution_m(5e-5, front_m, -0.1, -50.0)
            @test abs(ring_positions(result)[2] - expected_m) <= 1e-12

            free_position_m = prevfloat(front_m, 3)
            free_clutch = ModalDogClutch(; initial_position_m=free_position_m)
            result = solve_front(free_clutch; force_N=-50.0)
            free_m = front_solution_m.(result.t, free_position_m, 0.0, -50.0)
            @test maximum(abs, ring_positions(result) .- free_m) <= 1e-12
        end

        @testset "7. 경계 안" begin
            inside_position_m = 0.012999
            inside_clutch = ModalDogClutch(; initial_position_m=inside_position_m)
            result = solve_front(inside_clutch; force_N=-50.0)
            expected_m = front_solution_m.(result.t, inside_position_m, 0.0, -50.0)
            @test maximum(abs, ring_positions(result) .- expected_m) <= 1e-12
        end

        @testset "8. 시작 링 속도" begin
            at_stop = ModalDogClutch(; initial_position_m=front_m)
            approaching = solve_front(at_stop; ring_velocity_m_s=0.05)
            @test all(<=(front_m + 1e-15), ring_positions(approaching))
            leaving = solve_front(at_stop; ring_velocity_m_s=-0.05)
            @test ring_positions(leaving)[end] < front_m - 1e-4
        end

        @testset "9. 시작 속도 차" begin
            at_stop = ModalDogClutch(; initial_position_m=front_m)
            result = solve_front(at_stop; hub_velocity_rad_s=0.3, force_N=50.0)
            outputs = result.outputs["net"]
            # 잠김 충격 전후 각운동량이 보존된다 (J_H ω_H0 = (J_H + J_R) ω).
            locked_speed_rad_s = 0.01 * 0.3 / 0.03
            @test maximum(abs, view(outputs, 2, :) .- locked_speed_rad_s) <= 1e-12
            @test maximum(abs, view(outputs, 4, :) .- locked_speed_rad_s) <= 1e-12
            @test all(==(front_m), ring_positions(result))
        end

        @testset "10. 희소와 조밀" begin
            sparse = solve_front(clutch; force_N=-50.0, linear_solver=:sparse)
            dense = solve_front(clutch; force_N=-50.0, linear_solver=:dense)
            @test maximum(abs, ring_positions(sparse) .- ring_positions(dense)) <= 1e-12
        end

        @testset "11. CLI" begin
            case_text = """
            [case]
            name = "modal_front_start"
            solver = "system"

            [simulation]
            t_end = 0.005
            n_steps = 100
            method = "dopri5"
            relative_tolerance = 1e-12
            absolute_tolerance = 1e-15

            [[block]]
            name = "net"
            type = "physical_network"

            [[block.component]]
            name = "jh"
            type = "inertia"
            nodes = ["h"]
            inertia = 0.01

            [[block.component]]
            name = "jr"
            type = "inertia"
            nodes = ["r"]
            inertia = 0.02

            [[block.component]]
            name = "dog"
            type = "dog_clutch"
            nodes = ["h", "r", "s"]
            model = "dynamicmodal"
            init_pos = 0.013

            [[block.component]]
            name = "m"
            type = "mass"
            nodes = ["s"]
            mass = 0.5

            [[block.component]]
            name = "fs"
            type = "controlled_force_source"
            nodes = ["s", "ground"]

            [[block.component]]
            name = "sh"
            type = "rotational_motion_sensor"
            nodes = ["h", "ground"]

            [[block.component]]
            name = "sr"
            type = "rotational_motion_sensor"
            nodes = ["r", "ground"]

            [[block]]
            name = "f"
            type = "constant"
            value = -50.0

            [[connection]]
            from = "f:1"
            to = "net:1"
            """
            @test run_case(modal_case_from_text(case_text)) == released
        end
    end
end
