# Dog Clutch Friction clutch approximation (FrictionDogClutch)의 부품 계약, 매개변수 검사, PS 해석해, conserving 해석해,
# 모드 정리 결함 회귀, 시험 모델 FC1~FC3, 희소·조밀 일치, Jacobian과 CLI를 검증한다.

using NuriODE: BDF, NDF

include(joinpath(REPO, "benchmarks", "friction_dog_clutch_fixtures.jl"))
using .FrictionDogClutchFixtures

# 기록 시각 time_s [s]의 번호다 (기록 간격 step_s [s], 첫 기록은 t = 0).
friction_dog_test_record(time_s, step_s) = round(Int, time_s / step_s) + 1

# 회로망 블록 사건의 시각 [s] 목록이다 (계단과 램프 블록의 사건은 뺀다).
function friction_dog_test_event_times(result)
    return [event.time_s for event in result.events if event.block == "net"]
end

# 임시 파일에 케이스 TOML을 써서 읽는다.
function friction_dog_test_case_from_text(text)
    return mktempdir() do directory
        path = joinpath(directory, "case.toml")
        write(path, text)
        return load_case(path)
    end
end

# 두 출력 행렬의 차이를 상대 한계로 비교하기 위한 최대 크기 max(1, max|값|)이다.
friction_dog_test_output_scale(outputs) = max(1.0, maximum(abs, outputs))

# 국소 점 z = [ω_H, ω_R, v_S, τ], x = [X]에서 conserving 클러치의 (F, J)를 구한다.
function friction_dog_test_evaluation(clutch, mode, z, x)
    local_view = LocalView([1, 2, 3], 4:4, 1:1, 1:0, 1:1, 1:7)
    residual = zeros(4)
    jacobian = zeros(4, 4)
    point = NetworkPoint(z, x, Float64[], 0.0)
    evaluate!(residual, jacobian, clutch, local_view, point, mode)
    return residual, jacobian
end

# z에 대한 중앙 차분 Jacobian이다 (간격 1e-7 max(1, |z_i|)).
function friction_dog_test_difference_jacobian(clutch, mode, z, x)
    difference = zeros(4, 4)
    for i in 1:4
        step = 1e-7 * max(1.0, abs(z[i]))
        forward = copy(z)
        backward = copy(z)
        forward[i] += step
        backward[i] -= step
        forward_residual, _ = friction_dog_test_evaluation(clutch, mode, forward, x)
        backward_residual, _ = friction_dog_test_evaluation(clutch, mode, backward, x)
        difference[:, i] = (forward_residual .- backward_residual) ./ (2 * step)
    end
    return difference
end

@testset "041. Dog Clutch Friction clutch approximation" begin
    accurate_method = DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
    example_method = DormandPrince(; relative_tolerance=1e-8, absolute_tolerance=1e-11)
    example_path = joinpath(REPO, "examples", "system", "friction_dog_clutch.toml")

    @testset "1. 부품 인터페이스" begin
        ps = FrictionDogClutch()
        @test ps isa FrictionDogClutch{:ps}
        @test ps isa FrictionClutch
        @test port_domains(ps) == (MechanicalRotational, MechanicalRotational)
        @test component_inputs(ps) == 1
        @test component_outputs(ps) == 1
        @test component_states(ps) == 0
        @test component_internals(ps) == 1
        @test component_guards(ps) == 7
        @test guard_directions(ps) == (1, 1, 1, 1, 1, 1, 0)
        @test is_linear(ps)
        @test initial_states(ps) == Float64[]
        # 처음 모드는 (c 2, zone 2, speed 1)이다: 10 2 + 3 = 23. initial_engaged이면 c 0이다: 21.
        @test initial_mode(ps) == 23
        @test initial_mode(FrictionDogClutch(; initial_engaged=true)) == 21

        conserving = FrictionDogClutch(; shift_linkage=:conserving, initial_position_m=0.002)
        @test conserving isa FrictionDogClutch{:conserving}
        @test conserving isa FrictionClutch
        @test port_domains(conserving) == (MechanicalRotational, MechanicalRotational, MechanicalTranslational)
        @test component_inputs(conserving) == 0
        @test component_outputs(conserving) == 1
        @test component_states(conserving) == 1
        @test component_internals(conserving) == 1
        @test component_guards(conserving) == 7
        @test guard_directions(conserving) == (1, 1, 1, 1, 1, 1, 0)
        @test is_linear(conserving)
        @test initial_states(conserving) == [0.002]
        # 처음 모드는 u(0) = dir X(0)의 zone이다.
        for (initial_position_m, expected_mode) in ((0.0, 23), (0.004, 33), (0.008, 43), (0.013, 43))
            clutch = FrictionDogClutch(; shift_linkage=:conserving, initial_position_m)
            @test initial_mode(clutch) == expected_mode
        end
        @test initial_mode(FrictionDogClutch(; shift_linkage=:conserving, back_stop=false)) == 23
        @test initial_mode(FrictionDogClutch(; shift_linkage=:conserving, direction=:negative,
            initial_position_m=-0.008)) == 43
        @test initial_mode(FrictionDogClutch(; shift_linkage=:conserving, initial_engaged=true,
            initial_position_m=0.008)) == 41

        # zone 판정: 앞 멈춤 (zone 5)은 처음 위치로 만들 수 없으므로 (처음 위치는 gap + h까지) 판정 함수로 확인한다.
        zone_of = NuriNetwork.friction_dog_zone_of
        @test zone_of(conserving, -0.001) == 1
        @test zone_of(conserving, 0.0) == 2
        @test zone_of(conserving, 0.003) == 2
        @test zone_of(conserving, 0.004) == 3
        @test zone_of(conserving, 0.006) == 4
        @test zone_of(conserving, 0.013) == 4
        @test zone_of(conserving, 0.0131) == 5
        @test zone_of(FrictionDogClutch(; shift_linkage=:conserving, back_stop=false), -0.001) == 2
        @test zone_of(ps, -0.001) == 2

        # 모드 인코드와 디코드: mode = 10 l + (c + 1), l = zone + 5 (speed − 1).
        @test NuriNetwork.friction_dog_mode(-1, 5, 3) == 150
        @test NuriNetwork.friction_dog_mode(3, 1, 2) == 64
        @test NuriNetwork.friction_dog_mode(0, 4, 1) == 41
        @test NuriNetwork.friction_dog_mode_parts(150) == (-1, 5, 3)
        @test NuriNetwork.friction_dog_mode_parts(64) == (3, 1, 2)
        @test NuriNetwork.friction_dog_mode_parts(41) == (0, 4, 1)
        for clutch_mode in (-1, 0, 1, 2, 3), zone in 1:5, speed in 1:3
            mode = NuriNetwork.friction_dog_mode(clutch_mode, zone, speed)
            @test NuriNetwork.friction_dog_mode_parts(mode) == (clutch_mode, zone, speed)
        end
    end

    @testset "2. 매개변수 검사" begin
        @test_throws ArgumentError FrictionDogClutch(; max_torque_N_m=0)
        @test_throws ArgumentError FrictionDogClutch(; max_torque_N_m=-1)
        @test_throws ArgumentError FrictionDogClutch(; max_torque_N_m=Inf)
        @test_throws ArgumentError FrictionDogClutch(; max_torque_N_m=NaN)
        @test_throws ArgumentError FrictionDogClutch(; mean_radius_m=0)
        @test_throws ArgumentError FrictionDogClutch(; ring_hub_gap_m=0)
        @test_throws ArgumentError FrictionDogClutch(; tooth_height_m=0)
        @test_throws ArgumentError FrictionDogClutch(; engagement_overlap_m=0)
        @test_throws ArgumentError FrictionDogClutch(; engagement_overlap_m=0.01)
        @test_throws ArgumentError FrictionDogClutch(; engagement_overlap_m=0.012)
        @test_throws ArgumentError("shift_linkage must be :ps or :conserving") FrictionDogClutch(; shift_linkage=:foo)
        @test_throws ArgumentError FrictionDogClutch(; initial_engaged=1)

        # conserving만 검사하는 매개변수다.
        @test_throws ArgumentError FrictionDogClutch(; shift_linkage=:conserving, stop_stiffness_N_m=0)
        @test_throws ArgumentError FrictionDogClutch(; shift_linkage=:conserving, stop_damping_N_s_m=0)
        @test_throws ArgumentError FrictionDogClutch(; shift_linkage=:conserving, stop_damping_N_s_m=-1)
        @test_throws ArgumentError FrictionDogClutch(; shift_linkage=:conserving, linkage_viscous_N_s_m=-1)
        @test_throws ArgumentError FrictionDogClutch(; shift_linkage=:conserving, engagement_speed_rad_s=0)
        @test_throws ArgumentError FrictionDogClutch(; shift_linkage=:conserving, engagement_speed_rad_s=-1)
        @test_throws ArgumentError FrictionDogClutch(; shift_linkage=:conserving, engagement_speed_rad_s=NaN)
        @test_throws ArgumentError FrictionDogClutch(; shift_linkage=:conserving, initial_position_m=-0.001)
        @test_throws ArgumentError FrictionDogClutch(; shift_linkage=:conserving, initial_position_m=0.0131)
        @test_throws ArgumentError FrictionDogClutch(; shift_linkage=:conserving, back_stop=false,
            initial_position_m=-0.001)
        @test_throws ArgumentError FrictionDogClutch(; shift_linkage=:conserving, direction=:negative,
            initial_position_m=0.005)
        @test_throws ArgumentError FrictionDogClutch(; shift_linkage=:conserving, direction=:up)
        @test_throws ArgumentError FrictionDogClutch(; shift_linkage=:conserving, back_stop=1)

        # 오류가 아닌 것.
        @test FrictionDogClutch(; stop_stiffness_N_m=0, stop_damping_N_s_m=0) isa FrictionDogClutch{:ps}
        @test FrictionDogClutch(; shift_linkage=:conserving, linkage_viscous_N_s_m=0) isa FrictionDogClutch
        @test FrictionDogClutch(; shift_linkage=:conserving, engagement_speed_rad_s=Inf) isa FrictionDogClutch
        @test FrictionDogClutch(; shift_linkage=:conserving, initial_position_m=0.013) isa FrictionDogClutch
        @test FrictionDogClutch(; shift_linkage=:conserving, direction=:negative,
            initial_position_m=-0.008) isa FrictionDogClutch
    end

    @testset "3. PS 해석해" begin
        # G1 (ω_H0 10, z 0.013): λ = 1이라 미끄러지는 토크 1000 N·m로 속도 차 10 − 1500 t가 0이 되는 10/1500 s에 잠긴다.
        clutch = FrictionDogClutch()
        system = friction_ps_probe_system(clutch; hub_velocity_rad_s=10.0, position_signal=(:constant, 0.013))
        result = simulate(system, accurate_method; t_end=0.1, n_steps=20)
        event_times = friction_dog_test_event_times(result)
        @test abs(first(event_times) - 10 / 1500) <= 1e-9
        torque = result.outputs["net"][1, :]
        @test abs(torque[friction_dog_test_record(0.005, 0.005)] - 1000) <= 1e-9
        @test abs(torque[friction_dog_test_record(0.1, 0.005)]) <= 1e-9

        # G2 (ω_H0 10, z 0.0075): λ = 1.5/7이라 T = 1000 1.5/7 [N·m], 잠김 시각은 10 / (1.5 T)다.
        system = friction_ps_probe_system(clutch; hub_velocity_rad_s=10.0, position_signal=(:constant, 0.0075))
        result = simulate(system, accurate_method; t_end=0.1, n_steps=20)
        event_times = friction_dog_test_event_times(result)
        @test abs(first(event_times) - 10 / (1.5 * 1000 * 1.5 / 7)) <= 1e-9
        torque = result.outputs["net"][1, :]
        @test abs(torque[friction_dog_test_record(0.01, 0.005)] - 1000 * 1.5 / 7) <= 1e-9

        # G3 (τ 램프 1000 N·m/s, z 0.0075): 잠긴 채 T = (2/3) τ가 정지 한계 1.1 tK를 넘는 순간 풀린다.
        system = friction_ps_probe_system(clutch; torque_signal=(:ramp, 1000.0), position_signal=(:constant, 0.0075))
        result = simulate(system, accurate_method; t_end=0.5, n_steps=10)
        event_times = friction_dog_test_event_times(result)
        @test abs(first(event_times) - 1.1 * (1000 * 1.5 / 7) * 1.5 / 1000) <= 1e-9
        torque = result.outputs["net"][1, :]
        @test abs(torque[friction_dog_test_record(0.5, 0.05)] - 1000 * 1.5 / 7) <= 1e-9

        # G6 (τ 100, z = 0.0075에서 0.1 s부터 −0.001 m/s): T = 200/3 N·m가 1.1 tK와 같아지는 z_u에서 풀린다.
        system = friction_ps_probe_system(clutch; torque_signal=(:constant, 100.0),
            position_signal=(:late_ramp, 0.0075, -0.001, 0.1))
        result = simulate(system, accurate_method; t_end=1.5, n_steps=15)
        event_times = friction_dog_test_event_times(result)
        release_position_m = 0.006 + 0.007 * (200 / 3) / 1100
        @test abs(first(event_times) - (0.1 + (0.0075 - release_position_m) / 0.001)) <= 1e-8
        # 출력 X는 입력 z를 자르지 않고 그대로 낸다.
        position = result.outputs["net"][2, :]
        for k in 1:16
            time_s = 0.1 * (k - 1)
            expected_position_m = 0.0075
            if time_s > 0.1
                expected_position_m = 0.0075 - 0.001 * (time_s - 0.1)
            end
            @test abs(position[k] - expected_position_m) <= 1e-15
        end
    end

    @testset "4. conserving 해석해" begin
        # conserving 시험 모델의 결과다 (클러치 키워드 clutch_keywords, 시험 모델 키워드 probe_keywords).
        # 기록 간격은 t_end / 20이다.
        function conserving_probe_result(; clutch_keywords=(;), t_end=0.2, probe_keywords...)
            clutch = FrictionDogClutch(; shift_linkage=:conserving, clutch_keywords...)
            system = friction_conserving_probe_system(clutch; probe_keywords...)
            return simulate(system, accurate_method; t_end, n_steps=20)
        end

        # H1: 링 점성 b = 100 N·s/m에서 v = 0.5 (1 − e^(−200 t))이고 앞 멈춤에서 k_t (u − gap − h) = F로 선다.
        result = conserving_probe_result(; first_force_N=50.0)
        outputs = result.outputs["net"]
        record = friction_dog_test_record(0.01, 0.01)
        @test abs(outputs[2, record] - (0.5 * 0.01 - 0.0025 * (1 - exp(-2)))) <= 1e-10
        @test abs(outputs[2, end] - (0.013 + 50 / 1e6)) <= 1e-10
        # 잠긴 뒤 ω_H = ω_R = 10/3 (운동량 보존)이다.
        @test abs(outputs[3, end] - 10 / 3) <= 1e-9
        @test abs(outputs[5, end] - 10 / 3) <= 1e-9

        # H2: 뒤 멈춤에서 k_t u = F로 선다.
        result = conserving_probe_result(; first_force_N=-50.0)
        @test abs(result.outputs["net"][2, end] - (-50 / 1e6)) <= 1e-12

        # H5: 속도 차 10 rad/s가 ω_e 1 rad/s보다 커서 링이 gap에서 막히고, 마찰 한계가 0이라 모든 기록의 T가 0이다.
        result = conserving_probe_result(; clutch_keywords=(engagement_speed_rad_s=1.0,), first_force_N=50.0)
        outputs = result.outputs["net"]
        @test abs(outputs[2, end] - (0.003 + 50 / 1e6)) <= 1e-10
        @test all(iszero, outputs[1, :])

        # H9: 앞 멈춤이 부드러우면 (k_t 1e4, c_t 10) 침투 깊이가 F / k_t = 0.01 m다.
        result = conserving_probe_result(; clutch_keywords=(stop_stiffness_N_m=1e4, stop_damping_N_s_m=10.0),
            first_force_N=100.0, t_end=0.3)
        @test abs(result.outputs["net"][2, end] - 0.023) <= 1e-9

        # 거울: H1을 direction negative, F1 −50으로 돌리면 X는 부호만 반대이고 ω와 T는 같다.
        positive = conserving_probe_result(; first_force_N=50.0).outputs["net"]
        negative = conserving_probe_result(; clutch_keywords=(direction=:negative,), first_force_N=-50.0).outputs["net"]
        @test maximum(abs, negative[2, :] .+ positive[2, :]) <= 1e-12
        for row in (1, 3, 5)
            @test maximum(abs, negative[row, :] .- positive[row, :]) <= 1e-12
        end
    end

    @testset "5. 모드 정리 결함 회귀" begin
        # 시제품의 처음 판은 FC1 BDF rtol 1e-8에서 zone 경계 교차를 잃어 1.5, NDF rtol 1e-6에서 반올림 미끄럼으로 방향을
        # 뒤집어 2.0 틀렸다. 고친 시제품은 2.73e-8과 3.40e-6이다.
        reference = friction_dog_clutch_reference("FC1")
        cases = (
            (BDF(; relative_tolerance=1e-8, absolute_tolerance=1e-11), 1e-7),
            (NDF(; relative_tolerance=1e-6, absolute_tolerance=1e-9), 2e-5),
        )
        for (method, limit) in cases
            result = simulate(build_friction_dog_clutch_system("FC1"), method; t_end=friction_dog_clutch_end_s("FC1"),
                n_steps=FRICTION_DOG_CLUTCH_STEPS)
            error = friction_dog_clutch_relative_error(friction_dog_clutch_outputs(result), reference)
            @test error <= limit
        end
    end

    @testset "6. FC1~FC3 기준해와 사건 수" begin
        # DOPRI5 rtol 1e-10의 B1 한계.
        cases = (("FC1", 4e-11, 11), ("FC2", 2e-10, 15), ("FC3", 2e-9, 7))
        for (name, reference_limit, expected_events) in cases
            result = simulate(build_friction_dog_clutch_system(name), accurate_method;
                t_end=friction_dog_clutch_end_s(name), n_steps=FRICTION_DOG_CLUTCH_STEPS)
            reference_error = friction_dog_clutch_relative_error(friction_dog_clutch_outputs(result),
                friction_dog_clutch_reference(name))
            @test reference_error <= reference_limit
            @test length(result.events) == expected_events
        end
    end

    @testset "7. 희소와 조밀" begin
        for name in FRICTION_DOG_CLUTCH_FIXTURE_MODELS
            dense = simulate(build_friction_dog_clutch_system(name; linear_solver=:dense), accurate_method;
                t_end=friction_dog_clutch_end_s(name), n_steps=FRICTION_DOG_CLUTCH_STEPS)
            sparse = simulate(build_friction_dog_clutch_system(name; linear_solver=:sparse), accurate_method;
                t_end=friction_dog_clutch_end_s(name), n_steps=FRICTION_DOG_CLUTCH_STEPS)
            @test length(sparse.events) == length(dense.events)
            dense_outputs = dense.outputs["net"]
            sparse_outputs = sparse.outputs["net"]
            @test maximum(abs, sparse_outputs - dense_outputs) <= 1e-10 * friction_dog_test_output_scale(dense_outputs)
        end
    end

    @testset "8. Jacobian" begin
        clutch = FrictionDogClutch(; shift_linkage=:conserving)
        blocking_clutch = FrictionDogClutch(; shift_linkage=:conserving, engagement_speed_rad_s=0.1)
        negative_clutch = FrictionDogClutch(; shift_linkage=:conserving, direction=:negative)
        z = [0.7, 0.2, 3e-4, 0.3]
        # (이름, 클러치, (c, zone, speed), X [m]).
        cases = (
            ("c 1, zone 4", clutch, (1, 4, 1), 0.008),
            ("c -1, zone 4", clutch, (-1, 4, 1), 0.008),
            ("c 0, zone 4", clutch, (0, 4, 1), 0.008),
            ("c 2, zone 2", clutch, (2, 2, 1), 0.001),
            ("c 1, zone 1", clutch, (1, 1, 1), -0.001),
            ("c 1, zone 5", clutch, (1, 5, 1), 0.0131),
            ("c 1, zone 3, speed 2", blocking_clutch, (1, 3, 2), 0.004),
            ("c 3, zone 3, speed 1", clutch, (3, 3, 1), 0.004),
            ("negative, c 1, zone 4", negative_clutch, (1, 4, 1), -0.008),
        )
        for (name, component, (clutch_mode, zone, speed), position) in cases
            @testset "$name" begin
                mode = NuriNetwork.friction_dog_mode(clutch_mode, zone, speed)
                _, jacobian = friction_dog_test_evaluation(component, mode, z, [position])
                difference = friction_dog_test_difference_jacobian(component, mode, z, [position])
                @test maximum(abs, jacobian .- difference) <= 1e-6 * max(1.0, maximum(abs, jacobian))
            end
        end
        # 링 점성 b = 100은 항상 있고 멈춤이나 막힘이면 c_t = 1000이 더해진다. 잠김 행은 ω_H − ω_R이다.
        _, jacobian = friction_dog_test_evaluation(clutch, NuriNetwork.friction_dog_mode(1, 4, 1), z, [0.008])
        @test jacobian[3, 3] == 100
        _, jacobian = friction_dog_test_evaluation(clutch, NuriNetwork.friction_dog_mode(1, 5, 1), z, [0.0131])
        @test jacobian[3, 3] == 1100
        _, jacobian = friction_dog_test_evaluation(blocking_clutch, NuriNetwork.friction_dog_mode(1, 3, 2), z,
            [0.004])
        @test jacobian[3, 3] == 1100
        _, jacobian = friction_dog_test_evaluation(clutch, NuriNetwork.friction_dog_mode(0, 4, 1), z, [0.008])
        @test jacobian[4, 1] == 1
        @test jacobian[4, 2] == -1
        @test jacobian[4, 4] == 0
    end

    @testset "9. CLI 예제와 키" begin
        # 예제는 FC2다.
        api_result = simulate(build_friction_dog_clutch_system("FC2"), example_method; t_end=4.0,
            n_steps=FRICTION_DOG_CLUTCH_STEPS)
        @test run_case(load_case(example_path)) == api_result

        # 알 수 없는 model은 오류이고, model이 clutch이면 FrictionDogClutch다.
        @test_throws ArgumentError("unknown Dog Clutch model rigid; available: twomode, backlash, dynamicmodal, clutch") NuriNetwork.network_component_from_params(
            Dict("type" => "dog_clutch", "model" => "rigid"))
        @test NuriNetwork.network_component_from_params(Dict("type" => "dog_clutch", "model" => "clutch")) ==
            FrictionDogClutch()
        # 키는 모델마다 다르다. 열 포트 키는 받지 않는다.
        @test_throws ArgumentError NuriNetwork.network_component_from_params(
            Dict("type" => "dog_clutch", "model" => "clutch", "thermal_port" => "enabled"))
        @test_throws ArgumentError NuriNetwork.network_component_from_params(
            Dict("type" => "dog_clutch", "model" => "clutch", "w_threshold" => 0.4))
        @test_throws ArgumentError NuriNetwork.network_component_from_params(
            Dict("type" => "dog_clutch", "model" => "twomode", "max_torque" => 10.0))
        @test_throws ArgumentError NuriNetwork.network_component_from_params(
            Dict("type" => "dog_clutch", "model" => "clutch", "max_torque" => 0))

        # 모든 키는 API 키워드로 옮겨진다.
        params = Dict("type" => "dog_clutch", "model" => "clutch", "shift_linkage" => "conserving",
            "max_torque" => 10.0, "radius" => 0.07, "ring_hub_gap" => 0.002, "tooth_height" => 0.02,
            "engagement_overlap" => 0.001, "initial_state_engaged" => true, "back_stop" => false,
            "transl_stiffness" => 2e6, "transl_damping" => 2e3, "visc_fric_transl" => 50.0,
            "engagement_velocity" => 3.0, "direction" => "negative", "init_pos" => -0.005)
        @test NuriNetwork.network_component_from_params(params) == FrictionDogClutch(;
            shift_linkage=:conserving, max_torque_N_m=10.0, mean_radius_m=0.07, ring_hub_gap_m=0.002,
            tooth_height_m=0.02, engagement_overlap_m=0.001, initial_engaged=true, back_stop=false,
            stop_stiffness_N_m=2e6, stop_damping_N_s_m=2e3, linkage_viscous_N_s_m=50.0,
            engagement_speed_rad_s=3.0, direction=:negative, initial_position_m=-0.005)
        @test NuriNetwork.network_component_from_params(Dict("type" => "dog_clutch", "model" => "clutch",
            "shift_linkage" => "conserving", "engagement_velocity" => Inf)) ==
            FrictionDogClutch(; shift_linkage=:conserving, engagement_speed_rad_s=Inf)

        # FC1 (PS)은 키를 적은 케이스 글로 API와 같은 결과를 낸다.
        fc1_text = """
        [case]
        name = "fc1"
        solver = "system"

        [simulation]
        t_end = 3.0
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
        inertia = 0.05
        w = 20.0

        [[block.component]]
        name = "jr"
        type = "inertia"
        nodes = ["b"]
        inertia = 0.1

        [[block.component]]
        name = "dh"
        type = "rotational_damper"
        nodes = ["a", "ground"]
        D = 0.05

        [[block.component]]
        name = "dr"
        type = "rotational_damper"
        nodes = ["b", "ground"]
        D = 0.1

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
        nodes = ["h", "b"]
        model = "clutch"
        shift_linkage = "ps"
        max_torque = 10.0
        radius = 0.05
        ring_hub_gap = 0.003
        tooth_height = 0.01
        engagement_overlap = 0.003
        initial_state_engaged = false

        [[block]]
        name = "tau"
        type = "sum"
        signs = [1, 1]

        [[block]]
        name = "tau_1"
        type = "step"
        t_step = 1.505
        before = 0.0
        after = 12.0
        zero_crossing = true

        [[block]]
        name = "tau_2"
        type = "step"
        t_step = 1.805
        before = 0.0
        after = -12.0
        zero_crossing = true

        [[block]]
        name = "z"
        type = "sum"
        signs = [1, 1, 1]

        [[block]]
        name = "z_1"
        type = "ramp"
        slope = 0.01
        start_time = 0.0

        [[block]]
        name = "z_2"
        type = "ramp"
        slope = -0.01
        start_time = 1.0

        [[block]]
        name = "z_3"
        type = "ramp"
        slope = -0.01
        start_time = 2.0

        [[connection]]
        from = "tau_1:1"
        to = "tau:1"

        [[connection]]
        from = "tau_2:1"
        to = "tau:2"

        [[connection]]
        from = "z_1:1"
        to = "z:1"

        [[connection]]
        from = "z_2:1"
        to = "z:2"

        [[connection]]
        from = "z_3:1"
        to = "z:3"

        [[connection]]
        from = "tau:1"
        to = "net:1"

        [[connection]]
        from = "z:1"
        to = "net:2"
        """
        fc1_api = simulate(build_friction_dog_clutch_system("FC1"), example_method; t_end=3.0,
            n_steps=FRICTION_DOG_CLUTCH_STEPS)
        @test run_case(friction_dog_test_case_from_text(fc1_text)) == fc1_api

        # FC3 (conserving, direction negative, 처음 잠김)도 같다.
        fc3_text = """
        [case]
        name = "fc3"
        solver = "system"

        [simulation]
        t_end = 1.0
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
        inertia = 0.01

        [[block.component]]
        name = "jr"
        type = "inertia"
        nodes = ["b"]
        inertia = 0.02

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
        model = "clutch"
        shift_linkage = "conserving"
        max_torque = 10.0
        direction = "negative"
        init_pos = -0.008
        initial_state_engaged = true
        back_stop = true
        transl_stiffness = 1e6
        transl_damping = 1e3
        visc_fric_transl = 100.0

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
        amplitude = 8.0
        frequency_angular = $(4pi)

        [[block]]
        name = "f"
        type = "constant"
        value = 0.0

        [[connection]]
        from = "tau:1"
        to = "net:1"

        [[connection]]
        from = "f:1"
        to = "net:2"
        """
        fc3_api = simulate(build_friction_dog_clutch_system("FC3"), example_method; t_end=1.0,
            n_steps=FRICTION_DOG_CLUTCH_STEPS)
        @test run_case(friction_dog_test_case_from_text(fc3_text)) == fc3_api
    end

    @testset "10. 한계 0의 미끄럼" begin
        clutch = FrictionDogClutch(; shift_linkage=:conserving)
        local_view = LocalView([1, 2, 3], 4:4, 1:1, 1:0, 1:1, 1:7)
        guard_values = zeros(7)
        gap_m = clutch.ring_hub_gap_m
        engagement_m = gap_m + clutch.engagement_overlap_m
        front_m = gap_m + clutch.tooth_height_m
        engaged_position_m = (engagement_m + front_m) / 2
        partial_position_m = (gap_m + engagement_m) / 2

        # S = −1 rad/s인 점에서 마찰이 생기기 전에는 미끄럼 감시를 끈다.
        for (zone, position_m) in ((1, -gap_m / 2), (2, gap_m / 2), (3, partial_position_m))
            point = NetworkPoint([2.0, 1.0, 0.0, 0.0], [position_m], Float64[], 0.0)
            for clutch_mode in (1, -1)
                mode = NuriNetwork.friction_dog_mode(clutch_mode, zone, 1)
                guards!(guard_values, clutch, local_view, point, mode)
                @test guard_values[5:7] == [-1.0, -1.0, -1.0]
            end
        end
        engaged_point = NetworkPoint([2.0, 1.0, 0.0, 0.0], [engaged_position_m], Float64[], 0.0)
        for (clutch_mode, expected_guard) in ((1, 1.0), (-1, -1.0))
            mode = NuriNetwork.friction_dog_mode(clutch_mode, 4, 1)
            guards!(guard_values, clutch, local_view, engaged_point, mode)
            @test guard_values[5:7] == [expected_guard, -1.0, -1.0]
        end

        for (slip_rad_s, expected_clutch) in ((-1.0, -1), (1.0, 1), (-1e-12, 0))
            # 감시 2로 결합 경계를 넘을 때 사건 점에서 c를 정한다.
            algebraic = [2.0, 2.0 + slip_rad_s, 0.1, 0.0]
            point = NetworkPoint(algebraic, [engagement_m], Float64[], 0.0)
            partial_mode = NuriNetwork.friction_dog_mode(1, 3, 1)
            @test next_mode(clutch, partial_mode, 2, local_view, point) ==
                NuriNetwork.friction_dog_mode(expected_clutch, 4, 1)

            # zone 맞춤은 경계에 닿거나 여러 경계를 지난 경우에도 같은 규칙을 쓴다.
            @test NuriNetwork.friction_dog_sync_zone(clutch, local_view, point, partial_mode) ==
                NuriNetwork.friction_dog_mode(expected_clutch, 4, 1)
            front_point = NetworkPoint(algebraic, [front_m + gap_m / 2], Float64[], 0.0)
            retracted_mode = NuriNetwork.friction_dog_mode(1, 2, 1)
            @test NuriNetwork.friction_dog_sync_zone(clutch, local_view, front_point, retracted_mode) ==
                NuriNetwork.friction_dog_mode(expected_clutch, 5, 1)
        end
    end
end
