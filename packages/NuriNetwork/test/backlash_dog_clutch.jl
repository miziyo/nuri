# Dog Clutch Dynamic with backlash (BacklashDogClutch)의 부품 계약, 매개변수 검사, 토크 법칙, 결합과 출력 X,
# conserving 정적 위치, 큰 걸음과 이빨 번호, Jacobian, Detent 회전 수 고침, 시험 모델 BK1~BK3, 희소·조밀 일치와 CLI를 검증한다.

using NuriODE: BDF, NDF

include(joinpath(REPO, "benchmarks", "backlash_dog_clutch_fixtures.jl"))
using .BacklashDogClutchFixtures

# 시험 모델의 클러치: k 100 N·m/rad, c 1 N·m·s/rad이고 그 밖은 기본값이다. 키워드로 덮어쓴다.
function backlash_probe_clutch(; keywords...)
    return BacklashDogClutch(; stiffness_N_m_rad=100.0, damping_N_m_s_rad=1.0, keywords...)
end

# 기록 시각 time_s [s]의 번호다 (기록 간격 step_s [s], 첫 기록은 t = 0).
backlash_record(time_s, step_s) = round(Int, time_s / step_s) + 1

# 회로망 블록 사건의 시각 [s] 목록이다 (계단과 램프 블록의 사건은 뺀다).
function backlash_network_event_times(result)
    return [event.time_s for event in result.events if event.block == "net"]
end

# 임시 파일에 케이스 TOML을 써서 읽는다.
function backlash_case_from_text(text)
    return mktempdir() do directory
        path = joinpath(directory, "case.toml")
        write(path, text)
        return load_case(path)
    end
end

# 두 출력 행렬의 차이를 상대 한계로 비교하기 위한 최대 크기 max(1, max|값|)이다.
backlash_output_scale(outputs) = max(1.0, maximum(abs, outputs))

# 관성 0.01 kg·m² (ω0 [rad/s]) — 마찰 없는 Rotational Detent (a − 기준), 회전 운동 센서. 2 s를 20칸으로 푼다.
# 회로망 출력은 [ω, θ]다.
function backlash_detent_free_rotation(initial_velocity_rad_s, method)
    network = PhysicalNetwork()
    add_component!(network, "J", Inertia(; inertia_kg_m2=0.01, initial_velocity_rad_s), "a")
    add_component!(network, "detent", RotationalDetent(; viscous_N_m_s_rad=0, friction_ratio=0), "a", "ground")
    add_component!(network, "sens", RotationalMotionSensor(), "a", "ground")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    return simulate(system, method; t_end=2.0, n_steps=20)
end

# 국소 점 z = [ω_H, ω_R, v_S], x = [φ, X]에서 conserving 클러치의 (F, J)를 구한다.
function backlash_local_evaluation(clutch, mode, z, x)
    local_view = LocalView([1, 2, 3], 1:0, 1:2, 1:0, 1:1, 1:7)
    residual = zeros(3)
    jacobian = zeros(3, 3)
    point = NetworkPoint(z, x, Float64[], 0.0)
    evaluate!(residual, jacobian, clutch, local_view, point, mode)
    return residual, jacobian
end

# z에 대한 중앙 차분 Jacobian이다 (간격 1e-7 max(1, |z_i|)).
function backlash_difference_jacobian(clutch, mode, z, x)
    difference = zeros(3, 3)
    for i in 1:3
        step = 1e-7 * max(1.0, abs(z[i]))
        forward = copy(z)
        backward = copy(z)
        forward[i] += step
        backward[i] -= step
        forward_residual, _ = backlash_local_evaluation(clutch, mode, forward, x)
        backward_residual, _ = backlash_local_evaluation(clutch, mode, backward, x)
        difference[:, i] = (forward_residual .- backward_residual) ./ (2 * step)
    end
    return difference
end

@testset "039. Dog Clutch Dynamic with backlash" begin
    accurate_method = DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
    example_method = DormandPrince(; relative_tolerance=1e-8, absolute_tolerance=1e-11)
    example_path = joinpath(REPO, "examples", "system", "backlash_dog_clutch.toml")
    half_backlash = 5 * pi / 180
    tooth_pitch = pi / 3
    degrees = pi / 180

    @testset "1. 부품 인터페이스" begin
        ps = BacklashDogClutch()
        @test ps isa BacklashDogClutch{:ps}
        @test port_domains(ps) == (MechanicalRotational, MechanicalRotational)
        @test component_inputs(ps) == 1
        @test component_outputs(ps) == 1
        @test component_states(ps) == 1
        @test component_internals(ps) == 0
        @test component_guards(ps) == 7
        @test guard_directions(ps) == (1, 1, 1, 1, 1, 1, 1)
        @test is_linear(ps)
        # 처음 모드는 zone 2, region 2, speed 1, sign 1, n 0이다: 2 + 5 (2 − 1) = 7.
        @test initial_mode(ps) == 7
        @test initial_states(ps) == [0.0]
        @test initial_states(BacklashDogClutch(; initial_angle_rad=0.3)) == [0.3]

        conserving = BacklashDogClutch(; shift_linkage=:conserving, initial_angle_rad=0.3, initial_position_m=0.002)
        @test conserving isa BacklashDogClutch{:conserving}
        @test port_domains(conserving) == (MechanicalRotational, MechanicalRotational, MechanicalTranslational)
        @test component_inputs(conserving) == 0
        @test component_outputs(conserving) == 1
        @test component_states(conserving) == 2
        @test component_internals(conserving) == 0
        @test component_guards(conserving) == 7
        @test guard_directions(conserving) == (1, 1, 1, 1, 1, 1, 1)
        @test !is_linear(conserving)
        @test initial_mode(conserving) == 7
        @test initial_states(conserving) == [0.3, 0.002]

        # 모드 인코드와 디코드: mode = zone + 5 (region − 1) + 15 (speed − 1) + 45 (sign − 1) + 90 n.
        @test NuriNetwork.backlash_dog_mode(4, 3, 1, 2, -3) == -211
        @test NuriNetwork.backlash_dog_mode(5, 1, 3, 1, 2) == 215
        @test NuriNetwork.backlash_dog_mode_parts(-211) == (4, 3, 1, 2, -3)
        @test NuriNetwork.backlash_dog_mode_parts(215) == (5, 1, 3, 1, 2)
        for zone in 1:5, region in 1:3, speed in 1:3, sign in 1:2, tooth_index in -3:3
            mode = NuriNetwork.backlash_dog_mode(zone, region, speed, sign, tooth_index)
            @test NuriNetwork.backlash_dog_mode_parts(mode) == (zone, region, speed, sign, tooth_index)
        end
    end

    @testset "2. 매개변수 검사" begin
        @test_throws ArgumentError BacklashDogClutch(; stiffness_N_m_rad=0)
        @test_throws ArgumentError BacklashDogClutch(; damping_N_m_s_rad=0)
        @test_throws ArgumentError BacklashDogClutch(; backlash_rad=0)
        @test_throws ArgumentError BacklashDogClutch(; backlash_rad=pi / 3)
        @test_throws ArgumentError BacklashDogClutch(; backlash_rad=70 * degrees)
        @test_throws ArgumentError BacklashDogClutch(; tooth_count=0)
        @test_throws ArgumentError BacklashDogClutch(; tooth_count=2.5)
        @test_throws ArgumentError BacklashDogClutch(; ring_hub_gap_m=0)
        @test_throws ArgumentError BacklashDogClutch(; tooth_height_m=0)
        @test_throws ArgumentError BacklashDogClutch(; engagement_overlap_m=0)
        @test_throws ArgumentError BacklashDogClutch(; engagement_overlap_m=0.01)
        @test_throws ArgumentError BacklashDogClutch(; engagement_overlap_m=0.012)
        @test_throws ArgumentError BacklashDogClutch(; stiffness_N_m_rad=NaN)
        @test_throws ArgumentError BacklashDogClutch(; stiffness_N_m_rad=Inf)
        @test_throws ArgumentError("shift_linkage must be :ps or :conserving") BacklashDogClutch(; shift_linkage=:foo)
        @test_throws ArgumentError BacklashDogClutch(; direction=:up)
        @test_throws ArgumentError BacklashDogClutch(; back_stop=1)

        # conserving만 검사하는 매개변수다.
        @test_throws ArgumentError BacklashDogClutch(; shift_linkage=:conserving, mean_radius_m=0)
        @test_throws ArgumentError BacklashDogClutch(; shift_linkage=:conserving, tooth_friction_coefficient=0)
        @test_throws ArgumentError BacklashDogClutch(; shift_linkage=:conserving, tooth_friction_coefficient=-0.1)
        @test_throws ArgumentError BacklashDogClutch(; shift_linkage=:conserving, stop_stiffness_N_m=0)
        @test_throws ArgumentError BacklashDogClutch(; shift_linkage=:conserving, stop_damping_N_s_m=0)
        @test_throws ArgumentError BacklashDogClutch(; shift_linkage=:conserving, linkage_viscous_N_s_m=-1)
        @test_throws ArgumentError BacklashDogClutch(; shift_linkage=:conserving, engagement_speed_rad_s=0)
        @test_throws ArgumentError BacklashDogClutch(; shift_linkage=:conserving, engagement_speed_rad_s=-1)
        @test_throws ArgumentError BacklashDogClutch(; shift_linkage=:conserving, engagement_speed_rad_s=NaN)
        @test_throws ArgumentError BacklashDogClutch(; shift_linkage=:conserving, initial_position_m=-0.001)
        @test_throws ArgumentError BacklashDogClutch(; shift_linkage=:conserving, initial_position_m=0.0131)
        @test_throws ArgumentError BacklashDogClutch(; shift_linkage=:conserving, direction=:negative,
            initial_position_m=0.008)

        # 오류가 아닌 것.
        @test BacklashDogClutch(; tooth_count=1) isa BacklashDogClutch
        @test BacklashDogClutch(; mean_radius_m=0, tooth_friction_coefficient=0) isa BacklashDogClutch{:ps}
        @test BacklashDogClutch(; shift_linkage=:conserving, linkage_viscous_N_s_m=0) isa BacklashDogClutch
        @test BacklashDogClutch(; shift_linkage=:conserving, engagement_speed_rad_s=Inf) isa BacklashDogClutch
        @test BacklashDogClutch(; shift_linkage=:conserving, direction=:negative,
            initial_position_m=-0.008) isa BacklashDogClutch
        @test BacklashDogClutch(; shift_linkage=:conserving, initial_position_m=0.013) isa BacklashDogClutch
    end

    @testset "3. PS 토크 법칙" begin
        # PS 시험 모델 (z 0.012 m 상수). 기록 간격 0.5 s (t_end 8, n_steps 16).
        function ps_torque(; omega, initial_angle_rad=0.0)
            clutch = backlash_probe_clutch(; initial_angle_rad)
            system = backlash_ps_probe_system(clutch, (:constant, 0.012), omega)
            return simulate(system, accurate_method; t_end=8.0, n_steps=16).outputs["net"][1, :]
        end
        torque = ps_torque(; omega=0.1)
        @test abs(torque[backlash_record(0.5, 0.5)]) <= 1e-9
        @test abs(torque[backlash_record(1.0, 0.5)] - (100 * (0.1 - half_backlash) + 0.1)) <= 1e-9
        @test abs(torque[backlash_record(6.0, 0.5)] - (100 * (0.6 - tooth_pitch + half_backlash) + 0.1)) <= 1e-9
        @test abs(torque[backlash_record(8.0, 0.5)] - (100 * (0.8 - tooth_pitch + half_backlash) + 0.1)) <= 1e-9

        torque = ps_torque(; omega=-0.1)
        @test abs(torque[backlash_record(1.0, 0.5)] + (100 * (0.1 - half_backlash) + 0.1)) <= 1e-9

        torque = ps_torque(; omega=0.1, initial_angle_rad=3 * degrees)
        @test abs(torque[backlash_record(1.0, 0.5)] - (100 * (0.1 + 3 * degrees - half_backlash) + 0.1)) <= 1e-9
    end

    @testset "4. PS 결합과 출력 X" begin
        # z 램프 0.001 m/s, ω 0.02, 13 s: z = gap + ov = 6 mm가 되는 t = 6에서 결합한다. 기록 간격 1 s.
        system = backlash_ps_probe_system(backlash_probe_clutch(), (:ramp, 0.001), 0.02)
        result = simulate(system, accurate_method; t_end=13.0, n_steps=13)
        @test minimum(abs.(backlash_network_event_times(result) .- 6.0)) <= 1e-9
        torque = result.outputs["net"][1, backlash_record(7.0, 1.0)]
        @test abs(torque - (100 * (0.14 - half_backlash) + 0.02)) <= 1e-9
        # overlap 1 mm이면 z = 4 mm인 t = 4에서 결합한다.
        system = backlash_ps_probe_system(backlash_probe_clutch(; engagement_overlap_m=0.001), (:ramp, 0.001), 0.02)
        result = simulate(system, accurate_method; t_end=13.0, n_steps=13)
        @test minimum(abs.(backlash_network_event_times(result) .- 4.0)) <= 1e-9

        # z 삼각형 (0.001 m/s, 10 s에 꺾임): 6 s에 결합하고 z가 다시 6 mm로 내려오는 14 s에 풀린다.
        system = backlash_ps_probe_system(backlash_probe_clutch(), (:triangle, 0.001, 10.0), 0.02)
        result = simulate(system, accurate_method; t_end=20.0, n_steps=20)
        event_times = backlash_network_event_times(result)
        @test minimum(abs.(event_times .- 6.0)) <= 1e-9
        @test minimum(abs.(event_times .- 14.0)) <= 1e-9
        @test abs(result.outputs["net"][1, backlash_record(15.0, 1.0)]) <= 1e-9

        # 출력 X는 입력 z를 자르지 않고 그대로 낸다.
        for z in (0.02, -0.001)
            system = backlash_ps_probe_system(backlash_probe_clutch(), (:constant, z), 0.0)
            result = simulate(system, accurate_method; t_end=1.0, n_steps=4)
            @test abs(result.outputs["net"][2, end] - z) <= 1e-15
        end
    end

    @testset "5. conserving 정적 위치" begin
        # conserving 시험 모델 (질량 없음)의 0.2 s 끝 값 X [m]이다.
        function static_position(; force_N, omega_rad_s=0.0, t_end=0.2, keywords...)
            clutch = backlash_probe_clutch(; shift_linkage=:conserving, keywords...)
            system = backlash_conserving_probe_system(clutch; force_N, omega_rad_s)
            return simulate(system, accurate_method; t_end, n_steps=4).outputs["net"][2, end]
        end
        @test abs(static_position(; force_N=50.0) - (0.013 + 50 / 1e6)) <= 1e-12
        @test abs(static_position(; force_N=-50.0) - (-50 / 1e6)) <= 1e-12
        # 뒤 멈춤이 없으면 점성 b = 100 N·s/m만 남아 −0.5 m/s로 0.2 s 동안 −0.1 m 간다.
        @test abs(static_position(; force_N=-50.0, back_stop=false) - (-0.1)) <= 1e-12

        # 속도 차 0.1 rad/s가 ω_e 0.05보다 크면 링이 gap에서 막히고, 0.02 rad/s이면 지나간다.
        @test abs(static_position(; force_N=50.0, omega_rad_s=0.1, engagement_speed_rad_s=0.05) -
            (0.003 + 50 / 1e6)) <= 1e-12
        @test abs(static_position(; force_N=50.0, omega_rad_s=0.02, engagement_speed_rad_s=0.05) -
            (0.013 + 50 / 1e6)) <= 1e-12

        # 이빨이 맞지 않으면 (φ0 6°는 데드존 밖) 막히고, 맞으면 (4°) 지나간다. 5 N은 0.05 m/s라 0.5 s가 걸린다.
        @test abs(static_position(; force_N=5.0, t_end=0.5, initial_angle_rad=6 * degrees) -
            (0.003 + 5 / 1e6)) <= 1e-12
        @test abs(static_position(; force_N=5.0, t_end=0.5, initial_angle_rad=4 * degrees) -
            (0.013 + 5 / 1e6)) <= 1e-12

        # 방향이 음이면 X는 반대 방향으로 간다.
        @test abs(static_position(; force_N=-50.0, direction=:negative) - (-(0.013 + 50 / 1e6))) <= 1e-12

        # 처음 결합: X(0) 8 mm에서 시작하면 시작 모드 정리가 zone 2 → 3 → 4로 맞춘다. T = k (φ − δ/2) + c Δω.
        for (direction, initial_position_m) in ((:positive, 0.008), (:negative, -0.008))
            clutch = backlash_probe_clutch(; shift_linkage=:conserving, direction, initial_position_m)
            system = backlash_conserving_probe_system(clutch; omega_rad_s=0.5)
            result = simulate(system, accurate_method; t_end=0.5, n_steps=5)
            @test abs(result.outputs["net"][1, end] - (100 * (0.25 - half_backlash) + 0.5)) <= 1e-9
        end
    end

    @testset "6. 큰 걸음과 이빨 번호" begin
        # 덜컹거림 모델 (G1과 같고 ω_H0 3 rad/s): 첫 사건 (첫 접촉)은 δ/2 / 3 s다.
        # 이빨 번호가 없으면 DOPRI5의 큰 걸음이 영역 반대쪽의 뜀을 넘어 이 접촉을 놓쳤다.
        function rattle_result(method)
            clutch = BacklashDogClutch(; stiffness_N_m_rad=100.0, damping_N_m_s_rad=0.1)
            return simulate(backlash_rattle_system(clutch, 0.012, 3.0), method; t_end=1.0, n_steps=10)
        end
        coarse_method = DormandPrince(; relative_tolerance=1e-6, absolute_tolerance=1e-9)
        coarse = rattle_result(coarse_method)
        first_event_s = minimum(event.time_s for event in coarse.events)
        @test abs(first_event_s - half_backlash / 3) <= 1e-9
        fine = rattle_result(accurate_method)
        @test abs(coarse.outputs["net"][1, end] - fine.outputs["net"][1, end]) <= 1e-3

        # conserving 자유 회전: 풀린 채 각 영역을 따라가지 않으므로 사건이 없다. 관성 0.01 (100 rad/s).
        network = PhysicalNetwork()
        add_component!(network, "jh", Inertia(; inertia_kg_m2=0.01, initial_velocity_rad_s=100.0), "a")
        add_component!(network, "sh", RotationalMotionSensor(), "a", "ground")
        add_component!(network, "dog", backlash_probe_clutch(; shift_linkage=:conserving), "a", "ground", "s")
        add_component!(network, "fs", ControlledForceSource(), "s", "ground")
        system = BlockSystem()
        add_block!(system, "net", NetworkBlock(network))
        add_block!(system, "f", Constant(0.0))
        connect!(system, ("f", 1), ("net", 1))
        result = simulate(system, accurate_method; t_end=1.0, n_steps=10)
        @test isempty(result.events)
        @test abs(result.outputs["net"][1, end] - 100.0) <= 1e-9
    end

    @testset "7. Jacobian" begin
        clutch = backlash_probe_clutch(; shift_linkage=:conserving)
        negative_clutch = backlash_probe_clutch(; shift_linkage=:conserving, direction=:negative)
        # (이름, 클러치, 모드, z = [ω_H, ω_R, v_S], x = [φ, X]). 모드는 (zone, region, speed, sign, n)이다.
        cases = (
            ("a", clutch, NuriNetwork.backlash_dog_mode(4, 3, 1, 1, 0), [0.7, 0.2, 3e-4], [0.2, 0.008]),
            ("b", clutch, NuriNetwork.backlash_dog_mode(4, 1, 1, 2, 1), [0.2, 0.7, -2e-4], [pi / 3 - 0.2, 0.008]),
            ("c", clutch, NuriNetwork.backlash_dog_mode(3, 3, 1, 1, 0), [0.7, 0.2, 1e-3], [0.2, 0.004]),
            ("d", clutch, NuriNetwork.backlash_dog_mode(5, 3, 1, 1, 0), [0.7, 0.2, 5e-4], [0.2, 0.0131]),
            ("e", negative_clutch, NuriNetwork.backlash_dog_mode(4, 3, 1, 1, 0), [0.7, 0.2, -3e-4], [0.2, -0.008]),
        )
        for (name, component, mode, z, x) in cases
            @testset "($name)" begin
                _, jacobian = backlash_local_evaluation(component, mode, z, x)
                difference = backlash_difference_jacobian(component, mode, z, x)
                @test maximum(abs, jacobian .- difference) <= 1e-6 * max(1.0, maximum(abs, jacobian))
            end
        end
        # (a)의 마찰 항: J[3, 1]과 J[3, 2]는 0이 아니고 부호가 반대다 (T가 Δω에 기대는 항).
        _, jacobian = backlash_local_evaluation(clutch, NuriNetwork.backlash_dog_mode(4, 3, 1, 1, 0),
            [0.7, 0.2, 3e-4], [0.2, 0.008])
        @test jacobian[3, 1] != 0
        @test jacobian[3, 2] != 0
        @test sign(jacobian[3, 1]) == -sign(jacobian[3, 2])
    end

    @testset "8. Detent 회전 수 고침" begin
        # 마찰 없는 자유 회전 (보존계)의 사건 수와 각속도는 방법과 허용 오차에 상관없이 같아야 한다.
        for (initial_velocity_rad_s, expected_events) in ((5.0, 21), (50.0, 217))
            reference_method = DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-15)
            reference = backlash_detent_free_rotation(initial_velocity_rad_s, reference_method)
            @test length(reference.events) == expected_events
            reference_speed = reference.outputs["net"][1, :]
            for method_type in (DormandPrince, BDF), rtol in (1e-4, 1e-6)
                method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
                result = backlash_detent_free_rotation(initial_velocity_rad_s, method)
                @test length(result.events) == expected_events
                @test maximum(abs, result.outputs["net"][1, :] .- reference_speed) <= 1e-2
            end
        end

        # 회전 모드는 s + S n (S = 14)이다.
        @test initial_mode(RotationalDetent(; initial_angle_rad=2pi)) == 22
        @test initial_mode(RotationalDetent(; initial_angle_rad=-2pi)) == -6
        rotational = RotationalDetent()
        @test next_mode(rotational, 14, 2) == 15
        @test next_mode(rotational, 1, 1) == 0
        @test next_mode(rotational, 15, 1) == 14
        @test next_mode(rotational, 0, 2) == 1
        # 직선 모드는 구간 번호뿐이다.
        translational = TranslationalDetent()
        @test next_mode(translational, 14, 2) == 1
    end

    @testset "9. BK1~BK3 기준해와 사건 수" begin
        # DOPRI5 rtol 1e-10의 B1 한계.
        cases = (("BK1", 5e-9, 20), ("BK2", 2e-10, 26), ("BK3", 2e-9, 157))
        for (name, reference_limit, expected_events) in cases
            result = simulate(build_backlash_dog_clutch_system(name), accurate_method;
                t_end=backlash_dog_clutch_end_s(name), n_steps=BACKLASH_DOG_CLUTCH_STEPS)
            reference_error = backlash_dog_clutch_relative_error(backlash_dog_clutch_outputs(result),
                backlash_dog_clutch_reference(name))
            @test reference_error <= reference_limit
            @test length(result.events) == expected_events
        end
    end

    @testset "10. 희소와 조밀" begin
        for name in BACKLASH_DOG_CLUTCH_FIXTURE_MODELS
            dense = simulate(build_backlash_dog_clutch_system(name; linear_solver=:dense), accurate_method;
                t_end=backlash_dog_clutch_end_s(name), n_steps=BACKLASH_DOG_CLUTCH_STEPS)
            sparse = simulate(build_backlash_dog_clutch_system(name; linear_solver=:sparse), accurate_method;
                t_end=backlash_dog_clutch_end_s(name), n_steps=BACKLASH_DOG_CLUTCH_STEPS)
            @test length(sparse.events) == length(dense.events)
            dense_outputs = dense.outputs["net"]
            sparse_outputs = sparse.outputs["net"]
            @test maximum(abs, sparse_outputs - dense_outputs) <= 1e-10 * backlash_output_scale(dense_outputs)
        end
    end

    @testset "11. CLI 예제와 키" begin
        # 예제는 BK2다.
        api_result = simulate(build_backlash_dog_clutch_system("BK2"), example_method; t_end=4.0,
            n_steps=BACKLASH_DOG_CLUTCH_STEPS)
        @test run_case(load_case(example_path)) == api_result

        # 알 수 없는 model은 오류이고, model이 없거나 twomode이면 Two-mode DogClutch다.
        @test_throws ArgumentError("unknown Dog Clutch model rigid; available: twomode, backlash, dynamicmodal, clutch") NuriNetwork.network_component_from_params(
            Dict("type" => "dog_clutch", "model" => "rigid"))
        @test NuriNetwork.network_component_from_params(Dict("type" => "dog_clutch")) == DogClutch()
        @test NuriNetwork.network_component_from_params(Dict("type" => "dog_clutch", "model" => "twomode")) ==
            DogClutch()
        # 키는 모델마다 다르다.
        @test_throws ArgumentError NuriNetwork.network_component_from_params(
            Dict("type" => "dog_clutch", "model" => "backlash", "w_threshold" => 0.4))
        @test_throws ArgumentError NuriNetwork.network_component_from_params(
            Dict("type" => "dog_clutch", "model" => "twomode", "clutch_stiffness" => 100.0))
        @test_throws ArgumentError NuriNetwork.network_component_from_params(
            Dict("type" => "dog_clutch", "model" => "backlash", "clutch_stiffness" => 0))

        # Backlash 키 기본값은 API 기본값과 같고, 모든 키는 API 키워드로 옮겨진다.
        @test NuriNetwork.network_component_from_params(Dict("type" => "dog_clutch", "model" => "backlash")) ==
            BacklashDogClutch()
        params = Dict("type" => "dog_clutch", "model" => "backlash", "shift_linkage" => "conserving",
            "clutch_stiffness" => 100.0, "clutch_damping" => 2.0, "clutch_backlash" => 0.1, "n_teeth" => 8,
            "ring_hub_gap" => 0.002, "tooth_height" => 0.02, "engagement_overlap" => 0.001,
            "init_rel_angle" => 0.05, "radius" => 0.07, "fric_coeff" => 0.02, "transl_stiffness" => 2e6,
            "transl_damping" => 2e3, "visc_fric_transl" => 50.0, "back_stop" => false,
            "engagement_velocity" => 3.0, "direction" => "negative", "init_pos" => -0.005)
        @test NuriNetwork.network_component_from_params(params) == BacklashDogClutch(;
            shift_linkage=:conserving, stiffness_N_m_rad=100.0, damping_N_m_s_rad=2.0, backlash_rad=0.1,
            tooth_count=8, ring_hub_gap_m=0.002, tooth_height_m=0.02, engagement_overlap_m=0.001,
            initial_angle_rad=0.05, mean_radius_m=0.07, tooth_friction_coefficient=0.02,
            stop_stiffness_N_m=2e6, stop_damping_N_s_m=2e3, linkage_viscous_N_s_m=50.0, back_stop=false,
            engagement_speed_rad_s=3.0, direction=:negative, initial_position_m=-0.005)
        @test NuriNetwork.network_component_from_params(Dict("type" => "dog_clutch", "model" => "backlash",
            "engagement_velocity" => Inf)) == BacklashDogClutch(; engagement_speed_rad_s=Inf)

        # BK1 (PS)은 모든 키를 적은 케이스 글로 API와 같은 결과를 낸다.
        bk1_text = """
        [case]
        name = "bk1"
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
        inertia = 0.02
        w = 10.0

        [[block.component]]
        name = "jr"
        type = "inertia"
        nodes = ["b"]
        inertia = 0.05

        [[block.component]]
        name = "dr"
        type = "rotational_damper"
        nodes = ["b", "ground"]
        D = 0.2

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
        model = "backlash"
        shift_linkage = "ps"
        clutch_stiffness = 200.0
        clutch_damping = 0.5
        clutch_backlash = $(10 * pi / 180)
        n_teeth = 6
        ring_hub_gap = 0.003
        tooth_height = 0.01
        engagement_overlap = 0.003
        init_rel_angle = 0.0

        [[block]]
        name = "tau"
        type = "constant"
        value = 1.0

        [[block]]
        name = "z"
        type = "sum"
        signs = [1, 1, 1, 1]

        [[block]]
        name = "r1"
        type = "ramp"
        slope = 0.02
        start_time = 0.0

        [[block]]
        name = "r2"
        type = "ramp"
        slope = -0.02
        start_time = 0.6

        [[block]]
        name = "r3"
        type = "ramp"
        slope = -0.02
        start_time = 2.0

        [[block]]
        name = "r4"
        type = "ramp"
        slope = 0.02
        start_time = 2.6

        [[connection]]
        from = "tau:1"
        to = "net:1"

        [[connection]]
        from = "r1:1"
        to = "z:1"

        [[connection]]
        from = "r2:1"
        to = "z:2"

        [[connection]]
        from = "r3:1"
        to = "z:3"

        [[connection]]
        from = "r4:1"
        to = "z:4"

        [[connection]]
        from = "z:1"
        to = "net:2"
        """
        bk1_api = simulate(build_backlash_dog_clutch_system("BK1"), example_method; t_end=3.0,
            n_steps=BACKLASH_DOG_CLUTCH_STEPS)
        @test run_case(backlash_case_from_text(bk1_text)) == bk1_api

        # BK3 (conserving, direction negative, 처음 결합)도 같다.
        bk3_text = """
        [case]
        name = "bk3"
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
        name = "dr"
        type = "rotational_damper"
        nodes = ["b", "ground"]
        D = 0.5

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
        model = "backlash"
        shift_linkage = "conserving"
        clutch_stiffness = 100.0
        clutch_damping = 1.0
        direction = "negative"
        init_pos = -0.008
        fric_coeff = 0.01
        radius = 0.1

        [[block.component]]
        name = "m"
        type = "mass"
        nodes = ["s"]
        mass = 2.0

        [[block.component]]
        name = "fs"
        type = "controlled_force_source"
        nodes = ["s", "ground"]

        [[block]]
        name = "tau"
        type = "sine_wave"
        amplitude = 80.0
        frequency_angular = $(4pi)

        [[block]]
        name = "f"
        type = "constant"
        value = -20.0

        [[connection]]
        from = "tau:1"
        to = "net:1"

        [[connection]]
        from = "f:1"
        to = "net:2"
        """
        bk3_api = simulate(build_backlash_dog_clutch_system("BK3"), example_method; t_end=1.0,
            n_steps=BACKLASH_DOG_CLUTCH_STEPS)
        @test run_case(backlash_case_from_text(bk3_text)) == bk3_api
    end
end
