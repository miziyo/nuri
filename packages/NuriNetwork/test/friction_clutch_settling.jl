# 마찰 클러치 모드 정리의 두 결함 (D1: 문턱 감시 함수 4 반복, D2: 반올림 미끄럼 방향 뒤집기)의 회귀를 검증한다.
# 재현 모델은 prototypes/042-event-robustness/repro.jl과 같다.

using NuriODE: BDF, NDF

# D1 재현 모델: 관성 0.05 (a), 0.1 (b), 토크 원천 (a − 기준), 클러치 (a − b), 센서 (a − 기준), 센서 (b − 기준).
# 회로망 입력 순서는 토크 원천 [N·m] (0.5 s에 0에서 1e5로 계단), 클러치 입력 (압력 [Pa] 또는 수직력 [N], 상수)이다.
# 출력 행: 1 = ω_H (a의 속도), 3 = ω_R (b의 속도) [rad/s] (클러치는 출력이 없고 센서는 속도와 각도 두 행이다).
function settling_step_system(clutch, clutch_input)
    network = PhysicalNetwork()
    add_component!(network, "jh", Inertia(; inertia_kg_m2=0.05), "a")
    add_component!(network, "jr", Inertia(; inertia_kg_m2=0.1), "b")
    add_component!(network, "th", ControlledTorqueSource(), "a", "ground")
    add_component!(network, "c", clutch, "a", "b")
    add_component!(network, "sh", RotationalMotionSensor(), "a", "ground")
    add_component!(network, "sr", RotationalMotionSensor(), "b", "ground")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    add_block!(system, "tau", NuriSystem.Step(0.5, 0.0, 1e5; zero_crossing=true))
    add_block!(system, "p", Constant(clutch_input))
    connect!(system, ("tau", 1), ("net", 1))
    connect!(system, ("p", 1), ("net", 2))
    return system
end

# D2 재현 모델: 관성 0.05 (a, 1 rad/s), 0.1 (b, 1 rad/s), 감쇠 0.05 (a − 기준), 0.3 (b − 기준) [N·m·s/rad],
# 토크 원천 (a − 기준), 처음 잠긴 Fundamental Friction Clutch (a − b), 센서 둘. 회로망 입력 순서는
# 토크 원천 [N·m] (0.505 s에 0에서 12로 계단), 클러치 tK = 5, tP = 6, tM = −6 [N·m] (상수)다.
# 출력 행: 1 = 클러치 미끄럼 S = ω_b − ω_a, 2 = 방향 표시 M, 3 = ω_H, 5 = ω_R [rad/s] (센서는 속도와 각도 두 행).
function settling_fundamental_system()
    network = PhysicalNetwork()
    add_component!(network, "jh", Inertia(; inertia_kg_m2=0.05, initial_velocity_rad_s=1.0), "a")
    add_component!(network, "jr", Inertia(; inertia_kg_m2=0.1, initial_velocity_rad_s=1.0), "b")
    add_component!(network, "dh", RotationalDamper(; damping_N_m_s_rad=0.05), "a", "ground")
    add_component!(network, "dr", RotationalDamper(; damping_N_m_s_rad=0.3), "b", "ground")
    add_component!(network, "th", ControlledTorqueSource(), "a", "ground")
    add_component!(network, "c", FundamentalFrictionClutch(; initial_state=:locked), "a", "b")
    add_component!(network, "sh", RotationalMotionSensor(), "a", "ground")
    add_component!(network, "sr", RotationalMotionSensor(), "b", "ground")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    add_block!(system, "tau", NuriSystem.Step(0.505, 0.0, 12.0; zero_crossing=true))
    add_block!(system, "tk", Constant(5.0))
    add_block!(system, "tp", Constant(6.0))
    add_block!(system, "tm", Constant(-6.0))
    connect!(system, ("tau", 1), ("net", 1))
    connect!(system, ("tk", 1), ("net", 2))
    connect!(system, ("tp", 1), ("net", 3))
    connect!(system, ("tm", 1), ("net", 4))
    return system
end

# 두 값의 상대 차이 |a − b| / max(|a|, |b|, 1)이다.
function settling_relative_difference(first_value, second_value)
    scale = max(abs(first_value), abs(second_value), 1.0)
    return abs(first_value - second_value) / scale
end

# 포트 위치량 (ω_1, ω_2) [rad/s], 내부 미지수 τ = 0, 입력 inputs로 국소 점을 만든다.
function settling_point(velocity_1, velocity_2, inputs)
    return NetworkPoint([velocity_1, velocity_2, 0.0], Float64[], inputs, 0.0)
end

@testset "042. 마찰 클러치 모드 정리" begin
    @testset "1. D1: 문턱 입력 클러치가 잠긴 채 정지 한계를 넘는다" begin
        dopri_method = DormandPrince(; relative_tolerance=1e-8, absolute_tolerance=1e-11)
        bdf_method = BDF(; relative_tolerance=1e-8, absolute_tolerance=1e-11)

        dopri_result = simulate(settling_step_system(DiscFrictionClutch(), 2e5), dopri_method;
            t_end=1.0, n_steps=10)
        bdf_result = simulate(settling_step_system(DiscFrictionClutch(), 2e5), bdf_method;
            t_end=1.0, n_steps=10)
        dopri_outputs = dopri_result.outputs["net"]
        bdf_outputs = bdf_result.outputs["net"]
        @test all(isfinite, dopri_outputs)
        @test all(isfinite, bdf_outputs)

        # 두 방법의 끝 ω_H, ω_R이 상대 1e-6 안에서 같다.
        @test settling_relative_difference(dopri_outputs[1, end], bdf_outputs[1, end]) <= 1e-6
        @test settling_relative_difference(dopri_outputs[3, end], bdf_outputs[3, end]) <= 1e-6
        # 0.5 s의 토크 계단 뒤 클러치가 미끄러진다.
        @test abs(dopri_outputs[1, end] - dopri_outputs[3, end]) > 1
        @test abs(bdf_outputs[1, end] - bdf_outputs[3, end]) > 1
    end

    @testset "2. D1: 다른 문턱 입력 클러치" begin
        dopri_method = DormandPrince(; relative_tolerance=1e-8, absolute_tolerance=1e-11)
        # 입력은 수직력 N = 1e4 N (문턱 1 N 위)다. 입력 순서는 토크 원천, 수직력이다.
        loaded_result = simulate(settling_step_system(LoadedContactRotationalFriction(), 1e4), dopri_method;
            t_end=1.0, n_steps=10)
        @test all(isfinite, loaded_result.outputs["net"])
        @test abs(loaded_result.outputs["net"][1, end] - loaded_result.outputs["net"][3, end]) > 1

        cone_result = simulate(settling_step_system(ConeClutch(), 1e4), dopri_method; t_end=1.0, n_steps=10)
        @test all(isfinite, cone_result.outputs["net"])
        @test abs(cone_result.outputs["net"][1, end] - cone_result.outputs["net"][3, end]) > 1
    end

    @testset "3. D2: 잠긴 채 토크 계단으로 풀리는 Fundamental 클러치" begin
        reference_method = DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
        reference_result = simulate(settling_fundamental_system(), reference_method; t_end=1.0, n_steps=10)
        reference_outputs = reference_result.outputs["net"]
        # 토크 계단 뒤 클러치가 미끄러져 S가 크게 벌어진다.
        @test abs(reference_outputs[1, end]) > 1

        method_types = (DormandPrince, BDF, NDF)
        for method_type in method_types
            for rtol in (1e-4, 1e-6, 1e-8, 1e-10)
                method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
                result = simulate(settling_fundamental_system(), method; t_end=1.0, n_steps=10)
                outputs = result.outputs["net"]
                # 행 1 = 미끄럼 S, 행 3 = ω_H, 행 5 = ω_R의 끝 값이 기준 해의 상대 1e-3 안이다.
                for row in (1, 3, 5)
                    difference = settling_relative_difference(outputs[row, end], reference_outputs[row, end])
                    @test difference <= 1e-3
                end
            end
        end
    end

    @testset "4. next_mode와 velocity_reset 직접 검사" begin
        # Fundamental: 입력 tK, tP, tM, 미끄럼 감시 함수 (1)에서 반올림 미끄럼은 방향을 바꾸지 않는다.
        fundamental = FundamentalFrictionClutch()
        fundamental_view = LocalView([1, 2], 3:3, 1:0, 1:3, 1:0, 1:3)
        fundamental_inputs = [5.0, 6.0, -6.0]
        rounding_point = settling_point(1.0, 1.0 + 1e-15, fundamental_inputs)
        real_point = settling_point(1.0, 1.1, fundamental_inputs)
        reverse_rounding_point = settling_point(1.0, 1.0 - 1e-15, fundamental_inputs)
        @test next_mode(fundamental, -1, 1, fundamental_view, rounding_point) == -1
        @test next_mode(fundamental, -1, 1, fundamental_view, real_point) == 1
        @test next_mode(fundamental, 1, 1, fundamental_view, reverse_rounding_point) == 1

        # Disc: 문턱 감시 함수 (4)는 모드를 바꾸지 않고, 반올림 미끄럼의 잠김은 velocity_reset이 맡는다.
        disc = DiscFrictionClutch()
        disc_view = LocalView([1, 2], 3:3, 1:0, 1:1, 1:0, 1:4)
        disc_inputs = [2e5]
        equal_point = settling_point(1.0, 1.0, disc_inputs)
        apart_point = settling_point(1.0, 1.5, disc_inputs)
        @test next_mode(disc, -1, 4, disc_view, equal_point) == -1
        @test next_mode(disc, 1, 4, disc_view, apart_point) == 1
        @test velocity_reset(disc, -1, 4, disc_view, equal_point) == (0, 0.0, nothing)
        @test velocity_reset(disc, -1, 4, disc_view, apart_point) === nothing

        # Cone Clutch (conserving): 묶인 모드 (클러치 1, 연결 2)의 클러치 미끄럼 감시 함수 (3).
        linked = ConeClutch(; shift_linkage=:conserving)
        linked_view = LocalView([1, 2, 3], 4:4, 1:1, 1:0, 1:1, 1:5)
        sliding_mode = NuriNetwork.cone_clutch_mode(1, 2)
        linked_rounding_point = NetworkPoint([1.0, 1.0 + 1e-15, 0.0, 0.0], [0.0], Float64[], 0.0)
        linked_real_point = NetworkPoint([1.0, 0.5, 0.0, 0.0], [0.0], Float64[], 0.0)
        @test next_mode(linked, sliding_mode, 3, linked_view, linked_rounding_point) == sliding_mode
        @test next_mode(linked, sliding_mode, 3, linked_view, linked_real_point) ==
            NuriNetwork.cone_clutch_mode(-1, 2)
    end
end
