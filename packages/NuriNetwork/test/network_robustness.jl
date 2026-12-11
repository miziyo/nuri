# 044 회로망 풀이 견고성을 검증한다: 비선형 회로망의 종속 상태 (A), 겹친 잠김 (B), 묶인 포트의 충격량 되맞춤 (C),
# detent Newton 걸음 제한 (D), cone 뒤 멈춤 반올림 진입 (E). 시험 모델은 prototypes/044-network-robustness/repro.jl과
# prototypes/046-synchronizer/sy_nuri.jl의 모델이다.

using NuriODE: BDF, NDF

# R1: 잠긴 Fundamental 클러치 (한계 1e6 N·m)로 묶인 관성 둘 (0.05, 0.1 kg·m²)과 RotationalDetent (a − 기준, 비선형),
# 토크 원천 2 sin(10 t) N·m. locked_pair가 false이면 관성 0.15 kg·m² 하나와 같은 detent다.
function robust_r1_system(locked_pair)
    network = PhysicalNetwork()
    add_component!(network, "sa", RotationalMotionSensor(), "a", "ground")
    if locked_pair
        add_component!(network, "ja", Inertia(; inertia_kg_m2=0.05, initial_velocity_rad_s=1.0), "a")
        add_component!(network, "jb", Inertia(; inertia_kg_m2=0.1, initial_velocity_rad_s=1.0), "b")
        add_component!(network, "c", FundamentalFrictionClutch(; initial_state=:locked), "a", "b")
    else
        add_component!(network, "ja", Inertia(; inertia_kg_m2=0.15, initial_velocity_rad_s=1.0), "a")
    end
    add_component!(network, "det", RotationalDetent(), "a", "ground")
    add_component!(network, "ts", ControlledTorqueSource(), "a", "ground")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    add_block!(system, "tau", SineWave(; amplitude=2.0, angular_frequency_rad_s=10.0))
    if locked_pair
        # 클러치 입력 세 개: 미끄럼 한계 tK, 정지 한계 tP, tM.
        clutch_limits = [1e6, 1e6, -1e6]
        for index in eachindex(clutch_limits)
            add_block!(system, "limit$index", Constant(clutch_limits[index]))
            connect!(system, ("limit$index", 1), ("net", index))
        end
        connect!(system, ("tau", 1), ("net", 4))
    else
        connect!(system, ("tau", 1), ("net", 1))
    end
    return system
end

# R2: Logic-Controlled 클러치 둘 (tK 10, tP 12 N·m와 tK 15, tP 18 N·m)이 병렬이고 처음 잠김이다.
# 관성 0.05 (a, 5 rad/s), 0.1 kg·m² (b, 5 rad/s), 감쇠 0.3 N·m·s/rad (b − 기준), 0.2 s에 토크 계단 torque_N_m (a).
function robust_r2_system(torque_N_m)
    network = PhysicalNetwork()
    add_component!(network, "sa", RotationalMotionSensor(), "a", "ground")
    add_component!(network, "sb", RotationalMotionSensor(), "b", "ground")
    add_component!(network, "ja", Inertia(; inertia_kg_m2=0.05, initial_velocity_rad_s=5.0), "a")
    add_component!(network, "jb", Inertia(; inertia_kg_m2=0.1, initial_velocity_rad_s=5.0), "b")
    add_component!(network, "db", RotationalDamper(; damping_N_m_s_rad=0.3), "b", "ground")
    add_component!(network, "c1", LogicControlledClutch(; kinetic_torque_N_m=10, static_torque_N_m=12,
        initial_state=:locked), "a", "b")
    add_component!(network, "c2", LogicControlledClutch(; kinetic_torque_N_m=15, static_torque_N_m=18,
        initial_state=:locked), "a", "b")
    add_component!(network, "ts", ControlledTorqueSource(), "a", "ground")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    add_block!(system, "enable", Constant(1.0))
    add_block!(system, "tau", NuriSystem.Step(0.2, 0.0, torque_N_m; zero_crossing=true))
    connect!(system, ("enable", 1), ("net", 1))
    connect!(system, ("enable", 1), ("net", 2))
    connect!(system, ("tau", 1), ("net", 3))
    return system
end

# R3: 미끄러지는 Fundamental 클러치 둘 (tK 2, tP 3 N·m와 tK 1, tP 1.5 N·m)이 병렬이고
# 관성 0.05 (a, 10 rad/s), 0.1 kg·m² (b, 0), 감쇠 0.3 N·m·s/rad (b − 기준)이다.
# 미끄럼이 0이 되는 순간 둘이 함께 잠긴다. pair가 false이면 한계를 더한 클러치 하나 (tK 3, tP 4.5 N·m)다.
function robust_r3_system(pair)
    network = PhysicalNetwork()
    add_component!(network, "sa", RotationalMotionSensor(), "a", "ground")
    add_component!(network, "sb", RotationalMotionSensor(), "b", "ground")
    add_component!(network, "ja", Inertia(; inertia_kg_m2=0.05, initial_velocity_rad_s=10.0), "a")
    add_component!(network, "jb", Inertia(; inertia_kg_m2=0.1), "b")
    add_component!(network, "db", RotationalDamper(; damping_N_m_s_rad=0.3), "b", "ground")
    if pair
        kinetic_limits = [2.0, 1.0]
        static_limits = [3.0, 1.5]
    else
        kinetic_limits = [3.0]
        static_limits = [4.5]
    end
    for index in eachindex(kinetic_limits)
        add_component!(network, "c$index", FundamentalFrictionClutch(), "a", "b")
    end
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    input = 1
    for index in eachindex(kinetic_limits)
        add_block!(system, "tk$index", Constant(kinetic_limits[index]))
        connect!(system, ("tk$index", 1), ("net", input))
        input += 1
        add_block!(system, "tp$index", Constant(static_limits[index]))
        connect!(system, ("tp$index", 1), ("net", input))
        input += 1
        add_block!(system, "tm$index", Constant(-static_limits[index]))
        connect!(system, ("tm$index", 1), ("net", input))
        input += 1
    end
    return system
end

# R5: 저항 Ra만으로 이어진 마디 a, b (땅에 연결되지 않음). 전위가 정해지지 않아 오류여야 한다.
function robust_r5_system()
    network = PhysicalNetwork()
    add_component!(network, "V", DCVoltageSource(), "s", "ground")
    add_component!(network, "R0", Resistor(), "s", "ground")
    add_component!(network, "Ra", Resistor(), "a", "b")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    return system
end

# Synchronizer의 dog 모델 (clutch, backlash, dynamicmodal)에 맞는 Dog Clutch 부품. Synchronizer 기본 매개변수다.
function synchronizer_dog(model)
    common = (; shift_linkage=:conserving, ring_hub_gap_m=0.005, tooth_height_m=0.01, engagement_overlap_m=0.003,
        back_stop=true, stop_stiffness_N_m=1e6, stop_damping_N_s_m=1e3, linkage_viscous_N_s_m=100.0)
    if model == "clutch"
        return FrictionDogClutch(; common..., max_torque_N_m=1000.0, mean_radius_m=0.05)
    elseif model == "backlash"
        return BacklashDogClutch(; common...)
    end
    return ModalDogClutch(; ring_hub_gap_m=0.005, tooth_height_m=0.01, engagement_overlap_m=0.003, back_stop=true,
        engaged_viscous_N_s_m=100.0)
end

# 중심 매듭 (0)이 없는 12점 표의 TranslationalDetent다. 위치는 노치 폭 3 mm의 비율이고 힘은 peak 500 N의 비율이다.
function synchronizer_detent()
    ratios = [-1, -5 / 6, -2 / 3, -1 / 2, -1 / 3, -1 / 6, 1 / 6, 1 / 3, 1 / 2, 2 / 3, 5 / 6, 1]
    values = [0, -0.25, -0.75, -1, -0.75, -0.25, 0.25, 0.75, 1, 0.75, 0.25, 0]
    return TranslationalDetent(; parameterization=:tlu, relative_positions_m=ratios .* 0.0015,
        forces_N=values .* 500.0, interpolation=:linear)
end

# R4: Synchronizer 손 조립. dog (h, r, s), cone (r, h, sc), detent (s − sc), 질량 1 kg (s).
# 하중은 램프 800 N/s (0 s) + 램프 −800 N/s (0.9 s) + 계단 −1500 N (2 s)이다.
function synchronizer_system(model)
    network = PhysicalNetwork()
    add_component!(network, "sh", RotationalMotionSensor(), "h", "ground")
    add_component!(network, "sr", RotationalMotionSensor(), "r", "ground")
    add_component!(network, "jh", Inertia(; inertia_kg_m2=0.05, initial_velocity_rad_s=20.0), "h")
    add_component!(network, "jr", Inertia(; inertia_kg_m2=0.1), "r")
    add_component!(network, "dh", RotationalDamper(; damping_N_m_s_rad=0.05), "h", "ground")
    add_component!(network, "dr", RotationalDamper(; damping_N_m_s_rad=0.3), "r", "ground")
    add_component!(network, "dog", synchronizer_dog(model), "h", "r", "s")
    add_component!(network, "cone", ConeClutch(; shift_linkage=:conserving, ring_hub_gap_m=0.003,
        linkage_viscous_N_s_m=0.0), "r", "h", "sc")
    add_component!(network, "det", synchronizer_detent(), "s", "sc")
    add_component!(network, "m", Mass(; mass_kg=1.0), "s")
    add_component!(network, "fs", ControlledForceSource(), "s", "ground")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    add_block!(system, "f", NuriSystem.Sum(ones(3)))
    add_block!(system, "f_1", NuriSystem.Ramp(; slope=800.0, start_time_s=0.0))
    add_block!(system, "f_2", NuriSystem.Ramp(; slope=-800.0, start_time_s=0.9))
    add_block!(system, "f_3", NuriSystem.Step(2.0, 0.0, -1500.0; zero_crossing=true))
    for index in 1:3
        connect!(system, ("f_$index", 1), ("f", index))
    end
    connect!(system, ("f", 1), ("net", 1))
    return system
end

# 병렬 dog와 cone (선형): 관성 0.05 (h, 5 rad/s), 0.1 kg·m² (r, 5 rad/s) 사이에 FrictionDogClutch (H = h, R = r)와
# ConeClutch (B = r, F = h)가 병렬이다. 질량 1 kg (s, 힘 100 N), 질량 0.1 kg (sc, 힘 300 N), 감쇠 0.3 N·m·s/rad (r − 기준).
function robust_parallel_dog_cone_system()
    network = PhysicalNetwork()
    add_component!(network, "sh", RotationalMotionSensor(), "h", "ground")
    add_component!(network, "sr", RotationalMotionSensor(), "r", "ground")
    add_component!(network, "jh", Inertia(; inertia_kg_m2=0.05, initial_velocity_rad_s=5.0), "h")
    add_component!(network, "jr", Inertia(; inertia_kg_m2=0.1, initial_velocity_rad_s=5.0), "r")
    add_component!(network, "dr", RotationalDamper(; damping_N_m_s_rad=0.3), "r", "ground")
    dog = FrictionDogClutch(; shift_linkage=:conserving, ring_hub_gap_m=0.005, initial_engaged=true,
        initial_position_m=0.0145)
    add_component!(network, "dog", dog, "h", "r", "s")
    cone = ConeClutch(; shift_linkage=:conserving, initial_state=:locked, initial_position_m=0.0035,
        linkage_viscous_N_s_m=0.0)
    add_component!(network, "cone", cone, "r", "h", "sc")
    add_component!(network, "m", Mass(; mass_kg=1.0), "s")
    add_component!(network, "mc", Mass(; mass_kg=0.1), "sc")
    add_component!(network, "fs", ControlledForceSource(), "s", "ground")
    add_component!(network, "fc", ControlledForceSource(), "sc", "ground")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    add_block!(system, "force_s", Constant(100.0))
    add_block!(system, "force_sc", Constant(300.0))
    connect!(system, ("force_s", 1), ("net", 1))
    connect!(system, ("force_sc", 1), ("net", 2))
    return system
end

# Double-Sided Synchronizer의 dog 모델. direction이 :negative이면 A쪽, :positive이면 B쪽이다.
# back_stop 없음, 연결 점성 50 N·s/m (Simscape의 viscous friction / 2). dynamicmodal의 점성은 그대로다.
function double_sided_dog(model, direction)
    common = (; shift_linkage=:conserving, ring_hub_gap_m=0.005, tooth_height_m=0.01, engagement_overlap_m=0.003,
        back_stop=false, stop_stiffness_N_m=1e6, stop_damping_N_s_m=1e3, linkage_viscous_N_s_m=50.0, direction)
    if model == "clutch"
        return FrictionDogClutch(; common..., max_torque_N_m=1000.0, mean_radius_m=0.05)
    elseif model == "backlash"
        return BacklashDogClutch(; common...)
    end
    return ModalDogClutch(; ring_hub_gap_m=0.005, tooth_height_m=0.01, engagement_overlap_m=0.003, back_stop=false,
        engaged_viscous_N_s_m=100.0, direction)
end

# 중심 매듭 (0)을 뺀 12점 표의 TranslationalDetent다. 위치는 노치 폭 3 mm의 비율이고 힘은 peak 500 N의 비율이다.
function double_sided_detent(initial_position_m=0.0)
    ratios = [-1, -5 / 6, -2 / 3, -1 / 2, -1 / 3, -1 / 6, 1 / 6, 1 / 3, 1 / 2, 2 / 3, 5 / 6, 1]
    values = [0, -0.25, -0.75, -1, -0.75, -0.25, 0.25, 0.75, 1, 0.75, 0.25, 0]
    return TranslationalDetent(; parameterization=:tlu, relative_positions_m=ratios .* 0.0015,
        forces_N=values .* 500.0, interpolation=:linear, initial_position_m)
end

# C 문턱: Double-Sided Synchronizer 손 조립. dog A, dog B, cone A, cone B, detent (s − sc), 질량 1 kg (s)이다.
# 관성 0.05 (ha, 20 rad/s), 0.05 (hb, −10 rad/s), 0.1 kg·m² (r)이다. 출력 행 1은 ω_HA다.
# 하중은 램프 800 N/s (0 s) + 램프 −800 N/s (0.9 s) + 계단 −1500 N (1.5 s) + 계단 780 N (2.5 s)이다.
function double_sided_system(model)
    network = PhysicalNetwork()
    add_component!(network, "sa", RotationalMotionSensor(), "ha", "ground")
    add_component!(network, "sr", RotationalMotionSensor(), "r", "ground")
    add_component!(network, "sb", RotationalMotionSensor(), "hb", "ground")
    add_component!(network, "ja", Inertia(; inertia_kg_m2=0.05, initial_velocity_rad_s=20.0), "ha")
    add_component!(network, "jb", Inertia(; inertia_kg_m2=0.05, initial_velocity_rad_s=-10.0), "hb")
    add_component!(network, "jr", Inertia(; inertia_kg_m2=0.1), "r")
    add_component!(network, "da", RotationalDamper(; damping_N_m_s_rad=0.05), "ha", "ground")
    add_component!(network, "db", RotationalDamper(; damping_N_m_s_rad=0.05), "hb", "ground")
    add_component!(network, "dr", RotationalDamper(; damping_N_m_s_rad=0.3), "r", "ground")
    add_component!(network, "dog_a", double_sided_dog(model, :negative), "ha", "r", "s")
    add_component!(network, "dog_b", double_sided_dog(model, :positive), "hb", "r", "s")
    add_component!(network, "cone_a", ConeClutch(; shift_linkage=:conserving, ring_hub_gap_m=0.003, back_stop=false,
        linkage_viscous_N_s_m=0.0, direction=:negative), "r", "ha", "sc")
    add_component!(network, "cone_b", ConeClutch(; shift_linkage=:conserving, ring_hub_gap_m=0.003, back_stop=false,
        linkage_viscous_N_s_m=0.0, direction=:positive), "r", "hb", "sc")
    add_component!(network, "det", double_sided_detent(), "s", "sc")
    add_component!(network, "m", Mass(; mass_kg=1.0), "s")
    add_component!(network, "fs", ControlledForceSource(), "s", "ground")
    add_component!(network, "ms", TranslationalMotionSensor(), "s", "ground")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    add_block!(system, "f", NuriSystem.Sum(ones(4)))
    add_block!(system, "f_1", NuriSystem.Ramp(; slope=800.0, start_time_s=0.0))
    add_block!(system, "f_2", NuriSystem.Ramp(; slope=-800.0, start_time_s=0.9))
    add_block!(system, "f_3", NuriSystem.Step(1.5, 0.0, -1500.0; zero_crossing=true))
    add_block!(system, "f_4", NuriSystem.Step(2.5, 0.0, 780.0; zero_crossing=true))
    for index in 1:4
        connect!(system, ("f_$index", 1), ("f", index))
    end
    connect!(system, ("f", 1), ("net", 1))
    return system
end

@testset "044. 회로망 풀이 견고성" begin
    @testset "1. R1: 비선형 회로망의 종속 상태 (A)" begin
        accurate_methods = [
            NDF(; relative_tolerance=1e-10, absolute_tolerance=1e-13),
            DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-13)]
        for method in accurate_methods
            pair = simulate(robust_r1_system(true), method; t_end=2.0, n_steps=20).outputs["net"]
            single = simulate(robust_r1_system(false), method; t_end=2.0, n_steps=20).outputs["net"]
            @test size(pair, 2) == 21
            relative_difference = maximum(abs.(pair[1, :] .- single[1, :])) / maximum(abs, single[1, :])
            @test relative_difference <= 1e-8
        end
    end

    @testset "2. R2: 병렬 잠김의 토크 균등 분배 (B)" begin
        method = NDF(; relative_tolerance=1e-9, absolute_tolerance=1e-12)
        # Simscape double_lock.m의 끝 값 (ω_A, ω_B) [rad/s].
        simscape_ends = [(20.0, 53.883575, 53.883575), (30.0, 81.2326311, 80.1210118), (60.0, 563.3516, 76.0775526)]
        for (torque_N_m, expected_a, expected_b) in simscape_ends
            y = simulate(robust_r2_system(torque_N_m), method; t_end=1.0, n_steps=10).outputs["net"]
            velocity_a = y[1, end]
            velocity_b = y[3, end]
            @test abs(velocity_a - expected_a) <= 1e-6 * abs(expected_a)
            @test abs(velocity_b - expected_b) <= 1e-6 * abs(expected_b)
            if torque_N_m == 20.0
                # 둘 다 잠긴 채이면 ω_A = ω_B다.
                @test abs(velocity_a - velocity_b) <= 1e-12 * max(1.0, abs(velocity_a))
            end
        end
    end

    @testset "3. R3: 동시에 잠기는 클러치 둘 (B, C)" begin
        accurate_methods = [
            NDF(; relative_tolerance=1e-10, absolute_tolerance=1e-13),
            DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-13),
            BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-13)]
        for method in accurate_methods
            pair = simulate(robust_r3_system(true), method; t_end=1.0, n_steps=10).outputs["net"]
            single = simulate(robust_r3_system(false), method; t_end=1.0, n_steps=10).outputs["net"]
            # 행 1은 ω_A, 행 3은 ω_B다.
            @test maximum(abs.(pair[1, :] .- single[1, :])) <= 1e-12
            @test maximum(abs.(pair[3, :] .- single[3, :])) <= 1e-12
        end
    end

    @testset "4. R4: Synchronizer 손 조립 (A~E)" begin
        method = NDF(; relative_tolerance=1e-8, absolute_tolerance=1e-11)
        # Simscape 끝 값 (ω_H, ω_R) [rad/s].
        simscape_ends = [("clutch", 0.0259716893, 0.00354979956), ("backlash", 0.0144185845, 0.00454571568),
            ("dynamicmodal", 0.0258236113, 0.003532848)]
        for (model, expected_h, expected_r) in simscape_ends
            @testset "$model" begin
                y = simulate(synchronizer_system(model), method; t_end=3.0, n_steps=3000).outputs["net"]
                @test size(y, 2) == 3001
                @test abs(y[1, end] - expected_h) <= 1e-5 * abs(expected_h)
                @test abs(y[3, end] - expected_r) <= 1e-5 * abs(expected_r)
            end
        end
    end

    @testset "5. R5: 땅에 연결되지 않은 섬은 오류" begin
        exception = try
            simulate(robust_r5_system(), BDF(); t_end=1e-3, n_steps=5)
            nothing
        catch caught
            caught
        end
        @test exception isa ArgumentError
        message = ""
        if exception isa ArgumentError
            message = exception.msg
        end
        @test occursin("singular network equations", message)
    end

    @testset "6. 병렬 dog와 cone (선형)" begin
        method = NDF(; relative_tolerance=1e-8, absolute_tolerance=1e-11)
        y = simulate(robust_parallel_dog_cone_system(), method; t_end=0.5, n_steps=10).outputs["net"]
        velocity_h = y[1, end]
        velocity_r = y[3, end]
        @test abs(velocity_h - velocity_r) <= 1e-12 * max(1.0, abs(velocity_h))
    end

    @testset "7. A 검사: 제약이 대수 미지수에 기대면 오류" begin
        network = PhysicalNetwork()
        add_component!(network, "V", DCVoltageSource(), "a", "ground")
        add_component!(network, "R", Resistor(), "a", "ground")
        block = NetworkBlock(network)
        work = NuriSystem.simulation_internal_state(block)
        left_null = reshape([1.0, -1.0] ./ sqrt(2.0), 2, 1)
        # Wᵀ J = [1/√2, 2/√2]는 0이 아니다.
        dependent_jacobian = [1.0 0.0; 0.0 2.0]
        @test_throws ArgumentError(
            "dependent states whose constraint depends on algebraic unknowns are not supported (t = 0.0): Modes: []"
        ) NuriNetwork.check_structural_null(left_null, dependent_jacobian, block, work.modes, 0.0)
        # Wᵀ J = [0, 0]이다.
        structural_jacobian = [1.0 1.0; 1.0 1.0]
        @test NuriNetwork.check_structural_null(left_null, structural_jacobian, block, work.modes, 0.0) === nothing

        cache = NuriNetwork.StructuralCheckCache(left_null, 2)
        @test_throws ArgumentError(
            "dependent states whose constraint depends on algebraic unknowns are not supported (t = 0.0): Modes: []"
        ) NuriNetwork.check_structural_null_with_skip!(cache, left_null, dependent_jacobian, block, work.modes, 0.0)
        @test !cache.skip_allowed[]
    end

    @testset "8. D: detent Newton 걸음 제한" begin
        detent = TranslationalDetent()
        detent_view = LocalView([1, 2], 3:2, 1:1, 1:0, 1:0, 1:2)
        # 상대 속도 v = 50 m/s: a = 4 v / v_thr = 4000.
        point = NetworkPoint([50.0, 0.0], [0.0], Float64[], 0.0)
        # Δv = −100 m/s (Newton 걸음의 포트 1 성분 +100): |Δa| = 8000 > max(2, |a| − 1) = 3999.
        large_step = newton_step_scale(detent, detent_view, point, [100.0, 0.0])
        @test abs(large_step - 0.499875) <= 1e-12
        # Δv = −0.01 m/s: |Δa| = 0.8이라 한계 안이다.
        @test newton_step_scale(detent, detent_view, point, [0.01, 0.0]) == 1.0
        # Δv = +10 m/s: 0에서 멀어지는 걸음이다.
        @test newton_step_scale(detent, detent_view, point, [-10.0, 0.0]) == 1.0
    end

    @testset "9. E (045에서 띠로 바꿈): 반올림 위치의 뒤 멈춤 감시 값" begin
        linked = ConeClutch(; shift_linkage=:conserving)
        cone_view = LocalView([1, 2, 3], 4:4, 1:1, 1:0, 1:1, 1:5)
        empty_mode = NuriNetwork.cone_clutch_mode(2, 0)
        # 위치 −1e-60 m (반올림 수준)이고 v_S = 0이면 띠 때문에 뒤 멈춤 감시 값 −s − ε이 음수다.
        # 감시 값이 0을 지나지 않으므로 next_mode까지 오지 않고 빈 구간에 남는다.
        rounding_point = NetworkPoint([0.0, 0.0, 0.0, 0.0], [-1e-60], Float64[], 0.0)
        guard_values = zeros(5)
        guards!(guard_values, linked, cone_view, rounding_point, empty_mode)
        @test guard_values[2] < 0
        # v_S = −0.1 m/s이면 뒤 접촉이다.
        moving_point = NetworkPoint([0.0, 0.0, -0.1, 0.0], [-1e-60], Float64[], 0.0)
        moving_mode = next_mode(linked, empty_mode, 2, cone_view, moving_point)
        @test NuriNetwork.link_mode_part(moving_mode) == -1
    end

    @testset "10. C 문턱: Double-Sided Synchronizer 손 조립" begin
        method = NDF(; relative_tolerance=1e-8, absolute_tolerance=1e-11)
        # Simscape 끝 값 ω_HA [rad/s].
        expected_velocity_ha = 0.0432495184
        result = nothing
        exception = nothing
        try
            result = simulate(double_sided_system("clutch"), method; t_end=3.0, n_steps=3000)
        catch caught
            exception = caught
        end
        # 고치기 전에는 "impulse reset would change non-inertial states"로 끝났다.
        @test exception === nothing
        if result !== nothing
            y = result.outputs["net"]
            @test abs(y[1, end] - expected_velocity_ha) <= 1e-5 * abs(expected_velocity_ha)
        end
    end
end

function check_structural_skip_allocations(cache, left_null, jacobian, block, modes)
    NuriNetwork.check_structural_null_with_skip!(cache, left_null, jacobian, block, modes, 0.0)
    return @allocated NuriNetwork.check_structural_null_with_skip!(cache, left_null, jacobian, block, modes, 0.0)
end

@testset "지지 행과 구조 검사 재사용" begin
    weights = [1.0 1e-13; 1e-17 0.5; 0.0 2e-13]
    @test NuriNetwork.structural_support(weights) == [1, 2]
    @test NuriNetwork.structural_support([1.0 0.0; 1e-17 0.0; 0.0 0.0]) == [1]

    network = PhysicalNetwork()
    add_component!(network, "V", DCVoltageSource(), "a", "ground")
    add_component!(network, "R", Resistor(), "a", "ground")
    block = NetworkBlock(network)
    work = NuriSystem.simulation_internal_state(block)

    left_null = reshape([1.0, -1.0, 1e-17] ./ sqrt(2.0), 3, 1)
    jacobian = [1.0 2.0; 1.0 2.0; 5.0 7.0]
    cache = NuriNetwork.StructuralCheckCache(left_null, 2)
    @test NuriNetwork.structural_check_needed(cache, jacobian)
    NuriNetwork.check_structural_null_with_skip!(cache, left_null, jacobian, block, work.modes, 0.0)
    @test cache.skip_allowed[]
    @test !NuriNetwork.structural_check_needed(cache, jacobian)
    @test check_structural_skip_allocations(cache, left_null, jacobian, block, work.modes) == 0

    changed_support = copy(jacobian)
    changed_support[1, 1] = nextfloat(1.0)
    @test NuriNetwork.structural_check_needed(cache, changed_support)
    changed_outside = [1.0 2.0; 1.0 2.0; 50.0 70.0]
    @test !NuriNetwork.structural_check_needed(cache, changed_outside)

    # 전체 검사의 열 최대는 5지만 지지 행에서의 최대는 1이다.
    # 0.997e-9의 차이는 기존 검사 한계 안이고 지지 행의 여유 계수 0.994e-9는 넘는다.
    narrow_margin = [1.0 2.0; (1.0 - 0.997e-9) 2.0; 5.0 7.0]
    @test NuriNetwork.check_structural_null_with_skip!(
        cache, left_null, narrow_margin, block, work.modes, 0.0) === nothing
    @test !cache.skip_allowed[]
    @test NuriNetwork.structural_check_needed(cache, narrow_margin)
    @test check_structural_skip_allocations(cache, left_null, narrow_margin, block, work.modes) == 0
end
