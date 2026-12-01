# 문턱 입력이 있는 세 마찰 클러치의 문턱 감시 함수 (감시 함수 4)를 검증한다.
# 마찰이 생기는 순간에 반올림으로 들어간 미끄럼 모드를 잠가, 마찰이 에너지를 만들지 않아야 한다.

# 재현 모델 회로망: 관성 (질량) 0.3과 0.7이 정지에서 시작하고, 각 축에 J sin 2πt를 주어 자유 운동의
# 미끄럼은 0이다. kind는 :rotational, :translational, :disc 중 하나다.
# 부품 순서는 prototypes/035-clutch-threshold-guard/relock_models.jl과 같다.
# 회로망 입력 순서는 클러치 입력 (N [N] 또는 P [Pa]), 기준 쪽 토크 (힘), 반대쪽 토크 (힘)다.
# 클러치 부품 번호도 함께 반환한다.
function relock_network(kind; initial_state=:locked)
    network = PhysicalNetwork()
    if kind == :translational
        add_component!(network, "sensB", TranslationalMotionSensor(), "b", "ground")
        add_component!(network, "sensF", TranslationalMotionSensor(), "f", "ground")
        add_component!(network, "JB", Mass(; mass_kg=0.3), "b")
        add_component!(network, "JF", Mass(; mass_kg=0.7), "f")
        clutch = LoadedContactTranslationalFriction(; initial_state)
        clutch_index = add_component!(network, "clutch", clutch, "b", "f")
        add_component!(network, "srcB", ControlledForceSource(), "b", "ground")
        add_component!(network, "srcF", ControlledForceSource(), "f", "ground")
    else
        add_component!(network, "sensB", RotationalMotionSensor(), "b", "ground")
        add_component!(network, "sensF", RotationalMotionSensor(), "f", "ground")
        add_component!(network, "JB", Inertia(; inertia_kg_m2=0.3), "b")
        add_component!(network, "JF", Inertia(; inertia_kg_m2=0.7), "f")
        if kind == :disc
            clutch = DiscFrictionClutch(; initial_state)
        else
            clutch = LoadedContactRotationalFriction(; initial_state)
        end
        clutch_index = add_component!(network, "clutch", clutch, "b", "f")
        add_component!(network, "srcB", ControlledTorqueSource(), "b", "ground")
        add_component!(network, "srcF", ControlledTorqueSource(), "f", "ground")
    end
    return network, clutch_index
end

# 재현 모델 시스템: 문턱 입력은 0에서 커지는 램프 (N = 10 t [N], 디스크는 P = 1000 t [Pa])이고
# 문턱은 기본값 (1 N, 100 Pa)이라 t = 0.1 s에 지난다.
function relock_system(kind; initial_state=:locked)
    network, _ = relock_network(kind; initial_state)
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    if kind == :disc
        slope = 1000.0
    else
        slope = 10.0
    end
    add_block!(system, "N", Ramp(; slope))
    connect!(system, ("N", 1), ("net", 1))
    add_block!(system, "tB", SineWave(; amplitude=0.3))
    connect!(system, ("tB", 1), ("net", 2))
    add_block!(system, "tF", SineWave(; amplitude=0.7))
    connect!(system, ("tF", 1), ("net", 3))
    return system
end

@testset "035. 클러치 문턱 감시 함수" begin
    accurate_method = DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-13)

    @testset "1. 인터페이스" begin
        threshold_clutches = (
            LoadedContactRotationalFriction(), LoadedContactTranslationalFriction(), DiscFrictionClutch(),
        )
        for clutch in threshold_clutches
            @test component_guards(clutch) == 4
            @test guard_directions(clutch) == (1, 1, 0, 1)
        end
        plain_clutches = (FundamentalFrictionClutch(), LogicControlledClutch(), UnidirectionalClutch())
        for clutch in plain_clutches
            @test component_guards(clutch) == 3
            @test guard_directions(clutch) == (1, 1, 0)
        end
    end

    @testset "2. 재현 모델의 최대 미끄럼과 사건" begin
        for kind in (:rotational, :translational, :disc)
            for start_state in (:locked, :unlocked)
                result = simulate(relock_system(kind; initial_state=start_state), accurate_method;
                    t_end=3.0, n_steps=300)
                outputs = result.outputs["net"]
                # 센서 출력 행: 1 = 기준 쪽 속도, 3 = 반대쪽 속도 [rad/s 또는 m/s].
                slip = outputs[3, :] .- outputs[1, :]
                @test maximum(abs, slip) <= 6e-10
                @test abs(slip[end]) <= 1e-12
                @test length(result.events) == 2
                @test result.events[1].index == 4
                @test abs(result.events[1].time_s - 0.1) <= 1e-9
            end
        end
    end

    @testset "3. 감시 함수 값" begin
        network, clutch_index = relock_network(:rotational)
        block = NetworkBlock(network)
        work = NuriSystem.simulation_internal_state(block)
        x = initial_state(block)
        # 입력: 수직력 N = 5 N (문턱 1 N 위), 두 토크 0.
        u = [5.0, 0.0, 0.0]
        guards = zeros(n_events(block))

        # 잠김 모드 (0)에서는 감시 함수 4가 −1이라 사건이 없다.
        work.modes[clutch_index] = 0
        event_values!(guards, block, x, u, 0.5, work)
        @test guards[4] == -1.0

        # 미끄럼 모드 (1)에서는 문턱 여유 m = N − N_min = 4 N이다.
        work.modes[clutch_index] = 1
        event_values!(guards, block, x, u, 0.5, work)
        @test guards[4] == 4.0
    end
end
