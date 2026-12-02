# 039 시험 모델 BK1~BK3 (시제품 부품 DogBacklashG로 만든다). 기준해 (reference.jl)와 Simscape 모델 (simscape_backlash.m)이 같은 모델을 쓴다.
#
# BK1 (PS 연결): JH 0.02 kg·m² (ω0 10 rad/s, 토크 원천 1 N·m), JR 0.05 (ω0 0, 땅 감쇠 0.2 N·m·s/rad).
#   클러치 k 200 N·m/rad, c 0.5 N·m·s/rad, δ 10°, N 6, gap 3 mm, overlap 3 mm. z(t): 0.02 m/s로 0.6 s까지 올라 12 mm, 2.0 s부터 0.02 m/s로 내려 2.6 s에 0.
#   결합 t = 0.3 s, 풂 t = 2.3 s. 끝 3 s.
# BK2 (conserving, 동기화 뒤 결합): JH 0.05 (ω0 20, 토크 원천 2 N·m, 땅 감쇠 0.05), JR 0.1 (ω0 0, 땅 감쇠 0.1), H−R 점성 연결 0.2.
#   클러치 k 100, c 1, ω_e 6.5 rad/s, 링 질량 1 kg, 힘 F = 30 (t ≥ 0.1 s), −30 (t ≥ 3.0 s). 그 밖 기본값. 끝 4 s.
# BK3 (conserving, direction negative, 처음 결합, 이빨 건너뜀): JH 0.01 (ω0 0, 토크 80 sin(4π t)), JR 0.02 (땅 감쇠 0.5).
#   클러치 k 100, c 1, init_pos −8 mm, 링 질량 2 kg, μ 0.01, R 0.1 m, F = −20 N. 끝 1 s.
include(joinpath(@__DIR__, "bl_guarded.jl"))

const BK_END = Dict("BK1" => 3.0, "BK2" => 4.0, "BK3" => 1.0)

function bk_clutch(name)
    if name == "BK1"
        return DogBacklashG(DogBacklashP(; stiffness=200.0, damping=0.5))
    elseif name == "BK2"
        return DogBacklashG(DogBacklashP(; conserving=true, stiffness=100.0, damping=1.0, engagement_speed=6.5))
    end
    return DogBacklashG(DogBacklashP(; conserving=true, stiffness=100.0, damping=1.0, direction=-1.0,
        init_position=-0.008, tooth_friction=0.01, radius=0.1))
end

# 출력 (회로망 블록 출력 순서): ω_H, ω_R [rad/s], T [N·m], X [m].
function build_bk_system(name; clutch=bk_clutch(name), linear_solver=:auto)
    net = PhysicalNetwork()
    system = BlockSystem()
    add_component!(net, "sh", RotationalMotionSensor(), "a", "ground")
    add_component!(net, "sr", RotationalMotionSensor(), "b", "ground")
    if name == "BK1"
        add_component!(net, "jh", Inertia(; inertia_kg_m2=0.02, initial_velocity_rad_s=10.0), "a")
        add_component!(net, "jr", Inertia(; inertia_kg_m2=0.05), "b")
        add_component!(net, "dr", RotationalDamper(; damping_N_m_s_rad=0.2), "b", "ground")
        add_component!(net, "th", ControlledTorqueSource(), "a", "ground")
        add_component!(net, "ts", TorqueSensor(), "a", "h")
        add_component!(net, "dog", clutch, "h", "b")
        add_block!(system, "net", NetworkBlock(net; linear_solver))
        add_block!(system, "tau", Constant(1.0))
        connect!(system, ("tau", 1), ("net", 1))
        slopes = (0.02, -0.02, -0.02, 0.02)
        starts = (0.0, 0.6, 2.0, 2.6)
        add_block!(system, "z", NuriSystem.Sum([1.0, 1.0, 1.0, 1.0]))
        for k in 1:4
            add_block!(system, "r$k", NuriSystem.Ramp(; slope=slopes[k], start_time_s=starts[k]))
            connect!(system, ("r$k", 1), ("z", k))
        end
        connect!(system, ("z", 1), ("net", 2))
        return system
    end
    if name == "BK2"
        add_component!(net, "jh", Inertia(; inertia_kg_m2=0.05, initial_velocity_rad_s=20.0), "a")
        add_component!(net, "jr", Inertia(; inertia_kg_m2=0.1), "b")
        add_component!(net, "dh", RotationalDamper(; damping_N_m_s_rad=0.05), "a", "ground")
        add_component!(net, "dr", RotationalDamper(; damping_N_m_s_rad=0.1), "b", "ground")
        add_component!(net, "dc", RotationalDamper(; damping_N_m_s_rad=0.2), "a", "b")
        ring_mass = 1.0
    else
        add_component!(net, "jh", Inertia(; inertia_kg_m2=0.01), "a")
        add_component!(net, "jr", Inertia(; inertia_kg_m2=0.02), "b")
        add_component!(net, "dr", RotationalDamper(; damping_N_m_s_rad=0.5), "b", "ground")
        ring_mass = 2.0
    end
    add_component!(net, "th", ControlledTorqueSource(), "a", "ground")
    add_component!(net, "ts", TorqueSensor(), "a", "h")
    add_component!(net, "dog", clutch, "h", "b", "s")
    add_component!(net, "m", Mass(; mass_kg=ring_mass), "s")
    add_component!(net, "fs", ControlledForceSource(), "s", "ground")
    add_block!(system, "net", NetworkBlock(net; linear_solver))
    if name == "BK2"
        add_block!(system, "tau", Constant(2.0))
        add_block!(system, "f1", NuriSystem.Step(0.1, 0.0, 30.0; zero_crossing=true))
        add_block!(system, "f2", NuriSystem.Step(3.0, 0.0, -60.0; zero_crossing=true))
        add_block!(system, "f", NuriSystem.Sum([1.0, 1.0]))
        connect!(system, ("f1", 1), ("f", 1))
        connect!(system, ("f2", 1), ("f", 2))
    else
        add_block!(system, "tau", NuriSystem.SineWave(; amplitude=80.0, angular_frequency_rad_s=4pi))
        add_block!(system, "f", Constant(-20.0))
    end
    connect!(system, ("tau", 1), ("net", 1))
    connect!(system, ("f", 1), ("net", 2))
    return system
end

# 덜컹거림 시험 (Simscape bl_probe6.m G1~G3): 관성 JH (0.01, ω_H0) — 토크 센서 — 클러치 — 관성 JR (0.01). 출력 [T, X].
function rattle_system(clutch, z, omega_h)
    net = PhysicalNetwork()
    add_component!(net, "jh", Inertia(; inertia_kg_m2=0.01, initial_velocity_rad_s=omega_h), "a")
    add_component!(net, "ts", TorqueSensor(), "a", "h")
    add_component!(net, "dog", clutch, "h", "b")
    add_component!(net, "jr", Inertia(; inertia_kg_m2=0.01), "b")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(net))
    kind, value = z
    if kind == :const
        add_block!(system, "z", Constant(value))
    else
        add_block!(system, "z", NuriSystem.Ramp(; slope=value, start_time_s=0.0))
    end
    connect!(system, ("z", 1), ("net", 1))
    return system
end

if abspath(PROGRAM_FILE) == @__FILE__
    for name in ("BK1", "BK2", "BK3")
        for (label, method) in (("DP", DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-13)), ("BDF", BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-13)))
            try
                t0 = time()
                r = simulate(build_bk_system(name), method; t_end=BK_END[name], n_steps=2000)
                y = r.outputs["net"]
                kinds = Dict{Int, Int}()
                for e in r.events
                    kinds[e.index] = get(kinds, e.index, 0) + 1
                end
                @printf("%s %s 사건 %d %s 끝 ω_H %.6f ω_R %.6f T %.5f X %.6e, %.1f s\n", name, label, length(r.events),
                    sort(collect(kinds)), y[1, end], y[3, end], y[5, end], y[6, end], time() - t0)
            catch e
                println(name, " ", label, " 오류 ", sprint(showerror, e)[1:min(end, 200)])
            end
        end
    end
end
