# 040 시험 모델 MD1~MD3 (시제품 부품 DogModalP). 기준해 (reference.jl)와 Simscape (simscape_modal_dog_clutch.m)가 같은 모델을 쓴다.
# 공통: 클러치 기본값 (w 5 rpm, gap 3 mm, h 10 mm, ov 3 mm, b_e 100, b_d 50, v_tol 0.1, f_tol 0.001, k_b 1e7, c_b 300).
# 토크 센서 ts는 관성 H 마디 a와 클러치 H 마디 h 사이. 출력 행: ω_H (sh 1), ω_R (sr 3), T (ts 5), X (dog 6).
#
# MD1 (4 s): JH 0.05 (a, 20 rad/s), JR 0.1 (b), 감쇠 dh 0.05 (a − 기준), dr 0.1 (b − 기준), dc 2 (a − b, 원뿔 클러치 대신).
#   τ_H = 계단 0.5 s +2, 2.5 s −2 (결합 중 토크 전달). 링 1 kg, F = 계단 0 s +40, 1.0 s −100, 2.0 s +120 (40 → −60 → 60 N).
#   막힘 → 결합 (속도 차 감소) → 앞 멈춤 → 앞에서 떠남·풂·뒤 멈춤 → (구동 토크로 속도 차) 막힘 → 결합.
# MD2 (2 s): direction negative, X0 −13 mm (앞 멈춤에서 결합으로 시작, 두 관성 같은 속도 5 rad/s).
#   JH 0.02, JR 0.04, dr 0.3 (b − 기준), τ_H = 1.5 sin(3π t). 링 0.5 kg, F = −30 + 계단 0.5 s +45, 0.56 s −45, 1.0 s +90.
#   결합 안에서 앞 멈춤을 떠나 되돌아옴 (풀리지 않음), 1.0 s에 풂 (u < gap), 뒤 멈춤.
# MD3 (1 s): back_stop false, k_b 1e5, c_b 50. JH 0.01 (a, 3 rad/s), JR 0.01 (b), dc 0.05 (a − b).
#   τ_H 0.04 N·m (결합 토크 0.02, 풂 정상 속도 차 0.4 < 5 rpm). 링 0.2 kg, X0 1 mm, F = 30 sin(4π t). 막힘 진동, 막힘에서 풂, 음의 위치, 결합, 앞 멈춤, 앞에서 떠남·풂.
include(joinpath(@__DIR__, "dm_prototype.jl"))

const MD_END = Dict("MD1" => 4.0, "MD2" => 2.0, "MD3" => 1.0)

using NuriODE: with_maximum_step
# MD3은 링이 앞 멈춤에 붙은 동안 상태가 거의 변하지 않아 걸음이 커지고, 사인 힘 (입력)에만 기대는 떠남 감시 함수의
# 교차 두 번을 한 걸음에 건너뛴다 (DOPRI5 rtol 1e-7~1e-9). 032 C6처럼 maximum_step_s = t_end / 50 (Simulink 기본값)을 준다.
md_method(name, method) = name == "MD3" ? with_maximum_step(method, MD_END[name] / 50) : method

function md_clutch(name)
    if name == "MD2"
        return DogModalP(; direction=-1.0, init_position=-0.013)
    elseif name == "MD3"
        return DogModalP(; back_stop=false, block_stiffness=1e5, block_damping=50.0, init_position=0.001)
    end
    return DogModalP()
end

function add_steps!(system, name, steps)
    add_block!(system, name, NuriSystem.Sum(ones(length(steps))))
    for (k, (time_s, delta)) in enumerate(steps)
        add_block!(system, "$(name)_$k", NuriSystem.Step(time_s, 0.0, delta; zero_crossing=true))
        connect!(system, ("$(name)_$k", 1), (name, k))
    end
end

function build_md_system(name; clutch=md_clutch(name), linear_solver=:auto)
    net = PhysicalNetwork()
    add_component!(net, "sh", RotationalMotionSensor(), "a", "ground")
    add_component!(net, "sr", RotationalMotionSensor(), "b", "ground")
    if name == "MD1"
        add_component!(net, "jh", Inertia(; inertia_kg_m2=0.05, initial_velocity_rad_s=20.0), "a")
        add_component!(net, "jr", Inertia(; inertia_kg_m2=0.1), "b")
        add_component!(net, "dh", RotationalDamper(; damping_N_m_s_rad=0.05), "a", "ground")
        add_component!(net, "dr", RotationalDamper(; damping_N_m_s_rad=0.1), "b", "ground")
        add_component!(net, "dc", RotationalDamper(; damping_N_m_s_rad=2.0), "a", "b")
        ring_mass = 1.0
    elseif name == "MD2"
        add_component!(net, "jh", Inertia(; inertia_kg_m2=0.02, initial_velocity_rad_s=5.0), "a")
        add_component!(net, "jr", Inertia(; inertia_kg_m2=0.04, initial_velocity_rad_s=5.0), "b")
        add_component!(net, "dr", RotationalDamper(; damping_N_m_s_rad=0.3), "b", "ground")
        ring_mass = 0.5
    else
        add_component!(net, "jh", Inertia(; inertia_kg_m2=0.01, initial_velocity_rad_s=3.0), "a")
        add_component!(net, "jr", Inertia(; inertia_kg_m2=0.01), "b")
        add_component!(net, "dc", RotationalDamper(; damping_N_m_s_rad=0.05), "a", "b")
        ring_mass = 0.2
    end
    add_component!(net, "th", ControlledTorqueSource(), "a", "ground")
    add_component!(net, "ts", TorqueSensor(), "a", "h")
    add_component!(net, "dog", clutch, "h", "b", "s")
    add_component!(net, "m", Mass(; mass_kg=ring_mass), "s")
    add_component!(net, "fs", ControlledForceSource(), "s", "ground")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(net; linear_solver))
    if name == "MD1"
        add_steps!(system, "tau", [(0.5, 2.0), (2.5, -2.0)])
        add_steps!(system, "f", [(0.0, 40.0), (1.0, -100.0), (2.0, 120.0)])
    elseif name == "MD2"
        add_block!(system, "tau", NuriSystem.SineWave(; amplitude=1.5, angular_frequency_rad_s=3pi))
        add_steps!(system, "fstep", [(0.5, 45.0), (0.56, -45.0), (1.0, 90.0)])
        add_block!(system, "fbase", Constant(-30.0))
        add_block!(system, "f", NuriSystem.Sum([1.0, 1.0]))
        connect!(system, ("fbase", 1), ("f", 1))
        connect!(system, ("fstep", 1), ("f", 2))
    else
        add_block!(system, "tau", Constant(0.04))
        add_block!(system, "f", NuriSystem.SineWave(; amplitude=30.0, angular_frequency_rad_s=4pi))
    end
    connect!(system, ("tau", 1), ("net", 1))
    connect!(system, ("f", 1), ("net", 2))
    return system
end

if abspath(PROGRAM_FILE) == @__FILE__
    for name in ("MD1", "MD2", "MD3")
        for (label, method) in (("DP", DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-13)), ("BDF", BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-13)))
            try
                t0 = time()
                r = simulate(build_md_system(name), method; t_end=MD_END[name], n_steps=100)
                y = r.outputs["net"]
                net_events = [(round(e.time_s, digits=4), e.index) for e in r.events if e.block == "net"]
                @printf("%s %s 사건 %d (회로망 %d), 끝 ω_H %.6f ω_R %.6f T %.5f X %.6e, %.1f s\n", name, label, length(r.events),
                    length(net_events), y[1, end], y[3, end], y[5, end], y[6, end], time() - t0)
                label == "DP" && println("   ", net_events)
            catch e
                println(name, " ", label, " 오류 ", sprint(showerror, e)[1:min(end, 200)])
            end
        end
    end
end
