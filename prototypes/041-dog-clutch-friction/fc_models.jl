# 041 시험 모델 FC1~FC3 (시제품 부품 DogFrictionP, DogFrictionC). 기준해 (reference.jl)와 Simscape (simscape_friction_dog_clutch.m)가 같은 모델을 쓴다.
# 공통: 클러치 max_torque 10 N·m (그 밖 기본값: gap 3 mm, h 10 mm, ov 3 mm, k_t 1e6, c_t 1e3, b 100).
# 토크 센서 ts는 관성 H 마디 a와 클러치 H 마디 h 사이. 출력 행: ω_H (sh 1), ω_R (sr 3), T (ts 5), X (dog 6).
#
# FC1 (PS, 3 s): JH 0.05 (a, 20 rad/s), JR 0.1 (b), dh 0.05 (a − 기준), dr 0.1 (b − 기준).
#   z = Ramp(0.01, 0) + Ramp(−0.01, 1.0) + Ramp(−0.01, 2.0) (0 → 10 mm, 1~2 s 머묾, 2.4 s에 6 mm 아래).
#   τ_H = 계단 1.505 s +12, 1.805 s −12 (기록 시각을 피함). 미끄러짐 (λ 늘어남) → 잠김 → 토크로 풀림 → 다시 잠김 → λ 줄어 풀림 → 풂.
# FC2 (conserving, 4 s): JH 0.05 (a, 20), JR 0.1 (b), dh 0.05, dr 0.3, engagement_speed 5 rad/s. τ_H = 계단 2.5 s +3. 링 1 kg,
#   F = 계단 0 s +40, 2.0 s −100, 3.0 s +100. 막힘 (Δω > 5) → 결합·미끄러짐·잠김 → 앞 멈춤 → 빼냄·풂·뒤 멈춤 → 다시 결합.
# FC3 (conserving, 1 s): direction negative, X0 −8 mm, initial_state_engaged. JH 0.01 (a, 0), JR 0.02 (b, 0).
#   τ_H = 8 sin(4π t). 링 0.5 kg, F 0. λ = 2/7 고정 (tK 2.857, tP 3.143): 잠김과 미끄러짐을 되풀이.
include(joinpath(@__DIR__, "fc_conserving.jl"))

const FC_END = Dict("FC1" => 3.0, "FC2" => 4.0, "FC3" => 1.0)

function fc_model_clutch(name)
    if name == "FC1"
        return DogFrictionC(; max_torque=10.0, ps=true)
    elseif name == "FC2"
        return DogFrictionC(; max_torque=10.0, engagement_speed=5.0)
    end
    return DogFrictionC(; max_torque=10.0, direction=-1.0, init_position=-0.008, initial_locked=true)
end

function fc_add_steps!(system, name, steps)
    add_block!(system, name, NuriSystem.Sum(ones(length(steps))))
    for (k, (time_s, delta)) in enumerate(steps)
        add_block!(system, "$(name)_$k", NuriSystem.Step(time_s, 0.0, delta; zero_crossing=true))
        connect!(system, ("$(name)_$k", 1), (name, k))
    end
end

function build_fc_system(name; clutch=fc_model_clutch(name), linear_solver=:auto)
    net = PhysicalNetwork()
    add_component!(net, "sh", RotationalMotionSensor(), "a", "ground")
    add_component!(net, "sr", RotationalMotionSensor(), "b", "ground")
    if name == "FC3"
        add_component!(net, "jh", Inertia(; inertia_kg_m2=0.01), "a")
        add_component!(net, "jr", Inertia(; inertia_kg_m2=0.02), "b")
    else
        add_component!(net, "jh", Inertia(; inertia_kg_m2=0.05, initial_velocity_rad_s=20.0), "a")
        add_component!(net, "jr", Inertia(; inertia_kg_m2=0.1), "b")
        add_component!(net, "dh", RotationalDamper(; damping_N_m_s_rad=0.05), "a", "ground")
        add_component!(net, "dr", RotationalDamper(; damping_N_m_s_rad=name == "FC2" ? 0.3 : 0.1), "b", "ground")
    end
    add_component!(net, "th", ControlledTorqueSource(), "a", "ground")
    add_component!(net, "ts", TorqueSensor(), "a", "h")
    if name == "FC1"
        add_component!(net, "dog", clutch, "h", "b")
    else
        add_component!(net, "dog", clutch, "h", "b", "s")
        add_component!(net, "m", Mass(; mass_kg=name == "FC2" ? 1.0 : 0.5), "s")
        add_component!(net, "fs", ControlledForceSource(), "s", "ground")
    end
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(net; linear_solver))
    if name == "FC1"
        fc_add_steps!(system, "tau", [(1.505, 12.0), (1.805, -12.0)])
        add_block!(system, "z", NuriSystem.Sum([1.0, 1.0, 1.0]))
        for (k, (slope, start)) in enumerate([(0.01, 0.0), (-0.01, 1.0), (-0.01, 2.0)])
            add_block!(system, "z_$k", NuriSystem.Ramp(; slope, start_time_s=start))
            connect!(system, ("z_$k", 1), ("z", k))
        end
        connect!(system, ("tau", 1), ("net", 1))
        connect!(system, ("z", 1), ("net", 2))
    elseif name == "FC2"
        fc_add_steps!(system, "tau", [(2.5, 3.0)])
        fc_add_steps!(system, "f", [(0.0, 40.0), (2.0, -100.0), (3.0, 100.0)])
        connect!(system, ("tau", 1), ("net", 1))
        connect!(system, ("f", 1), ("net", 2))
    else
        add_block!(system, "tau", NuriSystem.SineWave(; amplitude=8.0, angular_frequency_rad_s=4pi))
        add_block!(system, "f", Constant(0.0))
        connect!(system, ("tau", 1), ("net", 1))
        connect!(system, ("f", 1), ("net", 2))
    end
    return system
end

if abspath(PROGRAM_FILE) == @__FILE__
    for name in ("FC1", "FC2", "FC3")
        for (label, method) in (("DP", DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-13)), ("BDF", BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-13)))
            try
                t0 = time()
                r = simulate(build_fc_system(name), method; t_end=FC_END[name], n_steps=100)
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
