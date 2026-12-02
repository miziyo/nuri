using NuriNetwork, NuriSystem
using NuriODE: DormandPrince
# 세 클러치의 재현 모델: 두 관성 (또는 질량) 정지, 각자 같은 가속을 주는 토크 (힘) J sin 2πt, 문턱 입력이 0에서 커진다.
function relock_model(kind; initial_state=:locked)
    net = PhysicalNetwork()
    if kind == :translational
        add_component!(net, "sensB", TranslationalMotionSensor(), "b", "ground")
        add_component!(net, "sensF", TranslationalMotionSensor(), "f", "ground")
        add_component!(net, "JB", Mass(; mass_kg=0.3), "b")
        add_component!(net, "JF", Mass(; mass_kg=0.7), "f")
        add_component!(net, "clutch", LoadedContactTranslationalFriction(; initial_state), "b", "f")
        add_component!(net, "srcB", ControlledForceSource(), "b", "ground")
        add_component!(net, "srcF", ControlledForceSource(), "f", "ground")
    else
        add_component!(net, "sensB", RotationalMotionSensor(), "b", "ground")
        add_component!(net, "sensF", RotationalMotionSensor(), "f", "ground")
        add_component!(net, "JB", Inertia(; inertia_kg_m2=0.3), "b")
        add_component!(net, "JF", Inertia(; inertia_kg_m2=0.7), "f")
        if kind == :disc
            add_component!(net, "clutch", DiscFrictionClutch(; initial_state), "b", "f")
        else
            add_component!(net, "clutch", LoadedContactRotationalFriction(; initial_state), "b", "f")
        end
        add_component!(net, "srcB", ControlledTorqueSource(), "b", "ground")
        add_component!(net, "srcF", ControlledTorqueSource(), "f", "ground")
    end
    sys = BlockSystem()
    add_block!(sys, "net", NetworkBlock(net))
    slope = kind == :disc ? 1000.0 : 10.0
    add_block!(sys, "N", Ramp(; slope)); connect!(sys, ("N", 1), ("net", 1))
    add_block!(sys, "tB", SineWave(; amplitude=0.3)); connect!(sys, ("tB", 1), ("net", 2))
    add_block!(sys, "tF", SineWave(; amplitude=0.7)); connect!(sys, ("tF", 1), ("net", 3))
    return sys
end
for kind in (:rotational, :translational, :disc), st in (:locked, :unlocked)
    r = simulate(relock_model(kind; initial_state=st), DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-13); t_end=3.0, n_steps=300)
    o = r.outputs["net"]
    println(kind, " ", st, ": 최대 미끄럼 ", maximum(abs.(o[3, :] .- o[1, :])), ", 끝 ", o[3, end] - o[1, end], ", 사건 ", [(round(e.time_s; digits=6), e.index) for e in r.events])
end
