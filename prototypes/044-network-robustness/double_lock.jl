using NuriNetwork, NuriSystem, NuriODE
for case in ("dog+cone locked", "two fundamental locked")
    network = PhysicalNetwork()
    add_component!(network, "sh", RotationalMotionSensor(), "h", "ground")
    add_component!(network, "jh", Inertia(; inertia_kg_m2=0.05, initial_velocity_rad_s=5.0), "h")
    add_component!(network, "jr", Inertia(; inertia_kg_m2=0.1, initial_velocity_rad_s=5.0), "r")
    add_component!(network, "dr", RotationalDamper(; damping_N_m_s_rad=0.3), "r", "ground")
    system = BlockSystem()
    if case == "dog+cone locked"
        add_component!(network, "dog", FrictionDogClutch(; shift_linkage=:conserving, ring_hub_gap_m=0.005, initial_engaged=true, initial_position_m=0.0145), "h", "r", "s")
        add_component!(network, "m", Mass(; mass_kg=1.0), "s")
        add_component!(network, "fs", ControlledForceSource(), "s", "ground")
        add_component!(network, "cone", ConeClutch(; shift_linkage=:conserving, initial_state=:locked, initial_position_m=0.0035, linkage_viscous_N_s_m=0.0), "r", "h", "sc")
        add_component!(network, "mc", Mass(; mass_kg=0.1), "sc")
        add_component!(network, "fc", ControlledForceSource(), "sc", "ground")
        add_block!(system, "net", NetworkBlock(network))
        add_block!(system, "f", Constant(100.0)); add_block!(system, "g", Constant(300.0))
        connect!(system, ("f", 1), ("net", 1)); connect!(system, ("g", 1), ("net", 2))
    else
        add_component!(network, "c1", FundamentalFrictionClutch(; initial_state=:locked), "h", "r")
        add_component!(network, "c2", FundamentalFrictionClutch(; initial_state=:locked), "h", "r")
        add_block!(system, "net", NetworkBlock(network))
        for k in 1:6
            add_block!(system, "u$k", Constant(k <= 3 ? 50.0 : (k <= 4 ? 60.0 : (k == 5 ? 50.0 : -60.0))))
        end
        # 입력 순서: c1 (tK, tP, tM), c2 (tK, tP, tM)
        vals = [50.0, 60.0, -60.0, 50.0, 60.0, -60.0]
        for k in 1:6
            add_block!(system, "v$k", Constant(vals[k])); connect!(system, ("v$k", 1), ("net", k))
        end
    end
    try
        r = simulate(system, NDF(; relative_tolerance=1e-8, absolute_tolerance=1e-11); t_end=0.5, n_steps=5)
        println(case, ": 성공, ω_H 끝 ", r.outputs["net"][1, end], " 사건 ", length(r.events))
    catch e
        println(case, ": 실패 ", sprint(showerror, e)[1:min(end, 300)])
    end
end
