using NuriNetwork, NuriSystem, NuriODE, Printf
include(joinpath(pwd(), "benchmarks", "electrical_network_fixtures.jl"))
include(joinpath(pwd(), "benchmarks", "dependent_state_fixtures.jl"))
using .ElectricalNetworkFixtures: circuit_system
using .DependentStateFixtures: dependent_case

println("== 1. 땅에 연결되지 않은 섬")
for case in ("resistor island", "capacitor island")
    network = PhysicalNetwork()
    add_component!(network, "V", DCVoltageSource(), "s", "ground")
    add_component!(network, "R0", Resistor(), "s", "ground")
    if case == "resistor island"
        add_component!(network, "Ra", Resistor(), "a", "b")
    else
        add_component!(network, "Ca", Capacitor(; series_resistance_Ohm=0), "a", "b")
        add_component!(network, "Ra", Resistor(), "a", "b")
    end
    try
        r = simulate(circuit_system(network), BDF(); t_end=1e-3, n_steps=5)
        println(case, ": 풀림 (출력 ", size(r.outputs["circuit"]), ")")
    catch e
        println(case, ": 오류 ", sprint(showerror, e)[1:min(end, 160)])
    end
end

println("== 2. 병렬 잠김 Logic-Controlled 둘, 토크 계단 0.2 s")
for torque in (20.0, 30.0, 60.0)
    network = PhysicalNetwork()
    add_component!(network, "sa", RotationalMotionSensor(), "a", "ground")
    add_component!(network, "sb", RotationalMotionSensor(), "b", "ground")
    add_component!(network, "ja", Inertia(; inertia_kg_m2=0.05, initial_velocity_rad_s=5.0), "a")
    add_component!(network, "jb", Inertia(; inertia_kg_m2=0.1, initial_velocity_rad_s=5.0), "b")
    add_component!(network, "db", RotationalDamper(; damping_N_m_s_rad=0.3), "b", "ground")
    add_component!(network, "c1", LogicControlledClutch(; kinetic_torque_N_m=10, static_torque_N_m=12, initial_state=:locked), "a", "b")
    add_component!(network, "c2", LogicControlledClutch(; kinetic_torque_N_m=15, static_torque_N_m=18, initial_state=:locked), "a", "b")
    add_component!(network, "ts", ControlledTorqueSource(), "a", "ground")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    add_block!(system, "e", Constant(1.0))
    add_block!(system, "tau", NuriSystem.Step(0.2, 0.0, torque; zero_crossing=true))
    connect!(system, ("e", 1), ("net", 1)); connect!(system, ("e", 1), ("net", 2)); connect!(system, ("tau", 1), ("net", 3))
    try
        r = simulate(system, NDF(; relative_tolerance=1e-9, absolute_tolerance=1e-12); t_end=1.0, n_steps=10)
        y = r.outputs["net"]
        @printf("τ %g: 끝 ω_A %.9g ω_B %.9g, 사건 %s\n", torque, y[1, end], y[3, end], [(round(e.time_s; digits=6), e.index) for e in r.events])
    catch e
        println("τ ", torque, ": 오류 ", sprint(showerror, e)[1:min(end, 200)])
    end
end

println("== 4. RC + 다이오드 (직렬 저항 0 대 1e-9)")
for resistance in (0.0, 1e-9, 1e-6)
    network, t_end, _ = dependent_case(Val(:rc); resistance_Ohm=resistance)
    add_component!(network, "D", ExponentialDiode(), "out", "ground")
    try
        r = simulate(circuit_system(network), BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-13); t_end, n_steps=10)
        @printf("R_s %g: 끝 상태 %s\n", resistance, string(round.(r.outputs["circuit"][:, end]; sigdigits=10)))
    catch e
        println("R_s ", resistance, ": 오류 ", sprint(showerror, e)[1:min(end, 200)])
    end
end
