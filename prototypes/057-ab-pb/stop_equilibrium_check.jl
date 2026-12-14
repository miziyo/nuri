# 실행: 저장소 루트에서 julia --project=. prototypes/057-ab-pb/stop_equilibrium_check.jl
# 057c 단위 테스트 4의 평형 위치 측정 (기존 Hard Stop 아래 경계 0으로 한쪽 정지면 흉내)
using NuriNetwork, NuriSystem, NuriODE, Printf
function run(kind)
    network = PhysicalNetwork()
    if kind == :pb
        add_component!(network, "sensor", TranslationalMotionSensor(), "a", "ground")
        add_component!(network, "m", Mass(; mass_kg=1.0), "a")
        add_component!(network, "stop", TranslationalHardStop(; model=:full_damped, lower_bound_m=0.0, upper_bound_m=1e3,
            lower_stiffness_N_m=1e4, lower_damping_N_s_m=200.0, transition_m=0.0, initial_position_m=0.05), "a", "ground")
        add_component!(network, "src", ControlledForceSource(), "a", "ground")
        value = -9.81
    else
        add_component!(network, "sensor", RotationalMotionSensor(), "a", "ground")
        add_component!(network, "J", Inertia(; inertia_kg_m2=0.01), "a")
        add_component!(network, "stop", RotationalHardStop(; model=:full_damped, lower_bound_rad=0.0, upper_bound_rad=1e3,
            lower_stiffness_N_m_rad=100.0, lower_damping_N_m_s_rad=2.0, transition_rad=0.0, initial_angle_rad=0.05), "a", "ground")
        add_component!(network, "src", ControlledTorqueSource(), "a", "ground")
        value = -0.5
    end
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    add_block!(system, "src", Constant(value))
    connect!(system, ("src", 1), ("net", 1))
    for (name, method) in (("BDF", BDF), ("DOPRI5", DormandPrince), ("NDF", NDF))
        result = simulate(system, method(; relative_tolerance=1e-10, absolute_tolerance=1e-13); t_end=5.0, n_steps=100)
        out = result.outputs["net"]
        x_end = out[2, end] + 0.05
        target = kind == :pb ? -9.81e-4 : -0.005
        @printf("%s %s x_end=%.12e err=%.2e v_end=%.2e events=%d\n", kind, name, x_end, abs(x_end - target), abs(out[1, end]), length(result.events))
    end
end
run(:pb)
run(:ab)
