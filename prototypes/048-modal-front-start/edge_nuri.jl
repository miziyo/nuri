# 048 경계 경우 시제품: 시작 링 속도, 허용 범위 (2 ulp), 시작 속도 차 결합.
# 실행: julia --project=<저장소> edge_nuri.jl
using NuriNetwork, NuriSystem, NuriODE, Printf

function front_system(clutch; hub_velocity_rad_s=0.0, ring_velocity_m_s=0.0, force_N=0.0, linear_solver=:auto)
    network = PhysicalNetwork()
    add_component!(network, "jh", Inertia(; inertia_kg_m2=0.01, initial_velocity_rad_s=hub_velocity_rad_s), "a")
    add_component!(network, "jr", Inertia(; inertia_kg_m2=0.02), "b")
    add_component!(network, "dog", clutch, "a", "b", "s")
    add_component!(network, "m", Mass(; mass_kg=0.5, initial_velocity_m_s=ring_velocity_m_s), "s")
    add_component!(network, "fs", ControlledForceSource(), "s", "ground")
    add_component!(network, "sh", RotationalMotionSensor(), "a", "ground")
    add_component!(network, "sr", RotationalMotionSensor(), "b", "ground")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network; linear_solver))
    add_block!(system, "f", Constant(force_N))
    connect!(system, ("f", 1), ("net", 1))
    return system
end

method = DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-15)
front = 0.003 + 0.01
run(clutch; kwargs...) = simulate(front_system(clutch; kwargs...), method; t_end=0.005, n_steps=100)
function show(label, result)
    x = result.outputs["net"][1, :]
    @printf("%-34s X(5e-5) %.15g  X(end) %.12g  max X - front %.2e  ω_H(end) %.12g ω_R(end) %.12g 사건 %d\n", label, x[2], x[end],
        maximum(x) - front, result.outputs["net"][2, end], result.outputs["net"][3, end], length(result.events))
end
if abspath(PROGRAM_FILE) == @__FILE__
for k in 0:4
    show("X0 = prevfloat(front, $k), F -50", run(ModalDogClutch(; initial_position_m=prevfloat(front, k)); force_N=-50.0))
end
show("v0 +0.05, F 0", run(ModalDogClutch(; initial_position_m=front); ring_velocity_m_s=0.05))
show("v0 -0.05, F 0", run(ModalDogClutch(; initial_position_m=front); ring_velocity_m_s=-0.05))
show("Δω 0.3, F +50", run(ModalDogClutch(; initial_position_m=front); hub_velocity_rad_s=0.3, force_N=50.0))
show("Δω 0.3, F -50", run(ModalDogClutch(; initial_position_m=front); hub_velocity_rad_s=0.3, force_N=-50.0))
show("Δω 1 (> w), F +50", run(ModalDogClutch(; initial_position_m=front); hub_velocity_rad_s=1.0, force_N=50.0))
end
