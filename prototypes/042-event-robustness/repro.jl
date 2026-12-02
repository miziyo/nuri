# 042 결함 재현: D1 문턱 클러치 모드 정리 반복, D2 반올림 미끄럼 방향 뒤집기, D3 재시작 δ 안의 교차, D4 입력 감시 함수의 큰 걸음.
using NuriNetwork, NuriSystem
using NuriODE: DormandPrince, BDF, NDF
using Printf

function disc_system(; pressure=2e5, torque_step=1e5)
    net = PhysicalNetwork()
    add_component!(net, "jh", Inertia(; inertia_kg_m2=0.05), "a")
    add_component!(net, "jr", Inertia(; inertia_kg_m2=0.1), "b")
    add_component!(net, "th", ControlledTorqueSource(), "a", "ground")
    add_component!(net, "c", DiscFrictionClutch(), "a", "b")
    add_component!(net, "sh", RotationalMotionSensor(), "a", "ground")
    add_component!(net, "sr", RotationalMotionSensor(), "b", "ground")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(net))
    add_block!(system, "tau", NuriSystem.Step(0.5, 0.0, torque_step; zero_crossing=true))
    add_block!(system, "p", Constant(pressure))
    connect!(system, ("tau", 1), ("net", 1))
    connect!(system, ("p", 1), ("net", 2))
    return system
end

# D2: Fundamental Friction Clutch (입력 tK, tP, tM 상수), 잠긴 채 토크 계단으로 풀림. NDF 낮은 rtol.
function fundamental_system(; torque_step=12.0)
    net = PhysicalNetwork()
    add_component!(net, "jh", Inertia(; inertia_kg_m2=0.05, initial_velocity_rad_s=1.0), "a")
    add_component!(net, "jr", Inertia(; inertia_kg_m2=0.1, initial_velocity_rad_s=1.0), "b")
    add_component!(net, "dh", RotationalDamper(; damping_N_m_s_rad=0.05), "a", "ground")
    add_component!(net, "dr", RotationalDamper(; damping_N_m_s_rad=0.3), "b", "ground")
    add_component!(net, "th", ControlledTorqueSource(), "a", "ground")
    add_component!(net, "c", FundamentalFrictionClutch(; initial_state=:locked), "a", "b")
    add_component!(net, "sh", RotationalMotionSensor(), "a", "ground")
    add_component!(net, "sr", RotationalMotionSensor(), "b", "ground")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(net))
    add_block!(system, "tau", NuriSystem.Step(0.505, 0.0, torque_step; zero_crossing=true))
    add_block!(system, "tk", Constant(5.0))
    add_block!(system, "tp", Constant(6.0))
    add_block!(system, "tm", Constant(-6.0))
    connect!(system, ("tau", 1), ("net", 1))
    connect!(system, ("tk", 1), ("net", 2))
    connect!(system, ("tp", 1), ("net", 3))
    connect!(system, ("tm", 1), ("net", 4))
    return system
end

println("== D1 Disc 클러치: 잠긴 채 토크 계단 ==")
for (label, method) in (("DP", DormandPrince(; relative_tolerance=1e-8, absolute_tolerance=1e-11)), ("BDF", BDF(; relative_tolerance=1e-8, absolute_tolerance=1e-11)))
    try
        r = simulate(disc_system(), method; t_end=1.0, n_steps=10)
        y = r.outputs["net"]
        println(label, " 끝 ω_H ", y[1, end], " ω_R ", y[3, end], " 사건 ", length(r.events))
    catch e
        println(label, " 오류: ", sprint(showerror, e)[1:min(end, 120)])
    end
end

println("== D2 Fundamental: 잠긴 채 토크 계단, 여러 rtol ==")
for (label, mt) in (("DP", DormandPrince), ("BDF", BDF), ("NDF", NDF))
    line = label
    for rtol in (1e-4, 1e-5, 1e-6, 1e-7, 1e-8, 1e-10)
        try
            r = simulate(fundamental_system(), mt(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol); t_end=1.0, n_steps=10)
            y = r.outputs["net"]
            line *= @sprintf("  %.0e: ω_H %.4f", rtol, y[1, end])
        catch e
            line *= @sprintf("  %.0e: 오류", rtol)
        end
    end
    println(line)
end
