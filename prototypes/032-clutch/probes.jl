# 시제품 032 확인: Simscape 검은 상자 시험 P1, P3, P6, P7, P9, P12를 시제품 클러치로 다시 풀고 Simscape 값과 비교한다.
# 사용 (저장소 최상위): julia --project=. prototypes/032-clutch/probes.jl
include("clutch_prototype.jl")

# 두 관성 B, F 사이 클러치. drive는 B에 주는 토크 블록 (Simscape 시험의 신호와 부호가 반대다), E는 맞물림 입력 블록.
function probe_system(clutch; JB=1.0, JF=1.0, wB=0.0, wF=0.0, drive=nothing, engage=nothing, limits=nothing)
    net = PhysicalNetwork()
    add_component!(net, "sensB", RotationalMotionSensor(), "b", "ground")
    add_component!(net, "sensF", RotationalMotionSensor(), "f", "ground")
    add_component!(net, "JB", Inertia(; inertia_kg_m2=JB, initial_velocity_rad_s=wB), "b")
    add_component!(net, "JF", Inertia(; inertia_kg_m2=JF, initial_velocity_rad_s=wF), "f")
    add_component!(net, "clutch", clutch, "b", "f")
    if drive !== nothing
        add_component!(net, "src", ControlledTorqueSource(), "b", "ground")
    end
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(net))
    port = 1
    if clutch.source == :fundamental
        for (k, value) in enumerate(limits)
            add_block!(system, "lim$k", Constant(value))
            connect!(system, ("lim$k", 1), ("net", k))
        end
        port = 4
    else
        if engage == :offon
            # E = 1 - step(t = 1) + step(t = 2)
            add_block!(system, "E1", Step(1.0, 1.0, 0.0; zero_crossing=true))
            add_block!(system, "E2", Step(2.0, 0.0, 1.0; zero_crossing=true))
            add_block!(system, "E", Sum([1, 1]))
            connect!(system, ("E1", 1), ("E", 1))
            connect!(system, ("E2", 1), ("E", 2))
        else
            add_block!(system, "E", engage)
        end
        connect!(system, ("E", 1), ("net", 1))
        port = 2
    end
    if drive !== nothing
        add_block!(system, "drive", drive)
        connect!(system, ("drive", 1), ("net", port))
    end
    return system
end

function report(name, system, t_end, times, method)
    empty!(LOCK_MARGINS)
    result = simulate(system, method; t_end, n_steps=1000)
    y = result.outputs["net"]
    @printf("== %s (%s): 사건 %d개, 잠김 여유 %s\n", name, nameof(typeof(method)), length(result.events),
        join([@sprintf("%.3g", m) for m in LOCK_MARGINS], ", "))
    for t in times
        k = argmin(abs.(result.t .- t))
        @printf("   t %.4f  wB %.12f  wF %.12f\n", result.t[k], y[1, k], y[3, k])
    end
    for event in result.events
        @printf("   사건 t = %.12f (%s %d)\n", event.time_s, event.block, event.index)
    end
end

logic(kinetic, static; kw...) = ClutchP{Rot}(:logic; kinetic, static, kw...)

for method in (DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-13),
        BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-13))
    # P1: Simscape 잠김 t = 20/3, 끝 wB = wF = 10/3
    report("P1", probe_system(logic(1.0, 2.0); JF=2.0, wB=10.0, engage=Constant(1.0)), 10.0, (1.0, 6.66, 10.0), method)
    # P3: t = 1에 S = 0, 잠기지 않고 역방향. 끝 (t = 2) wB 6, wF 5
    report("P3", probe_system(logic(1.0, 1.2); wF=5.0, engage=Constant(1.0), drive=Constant(3.0)), 2.0,
        (1.0, 1.5, 2.0), method)
    # P6: 처음 S = 0, 풀린 상태 -> 바로 잠김. 끝 (t = 1) wB = wF = -0.5 (Simscape 신호 +1 = Nuri -1)
    report("P6", probe_system(logic(1.0, 2.0); engage=Constant(1.0), drive=Constant(-1.0)), 1.0, (0.5, 1.0), method)
    # P7: 잠긴 채 시작, E가 t = 1에 0, t = 2에 1. t = 3에 다시 잠김, 끝 wB = wF = -1.5
    report("P7", probe_system(logic(1.0, 2.0; initial_locked=true);
        engage=:offon, drive=Constant(-1.0)), 3.5, (1.5, 2.5, 3.0, 3.5), method)
    # P9: 한 방향 클러치 (tK = tP = tM = 0). t = 1에 잠김, t = 2에 풀림. 끝 (t = 3) wB 0.5, wF 1.5
    report("P9", probe_system(ClutchP{Rot}(:fundamental; unidirectional=true); wF=1.0, limits=(0.0, 0.0, 0.0),
        drive=Step(2.0, 1.0, -1.0; zero_crossing=true)), 3.0, (1.5, 2.5, 3.0), method)
    # P12: tK 0.3, tP 2, tM -0.4, 처음 S = 0 (풀림), B에 토크 t (Simscape 신호 -t) -> t = 0.8에 역방향으로 풀림. 끝 (t = 5) wB 11.08, wF 1.42
    report("P12", probe_system(ClutchP{Rot}(:fundamental); limits=(0.3, 2.0, -0.4), drive=Ramp(; slope=1.0)), 5.0,
        (1.0, 5.0), method)
end
