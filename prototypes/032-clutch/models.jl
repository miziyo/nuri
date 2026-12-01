# 시제품 032 시험 모델 C1~C5 (Simscape 모델 benchmarks/matlab/simscape_clutch.m과 같은 블록, 같은 매개변수).
# C1: 논리 제어 클러치 (즉시), 엔진 관성 0.5 (토크 2 + 1.5 sin(πt)), 부하 관성 1 + 비틀림 스프링 4, 감쇠 0.3, 8 s.
# C2: 논리 제어 클러치 (1차 맞물림 0.1 s, tK 2, tS 3), E = 계단 0 -> 1 (t = 0.5) -> 0 (t = 3),
#     관성 0.3 (10 rad/s, 토크 0.5 sin 3t), 부하 관성 1 + 감쇠 0.4, 5 s.
# C3: 한 방향 클러치 (H = 허브, R = 링), 허브 관성 0.2 (토크 0.5 + 1.5 sin 2πt), 링 관성 1 + 감쇠 0.5, 4 s.
# C4: 하중 접촉 직선 마찰 (μs 0.3, μk 0.2, 문턱 1 N, 점성 0.1), N = 10 + 5 sin 3t, 질량 1 + 스프링 20,
#     질량 2 (힘 6 sin 1.5t), 8 s.
# C5: 하중 접촉 회전 마찰 브레이크 (고리 지름 0.15/0.1 m, μs 0.35, μk 0.3, 문턱 1 N), N = 50 − 50 cos(πt/2),
#     관성 0.5 (3 rad/s, 토크 1.2 sin 2t)와 브레이크 몸체 관성 1 + 스프링 10, 감쇠 0.5 (몸체-기준), 8 s.
#     (Simscape는 브레이크가 기준에 직접 잠기면 잠기는 순간 초기화에 실패한다: 문제 기록 032.)
# 출력: C1, C2 [wB, wF], C3 [wH, wR], C4 [vA, vB], C5 [wA, wC].
include("clutch_prototype.jl")

# C6 (기준해만): C5의 브레이크를 기준에 직접 잇는다 (관성 0.5, 3 rad/s). 잠긴 동안 상태가 변하지 않아 걸음이 커지고
#     입력에만 의존하는 풀림 감시 함수를 건너뛸 수 있으므로 maximum_step_s = 8/50 s를 준다 (Simulink 기본값과 같다).
const STOP_S = Dict("C1" => 8.0, "C2" => 5.0, "C3" => 4.0, "C4" => 8.0, "C5" => 8.0, "C6" => 8.0)
const C5_RADIUS = (0.15^3 - 0.1^3) / (0.15^2 - 0.1^2) / 3

function build(name; linear_solver=:auto)
    net = PhysicalNetwork()
    system = BlockSystem()
    sources = Pair{String, Any}[]
    if name == "C1"
        add_component!(net, "sensB", RotationalMotionSensor(), "b", "ground")
        add_component!(net, "sensF", RotationalMotionSensor(), "f", "ground")
        add_component!(net, "JB", Inertia(; inertia_kg_m2=0.5), "b")
        add_component!(net, "JF", Inertia(; inertia_kg_m2=1.0), "f")
        add_component!(net, "clutch", ClutchP{Rot}(:logic; kinetic=1.0, static=1.5), "b", "f")
        add_component!(net, "k", RotationalSpring(; stiffness_N_m_rad=4.0), "f", "ground")
        add_component!(net, "d", RotationalDamper(; damping_N_m_s_rad=1.0), "f", "ground")
        add_component!(net, "src", ControlledTorqueSource(), "b", "ground")
        push!(sources, "E" => Constant(1.0), "tau" => SineWave(; amplitude=2.5, bias=0.5, frequency_Hz=0.5))
    elseif name == "C2"
        add_component!(net, "sensB", RotationalMotionSensor(), "b", "ground")
        add_component!(net, "sensF", RotationalMotionSensor(), "f", "ground")
        add_component!(net, "JB", Inertia(; inertia_kg_m2=0.3, initial_velocity_rad_s=10.0), "b")
        add_component!(net, "JF", Inertia(; inertia_kg_m2=1.0), "f")
        add_component!(net, "clutch", ClutchP{Rot}(:logic; kinetic=2.0, static=3.0, transition=:first_order,
            time_constant=0.1), "b", "f")
        add_component!(net, "d", RotationalDamper(; damping_N_m_s_rad=0.4), "f", "ground")
        add_component!(net, "src", ControlledTorqueSource(), "b", "ground")
        push!(sources, "E" => :steps, "tau" => SineWave(; amplitude=0.5, angular_frequency_rad_s=3.0))
    elseif name == "C3"
        add_component!(net, "sensH", RotationalMotionSensor(), "h", "ground")
        add_component!(net, "sensR", RotationalMotionSensor(), "r", "ground")
        add_component!(net, "JH", Inertia(; inertia_kg_m2=0.2), "h")
        add_component!(net, "JR", Inertia(; inertia_kg_m2=1.0), "r")
        add_component!(net, "clutch", ClutchP{Rot}(:fundamental; unidirectional=true), "h", "r")
        add_component!(net, "d", RotationalDamper(; damping_N_m_s_rad=0.5), "r", "ground")
        add_component!(net, "src", ControlledTorqueSource(), "h", "ground")
        push!(sources, "tK" => Constant(0.0), "tP" => Constant(0.0), "tM" => Constant(0.0),
            "tau" => SineWave(; amplitude=1.5, bias=0.5, frequency_Hz=1.0))
    elseif name == "C4"
        add_component!(net, "sensA", TranslationalMotionSensor(), "a", "ground")
        add_component!(net, "sensB", TranslationalMotionSensor(), "b", "ground")
        add_component!(net, "ma", Mass(; mass_kg=1.0), "a")
        add_component!(net, "mb", Mass(; mass_kg=2.0), "b")
        add_component!(net, "k", TranslationalSpring(; stiffness_N_m=20.0), "a", "ground")
        add_component!(net, "friction", ClutchP{Tr}(:loaded; kinetic=0.2, static=0.3, threshold=1.0, viscous=0.1),
            "a", "b")
        add_component!(net, "src", ControlledForceSource(), "b", "ground")
        push!(sources, "N" => SineWave(; amplitude=5.0, bias=10.0, angular_frequency_rad_s=3.0),
            "force" => SineWave(; amplitude=6.0, angular_frequency_rad_s=1.5))
    elseif name == "C6"
        add_component!(net, "sensA", RotationalMotionSensor(), "a", "ground")
        add_component!(net, "JA", Inertia(; inertia_kg_m2=0.5, initial_velocity_rad_s=3.0), "a")
        add_component!(net, "brake", ClutchP{Rot}(:loaded; kinetic=0.3, static=0.35, threshold=1.0,
            radius=C5_RADIUS), "a", "ground")
        add_component!(net, "src", ControlledTorqueSource(), "a", "ground")
        push!(sources, "N" => SineWave(; amplitude=50.0, bias=50.0, frequency_Hz=0.25, phase_rad=-pi / 2),
            "tau" => SineWave(; amplitude=1.2, angular_frequency_rad_s=2.0))
    else
        add_component!(net, "sensA", RotationalMotionSensor(), "a", "ground")
        add_component!(net, "sensC", RotationalMotionSensor(), "c", "ground")
        add_component!(net, "JA", Inertia(; inertia_kg_m2=0.5, initial_velocity_rad_s=3.0), "a")
        add_component!(net, "JC", Inertia(; inertia_kg_m2=1.0), "c")
        add_component!(net, "brake", ClutchP{Rot}(:loaded; kinetic=0.3, static=0.35, threshold=1.0,
            radius=C5_RADIUS), "a", "c")
        add_component!(net, "k", RotationalSpring(; stiffness_N_m_rad=10.0), "c", "ground")
        add_component!(net, "d", RotationalDamper(; damping_N_m_s_rad=0.5), "c", "ground")
        add_component!(net, "src", ControlledTorqueSource(), "a", "ground")
        # N = 20 − 20 cos(πt/2) = 20 + 20 sin(πt/2 − π/2)
        push!(sources, "N" => SineWave(; amplitude=50.0, bias=50.0, frequency_Hz=0.25, phase_rad=-pi / 2),
            "tau" => SineWave(; amplitude=1.2, angular_frequency_rad_s=2.0))
    end
    add_block!(system, "net", NetworkBlock(net; linear_solver))
    for (port, (label, block)) in enumerate(sources)
        if block == :steps
            add_block!(system, "E1", Step(0.5, 0.0, 1.0; zero_crossing=true))
            add_block!(system, "E2", Step(3.0, 0.0, -1.0; zero_crossing=true))
            add_block!(system, label, Sum([1, 1]))
            connect!(system, ("E1", 1), (label, 1))
            connect!(system, ("E2", 1), (label, 2))
        else
            add_block!(system, label, block)
        end
        connect!(system, (label, 1), ("net", port))
    end
    return system
end

const OUTPUT_ROWS = Dict("C1" => [1, 3], "C2" => [1, 3], "C3" => [1, 3], "C4" => [1, 3], "C5" => [1, 3], "C6" => [1, 2])

model_method(method, name) = name == "C6" ? NuriODE.with_maximum_step(method, STOP_S[name] / 50) : method

model_outputs(result, name) = result.outputs["net"][OUTPUT_ROWS[name], :]

function main()
    for name in (isempty(ARGS) ? ["C1", "C2", "C3", "C4", "C5"] : ARGS)
        empty!(LOCK_MARGINS)
        fine = simulate(build(name), model_method(DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-15), name);
            t_end=STOP_S[name], n_steps=100)
        margins = copy(LOCK_MARGINS)
        reference = model_outputs(fine, name)
        @printf("%s: 사건 %d개 (시각 %s)\n   잠김 판정 여유 (토크 한계까지, 최소) %s\n", name, length(fine.events),
            join([@sprintf("%.4f", e.time_s) for e in fine.events], " "),
            isempty(margins) ? "-" : @sprintf("%.3g (%d번, 부호: + 잠김, − 통과)", minimum(abs, margins), length(margins)))
        for (label, kind) in (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF)), solver in (:auto, :sparse)
            for rtol in (1e-6, 1e-9)
                method = model_method(kind(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol), name)
                result = simulate(build(name; linear_solver=solver), method; t_end=STOP_S[name], n_steps=100)
                outputs = model_outputs(result, name)
                error = maximum(maximum(abs.(outputs[k, :] .- reference[k, :])) / maximum(abs, reference[k, :])
                    for k in axes(reference, 1))
                @printf("   %-6s rtol %.0e  오차 %.1e  사건 %d\n", label, rtol, error, length(result.events))
            end
        end
    end
end

if abspath(PROGRAM_FILE) == @__FILE__
    main()
end
