# 044 재현 시험 R1~R5. 실행: julia --project=. prototypes/044-network-robustness/repro.jl
# R1 비선형 회로망의 종속 상태, R2 병렬 잠김 (Simscape double_lock.m 값), R3 동시 잠김 (묶인 포트의 충격량 되맞춤),
# R4 detent tanh Newton 걸음, R5 땅에 연결되지 않은 섬 (여전히 오류).
using NuriNetwork
using NuriSystem
using NuriODE
using Printf

const ACCURATE = NDF(; relative_tolerance=1e-10, absolute_tolerance=1e-13)

# R1: 잠긴 Fundamental 클러치 (한계 1e6)로 묶인 관성 둘 (0.05, 0.1)과 RotationalDetent (a − 기준, 비선형),
# 토크 원천 2 sin(10 t). 비교: 관성 0.15 하나와 같은 detent.
function r1_system(locked_pair)
    network = PhysicalNetwork()
    add_component!(network, "sa", RotationalMotionSensor(), "a", "ground")
    if locked_pair
        add_component!(network, "ja", Inertia(; inertia_kg_m2=0.05, initial_velocity_rad_s=1.0), "a")
        add_component!(network, "jb", Inertia(; inertia_kg_m2=0.1, initial_velocity_rad_s=1.0), "b")
        add_component!(network, "c", FundamentalFrictionClutch(; initial_state=:locked), "a", "b")
    else
        add_component!(network, "ja", Inertia(; inertia_kg_m2=0.15, initial_velocity_rad_s=1.0), "a")
    end
    add_component!(network, "det", RotationalDetent(), "a", "ground")
    add_component!(network, "ts", ControlledTorqueSource(), "a", "ground")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    add_block!(system, "tau", SineWave(; amplitude=2.0, angular_frequency_rad_s=10.0))
    if locked_pair
        for (k, value) in enumerate((1e6, 1e6, -1e6))
            add_block!(system, "lim$k", Constant(value))
            connect!(system, ("lim$k", 1), ("net", k))
        end
        connect!(system, ("tau", 1), ("net", 4))
    else
        connect!(system, ("tau", 1), ("net", 1))
    end
    return system
end

# R2: Logic-Controlled 둘 (t_f 10, t_s 12; t_f 15, t_s 18) 병렬, 처음 잠김. 관성 0.05 (a, 5 rad/s), 0.1 (b, 5 rad/s),
# 감쇠 0.3 (b − 기준), 토크 계단 0.2 s τ (a). Simscape 끝 값 (double_lock.m, ode15s rtol 1e-8).
const R2_SIMSCAPE = Dict(20.0 => (53.883575, 53.883575), 30.0 => (81.2326311, 80.1210118), 60.0 => (563.3516, 76.0775526))

function r2_system(torque)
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
    connect!(system, ("e", 1), ("net", 1))
    connect!(system, ("e", 1), ("net", 2))
    connect!(system, ("tau", 1), ("net", 3))
    return system
end

# R3: 미끄러지는 Fundamental 클러치 둘 (tK 2, tP 3; tK 1, tP 1.5) 병렬, 관성 0.05 (a, 10 rad/s), 0.1 (b, 0).
# 미끄럼이 0이 되는 순간 둘이 함께 잠긴다. 비교: 한계를 더한 클러치 하나 (tK 3, tP 4.5).
function r3_system(pair)
    network = PhysicalNetwork()
    add_component!(network, "sa", RotationalMotionSensor(), "a", "ground")
    add_component!(network, "sb", RotationalMotionSensor(), "b", "ground")
    add_component!(network, "ja", Inertia(; inertia_kg_m2=0.05, initial_velocity_rad_s=10.0), "a")
    add_component!(network, "jb", Inertia(; inertia_kg_m2=0.1), "b")
    add_component!(network, "db", RotationalDamper(; damping_N_m_s_rad=0.3), "b", "ground")
    limits = pair ? [(2.0, 3.0), (1.0, 1.5)] : [(3.0, 4.5)]
    for k in eachindex(limits)
        add_component!(network, "c$k", FundamentalFrictionClutch(), "a", "b")
    end
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    input = 1
    for (k, (kinetic, static_limit)) in enumerate(limits)
        for (name, value) in (("tk", kinetic), ("tp", static_limit), ("tm", -static_limit))
            add_block!(system, "$name$k", Constant(value))
            connect!(system, ("$name$k", 1), ("net", input))
            input += 1
        end
    end
    return system
end

# R4 (참고만: 시작 추정에서는 main에서도 수렴한다. 순환 재현은 prototypes/046-synchronizer/sy_nuri.jl SY1, SY2): 질량 1 kg (50 m/s) − TranslationalDetent (peak 500 N, 폭 3 mm, μ_v 0.1, 마찰 5 N) − 마디 n − 감쇠 1e-6 N·s/m (n − 기준).
# 마디 n의 속도는 detent 식이 정하고, 시작 추정 (0)에서 tanh가 포화되어 걸음 제한 없이는 Newton이 ±50을 오간다.
function r4_system()
    network = PhysicalNetwork()
    add_component!(network, "ms", TranslationalMotionSensor(), "s", "ground")
    add_component!(network, "m", Mass(; mass_kg=1.0, initial_velocity_m_s=50.0), "s")
    add_component!(network, "det", TranslationalDetent(; peak_force_N=500.0, notch_width_m=0.003), "s", "n")
    add_component!(network, "d", TranslationalDamper(; damping_N_s_m=1e-6), "n", "ground")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    return system
end

# R5: 저항 Ra만으로 이어진 마디 a, b (땅에 연결되지 않음). 전위가 정해지지 않아 오류여야 한다.
function r5_system()
    network = PhysicalNetwork()
    add_component!(network, "V", DCVoltageSource(), "s", "ground")
    add_component!(network, "R0", Resistor(), "s", "ground")
    add_component!(network, "Ra", Resistor(), "a", "b")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    return system
end

function report(label, action)
    try
        action()
    catch error
        println(label, ": 오류 ", first(sprint(showerror, error), 200))
    end
end

report("R1", () -> begin
    pair = simulate(r1_system(true), ACCURATE; t_end=2.0, n_steps=20).outputs["net"]
    single = simulate(r1_system(false), ACCURATE; t_end=2.0, n_steps=20).outputs["net"]
    @printf("R1: 끝 ω 묶음 %.12g 하나 %.12g, 최대 상대 차이 %.2e\n", pair[1, end], single[1, end],
        maximum(abs.(pair[1, :] .- single[1, :])) / maximum(abs, single[1, :]))
end)
for torque in (20.0, 30.0, 60.0)
    report("R2 τ $torque", () -> begin
        y = simulate(r2_system(torque), NDF(; relative_tolerance=1e-9, absolute_tolerance=1e-12); t_end=1.0, n_steps=10).outputs["net"]
        expected = R2_SIMSCAPE[torque]
        @printf("R2 τ %g: 끝 ω_A %.9g ω_B %.9g, Simscape 상대 차이 %.2e, %.2e\n", torque, y[1, end], y[3, end],
            abs(y[1, end] - expected[1]) / abs(expected[1]), abs(y[3, end] - expected[2]) / abs(expected[2]))
    end)
end
report("R3", () -> begin
    pair = simulate(r3_system(true), ACCURATE; t_end=1.0, n_steps=10)
    single = simulate(r3_system(false), ACCURATE; t_end=1.0, n_steps=10)
    difference = maximum(abs.(pair.outputs["net"][[1, 3], :] .- single.outputs["net"][[1, 3], :]))
    @printf("R3: 끝 ω_A 둘 %.12g 하나 %.12g, 최대 차이 %.2e, 사건 %d / %d\n", pair.outputs["net"][1, end],
        single.outputs["net"][1, end], difference, length(pair.events), length(single.events))
end)
report("R4", () -> begin
    y = simulate(r4_system(), ACCURATE; t_end=1.0, n_steps=10).outputs["net"]
    @printf("R4: 끝 v %.12g (거의 50)\n", y[1, end])
end)
report("R5", () -> begin
    simulate(r5_system(), BDF(); t_end=1e-3, n_steps=5)
    println("R5: 풀림 (오류여야 한다)")
end)
