# 055a 시제품: 시험 회로 A1~A11과 해석해. 출력은 회로의 센서 순서다.
# 사용: julia --project=. prototypes/055a-electrical/circuits.jl

using LinearAlgebra
using NuriNetwork
using NuriSystem
using NuriODE: BDF, NDF, DormandPrince
include(joinpath(@__DIR__, "components.jl"))

capacitor(c; v0=0.0) = Capacitor(; capacitance_F=c, series_resistance_Ohm=0, parallel_conductance_S=0, initial_voltage_V=v0)
inductor(l) = Inductor(; inductance_H=l, series_resistance_Ohm=0, parallel_conductance_S=0)
resistor(r) = Resistor(; resistance_Ohm=r)

# A1 Op-Amp 손실 적분기: 1 V - R1 1 kΩ - (−입력), Rf 10 kΩ ∥ C 1 µF 되먹임, 부하 2 kΩ.
# 출력: v_out [V], 부하 전류 [A].
function circuit(::Val{1})
    n = PhysicalNetwork()
    add_component!(n, "Vin", DCVoltageSource(; voltage_V=1), "in", "ground")
    add_component!(n, "R1", resistor(1e3), "in", "m")
    add_component!(n, "U", OpAmp(), "ground", "m", "o")
    add_component!(n, "Rf", resistor(10e3), "m", "o")
    add_component!(n, "C", capacitor(1e-6), "m", "o")
    add_component!(n, "Vo", VoltageSensor(), "o", "ground")
    add_component!(n, "IL", CurrentSensor(), "o", "l")
    add_component!(n, "RL", resistor(2e3), "l", "ground")
    tau = 10e3 * 1e-6
    exact(t) = begin
        vc = 10 * (1 - exp(-t / tau))
        [-vc, -vc / 2e3]
    end
    return n, 30e-3, exact
end

# A2 Gyrator G = 0.01 S, 2차 쪽 C 1 µF → 1차 쪽 인덕턴스 C/G² = 0.01 H.
# 출력: 1차 전류 [A], 2차 전압 [V].
function circuit(::Val{2})
    G = 0.01
    n = PhysicalNetwork()
    add_component!(n, "Vs", DCVoltageSource(; voltage_V=1), "s", "ground")
    add_component!(n, "R", resistor(100), "s", "a")
    add_component!(n, "I1", CurrentSensor(), "a", "b")
    add_component!(n, "Gy", Gyrator(; conductance_S=G), "b", "ground", "c", "ground")
    add_component!(n, "C", capacitor(1e-6), "c", "ground")
    add_component!(n, "V2", VoltageSensor(), "c", "ground")
    tau = (1e-6 / G^2) / 100
    exact(t) = begin
        i1 = 0.01 * (1 - exp(-t / tau))
        [i1, i1 / G]
    end
    return n, 5e-4, exact
end

# A3 Ideal Transformer n = 2: 10 V - 10 Ω - 1차; 2차 - 100 Ω - 10 µF.
# v1 = n v2이므로 1차로 옮긴 임피던스는 n² Z다: R = 10 + 4 · 100 = 410 Ω, C = 10 µF / 4 = 2.5 µF.
# 출력: 1차 전류 [A], 2차 부하 전류 [A], 커패시터 전압 [V].
function circuit(::Val{3})
    n = PhysicalNetwork()
    add_component!(n, "Vs", DCVoltageSource(; voltage_V=10), "s", "ground")
    add_component!(n, "R1", resistor(10), "s", "a")
    add_component!(n, "I1", CurrentSensor(), "a", "b")
    add_component!(n, "T", IdealTransformer(; winding_ratio=2), "b", "ground", "c", "ground")
    add_component!(n, "I2", CurrentSensor(), "c", "d")
    add_component!(n, "R2", resistor(100), "d", "e")
    add_component!(n, "C", capacitor(10e-6), "e", "ground")
    add_component!(n, "VC", VoltageSensor(), "e", "ground")
    tau = 410 * 2.5e-6
    exact(t) = begin
        i1 = (10 / 410) * exp(-t / tau)
        [i1, 2 * i1, 10 * (1 - exp(-t / tau)) / 2]
    end
    return n, 7e-3, exact
end

# A4 DC 전동기: 12 V - 2 Ω - 0.01 H - 변환기 K = 0.05 V·s/rad - 관성 1e-3 kg·m², 감쇠 1e-4 N·m·s/rad.
# 상태 [i, ω]: L di/dt = V − R i − K ω, J dω/dt = K i − b ω. 출력: 전류 [A], 각속도 [rad/s], 각 [rad].
function circuit(::Val{4})
    V = 12.0
    R = 2.0
    L = 0.01
    K = 0.05
    Jm = 1e-3
    b = 1e-4
    n = PhysicalNetwork()
    add_component!(n, "Vs", DCVoltageSource(; voltage_V=V), "s", "ground")
    add_component!(n, "R", resistor(R), "s", "a")
    add_component!(n, "L", inductor(L), "a", "b")
    add_component!(n, "I", CurrentSensor(), "b", "c")
    add_component!(n, "M", RotationalElectromechanicalConverter(; constant_V_s_rad=K), "c", "ground", "w", "ground")
    add_component!(n, "J", Inertia(; inertia_kg_m2=Jm, initial_velocity_rad_s=0), "w")
    add_component!(n, "B", RotationalDamper(; damping_N_m_s_rad=b), "w", "ground")
    add_component!(n, "S", RotationalMotionSensor(), "w", "ground")
    A = [-R/L -K/L 0; K/Jm -b/Jm 0; 0 1 0]
    f = [V / L, 0, 0]
    # x(t) = ∫₀ᵗ exp(A s) f ds: 확대 행렬의 지수로 계산한다.
    exact(t) = begin
        big = zeros(4, 4)
        big[1:3, 1:3] = A
        big[1:3, 4] = f
        x = exp(big * t)[1:3, 4]
        [x[1], x[2], x[3]]
    end
    return n, 0.5, exact
end

# A5 음성 코일: 5 V - 4 Ω - 변환기 K = 2 V·s/m - 질량 0.05 kg, 스프링 400 N/m, 감쇠 0.5 N·s/m.
# i = (V − K v)/R. 상태 [x, v]: m dv/dt = K i − k x − c v. 출력: 전류 [A], 속도 [m/s], 위치 [m].
function circuit(::Val{5})
    V = 5.0
    R = 4.0
    K = 2.0
    m = 0.05
    k = 400.0
    c = 0.5
    n = PhysicalNetwork()
    add_component!(n, "Vs", DCVoltageSource(; voltage_V=V), "s", "ground")
    add_component!(n, "R", resistor(R), "s", "a")
    add_component!(n, "I", CurrentSensor(), "a", "b")
    add_component!(n, "M", TranslationalElectromechanicalConverter(; constant_V_s_m=K), "b", "ground", "x", "ground")
    add_component!(n, "m", Mass(; mass_kg=m, initial_velocity_m_s=0), "x")
    add_component!(n, "k", TranslationalSpring(; stiffness_N_m=k, initial_deformation_m=0), "x", "ground")
    add_component!(n, "c", TranslationalDamper(; damping_N_s_m=c), "x", "ground")
    add_component!(n, "S", TranslationalMotionSensor(), "x", "ground")
    A = [0 1; -k/m -(c + K^2 / R)/m]
    f = [0, K * V / (R * m)]
    exact(t) = begin
        big = zeros(3, 3)
        big[1:2, 1:2] = A
        big[1:2, 3] = f
        x = exp(big * t)[1:2, 3]
        [(V - K * x[2]) / R, x[2], x[1]]
    end
    return n, 0.5, exact
end

# 제어 원천 입력 쪽: 1 V - 1 kΩ - 1 µF, τ = 1 ms.
const TAU_IN = 1e-3

# A6 VCVS K = 5, 출력 - 500 Ω. 출력: 출력 전류 [A].
function circuit(::Val{6})
    n = PhysicalNetwork()
    add_component!(n, "Vs", DCVoltageSource(; voltage_V=1), "s", "ground")
    add_component!(n, "R", resistor(1e3), "s", "a")
    add_component!(n, "C", capacitor(1e-6), "a", "ground")
    add_component!(n, "E", VoltageControlledVoltageSource(; gain=5), "a", "ground", "o", "ground")
    add_component!(n, "I", CurrentSensor(), "o", "l")
    add_component!(n, "RL", resistor(500), "l", "ground")
    exact(t) = [5 * (1 - exp(-t / TAU_IN)) / 500]
    return n, 5e-3, exact
end

# A7 VCCS K = 1e-3 S, 출력 head - 2 µF. 출력: 출력 전류 [A], 출력 전압 [V].
function circuit(::Val{7})
    n = PhysicalNetwork()
    add_component!(n, "Vs", DCVoltageSource(; voltage_V=1), "s", "ground")
    add_component!(n, "R", resistor(1e3), "s", "a")
    add_component!(n, "C", capacitor(1e-6), "a", "ground")
    add_component!(n, "G", VoltageControlledCurrentSource(; transconductance_S=1e-3), "a", "ground", "o", "ground")
    add_component!(n, "I", CurrentSensor(), "o", "l")
    add_component!(n, "C2", capacitor(2e-6), "l", "ground")
    add_component!(n, "V", VoltageSensor(), "l", "ground")
    exact(t) = begin
        vc = 1 - exp(-t / TAU_IN)
        integral = t - TAU_IN * (1 - exp(-t / TAU_IN))
        [1e-3 * vc, 1e-3 * integral / 2e-6]
    end
    return n, 5e-3, exact
end

# A8 CCVS K = 100 Ω: 입력은 1 V - 1 kΩ - 입력 - 1 µF 직렬. 출력 - 500 Ω. 출력: 출력 전압 [V].
function circuit(::Val{8})
    n = PhysicalNetwork()
    add_component!(n, "Vs", DCVoltageSource(; voltage_V=1), "s", "ground")
    add_component!(n, "R", resistor(1e3), "s", "a")
    add_component!(n, "H", CurrentControlledVoltageSource(; transresistance_Ohm=100), "a", "b", "o", "ground")
    add_component!(n, "C", capacitor(1e-6), "b", "ground")
    add_component!(n, "RL", resistor(500), "o", "ground")
    add_component!(n, "V", VoltageSensor(), "o", "ground")
    exact(t) = begin
        i1 = 1e-3 * exp(-t / TAU_IN)
        [100 * i1]
    end
    return n, 5e-3, exact
end

# A9 CCCS K = 3: 입력은 A8과 같다. 출력 head - 500 Ω. 출력: 출력 전압 [V].
function circuit(::Val{9})
    n = PhysicalNetwork()
    add_component!(n, "Vs", DCVoltageSource(; voltage_V=1), "s", "ground")
    add_component!(n, "R", resistor(1e3), "s", "a")
    add_component!(n, "F", CurrentControlledCurrentSource(; gain=3), "a", "b", "o", "ground")
    add_component!(n, "C", capacitor(1e-6), "b", "ground")
    add_component!(n, "RL", resistor(500), "o", "ground")
    add_component!(n, "V", VoltageSensor(), "o", "ground")
    exact(t) = [3 * 1e-3 * exp(-t / TAU_IN) * 500]
    return n, 5e-3, exact
end

# A10 Floating Reference 두 개 (C 1 µF, G 1e-3 S), 기준 절점 없음. 1 mA 전류원 (+ = a), a - 2 kΩ - b.
# d = v_a − v_b: C d' = 2 I − (G + 2/R) d. 출력: 전압 v_a − v_b [V], 저항 전류 [A].
function circuit(::Val{10})
    C = 1e-6
    G = 1e-3
    R = 2e3
    I = 1e-3
    n = PhysicalNetwork()
    add_component!(n, "Is", DCCurrentSource(; current_A=I), "a", "b")
    add_component!(n, "FA", FloatingReference(; capacitance_F=C, parasitic_conductance_S=G), "a")
    add_component!(n, "FB", FloatingReference(; capacitance_F=C, parasitic_conductance_S=G), "b")
    add_component!(n, "IR", CurrentSensor(), "a", "r")
    add_component!(n, "R", resistor(R), "r", "b")
    add_component!(n, "V", VoltageSensor(), "a", "b")
    rate = (G + 2 / R) / C
    final = 2 * I / (G + 2 / R)
    exact(t) = begin
        d = final * (1 - exp(-rate * t))
        [d / R, d]
    end
    return n, 2.5e-3, exact
end

# A11 Infinite Resistance (R와 병렬)와 Open Circuit (커패시터 절점)을 붙인 RC 회로. 출력: 커패시터 전압 [V].
function circuit(::Val{11})
    n = PhysicalNetwork()
    add_component!(n, "Vs", DCVoltageSource(; voltage_V=1), "s", "ground")
    add_component!(n, "R", resistor(1e3), "s", "a")
    add_component!(n, "Rinf", InfiniteResistance(), "s", "a")
    add_component!(n, "C", capacitor(1e-6), "a", "ground")
    add_component!(n, "Open", OpenCircuit(), "a")
    add_component!(n, "V", VoltageSensor(), "a", "ground")
    exact(t) = [1 - exp(-t / TAU_IN)]
    return n, 5e-3, exact
end

const CIRCUIT_COUNT = 11

function run_circuit(k, method; solver=:auto, n_steps=100)
    network, t_end, exact = circuit(Val(k))
    system = BlockSystem()
    add_block!(system, "circuit", NetworkBlock(network; linear_solver=solver))
    result = simulate(system, method; t_end, n_steps)
    values = result.outputs["circuit"]
    reference = reduce(hcat, map(exact, result.t))
    return result, values, reference
end

function relative_error(values, reference)
    worst = 0.0
    for row in axes(reference, 1)
        scale = max(maximum(abs, reference[row, :]), 1e-300)
        worst = max(worst, maximum(abs, values[row, :] - reference[row, :]) / scale)
    end
    return worst
end

if abspath(PROGRAM_FILE) == @__FILE__
    for k in 1:CIRCUIT_COUNT
        for (name, method_type) in (("bdf", BDF), ("ndf", NDF), ("dopri5", DormandPrince))
            for solver in (:dense, :sparse)
                method = method_type(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
                try
                    _, values, reference = run_circuit(k, method; solver)
                    println("A$k $name $solver: ", relative_error(values, reference))
                catch error
                    println("A$k $name $solver: ERROR ", sprint(showerror, error)[1:min(end, 200)])
                end
            end
        end
    end
end
