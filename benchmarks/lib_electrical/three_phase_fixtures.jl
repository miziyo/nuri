# 작업 306b: 3상 원천, RLC·부하, 연결 블록의 시험 모델 T1~T6과 기준해를 만든다.
#
# 기준해는 블록 코드와 따로 쓴 상별 회로 식이다. 상태가 있으면 NuriODE DOPRI5 (rtol 1e-12)로 풀고, 대수 절점 전압은
# 작은 선형 계를 직접 푼다. 상 a, b, c의 위상은 0, −2π/3, +2π/3이다.
# - T1: Voltage Source (Three-Phase) 기본값 (선간 122.5 V, 60 Hz, X/R 15, S_sc 1 MVA) → Y 부하 직렬 RL (10 Ω, 20 mH),
#       두 중성점 접지. 출력 상 전류. 0.1 s.
# - T2: 원천 고조파 (5차 0.1, 7차 0.05), 직렬 RL 0.5 Ω·2 mH, 선간 400 V 50 Hz → Δ 부하 병렬 RC (20 Ω, 100 µF,
#       기생 0.1 Ω은 R·C 병렬 묶음 앞에 직렬 (312h, Simscape)) + Delta Reference. 출력 상 전류. 0.05 s.
# - T3: Current Source (Three-Phase) 10 A 실효 50 Hz → RLC (Three-Phase) 병렬 RL (5 Ω, 10 mH) → Grounded Neutral.
#       출력 상 전압. 0.1 s.
# - T4: Controlled Voltage Source (Three-Phase) 사인 입력 (V_t 400 V, φ = 0.5 sin(4π t), 50 Hz) → RLC (Three-Phase) R 1 Ω
#       → Y 부하 병렬 RLC 정격 전력 (400 V, 3 kW, Q_L 1 kvar, Q_C −0.5 kvar). 출력 상 전류. 0.1 s.
# - T5: Controlled Current Source (Three-Phase) 순시 입력 (10 A 50 Hz 3상 사인), 병렬 누설 1 mS → Phase Permute
#       → Y 부하 R 2 Ω, 중성점은 Electrical Reference. 출력 a2, b2, c2 전압. 0.05 s.
# - T6: 이상 원천 (선간 400 V 50 Hz) → Phase Splitter (+ Open Circuit (Three-Phase)) → RLC (Three-Phase) R 10 Ω
#       → Floating Neutral (1e-12 S). 출력 상 전류. 0.05 s.
module ElectricalThreePhaseFixtures

using LinearAlgebra
using NuriNetwork
using NuriODE: DormandPrince, ODEProblem, solve_ode
using NuriSystem

export THREE_PHASE_CASE_NAMES, THREE_PHASE_CASES, three_phase_case_system, three_phase_reference_outputs,
       three_phase_relative_error

const THREE_PHASE_CASE_NAMES = ("T1", "T2", "T3", "T4", "T5", "T6")
const THREE_PHASE_CASES = Dict("T1" => (stop_s=0.1, steps=400), "T2" => (stop_s=0.05, steps=500),
    "T3" => (stop_s=0.1, steps=400), "T4" => (stop_s=0.1, steps=500), "T5" => (stop_s=0.05, steps=200),
    "T6" => (stop_s=0.05, steps=200))

const OFFSETS = (0.0, -2pi / 3, 2pi / 3)
const PHASES = ("a", "b", "c")

const T1 = (V=sqrt(3) * 100 / sqrt(2), f=60.0, R=10.0, L=0.02)
const T2 = (V=400.0, f=50.0, Rs=0.5, Ls=2e-3, orders=(5.0, 7.0), ratios=(0.1, 0.05), R=20.0, C=1e-4, r=0.1)
const T3 = (I=10.0, f=50.0, R=5.0, L=0.01)
const T4 = (V=400.0, f=50.0, R1=1.0, P=3000.0, QL=1000.0, QC=-500.0)
const T5 = (I=10.0, f=50.0, G=1e-3, R=2.0)
const T6 = (V=400.0, f=50.0, R=10.0, G=1e-12)

# 3상 전류계를 from (a, b, c) → to (a, b, c) 사이에 둔다.
function add_current_sensor!(network, from, to)
    add_component!(network, "current", ThreePhaseCurrentSensor(), "$(from)a", "$(from)b", "$(from)c", "$(to)a",
        "$(to)b", "$(to)c")
    return network
end

function add_voltage_sensors!(network, prefix)
    for phase in PHASES
        add_component!(network, "voltage_$phase", VoltageSensor(), "$prefix$phase", "ground")
    end
    return network
end

function three_phase_case_system(name)
    network = PhysicalNetwork()
    system = BlockSystem()
    if name == "T1"
        add_component!(network, "source", ThreePhaseVoltageSource(), "sa", "sb", "sc", "ground")
        add_current_sensor!(network, "s", "l")
        load = ThreePhaseLoad(; parameterization=:values, structure=:series_RL, resistance_Ohm=T1.R, inductance_H=T1.L)
        add_component!(network, "load", load, "la", "lb", "lc", "ground")
    elseif name == "T2"
        source = ThreePhaseVoltageSource(; line_voltage_rms_V=T2.V, frequency_Hz=T2.f, impedance=:series_rl,
            resistance_Ohm=T2.Rs, inductance_H=T2.Ls, harmonic_orders=collect(T2.orders),
            harmonic_ratios=collect(T2.ratios))
        add_component!(network, "source", source, "sa", "sb", "sc", "ground")
        add_current_sensor!(network, "s", "l")
        load = ThreePhaseLoad(; connection=:delta, parameterization=:values, structure=:parallel_RC, resistance_Ohm=T2.R,
            capacitance_F=T2.C, capacitor_series_resistance_Ohm=T2.r)
        add_component!(network, "load", load, "la", "lb", "lc")
        add_component!(network, "reference", DeltaReference(), "la", "lb", "lc")
    elseif name == "T3"
        add_component!(network, "source", ThreePhaseCurrentSource(; current_rms_A=T3.I, frequency_Hz=T3.f), "a", "b",
            "c", "ground")
        rlc = RLCThreePhase(; structure=:parallel_RL, resistance_Ohm=T3.R, inductance_H=T3.L)
        add_component!(network, "rlc", rlc, "a", "b", "c", "na", "nb", "nc")
        add_component!(network, "neutral", GroundedNeutral(), "na", "nb", "nc")
        add_voltage_sensors!(network, "")
    elseif name == "T4"
        source = ControlledThreePhaseSource(; input_type=:sinusoidal, frequency_Hz=T4.f)
        add_component!(network, "source", source, "sa", "sb", "sc", "ground")
        add_current_sensor!(network, "s", "f")
        add_component!(network, "feeder", RLCThreePhase(; resistance_Ohm=T4.R1), "fa", "fb", "fc", "la", "lb", "lc")
        load = ThreePhaseLoad(; structure=:parallel_RLC, rated_voltage_V=T4.V, real_power_W=T4.P, frequency_Hz=T4.f,
            inductive_power_var=T4.QL, capacitive_power_var=T4.QC)
        add_component!(network, "load", load, "la", "lb", "lc", "ground")
        add_block!(system, "magnitude", SineWave(; amplitude=0, bias=T4.V, frequency_Hz=1))
        add_block!(system, "angle", SineWave(; amplitude=0.5, frequency_Hz=2))
        add_block!(system, "net", NetworkBlock(network))
        connect!(system, ("magnitude", 1), ("net", 1))
        connect!(system, ("angle", 1), ("net", 2))
        return system
    elseif name == "T5"
        source = ControlledThreePhaseSource(; quantity=:current, parasitic_conductance_S=T5.G)
        add_component!(network, "source", source, "a1", "b1", "c1", "n")
        add_component!(network, "permute", PhasePermute(), "a1", "b1", "c1", "a2", "b2", "c2")
        load = ThreePhaseLoad(; parameterization=:values, resistance_Ohm=T5.R)
        add_component!(network, "load", load, "a2", "b2", "c2", "n")
        add_component!(network, "reference", ElectricalReference(), "n")
        for phase in PHASES
            add_component!(network, "voltage_$phase", VoltageSensor(), "$(phase)2", "ground")
        end
        for phase in 1:3
            add_block!(system, "current_$phase", SineWave(; amplitude=sqrt(2) * T5.I, frequency_Hz=T5.f,
                phase_rad=OFFSETS[phase]))
        end
        add_block!(system, "net", NetworkBlock(network))
        for phase in 1:3
            connect!(system, ("current_$phase", 1), ("net", phase))
        end
        return system
    else
        source = ThreePhaseVoltageSource(; line_voltage_rms_V=T6.V, frequency_Hz=T6.f, impedance=:none)
        add_component!(network, "source", source, "sa", "sb", "sc", "ground")
        add_component!(network, "splitter", PhaseSplitter(), "sa", "sb", "sc", "pa", "pb", "pc")
        add_component!(network, "open", OpenCircuitThreePhase(), "pa", "pb", "pc")
        add_current_sensor!(network, "p", "r")
        add_component!(network, "rlc", RLCThreePhase(; resistance_Ohm=T6.R), "ra", "rb", "rc", "na", "nb", "nc")
        add_component!(network, "neutral", FloatingNeutral(; parasitic_conductance_S=T6.G), "na", "nb", "nc")
    end
    add_block!(system, "net", NetworkBlock(network))
    return system
end

# ---------------------------------------------------------------------------------------------------------------
# 기준해

function solve_states(rhs!, state, output, times_s)
    method = DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-12)
    values = reduce(hcat, [output(state, times_s[1])])
    for k in 2:length(times_s)
        problem = ODEProblem(rhs!, state, (times_s[k - 1], times_s[k]))
        state = solve_ode(problem, method).x[:, end]
        values = hcat(values, output(state, times_s[k]))
    end
    return values
end

peak_phase_voltage(line_voltage_rms_V) = sqrt(2) * line_voltage_rms_V / sqrt(3)

function t1_reference(times_s)
    # X/R 원천 임피던스: R_s = V²/(S_sc √(1 + 15²)), L_s = 15 R_s/(2π f).
    source_R = T1.V^2 / (1e6 * sqrt(1 + 15^2))
    source_L = 15 * source_R / (2pi * T1.f)
    peak = peak_phase_voltage(T1.V)
    function rhs!(dx, x, t)
        for k in 1:3
            v = peak * sin(2pi * T1.f * t + OFFSETS[k])
            dx[k] = (v - (source_R + T1.R) * x[k]) / (source_L + T1.L)
        end
        return nothing
    end
    return solve_states(rhs!, zeros(3), (x, t) -> copy(x), times_s)
end

function t2_source_voltage(k, t)
    peak = peak_phase_voltage(T2.V)
    angle = 2pi * T2.f * t + OFFSETS[k]
    value = sin(angle)
    for (order, ratio) in zip(T2.orders, T2.ratios)
        value += ratio * sin(order * angle)
    end
    return peak * value
end

# T2 절점 전압 (e_a, e_b, e_c)와 Delta Reference 전류: 선 전류 i, 축전기 전압 v_ab, v_bc, v_ca에서 선형 계를 푼다.
function t2_nodes(x)
    line = x[1:3]
    capacitor = x[4:6]
    g = 1 / T2.r    # 기생 저항은 병렬 묶음 (R, C) 전체와 직렬이다: I_ab = (e_a − e_b − v_ab)/r
    # 가지 ab: I_ab = g (e_a − e_b) − v_ab/r. 마디 a: i_a = I_ab − I_ca + i_ref.
    matrix = zeros(4, 4)
    rhs = zeros(4)
    branches = ((1, 2), (2, 3), (3, 1))
    for (index, (from, to)) in enumerate(branches)
        offset = -capacitor[index] / T2.r
        # 마디 from에서 나감 (+), 마디 to로 들어감 (−).
        matrix[from, from] += g
        matrix[from, to] -= g
        rhs[from] -= offset
        matrix[to, to] += g
        matrix[to, from] -= g
        rhs[to] += offset
    end
    for k in 1:3
        matrix[k, 4] = 1.0
        rhs[k] += line[k]
        matrix[4, k] = 1.0
    end
    return matrix \ rhs
end

function t2_reference(times_s)
    function rhs!(dx, x, t)
        nodes = t2_nodes(x)
        for k in 1:3
            dx[k] = (t2_source_voltage(k, t) - T2.Rs * x[k] - nodes[k]) / T2.Ls
        end
        branches = ((1, 2), (2, 3), (3, 1))
        for (index, (from, to)) in enumerate(branches)
            branch_current = (nodes[from] - nodes[to] - x[3 + index]) / T2.r
            dx[3 + index] = (branch_current - x[3 + index] / T2.R) / T2.C
        end
        return nothing
    end
    return solve_states(rhs!, zeros(6), (x, t) -> x[1:3], times_s)
end

function t3_reference(times_s)
    peak = sqrt(2) * T3.I
    source(k, t) = peak * sin(2pi * T3.f * t + OFFSETS[k])
    function rhs!(dx, x, t)
        for k in 1:3
            dx[k] = T3.R * (source(k, t) - x[k]) / T3.L
        end
        return nothing
    end
    output(x, t) = [T3.R * (source(k, t) - x[k]) for k in 1:3]
    return solve_states(rhs!, zeros(3), output, times_s)
end

function t4_reference(times_s)
    omega = 2pi * T4.f
    R = T4.V^2 / T4.P
    L = T4.V^2 / (omega * T4.QL)
    C = -T4.QC / (omega * T4.V^2)
    peak = peak_phase_voltage(T4.V)
    source(k, t) = peak * sin(omega * t + 0.5 * sin(4pi * t) + OFFSETS[k])
    # 상태 [e_k (축전기 전압), i_L,k].
    function rhs!(dx, x, t)
        for k in 1:3
            node = x[k]
            feed = (source(k, t) - node) / T4.R1
            dx[k] = (feed - node / R - x[3 + k]) / C
            dx[3 + k] = node / L
        end
        return nothing
    end
    output(x, t) = [(source(k, t) - x[k]) / T4.R1 for k in 1:3]
    return solve_states(rhs!, zeros(6), output, times_s)
end

function t5_reference(times_s)
    values = zeros(3, length(times_s))
    for (column, t) in enumerate(times_s)
        currents = [sqrt(2) * T5.I * sin(2pi * T5.f * t + OFFSETS[k]) for k in 1:3]
        # a1 → c2, b1 → a2, c1 → b2. 마디 전압 = i/(1/R + G).
        scale = 1 / (1 / T5.R + T5.G)
        values[1, column] = scale * currents[2]
        values[2, column] = scale * currents[3]
        values[3, column] = scale * currents[1]
    end
    return values
end

function t6_reference(times_s)
    peak = peak_phase_voltage(T6.V)
    values = zeros(3, length(times_s))
    for (column, t) in enumerate(times_s)
        voltages = [peak * sin(2pi * T6.f * t + OFFSETS[k]) for k in 1:3]
        neutral = sum(voltages) / T6.R / (3 / T6.R + T6.G)
        for k in 1:3
            values[k, column] = (voltages[k] - neutral) / T6.R
        end
    end
    return values
end

function three_phase_reference_outputs(name, times_s)
    if name == "T1"
        return t1_reference(times_s)
    elseif name == "T2"
        return t2_reference(times_s)
    elseif name == "T3"
        return t3_reference(times_s)
    elseif name == "T4"
        return t4_reference(times_s)
    elseif name == "T5"
        return t5_reference(times_s)
    elseif name == "T6"
        return t6_reference(times_s)
    end
    throw(ArgumentError("unknown case $name"))
end

# 세 상 전체의 최대 크기로 나눈 상대 오차.
function three_phase_relative_error(result, reference)
    scale = max(1e-12, maximum(abs, reference))
    return maximum(abs, result .- reference) / scale
end

end
