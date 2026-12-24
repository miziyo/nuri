# 작업 312s: Modular Multilevel Converter 시험 모델과 독립 기준해.
#
# 팔 시험 회로: 직류 V → 전류 센서 → R → L → 팔 (+ → −) → 접지. 게이트는 구간마다 일정한 값 (켜짐 10 V, 꺼짐 0 V)이다.
# 기준해는 부분 모듈을 이상 스위칭 함수 v = s v_c로 쓴 선형 식 x' = A x + b (x = [i, v_1, …, v_N])를 구간마다 행렬
# 지수로 푼다 (블록 코드와 따로 쓴 식).
module ElectricalMMCFixtures

using LinearAlgebra
using NuriNetwork
using NuriSystem

export MMC_ARM_CASES, mmc_arm_system, mmc_arm_reference, mmc_leg_system, mmc_leg_reference

const GATE_ON_V = 10.0

# 이름 => (키워드, 원천 V, R, L, 구간 시각 [s], 구간마다 게이트 비트 (부분 모듈 순서로 이어 붙임), 구간마다 s 벡터)
const MMC_ARM_CASES = Dict{String, NamedTuple}(
    "half_bridge" => (; keywords=(; topology=:half_bridge, submodules=2, capacitance_F=1e-3,
            initial_capacitor_voltage_V=[400.0, 450.0]), voltage_V=900.0, resistance_Ohm=1.0, inductance_H=1e-3,
        times_s=[0.0, 1e-3, 2e-3, 3e-3, 4e-3],
        gates=[[1, 0, 0, 1], [1, 0, 1, 0], [0, 1, 1, 0], [0, 1, 0, 1]],
        insertion=[[1, 0], [1, 1], [0, 1], [0, 0]]),
    "full_bridge" => (; keywords=(; topology=:full_bridge, submodules=1, capacitance_F=1e-3,
            initial_capacitor_voltage_V=500.0), voltage_V=300.0, resistance_Ohm=1.0, inductance_H=1e-3,
        times_s=[0.0, 1e-3, 2e-3, 3e-3],
        gates=[[1, 0, 0, 1], [0, 1, 1, 0], [1, 0, 1, 0]],
        insertion=[[1], [-1], [0]]),
    # 1 ms 뒤 모든 게이트를 끈다: 다이오드가 전류 방향으로 이어받고 전류가 0이 되면 막힌다.
    "half_bridge_blocked" => (; keywords=(; topology=:half_bridge, submodules=2, capacitance_F=1e-3,
            initial_capacitor_voltage_V=[400.0, 450.0]), voltage_V=900.0, resistance_Ohm=1.0, inductance_H=1e-3,
        times_s=[0.0, 1e-3, 4e-3], gates=[[1, 0, 0, 1], [0, 0, 0, 0]], insertion=Vector{Int}[]))

# 구간마다 일정한 신호를 Step 합으로 만든다.
function piecewise_signal!(system, name, times_s, values)
    add_block!(system, name, Sum(ones(Int, length(values))))
    for (k, value) in enumerate(values)
        before = k == 1 ? 0.0 : values[k - 1]
        step_name = "$(name)_$k"
        if k == 1
            add_block!(system, step_name, Constant(value))
        else
            add_block!(system, step_name, Step(times_s[k], 0.0, value - before; zero_crossing=true))
        end
        connect!(system, (step_name, 1), (name, k))
    end
    return system
end

function mmc_arm_system(name; keywords...)
    case = MMC_ARM_CASES[name]
    network = PhysicalNetwork()
    add_component!(network, "source", DCVoltageSource(; voltage_V=case.voltage_V), "s", "ground")
    add_component!(network, "i_arm", CurrentSensor(), "s", "r")
    add_component!(network, "resistor", Resistor(; resistance_Ohm=case.resistance_Ohm), "r", "m")
    add_component!(network, "inductor", Inductor(; inductance_H=case.inductance_H, series_resistance_Ohm=0,
        parallel_conductance_S=0), "m", "p")
    add_component!(network, "arm", ModularMultilevelConverterArm(; case.keywords..., keywords...), "p", "ground")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    gate_count = length(case.gates[1])
    for g in 1:gate_count
        piecewise_signal!(system, "gate_$g", case.times_s, [GATE_ON_V * bits[g] for bits in case.gates])
        connect!(system, ("gate_$g", 1), ("net", g))
    end
    return system
end

# 기준해 [i, v_1, …, v_N]를 기록 시각마다 낸다.
function mmc_arm_reference(name, times_s)
    case = MMC_ARM_CASES[name]
    count = case.keywords.submodules
    capacitance_F = case.keywords.capacitance_F
    x = vcat(0.0, collect(Float64, case.keywords.initial_capacitor_voltage_V .* ones(count)))
    values = zeros(count + 1, length(times_s))
    t = 0.0
    for (k, time_s) in enumerate(times_s)
        while t < time_s
            piece = searchsortedlast(case.times_s, t)
            t_next = min(time_s, case.times_s[piece + 1])
            x = ee_mmc_propagate(x, case, case.insertion[piece], capacitance_F, t_next - t)
            t = t_next
        end
        values[:, k] = x
    end
    return values
end

function ee_mmc_propagate(x, case, insertion, capacitance_F, dt)
    count = length(insertion)
    a = zeros(count + 2, count + 2)
    a[1, 1] = -case.resistance_Ohm / case.inductance_H
    for k in 1:count
        a[1, 1 + k] = -insertion[k] / case.inductance_H
        a[1 + k, 1] = insertion[k] / capacitance_F
    end
    a[1, end] = case.voltage_V / case.inductance_H
    return (exp(a * dt) * vcat(x, 1.0))[1:(count + 1)]
end

# 다리 시험 회로 (파형 제어 등가): + = V/2, − = −V/2 (가운데 접지), a → R_load → 접지, ref = (m_u, m_l) 일정.
const MMC_LEG_CASE = (; voltage_V=1000.0, load_Ohm=10.0, arm_inductance_H=5e-3, arm_resistance_Ohm=0.5,
    capacitance_F=2e-3, submodules=2, initial_V=[260.0, 250.0, 240.0, 250.0], references=(0.7, 0.3))

function mmc_leg_system(; fidelity=:waveform_equivalent)
    case = MMC_LEG_CASE
    network = PhysicalNetwork()
    add_component!(network, "upper_source", DCVoltageSource(; voltage_V=case.voltage_V / 2), "plus", "ground")
    add_component!(network, "lower_source", DCVoltageSource(; voltage_V=case.voltage_V / 2), "ground", "minus")
    add_component!(network, "i_load", CurrentSensor(), "a", "load")
    add_component!(network, "load", Resistor(; resistance_Ohm=case.load_Ohm), "load", "ground")
    add_component!(network, "leg", ModularMultilevelConverterLeg(; fidelity, submodules=case.submodules,
        capacitance_F=case.capacitance_F, initial_capacitor_voltage_V=case.initial_V,
        arm_inductance_H=case.arm_inductance_H, arm_resistance_Ohm=case.arm_resistance_Ohm), "plus", "minus", "a")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    for (k, reference) in enumerate(case.references)
        add_block!(system, "ref_$k", Constant(reference))
        connect!(system, ("ref_$k", 1), ("net", k))
    end
    return system
end

# 기준해 [i_load, v_u1, v_u2, v_l1, v_l2]. 상태 [i_u, i_l, v_u1, v_u2, v_l1, v_l2], i_load = i_u − i_l.
function mmc_leg_reference(times_s)
    case = MMC_LEG_CASE
    m_u, m_l = case.references
    L = case.arm_inductance_H
    R = case.arm_resistance_Ohm
    Rl = case.load_Ohm
    C = case.capacitance_F
    a = zeros(7, 7)
    # L di_u/dt = V/2 − m_u (v_u1 + v_u2) − R i_u − Rl (i_u − i_l)
    a[1, :] = [-(R + Rl), Rl, -m_u, -m_u, 0, 0, case.voltage_V / 2] ./ L
    # L di_l/dt = Rl (i_u − i_l) − R i_l − m_l (v_l1 + v_l2) + V/2
    a[2, :] = [Rl, -(R + Rl), 0, 0, -m_l, -m_l, case.voltage_V / 2] ./ L
    a[3, 1] = m_u / C
    a[4, 1] = m_u / C
    a[5, 2] = m_l / C
    a[6, 2] = m_l / C
    x0 = vcat(0.0, 0.0, case.initial_V, 1.0)
    values = zeros(5, length(times_s))
    for (k, t) in enumerate(times_s)
        x = exp(a * t) * x0
        values[:, k] = vcat(x[1] - x[2], x[3:6])
    end
    return values
end

end
