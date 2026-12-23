# 작업 311e: One-/Two-/Four-Quadrant Chopper의 시험 모델과 기준해를 만든다.
#
# 게이트는 311d와 같다: G = 10 sin(2π f t) + 7 [V] (sin ωt > −0.1에서 켜짐, 듀티 ≈ 0.532), 반대 게이트
# −10 sin(2π f t) + 5 [V], f = 10 kHz, 문턱 6 V. 스위치 R_on = 1 mΩ, G_off = 1e-5 S, 다이오드 V_f = 0.8 V, R_on = 1 mΩ,
# G_off = 1e-5 S. 1쪽 원천 48 V. 출력 [부하 전류 (2+에서 나감), 원천 전류 (1+로 들어감)], 3 ms, 기록 60 구간.
# - C1: One-Quadrant class A, 부하 2+ → 2 Ω → 5 mH → 접지. 게이트 G.
# - C2: One-Quadrant class B, 2쪽 2+ → 0.5 Ω → 5 mH → 기전력 24 V → 접지 (에너지를 1쪽으로 돌려보냄). 게이트 G.
# - C3: Two-Quadrant 1·2사분면, 2+ → 1 Ω → 5 mH → 기전력 30 V → 접지 (평균 전류 음수). 게이트 [G, 반대].
# - C4: Two-Quadrant 1·4사분면, 떠 있는 부하 2+ → 1 Ω → 20 mH → 2−. 게이트 [G, G].
# - C5: Four-Quadrant, 떠 있는 부하 2+ → 1 Ω → 20 mH → 2−. 게이트 [G, 반대, 반대, G] (양극 PWM).
# 기준해는 블록 코드와 따로 쓴 연결표다. 스위치 모드는 게이트의 해석적 교차 시각으로 정하고, 다이오드 모드는 부호
# 검사와 이분법으로 정한다. 모드가 같은 구간에서는 아핀 상태 식 (상태 [i_L, 1])을 행렬 지수로 푼다.
module ElectricalChopperFixtures

using LinearAlgebra
using NuriNetwork
using NuriSystem

export CHOPPER_CASE_NAMES, CHOPPER_CASES, chopper_case_system, chopper_reference_outputs, chopper_relative_error

const CHOPPER_CASE_NAMES = ("C1", "C2", "C3", "C4", "C5")
const CHOPPER_CASES = Dict(name => (stop_s=3e-3, steps=60) for name in CHOPPER_CASE_NAMES)

const GATE = (frequency_Hz=1e4, amplitude_V=10.0, bias_V=7.0, threshold_V=6.0)
const COMPLEMENT = (amplitude_V=-10.0, bias_V=5.0)
const SWITCH = (on_Ohm=1e-3, off_S=1e-5)
const DIODE = (forward_V=0.8, on_Ohm=1e-3, off_S=1e-5)
const SUPPLY_V = 48.0
# 부하 (R [Ω], L [H], 기전력 [V], 떠 있음).
const LOAD = Dict("C1" => (R=2.0, L=5e-3, emf_V=0.0), "C2" => (R=0.5, L=5e-3, emf_V=24.0),
    "C3" => (R=1.0, L=5e-3, emf_V=30.0), "C4" => (R=1.0, L=20e-3, emf_V=0.0), "C5" => (R=1.0, L=20e-3, emf_V=0.0))

function chopper_block(name)
    common = (; on_resistance_Ohm=SWITCH.on_Ohm, off_conductance_S=SWITCH.off_S, threshold_V=GATE.threshold_V,
        diode_forward_voltage_V=DIODE.forward_V, diode_on_resistance_Ohm=DIODE.on_Ohm,
        diode_off_conductance_S=DIODE.off_S)
    if name == "C1"
        return OneQuadrantChopper(; common...)
    elseif name == "C2"
        return OneQuadrantChopper(; chopper_type=:class_b, common...)
    elseif name == "C3"
        return TwoQuadrantChopper(; common...)
    elseif name == "C4"
        return TwoQuadrantChopper(; modeling=:first_fourth, common...)
    end
    return FourQuadrantChopper(; common...)
end

# 게이트 순서 (1 = G, 2 = 반대).
function gate_kinds(name)
    if name == "C3"
        return (1, 2)
    elseif name == "C4"
        return (1, 1)
    elseif name == "C5"
        return (1, 2, 2, 1)
    end
    return (1,)
end

floating_load(name) = name == "C4" || name == "C5"

"""
    chopper_case_system(name)

시험 모델의 BlockSystem이다. 회로망 블록 이름은 "net"이다.
"""
function chopper_case_system(name)
    load = LOAD[name]
    network = PhysicalNetwork()
    add_component!(network, "supply", DCVoltageSource(; voltage_V=SUPPLY_V), "s", "ground")
    add_component!(network, "input_current", CurrentSensor(), "s", "p1")
    negative = floating_load(name) ? "n2" : "ground"
    add_component!(network, "chopper", chopper_block(name), "p1", "ground", "p2", negative)
    add_component!(network, "load_current", CurrentSensor(), "p2", "q")
    add_component!(network, "load_r", Resistor(; resistance_Ohm=load.R), "q", "m")
    if load.emf_V == 0
        add_component!(network, "load_l", Inductor(; inductance_H=load.L, parallel_conductance_S=0), "m", negative)
    else
        add_component!(network, "load_l", Inductor(; inductance_H=load.L, parallel_conductance_S=0), "m", "e")
        add_component!(network, "emf", DCVoltageSource(; voltage_V=load.emf_V), "e", "ground")
    end
    system = BlockSystem()
    add_block!(system, "gate", SineWave(; amplitude=GATE.amplitude_V, bias=GATE.bias_V, frequency_Hz=GATE.frequency_Hz))
    add_block!(system, "complement", SineWave(; amplitude=COMPLEMENT.amplitude_V, bias=COMPLEMENT.bias_V,
        frequency_Hz=GATE.frequency_Hz))
    add_block!(system, "net", NetworkBlock(network))
    for (k, kind) in enumerate(gate_kinds(name))
        connect!(system, (kind == 1 ? "gate" : "complement", 1), ("net", k))
    end
    return system
end

# ---------------------------------------------------------------------------------------------------------------
# 연결표. 마디 0 = 접지 (1−), 1 = 1+ (원천, 고정), 3 = 2+, 4 = 2− (떠 있으면, 아니면 0), 5 = R과 L 사이,
# 6 = 기전력 마디 (고정). 소자: (:R, R, n₊, n₋), (:L, n₊, n₋) (상태 i_L), (:S, 게이트 번호, n₊, n₋), (:D, 애노드, 캐소드).

function chopper_netlist(name)
    load = LOAD[name]
    minus = floating_load(name) ? 4 : 0
    elements = Any[(:R, load.R, 3, 5), (:L, 5, load.emf_V == 0 ? minus : 6)]
    if name == "C1"
        append!(elements, [(:S, 1, 1, 3), (:D, 0, 3)])
    elseif name == "C2"
        append!(elements, [(:S, 1, 3, 0), (:D, 3, 1)])
    elseif name == "C3"
        append!(elements, [(:S, 1, 1, 3), (:D, 3, 1), (:S, 2, 3, 0), (:D, 0, 3)])
    elseif name == "C4"
        append!(elements, [(:S, 1, 1, 3), (:S, 2, 4, 0), (:D, 0, 3), (:D, 4, 1)])
    else
        append!(elements, [(:S, 1, 1, 3), (:D, 3, 1), (:S, 2, 3, 0), (:D, 0, 3), (:S, 3, 1, 4), (:D, 4, 1),
            (:S, 4, 4, 0), (:D, 0, 4)])
    end
    return elements
end

gate_value(kind, t) = kind == 1 ? GATE.amplitude_V * sin(2pi * GATE.frequency_Hz * t) + GATE.bias_V :
    COMPLEMENT.amplitude_V * sin(2pi * GATE.frequency_Hz * t) + COMPLEMENT.bias_V

# 게이트가 문턱을 지나는 시각: sin ωt = −0.1. 두 게이트 모두 같은 시각에 바뀐다.
function gate_crossings(stop_s)
    omega = 2pi * GATE.frequency_Hz
    base = asin(-0.1)
    times = Float64[]
    for n in 0:ceil(Int, stop_s * GATE.frequency_Hz) + 1
        for angle in (2pi * n + base, 2pi * n + pi - base)
            t = angle / omega
            if t > 0 && t < stop_s
                push!(times, t)
            end
        end
    end
    return sort(times)
end

element_nodes(element) = element[1] === :R || element[1] === :S ? (element[3], element[4]) : (element[2], element[3])

struct ChopperCircuit
    elements::Vector{Any}
    fixed::Dict{Int, Float64}
    unknown::Vector{Int}
    inductance_H::Float64
end

function ChopperCircuit(name)
    elements = chopper_netlist(name)
    fixed = Dict(0 => 0.0, 1 => SUPPLY_V, 6 => LOAD[name].emf_V)
    nodes = Int[]
    for element in elements
        positive, negative = element_nodes(element)
        push!(nodes, positive)
        push!(nodes, negative)
    end
    unknown = setdiff(sort(unique(nodes)), collect(keys(fixed)))
    return ChopperCircuit(elements, fixed, unknown, LOAD[name].L)
end

# 소자 전류 (n₊ → n₋). x = [i_L, 1].
function element_current(element, index, voltage, x, switch_modes, diode_modes)
    kind = element[1]
    if kind === :R
        return (voltage[element[3]] - voltage[element[4]]) / element[2]
    elseif kind === :L
        return x[1]
    elseif kind === :S
        drop = voltage[element[3]] - voltage[element[4]]
        if switch_modes[element[2]] == 1
            return drop / SWITCH.on_Ohm
        end
        return SWITCH.off_S * drop
    end
    drop = voltage[element[2]] - voltage[element[3]]
    if diode_modes[index] == 1
        return (drop - DIODE.forward_V * x[2]) / DIODE.on_Ohm + DIODE.off_S * DIODE.forward_V * x[2]
    end
    return DIODE.off_S * drop
end

function circuit_balance(circuit, x, unknown_V, switch_modes, diode_modes)
    voltage = Dict{Int, Float64}(node => value * x[2] for (node, value) in circuit.fixed)
    for (index, node) in enumerate(circuit.unknown)
        voltage[node] = unknown_V[index]
    end
    leaving = Dict{Int, Float64}(node => 0.0 for node in keys(voltage))
    currents = zeros(length(circuit.elements))
    for (index, element) in enumerate(circuit.elements)
        current = element_current(element, index, voltage, x, switch_modes, diode_modes)
        positive, negative = element_nodes(element)
        currents[index] = current
        leaving[positive] += current
        leaving[negative] -= current
    end
    return [leaving[node] for node in circuit.unknown], voltage, currents, leaving[1]
end

# 마디 전압을 푼다 (식은 x에 선형이다). 반환: (dx, 출력 [부하 전류, 원천 전류], 다이오드 감시 값).
function circuit_solution(circuit, x, switch_modes, diode_modes)
    count = length(circuit.unknown)
    base = circuit_balance(circuit, x, zeros(count), switch_modes, diode_modes)[1]
    zero_state = zeros(2)
    zero_base = circuit_balance(circuit, zero_state, zeros(count), switch_modes, diode_modes)[1]
    matrix = zeros(count, count)
    for j in 1:count
        unit = zeros(count)
        unit[j] = 1.0
        matrix[:, j] = circuit_balance(circuit, zero_state, unit, switch_modes, diode_modes)[1] .- zero_base
    end
    unknown_V = -(matrix \ base)
    _, voltage, currents, source_leaving = circuit_balance(circuit, x, unknown_V, switch_modes, diode_modes)
    inductor = circuit.elements[2]
    dx = [(voltage[inductor[2]] - voltage[inductor[3]]) / circuit.inductance_H, 0.0]
    guards = Dict{Int, Float64}()
    for (index, element) in enumerate(circuit.elements)
        if element[1] === :D
            # 꺼짐: v − V_f > 0이면 켠다. 켜짐: v − V_f < 0이면 끈다.
            drop = voltage[element[2]] - voltage[element[3]] - DIODE.forward_V * x[2]
            guards[index] = diode_modes[index] == 1 ? -drop : drop
        end
    end
    return dx, [currents[1], source_leaving], guards
end

function affine_matrix(circuit, switch_modes, diode_modes)
    A = zeros(2, 2)
    for j in 1:2
        unit = zeros(2)
        unit[j] = 1.0
        A[:, j] = circuit_solution(circuit, unit, switch_modes, diode_modes)[1]
    end
    return A
end

# 위반한 다이오드 (감시 값 > 1e-12)를 하나씩 뒤집어 모드를 맞춘다.
function settle_diodes!(circuit, x, switch_modes, diode_modes)
    for _ in 1:20
        guards = circuit_solution(circuit, x, switch_modes, diode_modes)[3]
        worst = 1e-12
        flip = 0
        for (index, value) in guards
            if value > worst
                worst = value
                flip = index
            end
        end
        if flip == 0
            return diode_modes
        end
        diode_modes[flip] = 1 - diode_modes[flip]
    end
    throw(ErrorException("diode modes did not settle"))
end

guard_crossed(circuit, x, switch_modes, diode_modes, limit) =
    any(value -> value > limit, values(circuit_solution(circuit, x, switch_modes, diode_modes)[3]))

# 스위치 모드가 같은 구간 [0, span]을 푼다. 다이오드 감시 값이 0을 위로 지나면 이분법으로 시각을 찾는다.
function advance_segment(circuit, x, span, switch_modes, diode_modes)
    remaining = span
    while remaining > 0
        A = affine_matrix(circuit, switch_modes, diode_modes)
        pieces = 40
        step = remaining / pieces
        crossing_piece = 0
        for piece in 1:pieces
            if guard_crossed(circuit, exp(A * (piece * step)) * x, switch_modes, diode_modes, 1e-12)
                crossing_piece = piece
                break
            end
        end
        if crossing_piece == 0
            return exp(A * remaining) * x
        end
        low = (crossing_piece - 1) * step
        high = crossing_piece * step
        for _ in 1:80
            middle = (low + high) / 2
            if guard_crossed(circuit, exp(A * middle) * x, switch_modes, diode_modes, 0.0)
                high = middle
            else
                low = middle
            end
        end
        x = exp(A * high) * x
        remaining -= high
        # 0을 지난 다이오드 (감시 값이 가장 큰 것)를 뒤집고 나머지를 맞춘다.
        guards = circuit_solution(circuit, x, switch_modes, diode_modes)[3]
        crossing = argmax(guards)
        diode_modes[crossing] = 1 - diode_modes[crossing]
        settle_diodes!(circuit, x, switch_modes, diode_modes)
    end
    return x
end

"""
    chopper_reference_outputs(name, times_s)

기준 출력 행렬 (행 = [부하 전류, 원천 전류], 열 = 시각)을 돌려준다.
"""
function chopper_reference_outputs(name, times_s)
    circuit = ChopperCircuit(name)
    kinds = gate_kinds(name)
    switch_modes_at(t) = [gate_value(kind, t) > GATE.threshold_V ? 1 : 0 for kind in kinds]
    diode_modes = Dict(index => 0 for (index, element) in enumerate(circuit.elements) if element[1] === :D)
    x = [0.0, 1.0]
    switch_modes = switch_modes_at(0.0)
    settle_diodes!(circuit, x, switch_modes, diode_modes)
    events = gate_crossings(times_s[end])
    values = zeros(2, length(times_s))
    values[:, 1] = circuit_solution(circuit, x, switch_modes, diode_modes)[2]
    clock = 0.0
    for k in 2:length(times_s)
        for event in filter(t -> t > clock && t <= times_s[k], events)
            x = advance_segment(circuit, x, event - clock, switch_modes, diode_modes)
            clock = event
            switch_modes = switch_modes_at(event + 1e-12)
            settle_diodes!(circuit, x, switch_modes, diode_modes)
        end
        x = advance_segment(circuit, x, times_s[k] - clock, switch_modes, diode_modes)
        clock = times_s[k]
        values[:, k] = circuit_solution(circuit, x, switch_modes, diode_modes)[2]
    end
    return values
end

# 출력 순서는 센서 추가 순서 (원천 전류, 부하 전류)다. 기준해 행 순서 [부하 전류, 원천 전류]에 맞춘다.
function chopper_relative_error(result, reference)
    ordered = result[[2, 1], :]
    error = 0.0
    for row in axes(reference, 1)
        scale = max(1e-12, maximum(abs, reference[row, :]))
        error = max(error, maximum(abs, ordered[row, :] .- reference[row, :]) / scale)
    end
    return error
end

end
