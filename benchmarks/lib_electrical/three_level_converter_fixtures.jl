# 작업 311g: Three-Level Converter (Three-Phase)의 시험 모델과 기준해를 만든다.
#
# 직류: + → 0 200 V, 0 → − 200 V (− 접지). 부하: 상마다 10 Ω + 20 mH → 중성점 0. 소자: 스위치 R_on = 1 mΩ,
# G_off = 1e-6 S, 문턱 6 V, 다이오드 V_f = 0.8 V, R_on = 1 mΩ, G_off = 1e-5 S. 3준위 계단 게이트 (s = sin(2π 50 t + θ_k)):
# S1 = 10 s + 1.5 (s > 0.45에서 켜짐), S2 = 10 s + 10.5 (s > −0.45), S3 = −10 s + 10.5 (s < 0.45),
# S4 = −10 s + 1.5 (s < −0.45). 그래서 상 전압은 s > 0.45에서 +, |s| < 0.45에서 0, s < −0.45에서 −다.
# 문턱 0.5를 쓰면 b, c상 전환 시각이 기록 시각 (0.5 ms 배수)과 겹쳐 기록 값이 전환 앞뒤 어느 쪽인지 갈린다.
# - T1: 보호 다이오드 있음 (기본). - T2: 보호 다이오드 없음.
# 출력 [a상 부하 전류, + 원천 전류]. 40 ms, 기록 80 구간.
# 기준해는 311f와 같은 연결표 엔진 (구간 아핀 식 + 행렬 지수 + 다이오드 사건 이분법)을 따로 쓴 것이다.
module ElectricalThreeLevelConverterFixtures

using LinearAlgebra
using NuriNetwork
using NuriSystem

export LEVEL_CASE_NAMES, LEVEL_CASES, level_case_system, level_reference_outputs, level_relative_error

const LEVEL_CASE_NAMES = ("T1", "T2")
const LEVEL_CASES = Dict(name => (stop_s=0.04, steps=80) for name in LEVEL_CASE_NAMES)

const DIODE = (forward_V=0.8, on_Ohm=1e-3, off_S=1e-5)
const SWITCH = (on_Ohm=1e-3, off_S=1e-6, threshold_V=6.0)
const HALF_V = 200.0
const LOAD = (R=10.0, L=20e-3)
const FREQUENCY_HZ = 50.0
const PHASE_OFFSETS = (0.0, -2pi / 3, 2pi / 3)
const PHASES = ("a", "b", "c")
# 게이트 (진폭, 치우침): S1, S2, S3, S4.
const GATE_SHAPES = ((10.0, 1.5), (10.0, 10.5), (-10.0, 10.5), (-10.0, 1.5))

"""
    level_case_system(name)

시험 모델의 BlockSystem이다. 회로망 블록 이름은 "net"이다.
"""
function level_case_system(name)
    converter = ThreeLevelConverterThreePhase(; protection_diode=name == "T1", on_resistance_Ohm=SWITCH.on_Ohm,
        off_conductance_S=SWITCH.off_S, threshold_V=SWITCH.threshold_V, diode_forward_voltage_V=DIODE.forward_V,
        diode_on_resistance_Ohm=DIODE.on_Ohm, diode_off_conductance_S=DIODE.off_S)
    network = PhysicalNetwork()
    add_component!(network, "upper_supply", DCVoltageSource(; voltage_V=HALF_V), "s", "z")
    add_component!(network, "lower_supply", DCVoltageSource(; voltage_V=HALF_V), "z", "ground")
    add_component!(network, "supply_current", CurrentSensor(), "s", "p")
    add_component!(network, "converter", converter, "a", "b", "c", "p", "z", "ground")
    add_component!(network, "load_current", CurrentSensor(), "a", "qa")
    add_component!(network, "load_r_a", Resistor(; resistance_Ohm=LOAD.R), "qa", "ma")
    for phase in ("b", "c")
        add_component!(network, "load_r_$phase", Resistor(; resistance_Ohm=LOAD.R), phase, "m$phase")
    end
    for phase in PHASES
        add_component!(network, "load_l_$phase", Inductor(; inductance_H=LOAD.L, parallel_conductance_S=0),
            "m$phase", "z")
    end
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    for (k, offset) in enumerate(PHASE_OFFSETS)
        for (j, shape) in enumerate(GATE_SHAPES)
            gate = "gate_$(k)_$j"
            add_block!(system, gate, SineWave(; amplitude=shape[1], bias=shape[2], frequency_Hz=FREQUENCY_HZ,
                phase_rad=offset))
            connect!(system, (gate, 1), ("net", 4 * (k - 1) + j))
        end
    end
    return system
end

# ---------------------------------------------------------------------------------------------------------------
# 연결표. 마디 0 = 직류 −, 4 = +, 6 = 0 (중성점), 1~3 = 상, 10 + k = 위 안쪽 마디, 20 + k = 아래 안쪽 마디,
# 30 + k = 부하 R과 L 사이. 소자는 311f와 같은 꼴이다.

struct BridgeCircuit
    elements::Vector{Any}
    fixed::Dict{Int, Function}
    unknown::Vector{Int}
    state_of::Dict{Int, Int}
    size::Int
    gates::Vector{Function}
end

function element_nodes(element)
    if element[1] === :R || element[1] === :L || element[1] === :S
        return element[3], element[4]
    elseif element[1] === :C
        return element[4], element[5]
    end
    return element[2], element[3]
end

function BridgeCircuit(name)
    elements = Any[]
    fixed = Dict{Int, Function}(0 => (x, size) -> 0.0, 4 => (x, size) -> 2 * HALF_V * x[size],
        6 => (x, size) -> HALF_V * x[size])
    gates = Function[]
    omega = 2pi * FREQUENCY_HZ
    for k in 1:3
        push!(elements, (:R, LOAD.R, k, 30 + k))
        push!(elements, (:L, LOAD.L, 30 + k, 6))
    end
    with_diodes = name == "T1"
    for k in 1:3
        switches = ((4, 10 + k), (10 + k, k), (k, 20 + k), (20 + k, 0))
        for (j, nodes) in enumerate(switches)
            push!(elements, (:S, 4 * (k - 1) + j, nodes[1], nodes[2]))
            if with_diodes
                push!(elements, (:D, nodes[2], nodes[1]))
            end
        end
        push!(elements, (:D, 6, 10 + k))
        push!(elements, (:D, 20 + k, 6))
        offset = PHASE_OFFSETS[k]
        for shape in GATE_SHAPES
            push!(gates, t -> shape[1] * sin(omega * t + offset) + shape[2])
        end
    end
    state_of = Dict{Int, Int}()
    nodes = Int[]
    for (index, element) in enumerate(elements)
        if element[1] === :L || element[1] === :C
            state_of[index] = length(state_of) + 1
        end
        positive, negative = element_nodes(element)
        push!(nodes, positive)
        push!(nodes, negative)
    end
    unknown = setdiff(sort(unique(nodes)), collect(keys(fixed)))
    return BridgeCircuit(elements, fixed, unknown, state_of, length(state_of) + 3, gates)
end

function element_current(circuit, element, index, voltage, x, switch_modes, diode_modes)
    kind = element[1]
    if kind === :R
        return (voltage[element[3]] - voltage[element[4]]) / element[2]
    elseif kind === :L
        return x[circuit.state_of[index]]
    elseif kind === :C
        return (voltage[element[4]] - voltage[element[5]] - x[circuit.state_of[index]]) / element[3]
    elseif kind === :S
        drop = voltage[element[3]] - voltage[element[4]]
        return switch_modes[element[2]] == 1 ? drop / SWITCH.on_Ohm : SWITCH.off_S * drop
    end
    drop = voltage[element[2]] - voltage[element[3]]
    if diode_modes[index] == 1
        return (drop - DIODE.forward_V * x[end]) / DIODE.on_Ohm + DIODE.off_S * DIODE.forward_V * x[end]
    end
    return DIODE.off_S * drop
end

function circuit_balance(circuit, x, unknown_V, switch_modes, diode_modes)
    voltage = Dict{Int, Float64}(node => source(x, circuit.size) for (node, source) in circuit.fixed)
    for (index, node) in enumerate(circuit.unknown)
        voltage[node] = unknown_V[index]
    end
    leaving = Dict{Int, Float64}(node => 0.0 for node in keys(voltage))
    currents = zeros(length(circuit.elements))
    for (index, element) in enumerate(circuit.elements)
        current = element_current(circuit, element, index, voltage, x, switch_modes, diode_modes)
        positive, negative = element_nodes(element)
        currents[index] = current
        leaving[positive] += current
        leaving[negative] -= current
    end
    return [leaving[node] for node in circuit.unknown], voltage, currents, leaving
end

# 반환: (dx, 출력 [a상 부하 전류, + 원천 전류], 다이오드 감시 값).
function circuit_solution(circuit, x, switch_modes, diode_modes)
    count = length(circuit.unknown)
    base = circuit_balance(circuit, x, zeros(count), switch_modes, diode_modes)[1]
    zero_state = zeros(circuit.size)
    zero_base = circuit_balance(circuit, zero_state, zeros(count), switch_modes, diode_modes)[1]
    matrix = zeros(count, count)
    for j in 1:count
        unit = zeros(count)
        unit[j] = 1.0
        matrix[:, j] = circuit_balance(circuit, zero_state, unit, switch_modes, diode_modes)[1] .- zero_base
    end
    unknown_V = -(matrix \ base)
    _, voltage, currents, leaving = circuit_balance(circuit, x, unknown_V, switch_modes, diode_modes)
    dx = zeros(circuit.size)
    guards = Dict{Int, Float64}()
    for (index, element) in enumerate(circuit.elements)
        if element[1] === :L
            dx[circuit.state_of[index]] = (voltage[element[3]] - voltage[element[4]]) / element[2]
        elseif element[1] === :C
            dx[circuit.state_of[index]] = currents[index] / element[2]
        elseif element[1] === :D
            # 꺼짐: v − V_f > 0이면 켠다. 켜짐: v − V_f < 0이면 끈다.
            drop = voltage[element[2]] - voltage[element[3]] - DIODE.forward_V * x[end]
            guards[index] = diode_modes[index] == 1 ? -drop : drop
        end
    end
    omega = 2pi * FREQUENCY_HZ
    dx[end - 2] = omega * x[end - 1]
    dx[end - 1] = -omega * x[end - 2]
    output = [currents[1], leaving[4]]
    return dx, output, guards
end

function affine_matrix(circuit, switch_modes, diode_modes)
    A = zeros(circuit.size, circuit.size)
    for j in 1:circuit.size
        unit = zeros(circuit.size)
        unit[j] = 1.0
        A[:, j] = circuit_solution(circuit, unit, switch_modes, diode_modes)[1]
    end
    return A
end

# 감시 값 여유 [V]. 다이오드 전류가 0을 지난 바로 뒤에는 반대 모드의 감시 값도 반올림 크기 (1e-14 V)만큼 양수일 수
# 있다. 여유가 그보다 작으면 같은 다이오드를 끝없이 뒤집는다.
const GUARD_MARGIN_V = 1e-9

# 위반한 다이오드 (감시 값 > 여유)를 하나씩 뒤집어 모드를 맞춘다.
function settle_diodes!(circuit, x, switch_modes, diode_modes)
    for _ in 1:40
        guards = circuit_solution(circuit, x, switch_modes, diode_modes)[3]
        worst = GUARD_MARGIN_V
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

# 스위치 모드가 같은 구간 [0, span]을 푼다. 다이오드 감시 값이 여유를 위로 지나면 이분법으로 시각을 찾는다.
function advance_segment(circuit, x, span, switch_modes, diode_modes)
    remaining = span
    while remaining > 0
        A = affine_matrix(circuit, switch_modes, diode_modes)
        pieces = 40
        step = remaining / pieces
        crossing_piece = 0
        for piece in 1:pieces
            if guard_crossed(circuit, exp(A * (piece * step)) * x, switch_modes, diode_modes, GUARD_MARGIN_V)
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
            if guard_crossed(circuit, exp(A * middle) * x, switch_modes, diode_modes, GUARD_MARGIN_V)
                high = middle
            else
                low = middle
            end
        end
        x = exp(A * high) * x
        remaining -= high
        guards = circuit_solution(circuit, x, switch_modes, diode_modes)[3]
        crossing = argmax(guards)
        diode_modes[crossing] = 1 - diode_modes[crossing]
        settle_diodes!(circuit, x, switch_modes, diode_modes)
    end
    return x
end

# 게이트가 문턱을 지나는 시각: sin(ωt + θ_k) = ±0.45.
function gate_crossings(stop_s)
    omega = 2pi * FREQUENCY_HZ
    times = Float64[]
    for offset in PHASE_OFFSETS
        for level in (0.45, -0.45)
            base = asin(level)
            for n in -1:ceil(Int, stop_s * FREQUENCY_HZ) + 1
                for angle in (2pi * n + base, 2pi * n + pi - base)
                    t = (angle - offset) / omega
                    if t > 0 && t < stop_s
                        push!(times, t)
                    end
                end
            end
        end
    end
    return sort(times)
end

"""
    level_reference_outputs(name, times_s)

기준 출력 행렬 (행 = [a상 부하 전류, + 원천 전류], 열 = 시각)을 돌려준다.
"""
function level_reference_outputs(name, times_s)
    circuit = BridgeCircuit(name)
    switch_modes_at(t) = [gate(t) > SWITCH.threshold_V ? 1 : 0 for gate in circuit.gates]
    diode_modes = Dict(index => 0 for (index, element) in enumerate(circuit.elements) if element[1] === :D)
    x = zeros(circuit.size)
    x[end - 1] = 1.0
    x[end] = 1.0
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

# 회로망 출력 순서는 센서 추가 순서 [+ 원천 전류, a상 부하 전류]다. 기준해 행 순서에 맞춘다.
function level_relative_error(result, reference)
    ordered = result[[2, 1], :]
    error = 0.0
    for row in axes(reference, 1)
        scale = max(1e-12, maximum(abs, reference[row, :]))
        error = max(error, maximum(abs, ordered[row, :] .- reference[row, :]) / scale)
    end
    return error
end

end
