# 작업 311h: Bidirectional DC-DC Converter의 시험 모델과 기준해를 만든다.
#
# 게이트는 311d와 같다: G = 10 sin(2π f t) + 7 [V] (sin ωt > −0.1에서 켜짐), 반대 게이트 −10 sin(2π f t) + 5 [V],
# f = 10 kHz, 문턱 6 V. 스위치 R_on = 1 mΩ, G_off = 1e-5 S, 보호 다이오드 V_f = 0.8 V, R_on = 1 mΩ, G_off = 1e-5 S.
# C1 = C2 = 100 µF (ESR 0.01 Ω). 3 ms, 기록 60 구간.
# - B1: 비절연형 강압 (1 → 2). 1쪽 48 V + 0.1 Ω, L = 1 mH (0.05 Ω), 2쪽 부하 5 Ω. 게이트 [G, 반대].
#       출력 [v(2+), 1쪽 원천 전류].
# - B2: 비절연형 승압 (2 → 1). 2쪽 12 V + 0.1 Ω, 1쪽 부하 20 Ω, 같은 게이트. 출력 [v(1+), 2쪽 원천 전류].
# - B3: 이중 능동 브리지. 1쪽 48 V + 0.1 Ω, 변압기 L₁ = L₂ = 1 mH, k = 0.95, 2쪽 부하 5 Ω, 두 쪽 −를 모두 접지.
#       변압기 2차는 d → c (Simscape 극성).
# - B4: B3에 1차 직렬 L = 0.5 mH, R_l = 0.05 Ω을 더한 것.
#       게이트 1쪽 [G, 반대, 반대, G], 2쪽은 위상을 0.6 rad 늦춘 [G', 반대', 반대', G']. 출력 [v(2+), 1쪽 원천 전류].
# 기준해는 311f 연결표 엔진에 변압기 (상태 i₁, i₂)를 더한 것이다 (구간 아핀 식 + 행렬 지수 + 다이오드 사건 이분법).
module ElectricalBidirectionalDCDCFixtures

using LinearAlgebra
using NuriNetwork
using NuriSystem

export BIDIRECTIONAL_CASE_NAMES, BIDIRECTIONAL_CASES, bidirectional_case_system, bidirectional_reference_outputs,
    bidirectional_relative_error

const BIDIRECTIONAL_CASE_NAMES = ("B1", "B2", "B3", "B4")

is_bridge(name) = name == "B3" || name == "B4"
const BIDIRECTIONAL_CASES = Dict(name => (stop_s=3e-3, steps=60) for name in BIDIRECTIONAL_CASE_NAMES)

const FREQUENCY_HZ = 1e4
const SHIFT_RAD = 0.6
const DIODE = (forward_V=0.8, on_Ohm=1e-3, off_S=1e-5)
const SWITCH = (on_Ohm=1e-3, off_S=1e-5, threshold_V=6.0)
const FILTER = (L=1e-3, inductor_Ohm=0.05, C=1e-4, esr_Ohm=0.01)
const TRANSFORMER = (L1=1e-3, L2=1e-3, k=0.95)
const SOURCE_OHM = 0.1
# B4의 1차 직렬 L과 R_l.
const SERIES = (L=0.5e-3, Ohm=0.05)

function bidirectional_block(name)
    modeling = is_bridge(name) ? :dual_active_bridge : :nonisolated
    # 블록 직렬 L은 1차 자기 인덕턴스에 더해지고 M은 그대로다. B3은 블록 L을 0으로 둘 수 없어 (Simscape) L₁의 0.05 mH를
    # 직렬 L로 옮긴다 (L₁ 0.95 mH, k = 0.95/√0.95 → 1차 합 1 mH, M 0.95 mH로 기준해와 같은 회로).
    inductance_H = FILTER.L
    resistance_Ohm = FILTER.inductor_Ohm
    L1_H = TRANSFORMER.L1
    coupling = TRANSFORMER.k
    if name == "B3"
        inductance_H = 0.05e-3
        resistance_Ohm = 0.0
        L1_H = 0.95e-3
        coupling = TRANSFORMER.k / sqrt(0.95)
    elseif name == "B4"
        inductance_H = SERIES.L
        resistance_Ohm = SERIES.Ohm
    end
    return BidirectionalDCDCConverter(; modeling, on_resistance_Ohm=SWITCH.on_Ohm, off_conductance_S=SWITCH.off_S,
        threshold_V=SWITCH.threshold_V, diode_forward_voltage_V=DIODE.forward_V, diode_on_resistance_Ohm=DIODE.on_Ohm,
        diode_off_conductance_S=DIODE.off_S, inductance_H, inductor_resistance_Ohm=resistance_Ohm,
        capacitance_1_F=FILTER.C, capacitor_1_esr_Ohm=FILTER.esr_Ohm, capacitance_2_F=FILTER.C,
        capacitor_2_esr_Ohm=FILTER.esr_Ohm, L1_H, L2_H=TRANSFORMER.L2, coupling)
end

# 게이트 (진폭, 치우침, 위상 [rad]) 목록. 부품 순서 = 입력 순서.
function gate_shapes(name)
    forward = (10.0, 7.0, 0.0)
    reverse = (-10.0, 5.0, 0.0)
    if is_bridge(name)
        shifted = (10.0, 7.0, -SHIFT_RAD)
        shifted_reverse = (-10.0, 5.0, -SHIFT_RAD)
        return [forward, reverse, reverse, forward, shifted, shifted_reverse, shifted_reverse, shifted]
    end
    return [forward, reverse]
end

"""
    bidirectional_case_system(name)

시험 모델의 BlockSystem이다. 회로망 블록 이름은 "net"이다.
"""
function bidirectional_case_system(name)
    network = PhysicalNetwork()
    if name == "B2"
        add_component!(network, "supply", DCVoltageSource(; voltage_V=12.0), "s", "ground")
        add_component!(network, "supply_r", Resistor(; resistance_Ohm=SOURCE_OHM), "s", "r")
        add_component!(network, "supply_current", CurrentSensor(), "r", "p2")
        add_component!(network, "converter", bidirectional_block(name), "p1", "ground", "p2", "ground")
        add_component!(network, "load", Resistor(; resistance_Ohm=20.0), "p1", "ground")
        add_component!(network, "output_voltage", VoltageSensor(), "p1", "ground")
    else
        add_component!(network, "supply", DCVoltageSource(; voltage_V=48.0), "s", "ground")
        add_component!(network, "supply_r", Resistor(; resistance_Ohm=SOURCE_OHM), "s", "r")
        add_component!(network, "supply_current", CurrentSensor(), "r", "p1")
        add_component!(network, "converter", bidirectional_block(name), "p1", "ground", "p2", "ground")
        add_component!(network, "load", Resistor(; resistance_Ohm=5.0), "p2", "ground")
        add_component!(network, "output_voltage", VoltageSensor(), "p2", "ground")
    end
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    for (k, shape) in enumerate(gate_shapes(name))
        add_block!(system, "gate_$k", SineWave(; amplitude=shape[1], bias=shape[2], frequency_Hz=FREQUENCY_HZ,
            phase_rad=shape[3]))
        connect!(system, ("gate_$k", 1), ("net", k))
    end
    return system
end

# ---------------------------------------------------------------------------------------------------------------
# 연결표. 마디 0 = 접지 (1−, 2−), 1 = 1+, 3 = 2+, 4 = a, 5 = b, 6 = c, 7 = d, 8 = 원천 기전력 (고정), 9 = 2쪽
# 부하가 아닌 원천 기전력 (B2). 소자: (:R, R, n₊, n₋), (:L, L, n₊, n₋), (:C, C, ESR, n₊, n₋), (:S, 게이트, n₊, n₋),
# (:D, 애노드, 캐소드), 변압기 (:M1, L₁, n₊, n₋, M), (:M2, L₂, n₊, n₋) (1차 바로 뒤에 2차).

struct BridgeCircuit
    elements::Vector{Any}
    fixed::Dict{Int, Function}
    unknown::Vector{Int}
    state_of::Dict{Int, Int}
    size::Int
    gates::Vector{Function}
    output_node::Int
    source_node::Int
end

function element_nodes(element)
    if element[1] === :R || element[1] === :L || element[1] === :S || element[1] === :M1 || element[1] === :M2
        return element[3], element[4]
    elseif element[1] === :C
        return element[4], element[5]
    end
    return element[2], element[3]
end

function push_switch!(elements, gate, positive, negative)
    push!(elements, (:S, gate, positive, negative))
    push!(elements, (:D, negative, positive))
    return elements
end

function BridgeCircuit(name)
    elements = Any[]
    fixed = Dict{Int, Function}(0 => (x, size) -> 0.0)
    if name == "B2"
        fixed[8] = (x, size) -> 12.0 * x[size]
        push!(elements, (:R, SOURCE_OHM, 8, 3))
        push!(elements, (:R, 20.0, 1, 0))
        output_node = 1
    else
        fixed[8] = (x, size) -> 48.0 * x[size]
        push!(elements, (:R, SOURCE_OHM, 8, 1))
        push!(elements, (:R, 5.0, 3, 0))
        output_node = 3
    end
    push!(elements, (:C, FILTER.C, FILTER.esr_Ohm, 1, 0))
    push!(elements, (:C, FILTER.C, FILTER.esr_Ohm, 3, 0))
    if is_bridge(name)
        push_switch!(elements, 1, 1, 4)
        push_switch!(elements, 2, 4, 0)
        push_switch!(elements, 3, 1, 5)
        push_switch!(elements, 4, 5, 0)
        push_switch!(elements, 5, 3, 6)
        push_switch!(elements, 6, 6, 0)
        push_switch!(elements, 7, 3, 7)
        push_switch!(elements, 8, 7, 0)
        # 2차는 d → c (Simscape 극성, PC 확인). B4는 1차에 직렬 L, R_l을 더한다 (L₁ 합, M은 그대로).
        mutual = TRANSFORMER.k * sqrt(TRANSFORMER.L1 * TRANSFORMER.L2)
        if name == "B4"
            push!(elements, (:R, SERIES.Ohm, 4, 10))
            push!(elements, (:M1, TRANSFORMER.L1 + SERIES.L, 10, 5, mutual))
        else
            push!(elements, (:M1, TRANSFORMER.L1, 4, 5, mutual))
        end
        push!(elements, (:M2, TRANSFORMER.L2, 7, 6))
    else
        push_switch!(elements, 1, 1, 4)
        push_switch!(elements, 2, 4, 0)
        push!(elements, (:L, FILTER.L, 4, 10))
        push!(elements, (:R, FILTER.inductor_Ohm, 10, 3))
    end
    omega = 2pi * FREQUENCY_HZ
    gates = Function[]
    for shape in gate_shapes(name)
        push!(gates, t -> shape[1] * sin(omega * t + shape[3]) + shape[2])
    end
    state_of = Dict{Int, Int}()
    nodes = Int[]
    for (index, element) in enumerate(elements)
        if element[1] === :L || element[1] === :C || element[1] === :M1 || element[1] === :M2
            state_of[index] = length(state_of) + 1
        end
        positive, negative = element_nodes(element)
        push!(nodes, positive)
        push!(nodes, negative)
    end
    unknown = setdiff(sort(unique(nodes)), collect(keys(fixed)))
    return BridgeCircuit(elements, fixed, unknown, state_of, length(state_of) + 3, gates, output_node, 8)
end

function element_current(circuit, element, index, voltage, x, switch_modes, diode_modes)
    kind = element[1]
    if kind === :R
        return (voltage[element[3]] - voltage[element[4]]) / element[2]
    elseif kind === :L
        return x[circuit.state_of[index]]
    elseif kind === :C
        return (voltage[element[4]] - voltage[element[5]] - x[circuit.state_of[index]]) / element[3]
    elseif kind === :M1 || kind === :M2
        return x[circuit.state_of[index]]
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

# 반환: (dx, 출력 [출력 쪽 전압, 원천 마디 전류], 다이오드 감시 값).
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
        elseif element[1] === :M1
            # 변압기: [v₁; v₂] = [L₁ M; M L₂] d[i₁; i₂]/dt. 1차 소자 바로 뒤가 2차 소자다.
            secondary = circuit.elements[index + 1]
            v1 = voltage[element[3]] - voltage[element[4]]
            v2 = voltage[secondary[3]] - voltage[secondary[4]]
            inductance = [element[2] element[5]; element[5] secondary[2]]
            rates = inductance \ [v1, v2]
            dx[circuit.state_of[index]] = rates[1]
            dx[circuit.state_of[index + 1]] = rates[2]
        elseif element[1] === :C
            dx[circuit.state_of[index]] = currents[index] / element[2]
        elseif element[1] === :D
            # 꺼짐: v − V_f > 0이면 켠다. 켜짐: v − V_f < 0이면 끈다.
            drop = voltage[element[2]] - voltage[element[3]] - DIODE.forward_V * x[end]
            guards[index] = diode_modes[index] == 1 ? -drop : drop
        end
    end
    output = [voltage[circuit.output_node], leaving[circuit.source_node]]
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

# 게이트가 문턱을 지나는 시각: sin(ωt + φ) = −0.1 (φ = 0, −0.6 rad).
function gate_crossings(name, stop_s)
    omega = 2pi * FREQUENCY_HZ
    base = asin(-0.1)
    offsets = is_bridge(name) ? (0.0, -SHIFT_RAD) : (0.0,)
    times = Float64[]
    for offset in offsets
        for n in -1:ceil(Int, stop_s * FREQUENCY_HZ) + 1
            for angle in (2pi * n + base, 2pi * n + pi - base)
                t = (angle - offset) / omega
                if t > 0 && t < stop_s
                    push!(times, t)
                end
            end
        end
    end
    return sort(times)
end

"""
    bidirectional_reference_outputs(name, times_s)

기준 출력 행렬 (행 = [출력 쪽 전압, 원천 전류], 열 = 시각)을 돌려준다.
"""
function bidirectional_reference_outputs(name, times_s)
    circuit = BridgeCircuit(name)
    switch_modes_at(t) = [gate(t) > SWITCH.threshold_V ? 1 : 0 for gate in circuit.gates]
    diode_modes = Dict(index => 0 for (index, element) in enumerate(circuit.elements) if element[1] === :D)
    x = zeros(circuit.size)
    x[end - 1] = 1.0
    x[end] = 1.0
    switch_modes = switch_modes_at(0.0)
    settle_diodes!(circuit, x, switch_modes, diode_modes)
    events = gate_crossings(name, times_s[end])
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

# 회로망 출력 순서는 센서 추가 순서 [원천 전류, 출력 전압]이다. 기준해 행 순서 [출력 전압, 원천 전류]에 맞춘다.
function bidirectional_relative_error(result, reference)
    ordered = result[[2, 1], :]
    error = 0.0
    for row in axes(reference, 1)
        scale = max(1e-12, maximum(abs, reference[row, :]))
        error = max(error, maximum(abs, ordered[row, :] .- reference[row, :]) / scale)
    end
    return error
end

end
