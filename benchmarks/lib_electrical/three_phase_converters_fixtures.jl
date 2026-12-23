# 작업 311f: Converter (Three-Phase), Rectifier (Three-Phase)의 시험 모델과 기준해를 만든다.
#
# 소자 값: 다이오드 V_f = 0.8 V, R_on = 1 mΩ, G_off = 1e-5 S. 스위치 R_on = 1 mΩ, G_off = 1e-5 S, 문턱 6 V.
# - R1: 3상 원천 (400 V, 50 Hz, 상마다 직렬 0.1 Ω + 1 mH, L 누설 1e-6 S, 중성점 접지) → Rectifier → 직류 1 mF (ESR 0.01 Ω) ∥ 50 Ω.
#       직류 −는 떠 있다 (다이오드가 모두 꺼지면 L 누설만 정류기 마디를 접지에 잇는다). 출력 [a상 전류, 직류 전압]. 40 ms, 기록 80 구간.
# - V2: R1과 같은 회로에 Converter (보호 다이오드 있음, 게이트 모두 0 V) → 다이오드 정류기로 동작한다.
# - V1: 직류 400 V (− 접지) → Converter (보호 다이오드 있음) → 상마다 10 Ω + 20 mH → 접지. 6계단 게이트:
#       위 G_k = 10 sin(2π 50 t + θ_k) + 7, 아래 −10 sin(2π 50 t + θ_k) + 5 (θ_a = 0, θ_b = −2π/3, θ_c = 2π/3).
#       출력 [a상 부하 전류, 직류 원천 전류]. 40 ms, 기록 80 구간.
# 기준해는 블록 코드와 따로 쓴 연결표다. 상태 [i_L…, v_C…, sin ωt, cos ωt, 1]의 아핀 식을 모드마다 행렬 지수로 풀고,
# 스위치 모드는 게이트의 해석적 교차 시각, 다이오드 모드는 부호 검사와 이분법으로 정한다.
module ElectricalThreePhaseConverterFixtures

using LinearAlgebra
using NuriNetwork
using NuriSystem

export BRIDGE_CASE_NAMES, BRIDGE_CASES, bridge_case_system, bridge_reference_outputs, bridge_relative_error

const BRIDGE_CASE_NAMES = ("R1", "V2", "V1")
const BRIDGE_CASES = Dict(name => (stop_s=0.04, steps=80) for name in BRIDGE_CASE_NAMES)

const DIODE = (forward_V=0.8, on_Ohm=1e-3, off_S=1e-5)
const SWITCH = (on_Ohm=1e-3, off_S=1e-5, threshold_V=6.0)
const GRID = (line_V=400.0, frequency_Hz=50.0, R=0.1, L=1e-3, leakage_S=1e-6)
const DC_LINK = (capacitance_F=1e-3, esr_Ohm=0.01, load_Ohm=50.0)
const INVERTER = (supply_V=400.0, R=10.0, L=20e-3)
const PHASE_OFFSETS = (0.0, -2pi / 3, 2pi / 3)
const PHASES = ("a", "b", "c")

function bridge_block(name)
    if name == "R1"
        return RectifierThreePhase(; forward_voltage_V=DIODE.forward_V, on_resistance_Ohm=DIODE.on_Ohm,
            off_conductance_S=DIODE.off_S)
    end
    return ConverterThreePhase(; protection_diode=true, on_resistance_Ohm=SWITCH.on_Ohm, off_conductance_S=SWITCH.off_S,
        threshold_V=SWITCH.threshold_V, diode_forward_voltage_V=DIODE.forward_V, diode_on_resistance_Ohm=DIODE.on_Ohm,
        diode_off_conductance_S=DIODE.off_S)
end

"""
    bridge_case_system(name)

시험 모델의 BlockSystem이다. 회로망 블록 이름은 "net"이다.
"""
function bridge_case_system(name)
    network = PhysicalNetwork()
    system = BlockSystem()
    if name == "V1"
        add_component!(network, "supply", DCVoltageSource(; voltage_V=INVERTER.supply_V), "s", "ground")
        add_component!(network, "supply_current", CurrentSensor(), "s", "p")
        add_component!(network, "converter", bridge_block(name), "a", "b", "c", "p", "ground")
        add_component!(network, "load_current", CurrentSensor(), "a", "qa")
        add_component!(network, "load_r_a", Resistor(; resistance_Ohm=INVERTER.R), "qa", "ma")
        for phase in ("b", "c")
            add_component!(network, "load_r_$phase", Resistor(; resistance_Ohm=INVERTER.R), phase, "m$phase")
        end
        for phase in PHASES
            add_component!(network, "load_l_$phase", Inductor(; inductance_H=INVERTER.L, parallel_conductance_S=0),
                "m$phase", "ground")
        end
        add_block!(system, "net", NetworkBlock(network))
        # 입력 순서: 상마다 위, 아래 (aH, aL, bH, bL, cH, cL).
        for (k, offset) in enumerate(PHASE_OFFSETS)
            add_block!(system, "upper_$k", SineWave(; amplitude=10.0, bias=7.0, frequency_Hz=GRID.frequency_Hz,
                phase_rad=offset))
            add_block!(system, "lower_$k", SineWave(; amplitude=-10.0, bias=5.0, frequency_Hz=GRID.frequency_Hz,
                phase_rad=offset))
            connect!(system, ("upper_$k", 1), ("net", 2 * k - 1))
            connect!(system, ("lower_$k", 1), ("net", 2 * k))
        end
        return system
    end
    add_component!(network, "grid", ThreePhaseVoltageSource(; line_voltage_rms_V=GRID.line_V,
        frequency_Hz=GRID.frequency_Hz, impedance=:series_rl, resistance_Ohm=GRID.R, inductance_H=GRID.L, parasitic_conductance_S=GRID.leakage_S),
        "ga", "b", "c", "ground")
    add_component!(network, "phase_current", CurrentSensor(), "ga", "a")
    add_component!(network, "bridge", bridge_block(name), "a", "b", "c", "p", "n")
    add_component!(network, "capacitor", Capacitor(; capacitance_F=DC_LINK.capacitance_F,
        series_resistance_Ohm=DC_LINK.esr_Ohm), "p", "n")
    add_component!(network, "load", Resistor(; resistance_Ohm=DC_LINK.load_Ohm), "p", "n")
    add_component!(network, "dc_voltage", VoltageSensor(), "p", "n")
    add_block!(system, "net", NetworkBlock(network))
    if name == "V2"
        add_block!(system, "gate", Constant(0.0))
        for k in 1:6
            connect!(system, ("gate", 1), ("net", k))
        end
    end
    return system
end

# ---------------------------------------------------------------------------------------------------------------
# 연결표. 마디 0 = 접지. 소자: (:R, R, n₊, n₋), (:L, L, n₊, n₋) (상태 i_L), (:C, C, ESR, n₊, n₋) (상태 v_C),
# (:S, 게이트 번호, n₊, n₋), (:D, 애노드, 캐소드). 고정 마디는 상태의 선형 함수 (원천).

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

# 상태 끝 세 칸은 sin ωt, cos ωt, 1이다.
function BridgeCircuit(name)
    elements = Any[]
    fixed = Dict{Int, Function}()
    gates = Function[]
    omega = 2pi * GRID.frequency_Hz
    if name == "V1"
        # 1, 2, 3 = 상, 4 = 직류 +, 0 = 직류 −, 20 + k = R과 L 사이.
        fixed[4] = (x, size) -> INVERTER.supply_V * x[size]
        for k in 1:3
            push!(elements, (:R, INVERTER.R, k, 20 + k))
            push!(elements, (:L, INVERTER.L, 20 + k, 0))
        end
        # 게이트 순서: 상마다 위, 아래 (aH, aL, bH, bL, cH, cL).
        for k in 1:3
            push!(elements, (:S, 2 * k - 1, 4, k))
            push!(elements, (:D, k, 4))
            push!(elements, (:S, 2 * k, k, 0))
            push!(elements, (:D, 0, k))
        end
        for offset in PHASE_OFFSETS
            push!(gates, t -> 10 * sin(omega * t + offset) + 7)
            push!(gates, t -> -10 * sin(omega * t + offset) + 5)
        end
    else
        # 100 + k = 원천 기전력, 10 + k = R과 L 사이, k = 상 포트, 4 = 직류 +, 5 = 직류 −.
        peak_V = sqrt(2 / 3) * GRID.line_V
        for k in 1:3
            offset = PHASE_OFFSETS[k]
            fixed[100 + k] = (x, size) -> peak_V * (x[size - 2] * cos(offset) + x[size - 1] * sin(offset))
            push!(elements, (:L, GRID.L, 10 + k, k))
            push!(elements, (:R, GRID.R, 100 + k, 10 + k))
            push!(elements, (:R, 1 / GRID.leakage_S, 10 + k, k))
        end
        # 정류기 다이오드 (R1) 또는 꺼진 스위치 + 보호 다이오드 (V2). 다이오드 위치는 둘이 같다.
        for k in 1:3
            push!(elements, (:D, k, 4))
            push!(elements, (:D, 5, k))
            if name == "V2"
                push!(elements, (:S, 1, 4, k))
                push!(elements, (:S, 1, k, 5))
            end
        end
        push!(elements, (:C, DC_LINK.capacitance_F, DC_LINK.esr_Ohm, 4, 5))
        push!(elements, (:R, DC_LINK.load_Ohm, 4, 5))
        if name == "V2"
            push!(gates, t -> 0.0)
        end
    end
    fixed[0] = (x, size) -> 0.0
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

# 반환: (dx, 출력, 다이오드 감시 값). 출력 R1·V2 [a상 전류, 직류 전압], V1 [a상 부하 전류, 직류 원천 전류].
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
    omega = 2pi * GRID.frequency_Hz
    dx[end - 2] = omega * x[end - 1]
    dx[end - 1] = -omega * x[end - 2]
    if haskey(circuit.fixed, 101)
        output = [currents[1], voltage[4] - voltage[5]]
    else
        output = [currents[2], leaving[4]]
    end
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

# 6계단 게이트가 문턱을 지나는 시각: sin(ωt + θ_k) = −0.1.
function gate_crossings(stop_s)
    omega = 2pi * GRID.frequency_Hz
    base = asin(-0.1)
    times = Float64[]
    for offset in PHASE_OFFSETS
        for n in -1:ceil(Int, stop_s * GRID.frequency_Hz) + 1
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
    bridge_reference_outputs(name, times_s)

기준 출력 행렬 (행 = 출력, 열 = 시각)을 돌려준다.
"""
function bridge_reference_outputs(name, times_s)
    circuit = BridgeCircuit(name)
    switch_modes_at(t) = [gate(t) > SWITCH.threshold_V ? 1 : 0 for gate in circuit.gates]
    diode_modes = Dict(index => 0 for (index, element) in enumerate(circuit.elements) if element[1] === :D)
    x = zeros(circuit.size)
    x[end - 1] = 1.0
    x[end] = 1.0
    switch_modes = switch_modes_at(0.0)
    settle_diodes!(circuit, x, switch_modes, diode_modes)
    events = name == "V1" ? gate_crossings(times_s[end]) : Float64[]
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

# 회로망 출력 순서는 센서 추가 순서다: R1·V2 [a상 전류, 직류 전압], V1 [직류 원천 전류, a상 부하 전류].
function bridge_relative_error(name, result, reference)
    ordered = name == "V1" ? result[[2, 1], :] : result
    error = 0.0
    for row in axes(reference, 1)
        scale = max(1e-12, maximum(abs, reference[row, :]))
        error = max(error, maximum(abs, ordered[row, :] .- reference[row, :]) / scale)
    end
    return error
end

end
