# 작업 311d: Buck·Boost·Buck-Boost Converter의 시험 모델과 기준해를 만든다.
#
# 모든 경우: 게이트 G = A sin(2π f t) + b [V], f = 10 kHz, 문턱 V_th = 6 V (A = 10, b = 7이면 sin ωt > −0.1에서 켜짐,
# 듀티 ≈ 0.532). 반대 게이트는 A = −10, b = 5 (sin ωt < −0.1에서 켜짐). 스위치 R_on = 1 mΩ, G_off = 1e-5 S,
# 다이오드 V_f = 0.8 V, R_on = 1 mΩ, G_off = 1e-5 S. 필터 L = 1 mH (직렬 0.05 Ω), C = 100 µF (ESR 0.01 Ω).
# 출력 [v(2+) − v(2−), 원천 전류 (1+로 들어감)], 3 ms, 기록 60 구간.
# - K1: Buck 비동기, 이상 스위치, 24 V, 부하 2 Ω.
# - K2: Boost 비동기, IGBT (V_f = 0.8 V), 12 V, 부하 10 Ω, 반대 게이트. t = 0에서 IGBT를 꺼 두어 켜짐 조건 v > V_f가
#   늘 참인 시각에만 켜지게 한다 (그래서 기준해 모드는 게이트만으로 정해진다).
# - K3: Buck-Boost 반전, 이상 스위치, 12 V, 부하 5 Ω.
# - K4: Buck 동기 (보호 다이오드 있음), 24 V, 부하 20 Ω.
# - K5: Buck-Boost 4스위치 (보호 다이오드 있음), 12 V, 부하 5 Ω. S1·S3는 G, S2·S4는 반대 게이트.
# 기준해는 블록 코드와 따로 쓴 연결표다. 스위치 모드는 게이트 식의 해석적 교차 시각으로 정하고, 다이오드 모드는
# 구간마다 부호 검사와 이분법으로 정한다. 모드가 같은 구간에서는 아핀 상태 식을 행렬 지수로 푼다.
module ElectricalDCDCConverterFixtures

using LinearAlgebra
using NuriNetwork
using NuriSystem

export CONVERTER_CASE_NAMES, CONVERTER_CASES, converter_case_system, converter_reference_outputs,
    converter_relative_error

const CONVERTER_CASE_NAMES = ("K1", "K2", "K3", "K4", "K5")
const CONVERTER_CASES = Dict(name => (stop_s=3e-3, steps=60) for name in CONVERTER_CASE_NAMES)

const GATE = (frequency_Hz=1e4, amplitude_V=10.0, bias_V=7.0, threshold_V=6.0)
const COMPLEMENT = (amplitude_V=-10.0, bias_V=5.0)
const SWITCH = (on_Ohm=1e-3, off_S=1e-5)
const DIODE = (forward_V=0.8, on_Ohm=1e-3, off_S=1e-5)
const FILTER = (inductance_H=1e-3, inductor_Ohm=0.05, capacitance_F=1e-4, esr_Ohm=0.01)
const SETUP = Dict("K1" => (supply_V=24.0, load_Ohm=2.0), "K2" => (supply_V=12.0, load_Ohm=10.0),
    "K3" => (supply_V=12.0, load_Ohm=5.0), "K4" => (supply_V=24.0, load_Ohm=20.0),
    "K5" => (supply_V=12.0, load_Ohm=5.0))

function converter_block(name)
    common = (; on_resistance_Ohm=SWITCH.on_Ohm, off_conductance_S=SWITCH.off_S, threshold_V=GATE.threshold_V,
        diode_forward_voltage_V=DIODE.forward_V, diode_on_resistance_Ohm=DIODE.on_Ohm,
        diode_off_conductance_S=DIODE.off_S, inductance_H=FILTER.inductance_H, inductor_resistance_Ohm=FILTER.inductor_Ohm,
        capacitance_F=FILTER.capacitance_F, capacitor_esr_Ohm=FILTER.esr_Ohm)
    if name == "K1"
        return BuckConverter(; common...)
    elseif name == "K2"
        return BoostConverter(; switching_device=:igbt, forward_voltage_V=0.8, common...)
    elseif name == "K3"
        return BuckBoostConverter(; common...)
    elseif name == "K4"
        return BuckConverter(; modeling=:synchronous, common...)
    end
    return BuckBoostConverter(; modeling=:four_switch, common...)
end

# 게이트 순서: K1, K3 [G], K2 [반대], K4 [G, 반대], K5 [G, 반대, G, 반대].
function gate_kinds(name)
    if name == "K2"
        return (2,)
    elseif name == "K4"
        return (1, 2)
    elseif name == "K5"
        return (1, 2, 1, 2)
    end
    return (1,)
end

"""
    converter_case_system(name)

시험 모델의 BlockSystem이다. 회로망 블록 이름은 "net"이다.
"""
function converter_case_system(name)
    setup = SETUP[name]
    network = PhysicalNetwork()
    add_component!(network, "supply", DCVoltageSource(; voltage_V=setup.supply_V), "s", "ground")
    add_component!(network, "input_current", CurrentSensor(), "s", "p1")
    add_component!(network, "converter", converter_block(name), "p1", "ground", "p2", "ground")
    add_component!(network, "load", Resistor(; resistance_Ohm=setup.load_Ohm), "p2", "ground")
    add_component!(network, "output_voltage", VoltageSensor(), "p2", "ground")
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
# 연결표. 마디 0 = 접지 (1−, 2−), 1 = 원천 + (고정 전압), 2 = 1+ (센서 뒤, 원천과 같은 전압), 3 = 2+, 4 = a, 5 = b.
# 원천 전류 센서는 0 Ω이므로 1+를 원천 마디 1로 두고 원천 전류는 마디 1의 KCL로 구한다.
# 소자: (:R, R, n₊, n₋), (:L, n₊, n₋), (:C, n₊, n₋), (:S, 게이트 번호, n₊, n₋, V_f), (:D, 애노드, 캐소드).
# 모든 스위치에는 역병렬 보호 다이오드가 있다 (블록 기본값).

function converter_netlist(name)
    elements = Any[(:R, SETUP[name].load_Ohm, 3, 0)]
    if name == "K1"
        append!(elements, [(:S, 1, 1, 4, 0.0), (:D, 4, 1), (:D, 0, 4), (:L, 4, 3), (:C, 3, 0)])
    elseif name == "K2"
        append!(elements, [(:L, 1, 4), (:S, 1, 4, 0, 0.8), (:D, 0, 4), (:D, 4, 3), (:C, 3, 0)])
    elseif name == "K3"
        append!(elements, [(:S, 1, 1, 4, 0.0), (:D, 4, 1), (:L, 4, 0), (:D, 3, 4), (:C, 3, 0)])
    elseif name == "K4"
        append!(elements, [(:S, 1, 1, 4, 0.0), (:D, 4, 1), (:S, 2, 4, 0, 0.0), (:D, 0, 4), (:L, 4, 3), (:C, 3, 0)])
    else
        append!(elements, [(:S, 1, 1, 4, 0.0), (:D, 4, 1), (:S, 2, 4, 0, 0.0), (:D, 0, 4), (:S, 3, 5, 0, 0.0),
            (:D, 0, 5), (:S, 4, 3, 5, 0.0), (:D, 5, 3), (:L, 4, 5), (:C, 3, 0)])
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

struct ConverterCircuit
    elements::Vector{Any}
    supply_V::Float64
    unknown::Vector{Int}
    inductor::Int
    capacitor::Int
end

function ConverterCircuit(name)
    elements = converter_netlist(name)
    nodes = Int[]
    for element in elements
        positive, negative = element_nodes(element)
        push!(nodes, positive)
        push!(nodes, negative)
    end
    unknown = setdiff(sort(unique(nodes)), [0, 1])
    inductor = findfirst(element -> element[1] === :L, elements)
    capacitor = findfirst(element -> element[1] === :C, elements)
    return ConverterCircuit(elements, SETUP[name].supply_V, unknown, inductor, capacitor)
end

# 소자 전류 (n₊ → n₋)와 다이오드의 감시 값. x = [i_L, v_C, 1], modes = (스위치 모드, 다이오드 모드).
function element_current(circuit, element, index, voltage, x, switch_modes, diode_modes)
    kind = element[1]
    if kind === :R
        return (voltage[element[3]] - voltage[element[4]]) / element[2]
    elseif kind === :L
        return x[1]
    elseif kind === :C
        return (voltage[element[2]] - voltage[element[3]] - x[2]) / FILTER.esr_Ohm
    elseif kind === :S
        drop = voltage[element[3]] - voltage[element[4]]
        if switch_modes[element[2]] == 1
            return (drop - element[5] * x[3]) / SWITCH.on_Ohm
        end
        return SWITCH.off_S * drop
    end
    drop = voltage[element[2]] - voltage[element[3]]
    if diode_modes[index] == 1
        return (drop - DIODE.forward_V * x[3]) / DIODE.on_Ohm + DIODE.off_S * DIODE.forward_V * x[3]
    end
    return DIODE.off_S * drop
end

function element_nodes(element)
    if element[1] === :R
        return element[3], element[4]
    elseif element[1] === :S
        return element[3], element[4]
    end
    return element[2], element[3]
end

function circuit_balance(circuit, x, unknown_V, switch_modes, diode_modes)
    voltage = Dict{Int, Float64}(0 => 0.0, 1 => circuit.supply_V * x[3])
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
    return [leaving[node] for node in circuit.unknown], voltage, currents, leaving[1]
end

# 마디 전압을 푼다 (식은 x에 선형이다). 반환: (dx, 출력 [v_out, 원천 전류], 다이오드 감시 값).
function circuit_solution(circuit, x, switch_modes, diode_modes)
    count = length(circuit.unknown)
    base = circuit_balance(circuit, x, zeros(count), switch_modes, diode_modes)[1]
    matrix = zeros(count, count)
    zero_state = zeros(3)
    zero_base = circuit_balance(circuit, zero_state, zeros(count), switch_modes, diode_modes)[1]
    for j in 1:count
        unit = zeros(count)
        unit[j] = 1.0
        matrix[:, j] = circuit_balance(circuit, zero_state, unit, switch_modes, diode_modes)[1] .- zero_base
    end
    unknown_V = -(matrix \ base)
    _, voltage, currents, source_leaving = circuit_balance(circuit, x, unknown_V, switch_modes, diode_modes)
    inductor = circuit.elements[circuit.inductor]
    inductor_drop = voltage[inductor[2]] - voltage[inductor[3]]
    dx = [(inductor_drop - FILTER.inductor_Ohm * x[1]) / FILTER.inductance_H,
        currents[circuit.capacitor] / FILTER.capacitance_F, 0.0]
    guards = Dict{Int, Float64}()
    for (index, element) in enumerate(circuit.elements)
        if element[1] === :D
            drop = voltage[element[2]] - voltage[element[3]]
            # 꺼짐: s = v − V_f > 0이면 켠다. 켜짐: s = (v − V_f)/R_on < 0이면 끈다.
            guards[index] = diode_modes[index] == 1 ? -(drop - DIODE.forward_V * x[3]) : drop - DIODE.forward_V * x[3]
        end
    end
    return dx, [voltage[3], source_leaving], guards
end

function affine_matrix(circuit, switch_modes, diode_modes)
    A = zeros(3, 3)
    for j in 1:3
        unit = zeros(3)
        unit[j] = 1.0
        A[:, j] = circuit_solution(circuit, unit, switch_modes, diode_modes)[1]
    end
    return A
end

# 위반한 다이오드 (감시 값 > 0)를 하나씩 뒤집어 모드를 맞춘다.
function settle_diodes!(circuit, x, switch_modes, diode_modes)
    for _ in 1:20
        guards = circuit_solution(circuit, x, switch_modes, diode_modes)[3]
        # 1e-12 V 안의 감시 값은 경계 위로 본다 (t = 0에서 i_L = 0이면 다이오드 전압이 V_f에 머문다).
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

# 스위치 모드가 같은 구간 [0, span]을 푼다. 다이오드 감시 값이 0을 위로 지나면 이분법으로 시각을 찾는다.
function advance_segment!(circuit, x, span, switch_modes, diode_modes)
    remaining = span
    while remaining > 0
        A = affine_matrix(circuit, switch_modes, diode_modes)
        pieces = 40
        step = remaining / pieces
        crossed = false
        previous = x
        for piece in 1:pieces
            candidate = exp(A * (piece * step)) * x
            guards = circuit_solution(circuit, candidate, switch_modes, diode_modes)[3]
            if any(value -> value > 1e-12, values(guards))
                low = (piece - 1) * step
                high = piece * step
                for _ in 1:80
                    middle = (low + high) / 2
                    trial = exp(A * middle) * x
                    if any(value -> value > 0, values(circuit_solution(circuit, trial, switch_modes, diode_modes)[3]))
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
                crossed = true
                break
            end
            previous = candidate
        end
        if !crossed
            x = previous
            remaining = 0.0
        end
    end
    return x
end

"""
    converter_reference_outputs(name, times_s)

기준 출력 행렬 (행 = [v_out, 원천 전류], 열 = 시각)을 돌려준다.
"""
function converter_reference_outputs(name, times_s)
    circuit = ConverterCircuit(name)
    kinds = gate_kinds(name)
    switch_modes_at(t) = [gate_value(kind, t) > GATE.threshold_V ? 1 : 0 for kind in kinds]
    diode_modes = Dict(index => 0 for (index, element) in enumerate(circuit.elements) if element[1] === :D)
    x = [0.0, 0.0, 1.0]
    switch_modes = switch_modes_at(0.0)
    settle_diodes!(circuit, x, switch_modes, diode_modes)
    events = gate_crossings(times_s[end])
    values = zeros(2, length(times_s))
    values[:, 1] = circuit_solution(circuit, x, switch_modes, diode_modes)[2]
    clock = 0.0
    for k in 2:length(times_s)
        for event in filter(t -> t > clock && t <= times_s[k], events)
            x = advance_segment!(circuit, x, event - clock, switch_modes, diode_modes)
            clock = event
            switch_modes = switch_modes_at(event + 1e-12)
            settle_diodes!(circuit, x, switch_modes, diode_modes)
        end
        x = advance_segment!(circuit, x, times_s[k] - clock, switch_modes, diode_modes)
        clock = times_s[k]
        values[:, k] = circuit_solution(circuit, x, switch_modes, diode_modes)[2]
    end
    return values
end

# 출력 순서는 센서 추가 순서 (원천 전류, 출력 전압)다. 기준해 행 순서 [v_out, 원천 전류]에 맞춘다.
function converter_relative_error(result, reference)
    ordered = result[[2, 1], :]
    error = 0.0
    for row in axes(reference, 1)
        scale = max(1e-12, maximum(abs, reference[row, :]))
        error = max(error, maximum(abs, ordered[row, :] .- reference[row, :]) / scale)
    end
    return error
end

end
