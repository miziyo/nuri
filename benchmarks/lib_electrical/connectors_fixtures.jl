# 작업 311c: Busbar, Busbar (DC), Cable and Connectors의 시험 모델과 기준해를 만든다.
#
# - B1: 3상 원천 (400 V, 50 Hz, 직렬 0.2 Ω + 2 mH) → Busbar 연결 1. 연결 2 → 상마다 20 Ω + 50 mH → 접지,
#       연결 3 → 상마다 30 Ω → 접지. 출력 [연결 2 a상 전류, 연결 3 b상 전류, 연결 1 a상 전압]. 40 ms, 기록 40 구간.
# - D1: 24 V 직류 원천 + 0.1 Ω → Busbar (DC) 연결 1 (− 접지). 연결 2 → 1 mF (직렬 0.5 Ω), 연결 3 → 10 Ω. 연결 2, 3의
#       −는 접지와 떨어진 마디다. 출력 [연결 2 전류, 연결 3 전류, 연결 3 전압 (+ − −)]. 20 ms, 기록 40 구간.
# - C1: Cable and Connectors 도체 3개, AWG 10, 20 m, 인덕턴스 있음, 핀 누설 1e-3 S. In1 ← 10 sin(2π 1000 t) V,
#       Out1 → 2 Ω → 접지, In2 접지, Out2 → 3 Ω → 접지, 도체 3은 양끝 떠 있음. 출력 [도체 1 전류, Out2 전압]. 5 ms.
# 기준해는 블록 코드와 따로 쓴 R·L·C 연결표의 마디 전류 법칙 + 행렬 지수다 (원천은 진동자·상수 상태). 소자 값 (도체 저항,
# 인덕턴스, AWG 지름)은 문서 식으로 다시 계산한다.
module ElectricalConnectorsFixtures

using LinearAlgebra
using NuriNetwork
using NuriSystem

export CONNECTOR_CASE_NAMES, CONNECTOR_CASES, connector_case_system, connector_reference_outputs,
    connector_relative_error

const CONNECTOR_CASE_NAMES = ("B1", "D1", "C1")
const CONNECTOR_CASES = Dict("B1" => (stop_s=0.04, steps=40), "D1" => (stop_s=0.02, steps=40),
    "C1" => (stop_s=5e-3, steps=40))

function connector_case_system(name)
    network = PhysicalNetwork()
    if name == "B1"
        add_component!(network, "source", ThreePhaseVoltageSource(; line_voltage_rms_V=400, frequency_Hz=50,
            impedance=:series_rl, resistance_Ohm=0.2, inductance_H=2e-3), "a1", "b1", "c1", "ground")
        add_component!(network, "busbar", BusbarThreePhase(; connections=3), "a1", "b1", "c1", "a2", "b2", "c2", "a3",
            "b3", "c3")
        for phase in ("a", "b", "c")
            add_component!(network, "sensor_2$phase", CurrentSensor(), "$(phase)2", "l$phase")
            add_component!(network, "load_r_$phase", Resistor(; resistance_Ohm=20), "l$phase", "m$phase")
            add_component!(network, "load_l_$phase", Inductor(; inductance_H=50e-3, parallel_conductance_S=0),
                "m$phase", "ground")
            add_component!(network, "sensor_3$phase", CurrentSensor(), "$(phase)3", "k$phase")
            add_component!(network, "load_$phase", Resistor(; resistance_Ohm=30), "k$phase", "ground")
        end
        # 출력 순서는 센서 추가 순서 (2a, 3a, 2b, 3b, 2c, 3c, 전압)다. 비교에는 2a, 3b, 전압만 쓴다.
        add_component!(network, "voltage", VoltageSensor(), "a1", "ground")
    elseif name == "D1"
        add_component!(network, "source", DCVoltageSource(; voltage_V=24), "s", "ground")
        add_component!(network, "source_r", Resistor(; resistance_Ohm=0.1), "s", "p1")
        add_component!(network, "busbar", BusbarDC(; connections=3), "p1", "ground", "p2", "n2", "p3", "n3")
        add_component!(network, "sensor_2", CurrentSensor(), "p2", "q2")
        add_component!(network, "capacitor", Capacitor(; capacitance_F=1e-3, series_resistance_Ohm=0.5), "q2", "n2")
        add_component!(network, "sensor_3", CurrentSensor(), "p3", "q3")
        add_component!(network, "load", Resistor(; resistance_Ohm=10), "q3", "n3")
        add_component!(network, "voltage", VoltageSensor(), "p3", "n3")
    else
        add_component!(network, "source", SineVoltageSource(; amplitude_V=10, frequency_Hz=1000), "s", "ground")
        add_component!(network, "sensor", CurrentSensor(), "s", "i1")
        add_component!(network, "cable", CableAndConnectors(; conductors=3, gauge=10, length_m=20, model_inductance=true,
            pin_conductance_S=1e-3), "i1", "ground", "i3", "o1", "o2", "o3")
        add_component!(network, "load_1", Resistor(; resistance_Ohm=2), "o1", "ground")
        add_component!(network, "load_2", Resistor(; resistance_Ohm=3), "o2", "ground")
        add_component!(network, "voltage", VoltageSensor(), "o2", "ground")
    end
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    return system
end

# ---------------------------------------------------------------------------------------------------------------
# 연결표 기준해. 소자 (종류, 값, 마디 1, 마디 2), 마디 0 = 접지. 원천 마디 전압은 상태의 선형 함수 (emf).

const MU0 = 4pi * 1e-7

function cable_values()
    d = 0.127e-3 * 92^((36 - 10) / 39)
    r = d / 2
    R = 20 / (5.96e7 * pi * r^2)
    L = MU0 / (2pi) * 20 * (log(2 * 20 / r) - 1)
    return R, L
end

# 원천 진동자 상태 (sin ωt, cos ωt)와 상수 상태 1. 반환: (연결표, 원천 (마디, 계수 함수), 진동 ω, 출력 함수).
function netlist(name)
    elements = Tuple{Symbol, Float64, Int, Int}[]
    sources = Tuple{Int, Function}[]
    if name == "B1"
        peak = sqrt(2 / 3) * 400
        offsets = (0.0, -2pi / 3, 2pi / 3)
        for k in 1:3
            emf = 100 + k
            bus = k
            push!(sources, (emf, x -> peak * (x[1] * cos(offsets[k]) + x[2] * sin(offsets[k]))))
            push!(elements, (:R, 0.2, emf, 10 + k))
            push!(elements, (:L, 2e-3, 10 + k, bus))
            push!(elements, (:R, 20.0, bus, 20 + k))
            push!(elements, (:L, 50e-3, 20 + k, 0))
            push!(elements, (:R, 30.0, bus, 0))
        end
        omega = 2pi * 50
        output(element_current, voltage) = [element_current(4), element_current(10), voltage(1)]
        return elements, sources, omega, output
    elseif name == "D1"
        push!(sources, (101, x -> 24 * x[3]))
        push!(elements, (:R, 0.1, 101, 1))
        # 연결 2, 3의 −는 Busbar로 접지에 이어진다 (마디 0).
        push!(elements, (:C, 1e-3, 1, 0))
        push!(elements, (:R, 10.0, 1, 0))
        output_dc(element_current, voltage) = [element_current(2), element_current(3), voltage(1)]
        return elements, sources, 0.0, output_dc
    end
    R, L = cable_values()
    push!(sources, (101, x -> 10 * x[1]))
    # 도체 k: 입력 바깥 i_k, 입력 핀 10+k, 도체 가운데 20+k, 출력 핀 30+k, 출력 바깥 o_k. In2 = 접지 (0), In1 = 101.
    outer_in = (101, 0, 3)
    outer_out = (41, 42, 43)
    for k in 1:3
        push!(elements, (:R, 1.0, outer_in[k], 10 + k))
        push!(elements, (:R, R, 10 + k, 20 + k))
        push!(elements, (:L, L, 20 + k, 30 + k))
        push!(elements, (:R, 1.0, 30 + k, outer_out[k]))
    end
    for pair in ((1, 2), (1, 3), (2, 3))
        push!(elements, (:R, 1e3, 10 + pair[1], 10 + pair[2]))
        push!(elements, (:R, 1e3, 30 + pair[1], 30 + pair[2]))
    end
    push!(elements, (:R, 2.0, 41, 0))
    push!(elements, (:R, 3.0, 42, 0))
    output_cable(element_current, voltage) = [element_current(1), voltage(42)]
    return elements, sources, 2pi * 1000, output_cable
end

function connector_reference_outputs(name, times_s)
    elements, sources, omega, output = netlist(name)
    source_nodes = [source[1] for source in sources]
    nodes = sort(unique(vcat([e[3] for e in elements], [e[4] for e in elements])))
    unknown = setdiff(nodes, [0; source_nodes])
    state_of = Dict{Int, Int}()
    for (index, element) in enumerate(elements)
        if element[1] === :L || element[1] === :C
            state_of[index] = length(state_of) + 4
        end
    end
    size_x = length(state_of) + 3
    # 상태 1, 2 = 진동자 (sin, cos), 3 = 상수 1. 용량은 직렬 0.5 Ω (D1)과 함께 쓴다.
    function circuit(x, unknown_V)
        voltage = Dict{Int, Float64}(0 => 0.0)
        for source in sources
            voltage[source[1]] = source[2](x)
        end
        for (index, node) in enumerate(unknown)
            voltage[node] = unknown_V[index]
        end
        leaving = Dict{Int, Float64}(node => 0.0 for node in keys(voltage))
        currents = zeros(length(elements))
        dx = zeros(size_x)
        for (index, element) in enumerate(elements)
            drop = voltage[element[3]] - voltage[element[4]]
            if element[1] === :R
                current = drop / element[2]
            elseif element[1] === :L
                current = x[state_of[index]]
                dx[state_of[index]] = drop / element[2]
            else
                current = (drop - x[state_of[index]]) / 0.5
                dx[state_of[index]] = current / element[2]
            end
            currents[index] = current
            leaving[element[3]] += current
            leaving[element[4]] -= current
        end
        dx[1] = omega * x[2]
        dx[2] = -omega * x[1]
        return [leaving[node] for node in unknown], dx, currents, voltage
    end
    count = length(unknown)
    zero_state = zeros(size_x)
    zero_base = circuit(zero_state, zeros(count))[1]
    matrix = zeros(count, count)
    for j in 1:count
        unit = zeros(count)
        unit[j] = 1.0
        matrix[:, j] = circuit(zero_state, unit)[1] .- zero_base
    end
    function evaluate(x)
        unknown_V = -(matrix \ circuit(x, zeros(count))[1])
        _, dx, currents, voltage = circuit(x, unknown_V)
        return dx, output(k -> currents[k], node -> voltage[node])
    end
    A = zeros(size_x, size_x)
    for j in 1:size_x
        unit = zeros(size_x)
        unit[j] = 1.0
        A[:, j] = evaluate(unit)[1]
    end
    state = zeros(size_x)
    state[2] = 1.0
    state[3] = 1.0
    first = evaluate(state)[2]
    values = zeros(length(first), length(times_s))
    values[:, 1] = first
    for k in 2:length(times_s)
        state = exp(A * (times_s[k] - times_s[k - 1])) * state
        values[:, k] = evaluate(state)[2]
    end
    return values
end

# B1은 센서 6개 + 전압 1개 중 [2a, 3b, 전압]을 고른다.
function connector_selected_outputs(name, outputs)
    if name == "B1"
        return outputs[[1, 4, 7], :]
    end
    return outputs
end

function connector_relative_error(name, result, reference)
    selected = connector_selected_outputs(name, result)
    error = 0.0
    for row in axes(reference, 1)
        scale = max(1e-12, maximum(abs, reference[row, :]))
        error = max(error, maximum(abs, selected[row, :] .- reference[row, :]) / scale)
    end
    return error
end

end
