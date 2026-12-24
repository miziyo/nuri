# 작업 312o: Gate Multiplexer 시험 모델.
#
# 1. 출력 사례 (pulses = 2, 4, 6, 8, 12, PS·Electrical): 게이트 k에 서로 다른 사인파 g_k(t) = k + sin(2π 50 t + k)를
#    준다. Electrical이면 기준 포트 j에 다른 사인파 r_j(t) = 100 j + 10 sin(2π 30 t + j)를 걸고 게이트 포트 전위는
#    기준 전위 + g_k다. 출력은 변환기 게이트 순서의 g_k여야 한다 (기준해 = 표에서 고른 g_k).
# 2. 6펄스 인버터 V1 (311f 시험 모델): 게이트 신호를 멀티플렉서를 거쳐 Converter (Three-Phase)에 넣는다. 결과는
#    311f 기준해 (게이트를 바로 넣은 회로)와 같아야 한다. Electrical (`reference_ports=:floating`)이면 위 게이트 원천은
#    상 마디 위에, 아래 원천은 직류 − 마디 위에 떠 있다.
# 3. 분리된 게이트 원천 (Simscape 기본 `:grounded`): 출력 = g_k, 기준 포트 전압 = 0.
# 4. PC Simscape 기록 six_pulse_ps, six_pulse_electrical (아래).
module ElectricalGateMultiplexerFixtures

using NuriNetwork
using NuriSystem

include(joinpath(@__DIR__, "three_phase_converters_fixtures.jl"))
using .ElectricalThreePhaseConverterFixtures

export output_case_system, output_case_expected, mux_inverter_system, bridge_reference_outputs, bridge_relative_error,
       isolated_gate_system, six_pulse_system, six_pulse_record, six_pulse_compare_rows

gate_signal(k, t) = k + sin(2pi * 50 * t + k)
reference_signal(j, t) = 100 * j + 10 * sin(2pi * 30 * t + j)

# 멀티플렉서의 출력 k가 고르는 게이트 번호 (PC 측정: 벡터 원소 k = 소자 k = PS 입력 k).
output_order(pulses) = collect(1:pulses)

"""
    output_case_system(pulses, gate_control)

멀티플렉서 하나만 둔 회로망. PS면 입력 k = g_k. Electrical이면 게이트 포트 k (블록 표의 게이트 번호)의 전위 =
r_(기준 포트) + g_k, 기준 포트 전위 = r_j. 출력은 멀티플렉서 출력 그대로.
"""
function output_case_system(pulses, gate_control)
    network = PhysicalNetwork()
    system = BlockSystem()
    mux = GateMultiplexer(; pulses, gate_control, reference_ports=:floating)
    if gate_control === :ps
        add_component!(network, "mux", mux)
        add_block!(system, "net", NetworkBlock(network))
        for k in 1:pulses
            add_block!(system, "g$k", SineWave(; amplitude=1.0, bias=Float64(k), frequency_Hz=50, phase_rad=Float64(k)))
            connect!(system, ("g$k", 1), ("net", k))
        end
        return system
    end
    ports = ["p$k" for k in 1:mux.port_count]
    add_component!(network, "mux", mux, ports...)
    # 기준 포트마다 원천 (접지 기준), 게이트 포트마다 원천 (그 기준 위).
    references = sort(unique(mux.references))
    signals = Tuple{String, Function}[]
    for (j, port) in enumerate(references)
        add_component!(network, "reference_$j", ControlledVoltageSource(), "p$port", "ground")
        push!(signals, ("r$j", t -> reference_signal(j, t)))
    end
    for k in 1:pulses
        gate_port = mux.sources[k]
        reference_port = mux.references[k]
        number = output_order(pulses)[k]
        add_component!(network, "gate_$k", ControlledVoltageSource(), "p$gate_port", "p$reference_port")
        push!(signals, ("g$number", t -> gate_signal(number, t)))
    end
    add_block!(system, "net", NetworkBlock(network))
    for (index, (label, _)) in enumerate(signals)
        if startswith(label, "r")
            j = parse(Int, label[2:end])
            add_block!(system, "src_$index", SineWave(; amplitude=10.0, bias=100.0 * j, frequency_Hz=30,
                phase_rad=Float64(j)))
        else
            k = parse(Int, label[2:end])
            add_block!(system, "src_$index", SineWave(; amplitude=1.0, bias=Float64(k), frequency_Hz=50,
                phase_rad=Float64(k)))
        end
        connect!(system, ("src_$index", 1), ("net", index))
    end
    return system
end

output_case_expected(pulses, times_s) = [gate_signal(k, t) for k in output_order(pulses), t in times_s]

"""
    mux_inverter_system(gate_control)

311f V1 회로에 6펄스 멀티플렉서를 더한다. 회로망 출력 1, 2는 V1과 같고 (직류 원천 전류, a상 부하 전류),
3~8은 멀티플렉서 출력이며 변환기 입력 1~6에 되먹인다.
"""
function mux_inverter_system(gate_control)
    network = PhysicalNetwork()
    system = BlockSystem()
    add_component!(network, "supply", DCVoltageSource(; voltage_V=400.0), "s", "ground")
    add_component!(network, "supply_current", CurrentSensor(), "s", "p")
    add_component!(network, "converter", ConverterThreePhase(; protection_diode=true, on_resistance_Ohm=1e-3,
        off_conductance_S=1e-5, threshold_V=6.0, diode_forward_voltage_V=0.8, diode_on_resistance_Ohm=1e-3,
        diode_off_conductance_S=1e-5), "a", "b", "c", "p", "ground")
    add_component!(network, "load_current", CurrentSensor(), "a", "qa")
    add_component!(network, "load_r_a", Resistor(; resistance_Ohm=10.0), "qa", "ma")
    for phase in ("b", "c")
        add_component!(network, "load_r_$phase", Resistor(; resistance_Ohm=10.0), phase, "m$phase")
    end
    for phase in ("a", "b", "c")
        add_component!(network, "load_l_$phase", Inductor(; inductance_H=20e-3, parallel_conductance_S=0),
            "m$phase", "ground")
    end
    if gate_control === :ps
        add_component!(network, "mux", GateMultiplexer(; pulses=6))
    else
        add_component!(network, "mux", GateMultiplexer(; pulses=6, gate_control=:electrical, reference_ports=:floating),
            "gaH", "a", "gbH", "b", "gcH", "c", "gaL", "gbL", "gcL", "ground")
        for phase in ("a", "b", "c")
            add_component!(network, "upper_gate_$phase", ControlledVoltageSource(), "g$(phase)H", phase)
        end
        for phase in ("a", "b", "c")
            add_component!(network, "lower_gate_$phase", ControlledVoltageSource(), "g$(phase)L", "ground")
        end
    end
    add_block!(system, "net", NetworkBlock(network))
    # PS 입력 순서는 aH, aL, bH, bL, cH, cL (입력 7~12). Electrical 게이트 원천은 위 a, b, c, 아래 a, b, c 순서로 더했다.
    offsets = (0.0, -2pi / 3, 2pi / 3)
    for (k, offset) in enumerate(offsets)
        add_block!(system, "upper_$k", SineWave(; amplitude=10.0, bias=7.0, frequency_Hz=50, phase_rad=offset))
        add_block!(system, "lower_$k", SineWave(; amplitude=-10.0, bias=5.0, frequency_Hz=50, phase_rad=offset))
        if gate_control === :ps
            connect!(system, ("upper_$k", 1), ("net", 5 + 2k))
            connect!(system, ("lower_$k", 1), ("net", 6 + 2k))
        else
            connect!(system, ("upper_$k", 1), ("net", 6 + k))
            connect!(system, ("lower_$k", 1), ("net", 9 + k))
        end
    end
    for k in 1:6
        connect!(system, ("net", 2 + k), ("net", k))
    end
    return system
end


"""
    isolated_gate_system(pulses)

Electrical 멀티플렉서 (`reference_ports=:grounded`, Simscape 기본)와 게이트마다 분리된 원천 (제어 전압원 + 100 Ω, 게이트
포트와 기준 포트 사이). 출력 1~n = 멀티플렉서 출력 (g_k여야 함), n+1~ = 기준 포트 전압 (0이어야 함).
"""
function isolated_gate_system(pulses)
    network = PhysicalNetwork()
    system = BlockSystem()
    mux = GateMultiplexer(; pulses, gate_control=:electrical)
    add_component!(network, "mux", mux, ["p$k" for k in 1:mux.port_count]...)
    for k in 1:pulses
        add_component!(network, "gate_$k", ControlledVoltageSource(), "s$k", "p$(mux.references[k])")
        add_component!(network, "gate_r_$k", Resistor(; resistance_Ohm=100.0), "s$k", "p$(mux.sources[k])")
    end
    for port in mux.reference_set
        add_component!(network, "reference_sensor_$port", VoltageSensor(), "p$port", "ground")
    end
    add_block!(system, "net", NetworkBlock(network))
    for k in 1:pulses
        add_block!(system, "g$k", SineWave(; amplitude=1.0, bias=Float64(k), frequency_Hz=50, phase_rad=Float64(k)))
        connect!(system, ("g$k", 1), ("net", k))
    end
    return system
end

# ---------------------------------------------------------------------------------------------------------------
# PC Simscape 사례 six_pulse_<ps|electrical> (docs/problems/312o-pc-probe.md 4절): Converter (Three-Phase) 기본값, + = 60 V,
# − = −40 V (접지 기준), 부하 10, 20, 30 Ω (상 → 접지). 게이트 0/10 V 구형파, 주기 20 ms, 소자 k는 지연 d_k부터 반 주기
# 동안 10 V (d = 0.1 ms + T (0, 1/2, 1/3, 5/6, 2/3, 1/6)). Electrical은 게이트마다 제어 전압원 + 100 Ω (게이트 포트와 기준
# 포트 사이, 전원 회로와 분리). 회로망 출력: i_plus, v_a, v_b, v_c, 게이트 값 6개.
const SIX_PULSE_PERIOD_S = 20e-3
const SIX_PULSE_DELAYS_S = 1e-4 .+ SIX_PULSE_PERIOD_S .* [0, 1 / 2, 1 / 3, 5 / 6, 2 / 3, 1 / 6]

# 소자 k의 게이트: 한 주기 안 계단 두 개 (PC 스크립트와 같음).
function six_pulse_gate_blocks!(system, k)
    start = mod(SIX_PULSE_DELAYS_S[k], SIX_PULSE_PERIOD_S)
    finish = start + SIX_PULSE_PERIOD_S / 2
    if finish > SIX_PULSE_PERIOD_S
        add_block!(system, "gate_up_$k", Step(finish - SIX_PULSE_PERIOD_S, 10.0, 0.0; zero_crossing=true))
        add_block!(system, "gate_down_$k", Step(start, 0.0, 10.0; zero_crossing=true))
    else
        add_block!(system, "gate_up_$k", Step(start, 0.0, 10.0; zero_crossing=true))
        add_block!(system, "gate_down_$k", Step(finish, 0.0, -10.0; zero_crossing=true))
    end
    add_block!(system, "gate_$k", Sum([1, 1]))
    connect!(system, ("gate_up_$k", 1), ("gate_$k", 1))
    connect!(system, ("gate_down_$k", 1), ("gate_$k", 2))
    return "gate_$k"
end

function six_pulse_system(gate_control)
    network = PhysicalNetwork()
    system = BlockSystem()
    add_component!(network, "plus", DCVoltageSource(; voltage_V=60.0), "sp", "ground")
    add_component!(network, "minus", DCVoltageSource(; voltage_V=-40.0), "n", "ground")
    add_component!(network, "plus_sensor", CurrentSensor(), "sp", "p")
    add_component!(network, "converter", ConverterThreePhase(), "a", "b", "c", "p", "n")
    for (phase, resistance) in (("a", 10.0), ("b", 20.0), ("c", 30.0))
        add_component!(network, "load_$phase", Resistor(; resistance_Ohm=resistance), phase, "ground")
    end
    for phase in ("a", "b", "c")
        add_component!(network, "voltage_$phase", VoltageSensor(), phase, "ground")
    end
    if gate_control === :ps
        add_component!(network, "mux", GateMultiplexer(; pulses=6))
    else
        mux = GateMultiplexer(; pulses=6, gate_control=:electrical)
        add_component!(network, "mux", mux, ["p$k" for k in 1:mux.port_count]...)
        for k in 1:6
            add_component!(network, "gate_source_$k", ControlledVoltageSource(), "s$k", "p$(mux.references[k])")
            add_component!(network, "gate_r_$k", Resistor(; resistance_Ohm=100.0), "s$k", "p$(mux.sources[k])")
        end
    end
    add_block!(system, "net", NetworkBlock(network))
    # 회로망 입력: 변환기 1~6, 그다음 멀티플렉서 PS 입력 또는 게이트 원천 7~12.
    for k in 1:6
        connect!(system, (six_pulse_gate_blocks!(system, k), 1), ("net", 6 + k))
        connect!(system, ("net", 4 + k), ("net", k))
    end
    return system
end

# 기록 열: t, v_a, v_b, v_c, i_plus, 게이트 6개 → 회로망 출력 순서 (i_plus, v_a, v_b, v_c, 게이트)로 바꾼다.
function six_pulse_record(gate_control)
    name = gate_control === :ps ? "ps" : "electrical"
    lines = readlines(joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_312o_six_pulse_$(name).csv"))
    data = reduce(hcat, [parse.(Float64, split(line, ',')) for line in lines[2:end]])
    return data[1, :], data[[5, 2, 3, 4, 6, 7, 8, 9, 10, 11], :]
end

# 바뀌는 순간 ±20 µs를 뺀 기록 점 (PC 비교와 같음).
function six_pulse_compare_rows(times_s)
    edges = vcat([mod(d, SIX_PULSE_PERIOD_S) for d in SIX_PULSE_DELAYS_S],
        [mod(d + SIX_PULSE_PERIOD_S / 2, SIX_PULSE_PERIOD_S) for d in SIX_PULSE_DELAYS_S])
    return findall(t -> all(edge -> abs(t - edge) > 2e-5 + 1e-12, edges), times_s)
end

end
