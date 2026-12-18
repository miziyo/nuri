# 작업 305b: CMOS 논리 게이트와 Schmitt Trigger의 시험 모델 L1~L8과 기준해를 만든다.
#
# 입력 용량은 0으로 두어 입력 전압이 원천 사인과 같다. 그래서 논리 전환 시각은 닫힌 식이고, 출력은 구간마다
# 지수 함수다: 출력 마디 테브난 전압 V_th = V R_L/(R_L + R_out), 시간 상수 τ = C_out (R_out ∥ R_L).
# 기준해는 이 닫힌 식이다 (블록 코드와 따로 씀).
# - 입력 A = 2.5 + 2.5 sin(2π 2.5 kHz t + 0.3), B = 2.5 + 2.5 sin(2π 1.5 kHz t + 1.0) [V], 부하 10 kΩ, 1.6 ms.
# - 전파 지연은 기본값 25 ns 대신 1 µs다 (C_out 40 nF). 25 ns에서는 출력이 0 V에서 오를 때 처음 걸음이
#   √(atol/ẍ) ≈ 1e-14 s로 최소 걸음 (3.5e-15 s)에 가까워 BDF가 멈춘다 (보고서 305b).
# - V_OL은 기본값 0 V 대신 0.1 V다. 출력이 0 V로 수렴한 뒤 (상태 ≈ 1e-13 V) HIGH로 바뀌는 사건에서 NuriODE의
#   첫 걸음 추정 (HINIT)이 1e-19 s를 내어 "step size too small"로 멈춘다 (docs/problems/305b-logic-gates.md).
# - L1 NOT, L2 Buffer, L3 AND, L4 NAND, L5 OR, L6 NOR (전파 지연 0, 출력이 대수식), L7 XOR: V_IL 2, V_IH 3,
#   V_OL 0.1, V_OH 5, R_out 25 Ω.
# - L8 Schmitt Trigger, 입력 2.5 + 2 sin(2π 2.5 kHz t + 0.3): V_IH 3 V 위로 오르면 HIGH, V_IL 2 V 아래로 내리면 LOW.
module ElectricalLogicGatesFixtures

using NuriNetwork
using NuriSystem

export LOGIC_CASE_NAMES, LOGIC_CASES, logic_case_system, logic_reference_outputs, logic_relative_error

const LOGIC_CASE_NAMES = ("L1", "L2", "L3", "L4", "L5", "L6", "L7", "L8")
const LOGIC_FUNCTION = Dict("L1" => :not, "L2" => :buffer, "L3" => :and, "L4" => :nand, "L5" => :or, "L6" => :nor,
    "L7" => :xor)
const LOGIC_CASES = Dict(name => (stop_s=1.6e-3, steps=400) for name in LOGIC_CASE_NAMES)

const LOAD_OHM = 1e4
const OUTPUT_OHM = 25.0
const DELAY_S = 1e-6
const LOW_V = 0.1
const INPUTS = ((frequency_Hz=2.5e3, phase_rad=0.3), (frequency_Hz=1.5e3, phase_rad=1.0))
const SCHMITT_AMPLITUDE = 2.0

gate_delay(name) = name == "L6" ? 0.0 : DELAY_S

function logic_case_system(name)
    network = PhysicalNetwork()
    system = BlockSystem()
    if name == "L8"
        input_count = 1
        amplitude = SCHMITT_AMPLITUDE
        gate = SchmittTrigger(; input_capacitance_F=0, propagation_delay_s=DELAY_S, low_output_V=LOW_V)
    else
        logic = LOGIC_FUNCTION[name]
        input_count = logic == :not || logic == :buffer ? 1 : 2
        amplitude = 2.5
        gate = CMOSLogicGate(; logic=logic, input_capacitance_F=0, propagation_delay_s=gate_delay(name),
            low_output_V=LOW_V)
    end
    nodes = String[]
    for k in 1:input_count
        node = "in$k"
        push!(nodes, node)
        add_component!(network, "source_$k", ControlledVoltageSource(), node, "ground")
        add_block!(system, "source_$k", SineWave(; amplitude=amplitude, bias=2.5, frequency_Hz=INPUTS[k].frequency_Hz,
            phase_rad=INPUTS[k].phase_rad))
    end
    add_component!(network, "gate", gate, nodes..., "out")
    add_component!(network, "load", Resistor(; resistance_Ohm=LOAD_OHM), "out", "ground")
    add_component!(network, "voltage", VoltageSensor(), "out", "ground")
    add_block!(system, "net", NetworkBlock(network))
    for k in 1:input_count
        connect!(system, ("source_$k", 1), ("net", k))
    end
    return system
end

# ---------------------------------------------------------------------------------------------------------------
# 기준해

# sin(2π f t + φ) = s₀의 해 가운데 (0, t_end) 안의 시각.
function sine_level_times(frequency_Hz, phase_rad, level, t_end)
    times = Float64[]
    base = asin(level)
    for angle0 in (base, pi - base)
        for n in -2:ceil(Int, 2 * frequency_Hz * t_end) + 2
            t = (angle0 + 2pi * n - phase_rad) / (2pi * frequency_Hz)
            if 0 < t < t_end
                push!(times, t)
            end
        end
    end
    return sort(times)
end

function input_voltage(name, k, t)
    amplitude = name == "L8" ? SCHMITT_AMPLITUDE : 2.5
    return 2.5 + amplitude * sin(2pi * INPUTS[k].frequency_Hz * t + INPUTS[k].phase_rad)
end

# 출력 원천이 HIGH인지: 게이트는 입력 논리 값, Schmitt Trigger는 이력 상태 (구간 가운데 시각에서 판단).
function gate_high(name, t, previous_high)
    if name == "L8"
        v = input_voltage(name, 1, t)
        if v > 3.0
            return true
        elseif v < 2.0
            return false
        end
        return previous_high
    end
    logic = LOGIC_FUNCTION[name]
    count = logic == :not || logic == :buffer ? 1 : 2
    bits = [input_voltage(name, k, t) > 2.5 for k in 1:count]
    if logic == :not
        return !bits[1]
    elseif logic == :buffer
        return bits[1]
    elseif logic == :and
        return bits[1] & bits[2]
    elseif logic == :nand
        return !(bits[1] & bits[2])
    elseif logic == :or
        return bits[1] | bits[2]
    elseif logic == :nor
        return !(bits[1] | bits[2])
    end
    return xor(bits[1], bits[2])
end

function switching_times(name, t_end)
    if name == "L8"
        frequency_Hz = INPUTS[1].frequency_Hz
        phase_rad = INPUTS[1].phase_rad
        return sort(vcat(sine_level_times(frequency_Hz, phase_rad, 0.25, t_end),
            sine_level_times(frequency_Hz, phase_rad, -0.25, t_end)))
    end
    logic = LOGIC_FUNCTION[name]
    count = logic == :not || logic == :buffer ? 1 : 2
    times = Float64[]
    for k in 1:count
        append!(times, sine_level_times(INPUTS[k].frequency_Hz, INPUTS[k].phase_rad, 0.0, t_end))
    end
    return sort(times)
end

function logic_reference_outputs(name, times_s)
    t_end = last(times_s)
    edges = vcat(0.0, switching_times(name, t_end), t_end)
    divider = LOAD_OHM / (LOAD_OHM + OUTPUT_OHM)
    delay_s = gate_delay(name)
    # 구간 [edges[j], edges[j+1]]의 출력 원천 수준과 그 시작의 출력 전압.
    levels = Float64[]
    starts = Float64[]
    high = false
    output_V = LOW_V
    tau_s = delay_s / OUTPUT_OHM * (OUTPUT_OHM * LOAD_OHM / (OUTPUT_OHM + LOAD_OHM))
    for j in 1:(length(edges) - 1)
        high = gate_high(name, (edges[j] + edges[j + 1]) / 2, high)
        target_V = (high ? 5.0 : LOW_V) * divider
        push!(levels, target_V)
        push!(starts, output_V)
        if delay_s > 0
            output_V = target_V + (output_V - target_V) * exp(-(edges[j + 1] - edges[j]) / tau_s)
        else
            output_V = target_V
        end
    end
    values = zeros(1, length(times_s))
    for (column, t) in enumerate(times_s)
        j = clamp(searchsortedlast(edges, t), 1, length(levels))
        if delay_s > 0
            values[1, column] = levels[j] + (starts[j] - levels[j]) * exp(-(t - edges[j]) / tau_s)
        else
            values[1, column] = levels[j]
        end
    end
    return values
end

function logic_relative_error(result, reference)
    scale = max(1e-12, maximum(abs, reference))
    return maximum(abs, result .- reference) / scale
end

end
