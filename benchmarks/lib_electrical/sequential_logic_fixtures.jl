# 작업 305c: D Flip-Flop, D Latch, S-R Latch의 시험 모델 S1~S4와 기준해를 만든다.
#
# 입력 용량은 0으로 두어 입력 전압이 원천 사인과 같다. 그래서 입력 논리 값이 바뀌는 시각은 닫힌 식이고, 그 시각
# 차례로 진리표를 적용하면 Q가 정해진다. 출력 (Q, !Q)은 구간마다 지수 함수다: 출력 마디 테브난 전압
# V R_L/(R_L + R_out), 시간 상수 τ = C_out (R_out ∥ R_L). 기준해는 이 닫힌 식이다 (블록 코드와 따로 씀).
# - 입력 1 = 2.5 + 2.5 sin(2π 2.5 kHz t + 0.3), 입력 2 = 2.5 + 2.5 sin(2π f₂ t + 1.0) [V] (f₂: 래치 1.5 kHz,
#   플립플롭 3.7 kHz), 부하 10 kΩ, 1.6 ms.
# - 전파 지연 1 µs, V_OL 0.1 V (305b와 같은 이유: docs/problems/305b-logic-gates.md). V_IL 2, V_IH 3, V_OH 5,
#   R_out 25 Ω, 처음 출력 Low.
# - S1 D Flip-Flop 하강 가장자리 (입력 1 = D, 입력 2 = Clk), S2 상승 가장자리, S3 D Latch (입력 2 = E),
#   S4 S-R Latch (입력 1 = S, 입력 2 = R, 출력 Q만).
# - S4 기준해 (312h 다음, docs/problems/178): S-R Latch는 출력 되먹임 모델이라 닫힌 식이 없다. 입력이 V_IL, V_IH를
#   지나는 시각 (닫힌 식)으로 구간을 나누고 구간마다 C_out dv/dt = (V(u) − v)/R_out − v/R_L을 DOPRI5 (rtol 1e-12)로 푼다.
module ElectricalSequentialLogicFixtures

using NuriNetwork
using NuriODE: DormandPrince, ODEProblem, solve_ode
using NuriSystem

export SEQUENTIAL_CASE_NAMES, SEQUENTIAL_CASES, sequential_case_system, sequential_reference_outputs,
       sequential_relative_error

const SEQUENTIAL_CASE_NAMES = ("S1", "S2", "S3", "S4")
const SEQUENTIAL_CASES = Dict(name => (stop_s=1.6e-3, steps=400) for name in SEQUENTIAL_CASE_NAMES)

const LOAD_OHM = 1e4
const OUTPUT_OHM = 25.0
const DELAY_S = 1e-6
const LOW_V = 0.1
const HIGH_V = 5.0
const LATCH_INPUTS = ((frequency_Hz=2.5e3, phase_rad=0.3), (frequency_Hz=1.5e3, phase_rad=1.0))
# 플립플롭은 클록을 3.7 kHz로 두어 Q가 여러 번 바뀌게 한다.
const FLIP_FLOP_INPUTS = ((frequency_Hz=2.5e3, phase_rad=0.3), (frequency_Hz=3.7e3, phase_rad=1.0))

case_inputs(name) = name == "S1" || name == "S2" ? FLIP_FLOP_INPUTS : LATCH_INPUTS

output_count(name) = name == "S4" ? 1 : 2

function sequential_block(name)
    if name == "S1"
        return DFlipFlop(; edge=:falling, input_capacitance_F=0, propagation_delay_s=DELAY_S, low_output_V=LOW_V)
    elseif name == "S2"
        return DFlipFlop(; edge=:rising, input_capacitance_F=0, propagation_delay_s=DELAY_S, low_output_V=LOW_V)
    elseif name == "S3"
        return DLatch(; input_capacitance_F=0, propagation_delay_s=DELAY_S, low_output_V=LOW_V)
    end
    return SRLatch(; input_capacitance_F=0, propagation_delay_s=DELAY_S, low_output_V=LOW_V)
end

function sequential_case_system(name)
    network = PhysicalNetwork()
    system = BlockSystem()
    inputs = case_inputs(name)
    for k in 1:2
        add_component!(network, "source_$k", ControlledVoltageSource(), "in$k", "ground")
        add_block!(system, "source_$k", SineWave(; amplitude=2.5, bias=2.5, frequency_Hz=inputs[k].frequency_Hz,
            phase_rad=inputs[k].phase_rad))
    end
    outputs = output_count(name) == 2 ? ("q", "qn") : ("q",)
    add_component!(network, "logic", sequential_block(name), "in1", "in2", outputs...)
    for node in outputs
        add_component!(network, "load_$node", Resistor(; resistance_Ohm=LOAD_OHM), node, "ground")
        add_component!(network, "voltage_$node", VoltageSensor(), node, "ground")
    end
    add_block!(system, "net", NetworkBlock(network))
    for k in 1:2
        connect!(system, ("source_$k", 1), ("net", k))
    end
    return system
end

# ---------------------------------------------------------------------------------------------------------------
# 기준해

# sin(2π f t + φ) = 0의 해 가운데 (0, t_end) 안의 시각.
function sine_zero_times(frequency_Hz, phase_rad, t_end)
    times = Float64[]
    for n in -2:ceil(Int, 2 * frequency_Hz * t_end) + 2
        t = (pi * n - phase_rad) / (2pi * frequency_Hz)
        if 0 < t < t_end
            push!(times, t)
        end
    end
    return times
end

input_bit(inputs, k, t) = sin(2pi * inputs[k].frequency_Hz * t + inputs[k].phase_rad) > 0

# 입력 논리 값이 old에서 new로 바뀔 때의 Q (진리표). old가 nothing이면 시작이다.
function truth_table_q(name, old, new, q)
    if name == "S1" || name == "S2"
        if old === nothing
            return q
        end
        rising = name == "S2"
        active = rising ? (!old[2] && new[2]) : (old[2] && !new[2])
        return active ? new[1] : q
    elseif name == "S3"
        return new[2] ? new[1] : q
    end
    if new[2]
        return false
    end
    return new[1] ? true : q
end

# sin(2π f t + φ) = value의 해 가운데 (0, t_end) 안의 시각.
function sine_level_times(frequency_Hz, phase_rad, value, t_end)
    times = Float64[]
    base = asin(value)
    for n in -2:ceil(Int, frequency_Hz * t_end) + 2
        for angle in (base + 2pi * n, pi - base + 2pi * n)
            t = (angle - phase_rad) / (2pi * frequency_Hz)
            if 0 < t < t_end
                push!(times, t)
            end
        end
    end
    return times
end

# S-R Latch 되먹임 모델의 기준해 (출력 Q 한 줄).
function latch_feedback_reference(times_s)
    inputs = LATCH_INPUTS
    t_end = last(times_s)
    low_input_V, high_input_V = 2.0, 3.0
    input_V(k, t) = 2.5 + 2.5 * sin(2pi * inputs[k].frequency_Hz * t + inputs[k].phase_rad)
    level(v) = clamp((v - low_input_V) / (high_input_V - low_input_V), 0.0, 1.0)
    capacitance_F = DELAY_S / OUTPUT_OHM
    function rhs!(dx, x, t)
        set_V = input_V(1, t)
        reset_V = input_V(2, t)
        u = 0.0
        if set_V <= low_input_V || reset_V <= low_input_V
            u = (1 - level(reset_V)) * min(1.0, level(set_V) + level(x[1]))
        end
        source_V = LOW_V + (HIGH_V - LOW_V) * u
        dx[1] = ((source_V - x[1]) / OUTPUT_OHM - x[1] / LOAD_OHM) / capacitance_F
        return nothing
    end
    # 입력이 V_IL (sin = −0.2), V_IH (sin = 0.2)를 지나는 시각과 기록 시각으로 구간을 나눈다.
    breaks = Float64[]
    for k in 1:2
        for value in (-0.2, 0.2)
            append!(breaks, sine_level_times(inputs[k].frequency_Hz, inputs[k].phase_rad, value, t_end))
        end
    end
    grid = sort(unique(vcat(times_s, breaks)))
    method = DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-14)
    x = [LOW_V]
    values = Dict(0.0 => x[1])
    for k in 2:length(grid)
        x = solve_ode(ODEProblem(rhs!, x, (grid[k - 1], grid[k])), method).x[:, end]
        values[grid[k]] = x[1]
    end
    return reshape([values[t] for t in times_s], 1, :)
end

function sequential_reference_outputs(name, times_s)
    if name == "S4"
        return latch_feedback_reference(times_s)
    end
    t_end = last(times_s)
    inputs = case_inputs(name)
    switches = sort(vcat(sine_zero_times(inputs[1].frequency_Hz, inputs[1].phase_rad, t_end),
        sine_zero_times(inputs[2].frequency_Hz, inputs[2].phase_rad, t_end)))
    edges = vcat(0.0, switches, t_end)
    divider = LOAD_OHM / (LOAD_OHM + OUTPUT_OHM)
    tau_s = DELAY_S / OUTPUT_OHM * (OUTPUT_OHM * LOAD_OHM / (OUTPUT_OHM + LOAD_OHM))
    count = output_count(name)
    # 구간 j의 Q와 출력마다 구간 시작 전압.
    q_levels = Bool[]
    starts = Vector{Float64}[]
    bits = nothing
    q = false
    output_V = count == 2 ? [LOW_V, HIGH_V] : [LOW_V]
    for j in 1:(length(edges) - 1)
        middle = (edges[j] + edges[j + 1]) / 2
        new_bits = (input_bit(inputs, 1, middle), input_bit(inputs, 2, middle))
        q = truth_table_q(name, bits, new_bits, q)
        bits = new_bits
        push!(q_levels, q)
        push!(starts, copy(output_V))
        highs = count == 2 ? (q, !q) : (q,)
        for m in 1:count
            target_V = (highs[m] ? HIGH_V : LOW_V) * divider
            output_V[m] = target_V + (output_V[m] - target_V) * exp(-(edges[j + 1] - edges[j]) / tau_s)
        end
    end
    values = zeros(count, length(times_s))
    for (column, t) in enumerate(times_s)
        j = clamp(searchsortedlast(edges, t), 1, length(q_levels))
        highs = count == 2 ? (q_levels[j], !q_levels[j]) : (q_levels[j],)
        for m in 1:count
            target_V = (highs[m] ? HIGH_V : LOW_V) * divider
            values[m, column] = target_V + (starts[j][m] - target_V) * exp(-(t - edges[j]) / tau_s)
        end
        if count == 2
            # 312h: !Q는 이상 전압 clamp(V_OL + V_OH − v_Q, V_OL, V_OH)다 (Simscape, docs/problems/173).
            values[2, column] = clamp(LOW_V + HIGH_V - values[1, column], LOW_V, HIGH_V)
        end
    end
    return values
end

function sequential_relative_error(result, reference)
    scale = max(1e-12, maximum(abs, reference))
    return maximum(abs, result .- reference) / scale
end

end
