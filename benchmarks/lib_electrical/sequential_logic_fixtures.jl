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
# - S1·S2 기준해 (312j): D Flip-Flop은 Simscape 규칙 (PC 측정 docs/problems/312i-pc-latch-probe.md 2절)이다.
#   기준 전압 C₀, D₀를 붙잡고, 입력이 그 값에서 V_th만큼 달라지는 시각을 표본 + 이분법으로 찾는다 (블록 코드와 따로 씀).
#   유지 시간 5 ns, 출력 지연 C_out = (t_pd − t_hold)/R_out.
# - PC 탐침 40개 (simscape_lib_electrical_312i_probe_dff_*): 같은 기준해를 Simscape 기록과 Nuri에 비교한다.
module ElectricalSequentialLogicFixtures

using NuriNetwork
using NuriODE: DormandPrince, ODEProblem, solve_ode
using NuriSystem

export SEQUENTIAL_CASE_NAMES, SEQUENTIAL_CASES, sequential_case_system, sequential_reference_outputs,
       sequential_relative_error, FLIP_FLOP_PROBES, flip_flop_probe_system, flip_flop_probe_outputs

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
# Simscape 기본 유지 시간 (PC 측정).
const FLIP_FLOP_HOLD_S = 5e-9
# 문턱을 넘었다고 보는 여유 [V] (블록과 같은 값, 극값에서 겨우 닿는 경우를 사건으로 보지 않음).
const RULE_MARGIN_V = 1e-9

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

# ---------------------------------------------------------------------------------------------------------------
# D Flip-Flop Simscape 규칙 기준해

# 저장 값이 바뀌는 시각과 Q [(시각, Q)]. data, clock은 입력 전압 [V]의 함수다.
function flip_flop_rule_switches(data, clock, rising, threshold_V, hold_s, t_end; samples=400_000)
    clock_ref = 0.0
    data_ref = 0.0
    if max(clock(0.0), data(0.0)) >= threshold_V - 1e-7
        clock_ref, data_ref = clock(0.0), data(0.0)
    end
    waiting = false
    active_V = 0.0
    holding = false
    edge_s = 0.0
    q = false
    switches = [(0.0, q)]
    # 감시 값 (양수 = 사건): 클록 올라감, 클록 내려감, D 올라감, D 내려감, 활성 전압으로 돌아옴.
    function guards(t)
        c = clock(t)
        d = data(t)
        up = waiting && rising ? -1.0 : c - (clock_ref + threshold_V) - RULE_MARGIN_V
        down = waiting && !rising ? -1.0 : (clock_ref - threshold_V) - c - RULE_MARGIN_V
        back = waiting ? (rising ? active_V - c : c - active_V) - 1e-6 : -1.0
        return (up, down, d - (data_ref + threshold_V) - RULE_MARGIN_V, (data_ref - threshold_V) - d - RULE_MARGIN_V,
            back)
    end
    dt = t_end / samples
    t = 0.0
    while t < t_end
        hold_t = holding ? edge_s + hold_s : Inf
        found = 0
        event_t = Inf
        left = t
        while left < t_end && left < hold_t
            right = min(left + dt, t_end)
            values = guards(right)
            if any(>(0), values)
                for j in 1:5
                    if values[j] > 0
                        low, high = left, right
                        for _ in 1:200
                            middle = (low + high) / 2
                            if middle == low || middle == high
                                break
                            end
                            if guards(middle)[j] > 0
                                high = middle
                            else
                                low = middle
                            end
                        end
                        if high < event_t
                            event_t, found = high, j
                        end
                    end
                end
                break
            end
            left = right
        end
        if hold_t <= event_t && hold_t <= t_end
            event_t, found = hold_t, 6
        end
        if found == 0 || event_t > t_end
            break
        end
        c = clock(event_t)
        d = data(event_t)
        if found == 5
            data_ref, waiting = d, false
        elseif found == 6
            q, holding = d > threshold_V, false
            push!(switches, (event_t, q))
        else
            edge = (found == 1 && rising && clock_ref <= threshold_V + 1e-6 && c >= threshold_V - 1e-6) ||
                (found == 2 && !rising && clock_ref >= threshold_V - 1e-6 && c <= threshold_V + 1e-6)
            if edge
                clock_ref, waiting, active_V = c, true, c
                if hold_s > 0
                    holding, edge_s = true, event_t
                else
                    q = d > threshold_V
                    push!(switches, (event_t, q))
                end
            else
                clock_ref, data_ref, waiting = c, d, false
            end
        end
        t = event_t
    end
    return switches
end

# 출력 (Q, !Q): Q는 구간마다 지수 함수, !Q = clamp(V_OL + V_OH − v_Q).
function flip_flop_rule_outputs(switches, times_s; high_V=HIGH_V, hold_s=FLIP_FLOP_HOLD_S, start_V=LOW_V)
    divider = LOAD_OHM / (LOAD_OHM + OUTPUT_OHM)
    tau_s = (DELAY_S - hold_s) / OUTPUT_OHM * (OUTPUT_OHM * LOAD_OHM / (OUTPUT_OHM + LOAD_OHM))
    level(q) = (q ? high_V : LOW_V) * divider
    starts = Float64[]
    v = start_V
    for j in eachindex(switches)
        push!(starts, v)
        if j < length(switches)
            target = level(switches[j][2])
            v = target + (v - target) * exp(-(switches[j + 1][1] - switches[j][1]) / tau_s)
        end
    end
    switch_times = first.(switches)
    values = zeros(2, length(times_s))
    for (column, t) in enumerate(times_s)
        j = max(1, searchsortedlast(switch_times, t))
        target = level(switches[j][2])
        values[1, column] = target + (starts[j] - target) * exp(-(t - switch_times[j]) / tau_s)
        values[2, column] = clamp(LOW_V + high_V - values[1, column], LOW_V, high_V)
    end
    return values
end

sine_input(input) = t -> 2.5 + 2.5 * sin(2pi * input.frequency_Hz * t + input.phase_rad)

# PC 탐침 (lib_electrical_312i_probe.m): 이름 => (edge, D, 클록, 매개변수). 입력은 사인 (frequency_Hz, phase_rad)
# 또는 일정한 D (값)와 5 → 0 → 5 V 클록 (:ramp, 10 V/ms, 1.0 ms부터 5 V).
const PROBE_WAVES = (
    sine=(0.3, 2.5e3, 1.0, 3.7e3, (;)), sine_VIL1=(0.3, 2.5e3, 1.0, 3.7e3, (; low_input_V=1.0)),
    sine_VIH4=(0.3, 2.5e3, 1.0, 3.7e3, (; high_input_V=4.0)), sine_VOH4=(0.3, 2.5e3, 1.0, 3.7e3, (; high_output_V=4.0)),
    # C_IN 5 pF: 입력이 이상 전압 원천이라 영향이 없다. Nuri 회로망은 원천에 바로 붙은 용량을 받지 않으므로 0으로 둔다.
    sine_CIN5p=(0.3, 2.5e3, 1.0, 3.7e3, (;)),
    sine_hold50=(0.3, 2.5e3, 1.0, 3.7e3, (; hold_time_s=50e-9)),
    sine_new1=(2.7, 4.1e3, 0.4, 2.3e3, (;)), sine_new2=(-0.6, 1.7e3, 2.2, 5.3e3, (; low_input_V=1.4)),
    sine_new3=(4.0, 6.1e3, -2.0, 4.3e3, (;)), sine_new4=(-0.9, 3.3e3, -1.1, 5.9e3, (;)),
    sine_new5=(5.0, 7.3e3, 0.8, 6.7e3, (; high_input_V=3.4)), sine_new6=(3.5, 1.3e3, 3.9, 7.9e3, (;)))
const PROBE_LEVELS = ("0" => 0.0, "1" => 1.0, "2" => 2.0, "2p4" => 2.4, "2p5" => 2.5, "2p6" => 2.6, "3" => 3.0,
    "5" => 5.0)

function probe_case(edge, label, data, clock, parameters, stop_s)
    return (name="$(edge)_$(label)", rising=edge == "rising", data=data, clock=clock, parameters=parameters,
        stop_s=stop_s)
end

const FLIP_FLOP_PROBES = vcat(
    [probe_case(edge, "D$(label)", value, :ramp, (;), 1.1e-3) for edge in ("falling", "rising")
        for (label, value) in PROBE_LEVELS],
    [probe_case(edge, String(label), (frequency_Hz=wave[2], phase_rad=wave[1]),
        (frequency_Hz=wave[4], phase_rad=wave[3]), wave[5], 1.6e-3) for edge in ("falling", "rising")
        for (label, wave) in pairs(PROBE_WAVES)])

ramp_clock(t) = t <= 0.5e-3 ? 5 - 1e4 * t : (t <= 1e-3 ? 1e4 * (t - 0.5e-3) : 5.0)

function probe_signals(case)
    data = case.data isa Number ? (t -> case.data) : sine_input(case.data)
    clock = case.clock === :ramp ? ramp_clock : sine_input(case.clock)
    return data, clock
end

function probe_block(case)
    return DFlipFlop(; edge=case.rising ? :rising : :falling, input_capacitance_F=0, propagation_delay_s=DELAY_S,
        low_output_V=LOW_V, case.parameters...)
end

function add_probe_source!(system, network, name, node, signal)
    add_component!(network, name, ControlledVoltageSource(), node, "ground")
    if signal isa Number
        add_block!(system, name, Constant(signal))
    elseif signal === :ramp
        add_block!(system, "$(name)_fall", Ramp(; slope=-1e4, initial_output=5))
        add_block!(system, "$(name)_rise", Ramp(; slope=2e4, start_time_s=0.5e-3))
        add_block!(system, "$(name)_stop", Ramp(; slope=1e4, start_time_s=1e-3))
        add_block!(system, name, Sum([1, 1, -1]))
        connect!(system, ("$(name)_fall", 1), (name, 1))
        connect!(system, ("$(name)_rise", 1), (name, 2))
        connect!(system, ("$(name)_stop", 1), (name, 3))
    else
        add_block!(system, name, SineWave(; amplitude=2.5, bias=2.5, frequency_Hz=signal.frequency_Hz,
            phase_rad=signal.phase_rad))
    end
    return nothing
end

function flip_flop_probe_system(case)
    network = PhysicalNetwork()
    system = BlockSystem()
    add_probe_source!(system, network, "source_1", "in1", case.data)
    add_probe_source!(system, network, "source_2", "in2", case.clock)
    add_component!(network, "logic", probe_block(case), "in1", "in2", "q", "qn")
    for node in ("q", "qn")
        add_component!(network, "load_$node", Resistor(; resistance_Ohm=LOAD_OHM), node, "ground")
        add_component!(network, "voltage_$node", VoltageSensor(), node, "ground")
    end
    add_block!(system, "net", NetworkBlock(network))
    connect!(system, ("source_1", 1), ("net", 1))
    connect!(system, ("source_2", 1), ("net", 2))
    return system
end

# 기준해 출력 (Q, !Q). start_V는 처음 Q 전압이다 (Simscape 기록은 시작 조건 풀이 값).
function flip_flop_probe_outputs(case, times_s; start_V=LOW_V)
    data, clock = probe_signals(case)
    parameters = case.parameters
    low_V = get(parameters, :low_input_V, 2.0)
    high_V = get(parameters, :high_input_V, 3.0)
    hold_s = get(parameters, :hold_time_s, FLIP_FLOP_HOLD_S)
    switches = flip_flop_rule_switches(data, clock, case.rising, (low_V + high_V) / 2, hold_s, case.stop_s)
    return flip_flop_rule_outputs(switches, times_s; high_V=get(parameters, :high_output_V, HIGH_V), hold_s=hold_s,
        start_V=start_V)
end

function sequential_reference_outputs(name, times_s)
    if name == "S4"
        return latch_feedback_reference(times_s)
    elseif name == "S1" || name == "S2"
        inputs = FLIP_FLOP_INPUTS
        switches = flip_flop_rule_switches(sine_input(inputs[1]), sine_input(inputs[2]), name == "S2", 2.5,
            FLIP_FLOP_HOLD_S, last(times_s))
        return flip_flop_rule_outputs(switches, times_s)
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
