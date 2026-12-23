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
#   처음 입력 (3.09 V)이 이미 V_IH 위지만 처음 출력 LOW를 지키고 다시 문턱을 지나야 바뀐다 (Simscape).
# - 입력 규칙은 Simscape 블록을 잰 규칙이다 (docs/problems/173 11번): f(v) = clamp((v − 2)/(3 − 2), 0, 1)로 Buffer f(a),
#   AND f(a) f(b), NAND 1 − f(a) f(b) (출력 원천이 연속으로 변함), OR f(a) + f(b) ≥ 1, XOR 한 입력 > 3, 다른 입력 < 2.
#   연속 게이트의 기준해는 출력 RC 식을 입력 문턱 사이 구간마다 DOPRI5 rtol 1e-12로 푼다.
module ElectricalLogicGatesFixtures

using NuriNetwork
using NuriSystem
using NuriODE: DormandPrince, ODEProblem, solve_ode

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
    return gate_fraction(name, t) > 0.5
end

input_fraction(v) = clamp(v - 2.0, 0.0, 1.0)

# 출력 원천 비율 y (0~1). 이산 게이트는 0 또는 1이다.
function gate_fraction(name, t)
    logic = LOGIC_FUNCTION[name]
    a = input_voltage(name, 1, t)
    if logic == :not
        return a < 2.5 ? 1.0 : 0.0
    elseif logic == :buffer
        return input_fraction(a)
    end
    b = input_voltage(name, 2, t)
    if logic == :and
        return input_fraction(a) * input_fraction(b)
    elseif logic == :nand
        return 1 - input_fraction(a) * input_fraction(b)
    elseif logic == :or || logic == :nor
        high = input_fraction(a) + input_fraction(b) >= 1
        return (logic == :or) == high ? 1.0 : 0.0
    end
    return (a > 3 && b < 2) || (a < 2 && b > 3) ? 1.0 : 0.0
end

# f(a) + f(b) = 1이 되는 시각 (OR, NOR의 전환): 촘촘한 격자에서 부호 바뀜을 찾아 이분법으로 좁힌다.
function or_boundary_times(name, t_end)
    # 위쪽을 자르지 않은 f̃(v) = max(v − 2, 0)의 합은 같은 판정을 하면서 합이 1에 붙는 구간이 없다.
    margin(t) = max(input_voltage(name, 1, t) - 2, 0.0) + max(input_voltage(name, 2, t) - 2, 0.0) - 1
    grid = range(0.0, t_end; length=200_001)
    times = Float64[]
    for j in 1:(length(grid) - 1)
        low, high = grid[j], grid[j + 1]
        if (margin(low) >= 0) != (margin(high) >= 0)
            for _ in 1:200
                middle = (low + high) / 2
                if (margin(middle) >= 0) == (margin(low) >= 0)
                    low = middle
                else
                    high = middle
                end
            end
            push!(times, (low + high) / 2)
        end
    end
    return times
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
    if logic == :not
        return sine_level_times(INPUTS[1].frequency_Hz, INPUTS[1].phase_rad, 0.0, t_end)
    elseif logic == :or || logic == :nor
        return or_boundary_times(name, t_end)
    end
    # 연속 게이트와 XOR: 입력이 V_IL = 2, V_IH = 3을 지나는 시각 (사인 수준 ∓0.2).
    for k in 1:count, level in (-0.2, 0.2)
        append!(times, sine_level_times(INPUTS[k].frequency_Hz, INPUTS[k].phase_rad, level, t_end))
    end
    return sort(times)
end

# 연속 게이트 (Buffer, AND, NAND)의 출력: C_out dv/dt = (V_OL + y (V_OH − V_OL) − v)/R_out − v/R_L을 입력 문턱 사이
# 구간과 기록 점마다 나누어 푼다. 처음 출력 전압은 V_OL이다 (처음 출력 LOW).
function continuous_reference(name, times_s)
    capacitance_F = DELAY_S / OUTPUT_OHM
    function rhs!(dx, x, t)
        source_V = LOW_V + gate_fraction(name, t) * (5.0 - LOW_V)
        dx[1] = ((source_V - x[1]) / OUTPUT_OHM - x[1] / LOAD_OHM) / capacitance_F
        return nothing
    end
    breaks = sort(unique(vcat(times_s, switching_times(name, last(times_s)))))
    method = DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-14)
    values = zeros(1, length(times_s))
    state = [LOW_V]
    values[1, 1] = state[1]
    column = 2
    for j in 1:(length(breaks) - 1)
        state = solve_ode(ODEProblem(rhs!, state, (breaks[j], breaks[j + 1])), method).x[:, end]
        if column <= length(times_s) && breaks[j + 1] == times_s[column]
            values[1, column] = state[1]
            column += 1
        end
    end
    return values
end

function logic_reference_outputs(name, times_s)
    if name in ("L2", "L3", "L4")
        return continuous_reference(name, times_s)
    end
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
        # Schmitt Trigger는 처음 출력 LOW를 지키다가 다시 문턱을 지나야 바뀐다 (첫 구간은 입력이 V_IH 위).
        high = name == "L8" && j == 1 ? false : gate_high(name, (edges[j] + edges[j + 1]) / 2, high)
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
