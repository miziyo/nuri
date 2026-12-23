# 작업 311n: Timer의 시험 모델과 구간별 닫힌 식 기준해를 만든다 (블록 코드와 따로 씀).
#
# 비안정 (astable) 회로: 전원 V_S → R_A → x (DISCH) → R_B → c (THRES, TRIG) → C → 접지. OUT → R_L → 접지.
# - T1: 기본 Timer (V_CC 15 V)에서 지연만 10 µs. CONT 열림, RESET = 전원. 5 ms.
# - T2: V_CC 12 V, V_OH 11 V, CONT를 9 V 전원으로 직접 구동, RESET = 10 + 10 sin(2π 150 t) V (V_CC/2 = 6 V 아래에서
#   지움). 10 ms.
# 기록 (출력 순서): v_c, v_OUT.
# 기준해: 모드 (비교 비트, 래치)가 같은 구간에서 v_c와 지연 상태 u는 각각 지수 함수다. 감시 함수 (v_c − V_CONT,
# V_CONT/2 − v_c, V_CC/2 − RESET, u − 0.5)를 고운 격자로 훑고 이분법으로 사건 시각을 찾는다.
module ElectricalTimerFixtures

using NuriNetwork
using NuriSystem

export TIMER_CASE_NAMES, TIMER_CASES, timer_case_system, timer_reference_outputs, timer_relative_error

const TIMER_CASE_NAMES = ("T1", "T2")
const TIMER_CASES = Dict("T1" => (stop_s=5e-3, steps=500), "T2" => (stop_s=10e-3, steps=1000))
const RA = 1e3
const RB = 10e3
const CAP = 0.1e-6
const RL = 1e3
const DELAY = 10e-6

case_parameters(name) = name == "T1" ?
    (vcc=15.0, vol=0.0, voh=14.1, supply=15.0, cont=nothing, reset=t -> 15.0) :
    (vcc=12.0, vol=0.0, voh=11.0, supply=12.0, cont=9.0, reset=t -> 10 + 10 * sin(2pi * 150 * t))

timer_block(p) = ElectricalTimer(; supply_voltage_V=p.vcc, low_output_V=p.vol, high_output_V=p.voh, propagation_delay_s=DELAY)

"""
    timer_case_system(name)

시험 모델의 BlockSystem이다. 회로망 블록 이름은 "net"이다.
"""
function timer_case_system(name)
    p = case_parameters(name)
    network = PhysicalNetwork()
    system = BlockSystem()
    add_component!(network, "supply", DCVoltageSource(; voltage_V=p.supply), "s", "ground")
    add_component!(network, "ra", Resistor(; resistance_Ohm=RA), "s", "x")
    add_component!(network, "rb", Resistor(; resistance_Ohm=RB), "x", "c")
    add_component!(network, "cap", Capacitor(; capacitance_F=CAP, series_resistance_Ohm=0), "c", "ground")
    reset_node = "s"
    if name == "T2"
        add_component!(network, "control", DCVoltageSource(; voltage_V=p.cont), "cont", "ground")
        add_component!(network, "reset", ControlledVoltageSource(), "r", "ground")
        reset_node = "r"
    end
    add_component!(network, "timer", timer_block(p), "c", "c", "cont", reset_node, "out", "x")
    add_component!(network, "load", Resistor(; resistance_Ohm=RL), "out", "ground")
    add_component!(network, "cap_voltage", VoltageSensor(), "c", "ground")
    add_component!(network, "out_voltage", VoltageSensor(), "out", "ground")
    add_block!(system, "net", NetworkBlock(network))
    if name == "T2"
        add_block!(system, "reset_signal", SineWave(; amplitude=10, bias=10, frequency_Hz=150))
        connect!(system, ("reset_signal", 1), ("net", 1))
    end
    return system
end

# ---------------------------------------------------------------------------------------------------------------
# 기준해

# 래치 L에서 v_c의 (정상값, 시간 상수).
function capacitor_law(p, latched)
    discharge_R = latched ? 500e6 : 12.0
    total_S = 1 / RA + 1 / RB + 1 / discharge_R
    # x = (V_S/R_A + v/R_B)/G, i = (x − v)/R_B = a − b v
    a = p.supply / RA / total_S / RB
    b = (1 - 1 / RB / total_S) / RB
    return a / b, CAP / b
end

control_voltage(p) = isnothing(p.cont) ? 2 / 3 * p.vcc : p.cont

function target_logic(p, v, reset_V, latched)
    control_V = control_voltage(p)
    if reset_V < p.vcc / 2 || v > control_V
        return 0.0
    elseif v < control_V / 2
        return 1.0
    end
    return latched ? 1.0 : 0.0
end

# 구간 시작 (t0, v0, u0), 래치 L, 목표 q에서 시각 t의 (v, u).
function segment_values(p, t0, v0, u0, latched, target, t)
    v_inf, tau = capacitor_law(p, latched)
    return v_inf + (v0 - v_inf) * exp(-(t - t0) / tau), target + (u0 - target) * exp(-(t - t0) / DELAY)
end

function guard_values(p, v, u, t)
    control_V = control_voltage(p)
    return (v - control_V, control_V / 2 - v, p.vcc / 2 - p.reset(t), u - 0.5)
end

"""
    timer_reference(name, times)

시각마다 [v_c, v_OUT] 열을 쌓은 행렬이다.
"""
function timer_reference(name, times)
    p = case_parameters(name)
    t0, v0, u0, latched = 0.0, 0.0, 0.0, false
    target = target_logic(p, v0, p.reset(t0), latched)
    stop_s = times[end]
    grid = DELAY / 50
    samples = Tuple{Float64, Float64, Float64}[]
    next_sample = 1
    t = t0
    while next_sample <= length(times)
        t_next = min(t + grid, stop_s)
        v1, u1 = segment_values(p, t0, v0, u0, latched, target, t)
        g1 = guard_values(p, v1, u1, t)
        v2, u2 = segment_values(p, t0, v0, u0, latched, target, t_next)
        g2 = guard_values(p, v2, u2, t_next)
        crossed = findall(k -> sign(g1[k]) != sign(g2[k]) && g2[k] != 0, 1:4)
        if isempty(crossed)
            while next_sample <= length(times) && times[next_sample] <= t_next
                ts = times[next_sample]
                push!(samples, (ts, segment_values(p, t0, v0, u0, latched, target, ts)...))
                next_sample += 1
            end
            t = t_next
            continue
        end
        # 가장 이른 사건을 이분법으로 찾는다.
        lo, hi = t, t_next
        for _ in 1:80
            mid = (lo + hi) / 2
            vm, um = segment_values(p, t0, v0, u0, latched, target, mid)
            gm = guard_values(p, vm, um, mid)
            if any(k -> sign(g1[k]) != sign(gm[k]) && gm[k] != 0, 1:4)
                hi = mid
            else
                lo = mid
            end
        end
        while next_sample <= length(times) && times[next_sample] <= hi
            ts = times[next_sample]
            push!(samples, (ts, segment_values(p, t0, v0, u0, latched, target, ts)...))
            next_sample += 1
        end
        ve, ue = segment_values(p, t0, v0, u0, latched, target, hi)
        if sign(g1[4]) != sign(ue - 0.5)
            latched = ue > 0.5
        end
        t0, v0, u0, t = hi, ve, ue, hi
        # 사건 바로 뒤의 비교 결과로 목표를 정한다.
        after = hi + 1e-15
        target = target_logic(p, v0, p.reset(after), latched)
    end
    reference = zeros(2, length(times))
    for (k, (_, v, u)) in enumerate(samples)
        source_V = p.vol + (p.voh - p.vol) * clamp(3u - 1, 0.0, 1.0)
        reference[1, k] = v
        reference[2, k] = source_V * RL / (RL + 8.0)
    end
    return reference
end

timer_reference_outputs(name, times_s) = timer_reference(name, collect(times_s))

# 출력마다 따로 최대 크기로 나눈 상대 오차의 최댓값.
function timer_relative_error(result, reference)
    error = 0.0
    for row in axes(reference, 1)
        scale = max(1e-12, maximum(abs, reference[row, :]))
        error = max(error, maximum(abs, result[row, :] .- reference[row, :]) / scale)
    end
    return error
end

end
