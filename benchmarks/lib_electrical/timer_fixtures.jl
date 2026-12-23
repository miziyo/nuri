# 작업 311n: Timer의 시험 모델과 구간별 닫힌 식 기준해를 만든다 (블록 코드와 따로 씀).
#
# 비안정 (astable) 회로: 전원 V_S → R_A → x (DISCH) → R_B → c (THRES, TRIG) → C → 접지. OUT → R_L → 접지.
# - T1: 기본 Timer (V_CC 15 V)에서 지연만 10 µs. CONT 열림, RESET = 전원. 5 ms.
# - T2: V_CC 12 V, V_OH 11 V, CONT를 9 V 전원으로 직접 구동, RESET = 10 + 10 sin(2π 150 t) V (V_CC/2 = 6 V 아래에서
#   지움). 10 ms.
# 기록 (출력 순서): v_c, v_OUT.
# 기준해: 상태 (v_c, u)의 상미분 방정식을 NuriODE DOPRI5 (rtol 1e-12)로 푼다. 모드 (비교 결과, 방전 스위치)는 구간마다
# 고정하고, 감시 함수 (v_c − V_CONT, V_CONT/2 − v_c, V_CC/2 − RESET, u − 0.5)와 식이 꺾이는 점을 기록 구간 끝에서 보고
# 부호가 바뀌면 이분법으로 사건 시각을 찾는다. 게이트 식 (PC Simscape 측정, c(x) = clamp(3x − 1, 0, 1)):
#   지움이면 q = 0, 아니면 q = min(1, c(c(RESET/V_CC))·[TRIG 낮음] + c(u)),  τ u' = q − u,  방전은 u < 0.5에서 켜짐.
module ElectricalTimerFixtures

using NuriNetwork
using NuriSystem
using NuriODE: DormandPrince, ODEProblem, solve_ode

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

gate(x) = clamp(3x - 1, 0.0, 1.0)

# 방전 스위치 상태에서 v_c의 (정상값, 시간 상수).
function capacitor_law(p, discharge_off)
    discharge_R = discharge_off ? 500e6 : 12.0
    total_S = 1 / RA + 1 / RB + 1 / discharge_R
    # x = (V_S/R_A + v/R_B)/G, i = (x − v)/R_B = a − b v
    a = p.supply / RA / total_S / RB
    b = (1 - 1 / RB / total_S) / RB
    return a / b, CAP / b
end

control_voltage(p) = isnothing(p.cont) ? 2 / 3 * p.vcc : p.cont

# 모드: (THRES 높음, TRIG 낮음, RESET 낮음, 방전 꺼짐).
function comparator_mode(p, v, t, discharge_off)
    control_V = control_voltage(p)
    return (v > control_V, v < control_V / 2, p.reset(t) < p.vcc / 2, discharge_off)
end

set_signal(p, t, mode) = mode[2] ? gate(gate(p.reset(t) / p.vcc)) : 0.0

function target(p, t, u, mode)
    if mode[1] || mode[3]
        return 0.0
    end
    return min(1.0, set_signal(p, t, mode) + gate(u))
end

function guards(p, x, t, mode)
    control_V = control_voltage(p)
    v, u = x
    ratio = p.reset(t) / p.vcc
    return (v - control_V, control_V / 2 - v, 0.5 - ratio, u - 0.5, u - 1 / 3, u - 2 / 3, ratio - 5 / 9,
        ratio - 2 / 3, set_signal(p, t, mode) + gate(u) - 1)
end

function advance(p, x, mode, t0, t1)
    if t1 <= t0
        return copy(x)
    end
    v_inf, tau = capacitor_law(p, mode[4])
    function rhs!(dx, y, t)
        dx[1] = (v_inf - y[1]) / tau
        dx[2] = (target(p, t, y[2], mode) - y[2]) / DELAY
        return nothing
    end
    if t1 - t0 < 1e-12
        # 이분법의 아주 짧은 구간은 오일러 한 걸음 (적분기 최소 걸음보다 짧음).
        dx = zeros(2)
        rhs!(dx, x, t0)
        return x .+ (t1 - t0) .* dx
    end
    method = DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-14)
    return solve_ode(ODEProblem(rhs!, copy(x), (t0, t1)), method).x[:, end]
end

changed(g0, g1) = any(k -> sign(g0[k]) != sign(g1[k]) && g1[k] != 0, eachindex(g0))

"""
    timer_reference(name, times)

시각마다 [v_c, v_OUT] 열을 쌓은 행렬이다.
"""
function timer_reference(name, times)
    p = case_parameters(name)
    x = [0.0, 0.0]
    mode = comparator_mode(p, 0.0, 0.0, false)
    reference = zeros(2, length(times))
    record(k, y) = (reference[1, k] = y[1];
        reference[2, k] = (p.vol + (p.voh - p.vol) * gate(y[2])) * RL / (RL + 8.0))
    record(1, x)
    t = times[1]
    for k in 2:length(times)
        while true
            g0 = guards(p, x, t, mode)
            x1 = advance(p, x, mode, t, times[k])
            if changed(g0, guards(p, x1, times[k], mode))
                lo, hi = t, times[k]
            else
                x, t = x1, times[k]
                break
            end
            for _ in 1:60
                mid = (lo + hi) / 2
                if changed(g0, guards(p, advance(p, x, mode, t, mid), mid, mode))
                    hi = mid
                else
                    lo = mid
                end
            end
            x_event = advance(p, x, mode, t, hi)
            g1 = guards(p, x_event, hi, mode)
            discharge_off = sign(g0[4]) != sign(g1[4]) ? x_event[2] > 0.5 : mode[4]
            x, t = x_event, hi
            mode = comparator_mode(p, x[1], t + 1e-15, discharge_off)
        end
        record(k, x)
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
