# 작업 311x: H-Bridge의 시험 모델과 기준해를 만든다 (블록 코드와 따로 씀).
#
# PC Simscape 측정 (benchmarks/matlab/lib_electrical_311x_probe.m)과 같은 설정: 블록 기본값 (12 V, R_on 0.1 Ω,
# R_d 0.05 Ω), 부하 R 2 Ω + L 1 mH (+ → −, −는 접지). 5 ms.
# - B1: PWM 모드, PWM 단자에 0/5 V 10 kHz 듀티 0.6 펄스 (t = 0에 켜짐).
# - B2: Averaged (Smoothed), PWM 단자 3 V 상수 (D = 0.6).
# - B3: B1에 REV 5 V (역방향).
# - B4: B1에 BRK 5 V (제동), 부하 시작 전류 3 A.
# 기록 (출력 순서): 출력 전압 v₊ − v₋, 부하 전류 (+ → 부하). 기록 점은 2.5 µs 간격 (Simscape 기록은 그 홀수 점).
# 기준해: 구간마다 선형 1차 식 L di/dt = E − (R + R_x) i의 닫힌 해 (켜짐 E = s V, R_x = R_on; 환류 E = 0,
# R_x = R_on/2 + R_d; 제동 E = 0, R_x = R_on/2 + (R_on/2 ∥ R_d)).
module ElectricalHBridgeFixtures

using NuriNetwork
using NuriSystem

export H_BRIDGE_CASE_NAMES, H_BRIDGE_CASES, H_BRIDGE_CSV_NAMES, h_bridge_case_system, h_bridge_reference,
    h_bridge_relative_error

const H_BRIDGE_CASE_NAMES = ("B1", "B2", "B3", "B4")
const H_BRIDGE_CASES = Dict(name => (stop_s=5e-3, steps=2000) for name in H_BRIDGE_CASE_NAMES)
const H_BRIDGE_CSV_NAMES = Dict("B1" => "pwm", "B2" => "averaged_smoothed", "B3" => "pwm_reverse", "B4" => "pwm_brake")
const VM, RON, RD = 12.0, 0.1, 0.05
const RLOAD, LLOAD = 2.0, 1e-3
const PERIOD, DUTY = 1e-4, 0.6
const EDGE_S = 1e-9

control_voltages(name) = (reverse=name == "B3" ? 5.0 : 0.0, brake=name == "B4" ? 5.0 : 0.0)
initial_current(name) = name == "B4" ? 3.0 : 0.0

"""
    h_bridge_case_system(name)

시험 모델의 BlockSystem이다. 회로망 블록 이름은 "net"이다.
"""
function h_bridge_case_system(name)
    network = PhysicalNetwork()
    if name == "B2"
        add_component!(network, "pwm", WaveformVoltageSource(ConstantWaveform(5DUTY)), "pwm", "ground")
        bridge = HBridge(; simulation=:averaged)
    else
        pulse = PulseWaveform(; initial=0, pulsed=5, rise_s=EDGE_S, fall_s=EDGE_S, width_s=DUTY * PERIOD - EDGE_S,
            period_s=PERIOD)
        add_component!(network, "pwm", WaveformVoltageSource(pulse), "pwm", "ground")
        bridge = HBridge()
    end
    controls = control_voltages(name)
    add_component!(network, "reverse", WaveformVoltageSource(ConstantWaveform(controls.reverse)), "rev", "ground")
    add_component!(network, "brake", WaveformVoltageSource(ConstantWaveform(controls.brake)), "brk", "ground")
    add_component!(network, "bridge", bridge, "pwm", "ground", "rev", "brk", "p", "ground")
    add_component!(network, "output", VoltageSensor(), "p", "ground")
    add_component!(network, "current", CurrentSensor(), "p", "l")
    add_component!(network, "load_R", Resistor(; resistance_Ohm=RLOAD), "l", "m")
    add_component!(network, "load_L", Inductor(; inductance_H=LLOAD, initial_current_A=initial_current(name)), "m", "ground")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    return system
end

# 시각 t의 (원천 E, 내부 저항 R_x).
function bridge_state(name, t)
    if name == "B4"
        half = RON / 2
        return 0.0, half + half * RD / (half + RD)
    elseif name == "B2"
        return DUTY * VM, RON
    end
    sign_value = name == "B3" ? -1.0 : 1.0
    on = mod(t, PERIOD) < DUTY * PERIOD
    return on ? (sign_value * VM, RON) : (0.0, RON / 2 + RD)
end

"""
    h_bridge_reference(name, times_s)

시각마다 [출력 전압, 부하 전류]를 쌓은 행렬이다. 스위칭 시각 (k T, k T + D T)을 구간 끝으로 둔다.
"""
function h_bridge_reference(name, times_s)
    current = initial_current(name)
    time = 0.0
    values = zeros(2, length(times_s))
    for (k, target) in enumerate(times_s)
        while time < target
            boundaries = (floor(time / PERIOD + 1e-12) * PERIOD) .+ (DUTY * PERIOD, PERIOD)
            next_edge = minimum(b for b in boundaries if b > time + 1e-15)
            stop = min(target, next_edge)
            emf, internal = bridge_state(name, time + 1e-12)
            total = internal + RLOAD
            final = emf / total
            current = final + (current - final) * exp(-total * (stop - time) / LLOAD)
            time = stop
        end
        emf, internal = bridge_state(name, target + 1e-12)
        values[:, k] = [emf - internal * current, current]
    end
    return values
end

# 출력마다 따로 최대 크기로 나눈 상대 오차의 최댓값.
function h_bridge_relative_error(result, reference)
    error = 0.0
    for row in axes(reference, 1)
        scale = max(1e-12, maximum(abs, reference[row, :]))
        error = max(error, maximum(abs, result[row, :] .- reference[row, :]) / scale)
    end
    return error
end

end
