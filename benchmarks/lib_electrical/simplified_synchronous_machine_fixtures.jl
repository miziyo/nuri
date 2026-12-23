# 작업 312c: Simplified Synchronous Machine의 시험 모델 C1, C2와 기준해를 만든다.
#
# PC Simscape 측정 (lib_electrical_311y_probe.m C절)과 같은 설정: 10 kVA, 400 V, 50 Hz, 극쌍 2, SI R 0.05 Ω,
# L 2 mH, E = 300 V (상 최댓값) 상수, 정격 기계 속도 고정, 시작 전류 0, 각 0, 중성점 접지.
# - C1: 무부하 (상마다 1e6 Ω). C2: Y 저항 부하 10 Ω. 0.1 s, 기록 0.1 ms.
# 기록 (출력 순서): 상 a 전압, 상 a 전류 (기계 → 부하), R로 들어가는 토크 (센서 값).
# 기준해는 상마다 L di/dt = E sin(θ − 2π(k−1)/3) − (R + R_L) i의 닫힌 해다 (정상 진폭·위상 + 감쇠 항).
module ElectricalSimplifiedSynchronousFixtures

using NuriNetwork
using NuriSystem

export SIMPLIFIED_SM_CASE_NAMES, SIMPLIFIED_SM_CASES, SIMPLIFIED_SM_CSV_NAMES, simplified_sm_case_system,
    simplified_sm_reference, simplified_sm_relative_error

const SIMPLIFIED_SM_CASE_NAMES = ("C1", "C2")
const SIMPLIFIED_SM_CASES = Dict(name => (stop_s=0.1, steps=1000) for name in SIMPLIFIED_SM_CASE_NAMES)
const SIMPLIFIED_SM_CSV_NAMES = Dict("C1" => "C1_simplified_open", "C2" => "C2_simplified_load10")
const EMF_V, R_OHM, L_H, POLE_PAIRS, FREQ = 300.0, 0.05, 2e-3, 2, 50.0

load_resistance(name) = name == "C1" ? 1e6 : 10.0

"""
    simplified_sm_case_system(name)

시험 모델의 BlockSystem이다. 회로망 입력 1은 회전자 각속도, 입력 2는 E [V]다.
"""
function simplified_sm_case_system(name)
    network = PhysicalNetwork()
    add_component!(network, "speed", ControlledAngularVelocitySource(), "w", "ground")
    machine = SimplifiedSynchronousMachine(; rated_power_VA=1e4, rated_voltage_V=400, frequency_Hz=FREQ,
        pole_pairs=POLE_PAIRS, resistance_Ohm=R_OHM, inductance_H=L_H)
    add_component!(network, "machine", machine, "a", "b", "c", "ground", "r", "ground")
    add_component!(network, "voltage_a", VoltageSensor(), "a", "ground")
    add_component!(network, "current_a", CurrentSensor(), "a", "la")
    add_component!(network, "torque", TorqueSensor(), "w", "r")
    add_component!(network, "load_a", Resistor(; resistance_Ohm=load_resistance(name)), "la", "ground")
    add_component!(network, "load_b", Resistor(; resistance_Ohm=load_resistance(name)), "b", "ground")
    add_component!(network, "load_c", Resistor(; resistance_Ohm=load_resistance(name)), "c", "ground")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    add_block!(system, "speed_value", Constant(2pi * FREQ / POLE_PAIRS))
    add_block!(system, "emf", Constant(EMF_V))
    connect!(system, ("speed_value", 1), ("net", 1))
    connect!(system, ("emf", 1), ("net", 2))
    return system
end

"""
    simplified_sm_reference(name, times_s)

기준해 기록 (3 × 시각 수): 상 a 전압 [V], 상 a 전류 [A], 토크 [N·m].
"""
function simplified_sm_reference(name, times_s)
    resistance = R_OHM + load_resistance(name)
    w = 2pi * FREQ
    impedance = hypot(resistance, w * L_H)
    lag = atan(w * L_H, resistance)
    tau = L_H / resistance
    record = zeros(3, length(times_s))
    for (column, t) in enumerate(times_s)
        power = 0.0
        current_a = 0.0
        for k in 1:3
            shift = 2pi * (k - 1) / 3
            # i_k = (E/|Z|) [sin(ωt − φ_k − lag) − sin(−φ_k − lag) e^{−t/τ}].
            current = EMF_V / impedance * (sin(w * t - shift - lag) - sin(-shift - lag) * exp(-t / tau))
            power += EMF_V * sin(w * t - shift) * current
            if k == 1
                current_a = current
            end
        end
        record[1, column] = load_resistance(name) * current_a
        record[2, column] = current_a
        record[3, column] = power / (w / POLE_PAIRS)
    end
    return record
end

function simplified_sm_relative_error(result, reference)
    error = 0.0
    for row in axes(reference, 1)
        scale = max(1e-12, maximum(abs, reference[row, :]))
        error = max(error, maximum(abs, result[row, :] .- reference[row, :]) / scale)
    end
    return error
end

end
