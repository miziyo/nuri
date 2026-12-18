# 작업 303a: 측정 센서 시험 모델 M1과 기준해를 만든다.
#
# 50 Hz, 진폭 10 V의 3상 원천 (위상 0, −120°, +120°)이 3상 전류·전압 센서, 3상 전류 센서, 3상 일률 센서,
# 단상 일률 센서 (a상)를 차례로 지나 불평형 저항 부하 (5, 10, 20 Ω, 기준 절점으로)에 이어진다.
# 선간 전압 센서와 상 전압 센서 (중성점 = 기준 절점)는 원천 절점을 잰다.
# 모든 센서는 단락 또는 개방이라 기준해는 i_k = v_k / R_k인 닫힌 식이다.
module ElectricalMeasurementSensorsFixtures

using NuriNetwork
using NuriSystem

export MEASUREMENT_STOP_S, measurement_case_system, measurement_reference_outputs

const MEASUREMENT_STOP_S = 0.04
const AMPLITUDE_V = 10.0
const FREQUENCY_HZ = 50.0
const SHIFTS_DEG = (0.0, -120.0, 120.0)
const LOADS_OHM = (5.0, 10.0, 20.0)

"""
    measurement_case_system()

M1 BlockSystem이다. 출력 18개: 3상 전류·전압 6, 3상 전류 3, 3상 일률 2, 단상 일률 1, 선간 전압 3, 상 전압 3.
"""
function measurement_case_system()
    network = PhysicalNetwork()
    phases = ("a", "b", "c")
    for (k, phase) in enumerate(phases)
        source = ACVoltageSource(; amplitude_V=AMPLITUDE_V, frequency_Hz=FREQUENCY_HZ, shift_deg=SHIFTS_DEG[k])
        add_component!(network, "source_$phase", source, "$(phase)1", "ground")
    end
    add_component!(network, "current_voltage", ThreePhaseCurrentVoltageSensor(), "a1", "b1", "c1", "a2", "b2", "c2")
    add_component!(network, "current", ThreePhaseCurrentSensor(), "a2", "b2", "c2", "a3", "b3", "c3")
    add_component!(network, "power3", ThreePhasePowerSensor(), "a3", "b3", "c3", "a4", "b4", "c4")
    add_component!(network, "power1", ElectricalPowerSensor(), "a4", "a5", "a5", "ground")
    add_component!(network, "load_a", Resistor(; resistance_Ohm=LOADS_OHM[1]), "a5", "ground")
    add_component!(network, "load_b", Resistor(; resistance_Ohm=LOADS_OHM[2]), "b4", "ground")
    add_component!(network, "load_c", Resistor(; resistance_Ohm=LOADS_OHM[3]), "c4", "ground")
    add_component!(network, "line", LineVoltageSensor(), "a1", "b1", "c1")
    add_component!(network, "phase", PhaseVoltageSensor(), "a1", "b1", "c1", "ground")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    return system
end

"""
    measurement_reference_outputs(times_s)

기준 출력 (18 × 시각 수)이다.
"""
function measurement_reference_outputs(times_s)
    outputs = zeros(18, length(times_s))
    for (column, t) in enumerate(times_s)
        voltages = [AMPLITUDE_V * sin(2pi * FREQUENCY_HZ * t + deg2rad(shift)) for shift in SHIFTS_DEG]
        currents = voltages ./ collect(LOADS_OHM)
        active_W = sum(voltages .* currents)
        reactive_var = ((voltages[2] - voltages[3]) * currents[1] + (voltages[3] - voltages[1]) * currents[2] +
            (voltages[1] - voltages[2]) * currents[3]) / sqrt(3)
        line = [voltages[1] - voltages[2], voltages[2] - voltages[3], voltages[3] - voltages[1]]
        outputs[:, column] = vcat(currents, voltages, currents, [active_W, reactive_var],
            [voltages[1] * currents[1]], line, voltages)
    end
    return outputs
end

end
