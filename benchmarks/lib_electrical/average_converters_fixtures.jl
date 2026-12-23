# 작업 310a: Average-Value DC-DC Converter, Average-Value Rectifier·Inverter (Three-Phase)의 시험 모델과 닫힌 식
# 기준해를 만든다 (모두 대수식, 블록 코드와 따로 씀).
# - D1 Buck (듀티 비 0.4 + 0.2 sin(2π 50 t)), v₁ 48 V, 부하 5 Ω, 효율 90 %.
# - D2 Boost (0.3 + 0.2 sin), v₁ 24 V, 부하 10 Ω, 효율 표 [0, 2, 5] A → [90, 95, 98] %.
# - D3 전류 기준 I_ref = 2 + sin(2π 50 t) A, v₁ 24 V, 부하 8 Ω, 효율 95 %.
# - D4 전압 기준 V_ref = 12 + 3 sin(2π 50 t) V, 2쪽은 2 Ω을 거쳐 14 V 전원 (전력이 두 방향), v₁ 24 V, 효율 90 %.
#   기록: 1+로 들어가는 전류, v₂.
# - R1 Rectifier: 불균형 상 전압 (진폭 325, 300, 340 V, 50 Hz), 직류 부하 20 Ω, V_rated 400 V, P_fixed 1 kW.
#   기록: 상 a 전류, v_DC, v₊.
# - I1 Inverter: 직류 300 V (− 접지), Y 부하 10 Ω (중성점은 1 MΩ으로 접지), 위상 30°, 60 Hz, 20 ms.
# - I2 Inverter: 직류 120 − 3000 t V (15 ms에 75 V 아래 → 꺼짐), 나머지는 I1과 같다.
#   기록: 직류 전류, 상 a 전류 (부하 쪽으로).
module ElectricalAverageConvertersFixtures

using NuriNetwork
using NuriSystem

export AVERAGE_CONVERTER_CASE_NAMES, AVERAGE_CONVERTER_CASES, average_converter_case_system,
       average_converter_reference_outputs, average_converter_relative_error

const AVERAGE_CONVERTER_CASE_NAMES = ("D1", "D2", "D3", "D4", "R1", "I1", "I2")
const AVERAGE_CONVERTER_CASES = Dict(name => (stop_s=startswith(name, "D") ? 0.04 : 0.02, steps=400)
    for name in AVERAGE_CONVERTER_CASE_NAMES)

const PHASE_AMPLITUDES = (325.0, 300.0, 340.0)
const PHASE_SHIFTS = (0.0, -2pi / 3, 2pi / 3)
const NEUTRAL_OHM = 1e6

function dcdc_case(name, network, system)
    add_component!(network, "supply", DCVoltageSource(; voltage_V=name == "D1" ? 48 : 24), "s", "ground")
    add_component!(network, "current", CurrentSensor(), "s", "p1")
    if name == "D1"
        converter = AverageValueDCDCConverter(; efficiency_percent=90)
        add_block!(system, "command", SineWave(; amplitude=0.2, bias=0.4, frequency_Hz=50))
    elseif name == "D2"
        converter = AverageValueDCDCConverter(; converter_type=:boost, efficiency=:tabulated)
        add_block!(system, "command", SineWave(; amplitude=0.2, bias=0.3, frequency_Hz=50))
    elseif name == "D3"
        converter = AverageValueDCDCConverter(; control=:current_reference, efficiency_percent=95)
        add_block!(system, "command", SineWave(; amplitude=1, bias=2, frequency_Hz=50))
    else
        converter = AverageValueDCDCConverter(; control=:voltage_reference, efficiency_percent=90)
        add_block!(system, "command", SineWave(; amplitude=3, bias=12, frequency_Hz=50))
    end
    add_component!(network, "converter", converter, "p1", "ground", "p2", "ground")
    if name == "D4"
        add_component!(network, "line", Resistor(; resistance_Ohm=2), "p2", "q")
        add_component!(network, "battery", DCVoltageSource(; voltage_V=14), "q", "ground")
    else
        add_component!(network, "load", Resistor(; resistance_Ohm=Dict("D1" => 5.0, "D2" => 10.0, "D3" => 8.0)[name]),
            "p2", "ground")
    end
    add_component!(network, "voltage", VoltageSensor(), "p2", "ground")
    return nothing
end

function average_converter_case_system(name)
    network = PhysicalNetwork()
    system = BlockSystem()
    if startswith(name, "D")
        dcdc_case(name, network, system)
        add_block!(system, "net", NetworkBlock(network))
        connect!(system, ("command", 1), ("net", 1))
        return system
    elseif name == "R1"
        for (k, phase) in enumerate(("a", "b", "c"))
            add_component!(network, "source_$phase", WaveformVoltageSource(SineWaveform(;
                amplitude=PHASE_AMPLITUDES[k], frequency_Hz=50, phase_rad=PHASE_SHIFTS[k])), "s$phase", "ground")
        end
        add_component!(network, "current", CurrentSensor(), "sa", "a")
        add_component!(network, "rectifier", AverageValueRectifier(; rated_voltage_V=400), "a", "sb", "sc", "p", "n")
        add_component!(network, "load", Resistor(; resistance_Ohm=20), "p", "n")
        add_component!(network, "dc_voltage", VoltageSensor(), "p", "n")
        add_component!(network, "positive_voltage", VoltageSensor(), "p", "ground")
        add_block!(system, "net", NetworkBlock(network))
        return system
    end
    add_component!(network, "supply", ControlledVoltageSource(), "s", "ground")
    add_component!(network, "dc_current", CurrentSensor(), "s", "p")
    add_component!(network, "inverter", AverageValueInverter(; phase_shift_deg=30), "p", "ground", "a", "b", "c")
    add_component!(network, "current", CurrentSensor(), "a", "la")
    add_component!(network, "load_a", Resistor(; resistance_Ohm=10), "la", "neutral")
    add_component!(network, "load_b", Resistor(; resistance_Ohm=10), "b", "neutral")
    add_component!(network, "load_c", Resistor(; resistance_Ohm=10), "c", "neutral")
    add_component!(network, "neutral_ground", Resistor(; resistance_Ohm=NEUTRAL_OHM), "neutral", "ground")
    if name == "I1"
        add_block!(system, "supply", Constant(300.0))
    else
        add_block!(system, "supply", Ramp(; slope=-3000, initial_output=120))
    end
    add_block!(system, "net", NetworkBlock(network))
    connect!(system, ("supply", 1), ("net", 1))
    return system
end

# ---------------------------------------------------------------------------------------------------------------
# 기준해

function dcdc_reference(name, t)
    s = sin(2pi * 50 * t)
    if name == "D1"
        duty = 0.4 + 0.2 * s
        v2 = 48 * duty
        i2 = v2 / 5
        return [duty * i2 / 0.9, v2]
    elseif name == "D2"
        duty = 0.3 + 0.2 * s
        v2 = 24 / (1 - duty)
        i2 = v2 / 10
        # 효율 표 [0, 2, 5] A → [0.90, 0.95, 0.98] (i₂는 2~5 A 구간).
        eta = 0.95 + (0.98 - 0.95) * (i2 - 2) / 3
        return [i2 / (1 - duty) / eta, v2]
    elseif name == "D3"
        current = 2 + s
        v2 = 8 * current
        return [v2 * current / (24 * 0.95), v2]
    end
    v2 = 12 + 3 * s
    i2 = (v2 - 14) / 2
    loss = v2 * i2 >= 0 ? 1 / 0.9 : 0.9
    return [v2 * i2 * loss / 24, v2]
end

function rectifier_reference(t)
    v = [PHASE_AMPLITUDES[k] * sin(2pi * 50 * t + PHASE_SHIFTS[k]) for k in 1:3]
    reference = sum(v) / 3
    rms = sqrt(((v[1] - v[2])^2 + (v[2] - v[3])^2 + (v[3] - v[1])^2) / 3)
    dc = 3 * sqrt(2) / pi * rms
    power = dc^2 / 20
    admittance = power / rms^2 + 1e3 / 400^2
    return [(v[1] - reference) * admittance, dc, reference + dc / 2]
end

function inverter_reference(name, t)
    dc = name == "I1" ? 300.0 : 120 - 3000 * t
    if name == "I2" && dc < 75
        return [dc * 1e3 / 100^2, 0.0]    # 바꿈 24: 꺼지면 직류 쪽은 컨덕턴스 P_fixed/V_on²다.
    end
    peak = sqrt(2 / 3) * sqrt(6) / pi * dc
    angles = (0.0, -2pi / 3, 2pi / 3)
    v = [peak * sin(2pi * 60 * t + pi / 6 + angles[k]) + dc / 2 for k in 1:3]
    neutral = (sum(v) / 10) / (3 / 10 + 1 / NEUTRAL_OHM)
    load_currents = (v .- neutral) ./ 10
    power = sum(v .* load_currents)
    return [(max(power, 0) + 1e3) / dc, load_currents[1]]
end

function average_converter_reference_outputs(name, times_s)
    if startswith(name, "D")
        return reduce(hcat, [dcdc_reference(name, t) for t in times_s])
    elseif name == "R1"
        return reduce(hcat, [rectifier_reference(t) for t in times_s])
    end
    return reduce(hcat, [inverter_reference(name, t) for t in times_s])
end

# 행마다 그 행의 최대 크기로 나눈 오차의 최댓값.
function average_converter_relative_error(result, reference)
    error = 0.0
    for row in axes(reference, 1)
        scale = max(1e-12, maximum(abs, reference[row, :]))
        error = max(error, maximum(abs, result[row, :] .- reference[row, :]) / scale)
    end
    return error
end

end
