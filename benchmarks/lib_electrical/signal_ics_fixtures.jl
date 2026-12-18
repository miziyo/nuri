# 작업 305d: OTA, Voltage-Controlled Oscillator, Controlled PWM Voltage의 시험 모델과 닫힌 식 기준해를 만든다.
#
# 기준해는 블록 코드와 따로 쓴 닫힌 식이다.
# - O1 OTA (지연 없음): v₊ = 0.15 sin(2π 1 kHz t) V, 제어 전류 i_c = 300 + 200 sin(2π 300 t) µA, 부하 50 kΩ.
#   i_gm = clamp(g_m0 i_c/i_c0 v, ±i_c), R_out = R_out0 i_c0/i_c. 출력은 R_out ∥ R_L에 i_gm이 흐른 전압이고 15 V를
#   넘으면 제한 저항 1 Ω이 더해진다 (선형 식을 그대로 풂). + 입력 전류와 출력 v_o를 비교한다 (기록 순서).
# - O2 OTA (유한 띠폭 2 kHz): v₊ = 50 mV sin(2π 1 kHz t), i_c = 500 µA, 부하 10 kΩ. 기울기 제한·전류 제한에 닿지
#   않아 x' = a (g v − x) (a = 2π 2 kHz)의 닫힌 해를 쓴다.
# - V1 VCO 선형: f_nom 1 kHz, k 400 Hz/V, v_nom 0.5, 범위 [0, 1], v_in = 0.5 + 0.8 sin(2π 50 t) (자르기 걸림),
#   A 2 V, R_out 10 Ω, 부하 1 kΩ. Φ = 2π k ∫ clamp(0.8 sin, ±0.5) dt를 구간마다 적분.
# - V2 VCO 표: 기본 표, v_in = 750 t (1 V에서 표 끝으로 자름), A 1 V, 부하 1 kΩ. Δf가 t에 구간 선형이라 Φ는 구간
#   이차식이다.
# - V3 VCO 추적 동특성: k 400 Hz/V, v_in = 0.9 V, τ 0.3 ms, 처음 주파수 1 kHz (Δf₀ = 0).
# - P1 PWM (전기 입력): v_ref = 2.5 + 2 sin(2π 200 t + 0.3) V, 10 kHz, 5 V, 부하 1 kΩ (REF는 기준).
# - P2 PWM 평균 (신호 입력): u = 0.5 + 0.7 sin(2π 300 t), 출력 5 clamp(u, 0, 1).
# - P3 PWM (신호 입력): u = 0.5 + 0.6 sin(2π 1 kHz t), 10 kHz, 지연 0.25 ms, 폭 오프셋 5 µs, 최소 폭 10 µs.
# PWM 기록 시각은 주기 경계와 겹치지 않게 1.63 ms를 400칸으로 나눈다.
module ElectricalSignalICsFixtures

using NuriNetwork
using NuriSystem

export SIGNAL_IC_CASE_NAMES, SIGNAL_IC_CASES, signal_ic_case_system, signal_ic_reference_outputs,
       signal_ic_relative_error

const SIGNAL_IC_CASE_NAMES = ("O1", "O2", "V1", "V2", "V3", "P1", "P2", "P3")
# O2의 상태는 전류 (약 4e-4 A)라 절대 허용 오차를 1e-15로 낮춘다 (1e-12이면 BDF 오차가 2e-8).
const SIGNAL_IC_CASES = Dict(name => (stop_s=startswith(name, "P") ? 1.63e-3 : 1.6e-3, steps=400,
    absolute_tolerance=name == "O2" ? 1e-15 : 1e-12) for name in SIGNAL_IC_CASE_NAMES)

const VCO_GAIN_HZ_V = 400.0
const VCO_TABLE_V = [0, 0.2, 0.4, 0.6, 0.8, 1]
const VCO_TABLE_HZ = [-1000, -329, -51, 162, 342, 500]
const TAU_S = 0.3e-3

function signal_ic_case_system(name)
    network = PhysicalNetwork()
    system = BlockSystem()
    if startswith(name, "O")
        lag = name == "O2"
        add_component!(network, "input", ControlledVoltageSource(), "s", "ground")
        add_component!(network, "input_current", CurrentSensor(), "s", "p")
        add_component!(network, "control", ControlledCurrentSource(), "c", "ground")
        add_component!(network, "ota", OTA(; dynamics=lag ? :finite_bandwidth : :none, bandwidth_Hz=2e3), "p", "ground",
            "c", "out")
        add_component!(network, "load", Resistor(; resistance_Ohm=lag ? 1e4 : 5e4), "out", "ground")
        add_component!(network, "voltage", VoltageSensor(), "out", "ground")
        add_block!(system, "input", SineWave(; amplitude=lag ? 0.05 : 0.15, frequency_Hz=1e3))
        if lag
            add_block!(system, "control", Constant(500e-6))
        else
            add_block!(system, "control", SineWave(; amplitude=200e-6, bias=300e-6, frequency_Hz=300))
        end
        add_block!(system, "net", NetworkBlock(network))
        connect!(system, ("input", 1), ("net", 1))
        connect!(system, ("control", 1), ("net", 2))
        return system
    elseif startswith(name, "V")
        if name == "V1"
            vco = VoltageControlledOscillator(; frequency_gain_Hz_V=VCO_GAIN_HZ_V, amplitude_V=2,
                output_resistance_Ohm=10)
            add_block!(system, "input", SineWave(; amplitude=0.8, bias=0.5, frequency_Hz=50))
        elseif name == "V2"
            vco = VoltageControlledOscillator(; frequency_dependence=:tabulated)
            add_block!(system, "input", Ramp(; slope=750))
        else
            vco = VoltageControlledOscillator(; frequency_gain_Hz_V=VCO_GAIN_HZ_V, dynamics=:tracking,
                time_constant_s=TAU_S)
            add_block!(system, "input", Constant(0.9))
        end
        add_component!(network, "input", ControlledVoltageSource(), "in", "ground")
        add_component!(network, "vco", vco, "in", "ground", "out", "ground")
        add_component!(network, "load", Resistor(; resistance_Ohm=1e3), "out", "ground")
        add_component!(network, "voltage", VoltageSensor(), "out", "ground")
        add_block!(system, "net", NetworkBlock(network))
        connect!(system, ("input", 1), ("net", 1))
        return system
    end
    if name == "P1"
        add_component!(network, "reference", ControlledVoltageSource(), "ref", "ground")
        add_component!(network, "pwm", ControlledPWMVoltage(; frequency_Hz=1e4), "ref", "ground", "out", "ground")
        add_block!(system, "input", SineWave(; amplitude=2, bias=2.5, frequency_Hz=200, phase_rad=0.3))
    elseif name == "P2"
        add_component!(network, "pwm", ControlledPWMVoltage(; input=:signal, simulation_mode=:averaged), "out", "ground")
        add_block!(system, "input", SineWave(; amplitude=0.7, bias=0.5, frequency_Hz=300))
    else
        add_component!(network, "pwm", ControlledPWMVoltage(; input=:signal, frequency_Hz=1e4,
            delay_s=0.25e-3, pulse_width_offset_s=5e-6, minimum_pulse_width_s=10e-6), "out", "ground")
        add_block!(system, "input", SineWave(; amplitude=0.6, bias=0.5, frequency_Hz=1e3))
    end
    add_component!(network, "load", Resistor(; resistance_Ohm=1e3), "out", "ground")
    add_component!(network, "voltage", VoltageSensor(), "out", "ground")
    add_block!(system, "net", NetworkBlock(network))
    connect!(system, ("input", 1), ("net", 1))
    return system
end

# ---------------------------------------------------------------------------------------------------------------
# 기준해

# ∫₀^θ clamp(a sin φ, −b, b) dφ (a > b > 0).
function clamped_sine_integral(a, b, theta)
    alpha = asin(b / a)
    # 한 주기 [0, 2π)의 구간: (시작, 끝, 종류) 종류 0 = a sin, +1 = b, −1 = −b.
    pieces = ((0.0, alpha, 0), (alpha, pi - alpha, 1), (pi - alpha, pi + alpha, 0), (pi + alpha, 2pi - alpha, -1),
        (2pi - alpha, 2pi, 0))
    periods = floor(theta / 2pi)
    rest = theta - 2pi * periods
    total = 0.0
    for (start, stop, kind) in pieces
        upper = min(stop, rest)
        if upper <= start
            break
        end
        if kind == 0
            total += a * (cos(start) - cos(upper))
        else
            total += kind * b * (upper - start)
        end
    end
    # 한 주기 적분은 0이다.
    return total
end

function table_deviation_Hz(v)
    v = clamp(v, VCO_TABLE_V[1], VCO_TABLE_V[end])
    k = clamp(searchsortedlast(VCO_TABLE_V, v), 1, length(VCO_TABLE_V) - 1)
    return VCO_TABLE_HZ[k] + (v - VCO_TABLE_V[k]) / (VCO_TABLE_V[k + 1] - VCO_TABLE_V[k]) *
        (VCO_TABLE_HZ[k + 1] - VCO_TABLE_HZ[k])
end

# V2: ∫₀ᵗ Δf(750 s) ds. Δf(750 s)는 꺾임점 사이에서 선형이라 사다리꼴이 정확하다.
function table_phase_rad(t)
    slope = 750.0
    breaks = [v / slope for v in VCO_TABLE_V if 0 < v / slope < t]
    points = vcat(0.0, breaks, t)
    total = 0.0
    for j in 1:(length(points) - 1)
        left = points[j]
        right = points[j + 1]
        total += (right - left) * (table_deviation_Hz(slope * left) + table_deviation_Hz(slope * right)) / 2
    end
    return 2pi * total
end

function ota_reference(name, t)
    g0 = 9600e-6
    ic0 = 500e-6
    if name == "O2"
        a = 2pi * 2e3
        omega = 2pi * 1e3
        amplitude = 0.05
        g = g0
        x = g * amplitude * a / (a^2 + omega^2) * (a * sin(omega * t) - omega * cos(omega * t) + omega * exp(-a * t))
        parallel = 1 / (1 / 3e6 + 1 / 1e4)
        return [amplitude * sin(omega * t) / 25e3, x * parallel]
    end
    v = 0.15 * sin(2pi * 1e3 * t)
    ic = 300e-6 + 200e-6 * sin(2pi * 300 * t)
    current = clamp(g0 * ic / ic0 * v, -ic, ic)
    conductance = ic / (3e6 * ic0) + 1 / 5e4
    output = current / conductance
    if output > 15
        output = (current + 15 / 1.0) / (conductance + 1 / 1.0)
    elseif output < -15
        output = (current - 15 / 1.0) / (conductance + 1 / 1.0)
    end
    return [v * ic / (25e3 * ic0), output]
end

function vco_reference(name, t)
    if name == "V1"
        phase = 2pi * VCO_GAIN_HZ_V * clamped_sine_integral(0.8, 0.5, 2pi * 50 * t) / (2pi * 50)
        return 2 * sin(2pi * 1e3 * t + phase) * 1e3 / (1e3 + 10)
    elseif name == "V2"
        return sin(2pi * 1e3 * t + table_phase_rad(t))
    end
    target = VCO_GAIN_HZ_V * (0.9 - 0.5)
    phase = 2pi * (target * t - target * TAU_S * (1 - exp(-t / TAU_S)))
    return sin(2pi * 1e3 * t + phase)
end

function pwm_reference(name, t)
    if name == "P2"
        return 5 * clamp(0.5 + 0.7 * sin(2pi * 300 * t), 0, 1)
    end
    if name == "P1"
        width = clamp((2.5 + 2 * sin(2pi * 200 * t + 0.3)) / 5, 0, 1)
        delay = 0.0
    else
        width = clamp(0.5 + 0.6 * sin(2pi * 1e3 * t) + 5e-6 * 1e4, 0, 1)
        if width * 1e-4 < 10e-6
            width = 0.0
        end
        delay = 0.25e-3
    end
    if t < delay
        return 0.0
    end
    phase = (t - delay) * 1e4
    return phase - floor(phase) < width ? 5.0 : 0.0
end

function signal_ic_reference_outputs(name, times_s)
    if startswith(name, "O")
        return reduce(hcat, [ota_reference(name, t) for t in times_s])
    elseif startswith(name, "V")
        return reshape([vco_reference(name, t) for t in times_s], 1, :)
    end
    return reshape([pwm_reference(name, t) for t in times_s], 1, :)
end

# 행마다 그 행의 최대 크기로 나눈 오차의 최댓값.
function signal_ic_relative_error(result, reference)
    error = 0.0
    for row in axes(reference, 1)
        scale = max(1e-12, maximum(abs, reference[row, :]))
        error = max(error, maximum(abs, result[row, :] .- reference[row, :]) / scale)
    end
    return error
end

end
