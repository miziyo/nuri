# 작업 311i: AC-DC Converter (Three-Phase)의 시험 모델과 닫힌 식 기준해를 만든다 (블록 코드와 따로 씀).
#
# 교류 원천은 균형 3상, 선간 실효값 110 V (상 진폭 V̂ = 110 √(2/3)), 60 Hz, a상 위상 0.3 rad이다.
# 직류 − 포트는 접지, + 포트에 부하 R. 기생 컨덕턴스 G = 1e-6 S (기본값, 교류 포트에서 접지로). 0.1 s, 기록 400 구간.
# - A1: 직류·전력 동특성 모두 켬 (τ_DC 0.02 s, τ_P 0.01 s, τ_AC 0.01 s), V_ref = 120 V, D = 1 V/A, R = 10 Ω.
#       시작값 V_DC 100 V, P_AC 1 kW, 교류 선간 100 V, 각 0.
# - A2: 동특성 없음, V_ref = 100 + 20 sin(2π 5 t) V, D = 0.5 V/A, R = 20 Ω. 교류 전압 거르기 (τ_AC)는 그대로.
# 기록: a상으로 들어가는 전류, V_DC, 부하 전류.
#
# 기준해: 균형 원천이 회전 좌표와 같은 주파수라 v_d = V̂ cos φ, v_q = V̂ sin φ가 상수다. 그러면
#   v_dx = v_d + (v_dx0 − v_d) e^{−t/τ_AC}
#   I_DC = k V_DC (k = 1/R),  A1: V_DC = V∞ + (V₀ − V∞) e^{−a t}, a = (1 + D k)/τ_DC, V∞ = V_ref/(1 + D k)
#   A1: τ_P P' + P = k V_DC²는 지수 항마다 닫힌 꼴 (항 c e^{−βt} → c/(1 − τ_P β) e^{−βt}) + 자유 항.
#   A2: V_DC = V_ref/(1 + D k), P = k V_DC².
#   i_a = sin θ i_d + cos θ i_q + G v_a, i_d = (2/3) P v_dx/(v_dx² + v_qx²), θ = 2π 60 t.
module ElectricalACDCConverterFixtures

using NuriNetwork
using NuriSystem

export ACDC_CASE_NAMES, ACDC_CASES, acdc_case_system, acdc_reference_outputs, acdc_relative_error

const ACDC_CASE_NAMES = ("A1", "A2")
const ACDC_CASES = Dict(name => (stop_s=0.1, steps=400) for name in ACDC_CASE_NAMES)

const FREQUENCY_HZ = 60.0
const SOURCE_PEAK_V = 110 * sqrt(2 / 3)
const SOURCE_PHASE_RAD = 0.3
const PHASE_SHIFTS = (0.0, -2pi / 3, 2pi / 3)
const PARASITIC_S = 1e-6
const AC_TAU_S = 0.01
const INITIAL_PEAK_V = 100 * sqrt(2 / 3)
const SETTINGS = Dict("A1" => (droop=1.0, load_Ohm=10.0), "A2" => (droop=0.5, load_Ohm=20.0))

function acdc_block(name)
    if name == "A1"
        return ACDCConverterThreePhase(; droop_V_per_A=1, dc_dynamics=:time_constant, power_dynamics=:time_constant)
    end
    return ACDCConverterThreePhase(; droop_V_per_A=0.5, dc_dynamics=:none, power_dynamics=:none)
end

"""
    acdc_case_system(name)

시험 모델의 BlockSystem이다. 회로망 블록 이름은 "net"이고 입력 1은 V_ref다.
"""
function acdc_case_system(name)
    network = PhysicalNetwork()
    system = BlockSystem()
    for (k, phase) in enumerate(("a", "b", "c"))
        add_component!(network, "source_$phase", WaveformVoltageSource(SineWaveform(; amplitude=SOURCE_PEAK_V,
            frequency_Hz=FREQUENCY_HZ, phase_rad=SOURCE_PHASE_RAD + PHASE_SHIFTS[k])), "s$phase", "ground")
    end
    add_component!(network, "current", CurrentSensor(), "sa", "a")
    add_component!(network, "converter", acdc_block(name), "a", "sb", "sc", "p", "ground")
    add_component!(network, "dc_voltage", VoltageSensor(), "p", "ground")
    add_component!(network, "load_current", CurrentSensor(), "p", "l")
    add_component!(network, "load", Resistor(; resistance_Ohm=SETTINGS[name].load_Ohm), "l", "ground")
    if name == "A1"
        add_block!(system, "reference", Constant(120.0))
    else
        add_block!(system, "reference", SineWave(; amplitude=20, bias=100, frequency_Hz=5))
    end
    add_block!(system, "net", NetworkBlock(network))
    connect!(system, ("reference", 1), ("net", 1))
    return system
end

# ---------------------------------------------------------------------------------------------------------------
# 기준해

# τ_P P' + P = Σ cⱼ e^{−βⱼ t}, P(0) = P₀의 닫힌 해.
function lagged_power(terms, initial_W, tau_s, t)
    forced = 0.0
    forced_start = 0.0
    for (coefficient, rate) in terms
        gain = coefficient / (1 - tau_s * rate)
        forced += gain * exp(-rate * t)
        forced_start += gain
    end
    return forced + (initial_W - forced_start) * exp(-t / tau_s)
end

function acdc_reference(name, t)
    settings = SETTINGS[name]
    conductance = 1 / settings.load_Ohm
    if name == "A1"
        rate = (1 + settings.droop * conductance) / 0.02
        final_V = 120 / (1 + settings.droop * conductance)
        offset_V = 100 - final_V
        dc_V = final_V + offset_V * exp(-rate * t)
        # k V_DC² = k (V∞² + 2 V∞ Δ e^{−at} + Δ² e^{−2at}).
        terms = ((conductance * final_V^2, 0.0), (2 * conductance * final_V * offset_V, rate),
            (conductance * offset_V^2, 2 * rate))
        power_W = lagged_power(terms, 1e3, 0.01, t)
    else
        reference_V = 100 + 20 * sin(2pi * 5 * t)
        dc_V = reference_V / (1 + settings.droop * conductance)
        power_W = conductance * dc_V^2
    end
    decay = exp(-t / AC_TAU_S)
    d_V = SOURCE_PEAK_V * cos(SOURCE_PHASE_RAD)
    q_V = SOURCE_PEAK_V * sin(SOURCE_PHASE_RAD)
    filtered_d_V = d_V + (INITIAL_PEAK_V - d_V) * decay
    filtered_q_V = q_V * (1 - decay)
    denominator = filtered_d_V^2 + filtered_q_V^2
    d_A = 2 / 3 * power_W * filtered_d_V / denominator
    q_A = 2 / 3 * power_W * filtered_q_V / denominator
    angle = 2pi * FREQUENCY_HZ * t
    phase_a_V = SOURCE_PEAK_V * sin(angle + SOURCE_PHASE_RAD)
    return [sin(angle) * d_A + cos(angle) * q_A + PARASITIC_S * phase_a_V, dc_V, dc_V / settings.load_Ohm]
end

acdc_reference_outputs(name, times_s) = reduce(hcat, [acdc_reference(name, t) for t in times_s])

# 행마다 그 행의 최대 크기로 나눈 오차의 최댓값.
function acdc_relative_error(result, reference)
    error = 0.0
    for row in axes(reference, 1)
        scale = max(1e-12, maximum(abs, reference[row, :]))
        error = max(error, maximum(abs, result[row, :] .- reference[row, :]) / scale)
    end
    return error
end

end
