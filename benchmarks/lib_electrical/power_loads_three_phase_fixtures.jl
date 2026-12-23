# 작업 311j: Constant Power Load (Three-Phase), Dynamic Load (Three-Phase)의 시험 모델과 닫힌 식 기준해를 만든다
# (블록 코드와 따로 씀).
#
# 교류 원천은 균형 3상 60 Hz, a상 위상 0.4 rad, 각 상은 접지 기준 이상 전압원이다. 부하 시작 전압은 선간 200 V,
# 각 0, τ = 0.01 s, V_min = 100 V. 0.06 s, 기록 300 구간.
# - P1: Constant Power Load, P = 2 kW, Q = 800 VAr, G = 1e-6 S, 원천 선간 220 V.
# - P2: Dynamic Load, P = 1500 + 500 sin(2π 5 t) W, Q = −300 VAr, G = 0, 원천 선간 220 V.
# - P3: Dynamic Load, P = 1 kW, Q = 400 VAr, 원천 선간 80 V (< V_min) → 거른 전압이 V_min을 지나 일정 임피던스로.
# 기록: a상, b상으로 들어가는 전류.
#
# 기준해: 원천이 회전 좌표와 같은 주파수라 v_d = V̂ cos φ, v_q = V̂ sin φ가 상수이고
#   v_dx = v_d + (v_dx0 − v_d) e^{−t/τ},   v_qx = v_q (1 − e^{−t/τ})
#   W = max(v_dx² + v_qx², (2/3) V_min²),   i_d = (2/3)(P v_dx + Q v_qx)/W,   i_q = (2/3)(P v_qx − Q v_dx)/W
#   i_k = sin θ_k i_d + cos θ_k i_q + G v_k.
module ElectricalPowerLoadsThreePhaseFixtures

using NuriNetwork
using NuriSystem

export POWER_LOAD_CASE_NAMES, POWER_LOAD_CASES, power_load_case_system, power_load_reference_outputs,
    power_load_relative_error

const POWER_LOAD_CASE_NAMES = ("P1", "P2", "P3")
const POWER_LOAD_CASES = Dict(name => (stop_s=0.06, steps=300) for name in POWER_LOAD_CASE_NAMES)

const FREQUENCY_HZ = 60.0
const SOURCE_PHASE_RAD = 0.4
const PHASE_SHIFTS = (0.0, -2pi / 3, 2pi / 3)
const TAU_S = 0.01
const MINIMUM_V = 100.0
const INITIAL_PEAK_V = 200 * sqrt(2 / 3)
const SOURCE_LINE_V = Dict("P1" => 220.0, "P2" => 220.0, "P3" => 80.0)

source_peak_V(name) = SOURCE_LINE_V[name] * sqrt(2 / 3)

"""
    power_load_case_system(name)

시험 모델의 BlockSystem이다. 회로망 블록 이름은 "net"이고 Dynamic Load 입력은 (P, Q)다.
"""
function power_load_case_system(name)
    network = PhysicalNetwork()
    system = BlockSystem()
    for (k, phase) in enumerate(("a", "b", "c"))
        add_component!(network, "source_$phase", WaveformVoltageSource(SineWaveform(; amplitude=source_peak_V(name),
            frequency_Hz=FREQUENCY_HZ, phase_rad=SOURCE_PHASE_RAD + PHASE_SHIFTS[k])), "s$phase", "ground")
    end
    add_component!(network, "current_a", CurrentSensor(), "sa", "a")
    add_component!(network, "current_b", CurrentSensor(), "sb", "b")
    if name == "P1"
        load = ConstantPowerLoadThreePhase(; active_power_W=2e3, reactive_power_VAr=800)
        add_component!(network, "load", load, "a", "b", "sc")
        add_block!(system, "net", NetworkBlock(network))
        return system
    end
    add_component!(network, "load", DynamicLoadThreePhase(), "a", "b", "sc")
    if name == "P2"
        add_block!(system, "active", SineWave(; amplitude=500, bias=1500, frequency_Hz=5))
        add_block!(system, "reactive", Constant(-300.0))
    else
        add_block!(system, "active", Constant(1e3))
        add_block!(system, "reactive", Constant(400.0))
    end
    add_block!(system, "net", NetworkBlock(network))
    connect!(system, ("active", 1), ("net", 1))
    connect!(system, ("reactive", 1), ("net", 2))
    return system
end

# ---------------------------------------------------------------------------------------------------------------
# 기준해

function load_powers(name, t)
    if name == "P1"
        return 2e3, 800.0
    elseif name == "P2"
        return 1500 + 500 * sin(2pi * 5 * t), -300.0
    end
    return 1e3, 400.0
end

function power_load_reference(name, t)
    peak_V = source_peak_V(name)
    decay = exp(-t / TAU_S)
    d_V = peak_V * cos(SOURCE_PHASE_RAD)
    q_V = peak_V * sin(SOURCE_PHASE_RAD)
    filtered_d_V = d_V + (INITIAL_PEAK_V - d_V) * decay
    filtered_q_V = q_V * (1 - decay)
    denominator = max(filtered_d_V^2 + filtered_q_V^2, 2 / 3 * MINIMUM_V^2)
    active_W, reactive_VAr = load_powers(name, t)
    d_A = 2 / 3 * (active_W * filtered_d_V + reactive_VAr * filtered_q_V) / denominator
    q_A = 2 / 3 * (active_W * filtered_q_V - reactive_VAr * filtered_d_V) / denominator
    conductance_S = name == "P1" ? 1e-6 : 0.0
    angle = 2pi * FREQUENCY_HZ * t
    currents = zeros(2)
    for k in 1:2
        phase_V = peak_V * sin(angle + SOURCE_PHASE_RAD + PHASE_SHIFTS[k])
        currents[k] = sin(angle + PHASE_SHIFTS[k]) * d_A + cos(angle + PHASE_SHIFTS[k]) * q_A + conductance_S * phase_V
    end
    return currents
end

power_load_reference_outputs(name, times_s) = reduce(hcat, [power_load_reference(name, t) for t in times_s])

# 행마다 그 행의 최대 크기로 나눈 오차의 최댓값.
function power_load_relative_error(result, reference)
    error = 0.0
    for row in axes(reference, 1)
        scale = max(1e-12, maximum(abs, reference[row, :]))
        error = max(error, maximum(abs, result[row, :] .- reference[row, :]) / scale)
    end
    return error
end

end
