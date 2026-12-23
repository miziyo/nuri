# 작업 311m: Average-Value Chopper의 시험 모델과 닫힌 식 기준해를 만든다 (블록 코드와 따로 씀).
#
# 1쪽은 이상 직류 100 V, 2쪽은 전류원 부하 i₂ = 3 sin(2π 50 t) A (2+에서 나감, 부호가 바뀌어 모드가 바뀐다).
# 듀티 비 D = 0.5 + 0.3 sin(2π 7 t). 0.1 s, 기록 200 구간. 기록: 1+로 들어가는 전류 i₁, v₂.
# - H1~H5: class A~E. H2·H4는 효율 표 (기본 [0, 2, 5] A → [90, 95, 98] %), 나머지는 효율 90 %.
# 식 (PC Simscape 측정): I_th = 0.1 mA,
#   A: i₂ > −I_th → f = D, 아니면 f = 1 (η로 나눔).   B: i₂ > I_th → f = 0, 아니면 f = 1 − D.   C: f = D.
#   D: i₂ > −I_th → f = 2D − 1, 아니면 f = 1 (η로 나눔).   E: f = 2D − 1.
#   v₂ = f v₁,  i₁ = f i₂/η (v₂ i₂ ≥ 0 또는 위 예외) 또는 f i₂ η.  표 효율은 부호 있는 i₂로 보간, 표 밖은 끝값.
module ElectricalAverageValueChopperFixtures

using NuriNetwork
using NuriSystem

export AVERAGE_CHOPPER_CASE_NAMES, AVERAGE_CHOPPER_CASES, average_chopper_case_system,
    average_chopper_reference_outputs, average_chopper_relative_error

const AVERAGE_CHOPPER_CASE_NAMES = ("H1", "H2", "H3", "H4", "H5")
const AVERAGE_CHOPPER_CASES = Dict(name => (stop_s=0.1, steps=200) for name in AVERAGE_CHOPPER_CASE_NAMES)
const CLASSES = Dict("H1" => :class_a, "H2" => :class_b, "H3" => :class_c, "H4" => :class_d, "H5" => :class_e)
const TABULATED = ("H2", "H4")
const SUPPLY_V = 100.0
const THRESHOLD_A = 1e-4

function chopper_block(name)
    if name in TABULATED
        return AverageValueChopper(; chopper_class=CLASSES[name], efficiency=:tabulated)
    end
    return AverageValueChopper(; chopper_class=CLASSES[name], efficiency_percent=90)
end

"""
    average_chopper_case_system(name)

시험 모델의 BlockSystem이다. 회로망 블록 이름은 "net"이고 입력은 (D, i₂)다.
"""
function average_chopper_case_system(name)
    network = PhysicalNetwork()
    system = BlockSystem()
    add_component!(network, "supply", DCVoltageSource(; voltage_V=SUPPLY_V), "s", "ground")
    add_component!(network, "input_current", CurrentSensor(), "s", "p1")
    add_component!(network, "chopper", chopper_block(name), "p1", "ground", "p2", "ground")
    # 전류원은 + 포트로 u를 내보내므로 (+ = 접지, − = 2+)이면 2+에서 u를 끌어간다.
    add_component!(network, "load", ControlledCurrentSource(), "ground", "p2")
    add_component!(network, "output_voltage", VoltageSensor(), "p2", "ground")
    add_block!(system, "duty", SineWave(; amplitude=0.3, bias=0.5, frequency_Hz=7))
    add_block!(system, "current", SineWave(; amplitude=3, frequency_Hz=50))
    add_block!(system, "net", NetworkBlock(network))
    connect!(system, ("duty", 1), ("net", 1))
    connect!(system, ("current", 1), ("net", 2))
    return system
end

# ---------------------------------------------------------------------------------------------------------------
# 기준해

function table_efficiency(current_A)
    currents = (0.0, 2.0, 5.0)
    values = (0.90, 0.95, 0.98)
    if current_A <= currents[1]
        return values[1]
    elseif current_A >= currents[3]
        return values[3]
    elseif current_A <= currents[2]
        return values[1] + (values[2] - values[1]) * (current_A - currents[1]) / (currents[2] - currents[1])
    end
    return values[2] + (values[3] - values[2]) * (current_A - currents[2]) / (currents[3] - currents[2])
end

function average_chopper_reference(name, t)
    duty = 0.5 + 0.3 * sin(2pi * 7 * t)
    current_A = 3 * sin(2pi * 50 * t)
    class = CLASSES[name]
    bypass = false
    if class === :class_a
        bypass = current_A < -THRESHOLD_A
        ratio = bypass ? 1.0 : duty
    elseif class === :class_b
        ratio = current_A > THRESHOLD_A ? 0.0 : 1 - duty
    elseif class === :class_c
        ratio = duty
    elseif class === :class_d
        bypass = current_A < -THRESHOLD_A
        ratio = bypass ? 1.0 : 2 * duty - 1
    else
        ratio = 2 * duty - 1
    end
    efficiency = name in TABULATED ? table_efficiency(current_A) : 0.9
    output_V = ratio * SUPPLY_V
    forward = bypass || output_V * current_A >= 0
    input_A = forward ? ratio * current_A / efficiency : ratio * current_A * efficiency
    return [input_A, output_V]
end

average_chopper_reference_outputs(name, times_s) =
    reduce(hcat, [average_chopper_reference(name, t) for t in times_s])

# 출력마다 따로 최대 크기로 나눈 상대 오차의 최댓값.
function average_chopper_relative_error(result, reference)
    error = 0.0
    for row in axes(reference, 1)
        scale = max(1e-12, maximum(abs, reference[row, :]))
        error = max(error, maximum(abs, result[row, :] .- reference[row, :]) / scale)
    end
    return error
end

end
