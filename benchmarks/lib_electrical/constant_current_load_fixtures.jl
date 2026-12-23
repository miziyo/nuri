# 작업 310n: Constant Current Load (Three-Phase)의 시험 모델 C1~C3과 기준해를 만든다.
#
# 3상 원천 (임피던스 없음, 50 Hz) → 상마다 선 저항 0.5, 1, 1.5 Ω (불평형) → 부하 (a, b, c). 출력 [i_a, i_b].
# - C1: 선간 400 V rms, I_rms 20 A, V_min 10 V (정전류 영역).
# - C2: 선간 8 V rms, I_rms 2 A, V_min 10 V (V < V_min, 고정 저항 영역).
# - C3: C1에 30.55 ms 개방 고장 (기록 점과 겹치지 않게) (G_oc 1e-4 S).
# 0~0.06 s, 600점. 상태가 없는 회로라 기준해는 기록 점마다 마디 전압 3개의 식
# (v_s,k − v_k)/R_k = i_k(v)를 따로 쓴 Newton (차분 야코비안, 잔차 1e-12 A)으로 푼 것이다.
module ElectricalConstantCurrentLoadFixtures

using LinearAlgebra
using NuriNetwork
using NuriSystem

export CURRENT_LOAD_CASE_NAMES, CURRENT_LOAD_CASES, current_load_case_system, current_load_reference_outputs,
    current_load_relative_error

const CURRENT_LOAD_CASE_NAMES = ("C1", "C2", "C3")
const CURRENT_LOAD_CASES = Dict(name => (stop_s=0.06, steps=600) for name in CURRENT_LOAD_CASE_NAMES)
const LINE_RESISTANCES_OHM = [0.5, 1.0, 1.5]
const FREQUENCY_HZ = 50.0
const MINIMUM_V = 10.0
const FAULT_S = 0.03055
const OPEN_S = 1e-4

case_parameters(name) = name == "C2" ? (line_V=8.0, current_A=2.0) : (line_V=400.0, current_A=20.0)

function current_load_case_system(name)
    parameters = case_parameters(name)
    network = PhysicalNetwork()
    add_component!(network, "source", ThreePhaseVoltageSource(; line_voltage_rms_V=parameters.line_V,
        frequency_Hz=FREQUENCY_HZ, impedance=:none), "sa", "sb", "sc", "ground")
    add_component!(network, "current_a", CurrentSensor(), "sa", "ta")
    add_component!(network, "current_b", CurrentSensor(), "sb", "tb")
    add_component!(network, "line_a", Resistor(; resistance_Ohm=LINE_RESISTANCES_OHM[1]), "ta", "a")
    add_component!(network, "line_b", Resistor(; resistance_Ohm=LINE_RESISTANCES_OHM[2]), "tb", "b")
    add_component!(network, "line_c", Resistor(; resistance_Ohm=LINE_RESISTANCES_OHM[3]), "sc", "c")
    fault_time = name == "C3" ? FAULT_S : nothing
    add_component!(network, "load", ConstantCurrentLoadThreePhase(; current_rms_A=parameters.current_A,
        minimum_line_voltage_V=MINIMUM_V, fault_time_s=fault_time, open_circuit_conductance_S=OPEN_S), "a", "b", "c")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    return system
end

# ---------------------------------------------------------------------------------------------------------------
# 기준해.

function source_voltages(line_V, t)
    peak = sqrt(2) * line_V / sqrt(3)
    angle = 2pi * FREQUENCY_HZ * t
    return [peak * sin(angle), peak * sin(angle - 2pi / 3), peak * sin(angle + 2pi / 3)]
end

# 부하 전류: 떠 있는 Y 중성점 (평균) 기준, G = √3 I / max(V, V_min) 또는 고장 G_oc.
function load_currents(voltages, current_A, faulted)
    deviations = voltages .- sum(voltages) / 3
    if faulted
        return OPEN_S .* voltages
    end
    line_voltage = norm(deviations)
    # Y 중성점은 접지다 (docs/problems/173 10번): 전류는 접지 기준 상 전압에 비례한다.
    return voltages .* (sqrt(3) * current_A / max(line_voltage, MINIMUM_V))
end

function solve_nodes(source, current_A, faulted)
    residual(v) = (source .- v) ./ LINE_RESISTANCES_OHM .- load_currents(v, current_A, faulted)
    voltages = copy(source)
    for iteration in 1:100
        value = residual(voltages)
        if maximum(abs, value) < 1e-12
            return voltages
        end
        jacobian = zeros(3, 3)
        for j in 1:3
            step = 1e-6 * max(1.0, abs(voltages[j]))
            shifted = copy(voltages)
            shifted[j] += step
            jacobian[:, j] = (residual(shifted) .- value) ./ step
        end
        voltages -= jacobian \ value
    end
    throw(ErrorException("reference Newton did not converge"))
end

function current_load_reference_outputs(name, times_s)
    parameters = case_parameters(name)
    columns = Vector{Vector{Float64}}()
    for t in times_s
        source = source_voltages(parameters.line_V, t)
        faulted = name == "C3" && t >= FAULT_S
        voltages = solve_nodes(source, parameters.current_A, faulted)
        line_currents = (source .- voltages) ./ LINE_RESISTANCES_OHM
        push!(columns, line_currents[1:2])
    end
    return reduce(hcat, columns)
end

# 출력마다 따로 최대 크기로 나눈 상대 오차의 최댓값.
function current_load_relative_error(result, reference)
    error = 0.0
    for row in axes(reference, 1)
        scale = max(1e-12, maximum(abs, reference[row, :]))
        error = max(error, maximum(abs, result[row, :] .- reference[row, :]) / scale)
    end
    return error
end

end
