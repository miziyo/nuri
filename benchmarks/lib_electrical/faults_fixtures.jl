# 작업 310l: Fault, Fault (Three-Phase)의 시험 모델 F1~F3과 기준해를 만든다.
#
# - F1: 단상. 교류 원천 325 V 50 Hz → R 1 Ω → L 5 mH → 마디 m, m에 부하 10 Ω과 Fault (R_f 0.5 Ω, R_u Inf).
#       시간 조건: 20.05 ms에 고장, 30 ms 동안 (기록 점과 겹치지 않게). 출력 [선 전류, X]. 0~0.1 s, 1000점.
# - F2: 3상. 3상 원천 (선간 400 V rms, 50 Hz) → 상마다 R 0.5 Ω, L 2 mH → 부하 Y 10 Ω (접지).
#       Fault (Three-Phase) a-b-g, 외부 조건 F = sin(2π 10 t) > 0.5, 풀림 있음 (resets=true).
#       고장 구간은 [1/120, 5/120] s와 그 뒤 주기. 출력 [i_a, i_b, i_c, X]. 0~0.1 s, 1000점.
# - F3: F2 회로, a-b-c (접지 없음), R_pn 0.2 Ω, 외부 조건 F = sin(2π 10 t) > 0.5, 풀림 없음 (한 번 걸리면 유지).
# 기준해는 선 전류 상태 식을 따로 쓰고 (마디 전압은 선형 방정식), 고장 시각을 구간 끝으로 삼아 NuriODE DOPRI5
# (rtol 1e-12)로 기록 점 사이마다 푼 것이다.
module ElectricalFaultsFixtures

using LinearAlgebra
using NuriNetwork
using NuriODE: DormandPrince, ODEProblem, solve_ode
using NuriSystem

export FAULT_CASE_NAMES, FAULT_CASES, fault_case_system, fault_reference_outputs, fault_relative_error

const FAULT_CASE_NAMES = ("F1", "F2", "F3")
const FAULT_CASES = Dict(name => (stop_s=0.1, steps=1000) for name in FAULT_CASE_NAMES)

const SINGLE_AMPLITUDE_V = 325.0
const SINGLE_R_OHM = 1.0
const SINGLE_L_H = 5e-3
const SINGLE_LOAD_OHM = 10.0
const SINGLE_FAULT_OHM = 0.5
const SINGLE_START_S = 0.02005
const SINGLE_DURATION_S = 0.03

const LINE_V = 400.0
const FREQUENCY_HZ = 50.0
const LINE_R_OHM = 0.5
const LINE_L_H = 2e-3
const LOAD_OHM = 10.0
const UNFAULTED_S = 1e-6
const CONTROL_HZ = 10.0

function three_phase_source(t)
    peak = sqrt(2) * LINE_V / sqrt(3)
    angle = 2pi * FREQUENCY_HZ * t
    return [peak * sin(angle), peak * sin(angle - 2pi / 3), peak * sin(angle + 2pi / 3)]
end

function fault_case_system(name)
    network = PhysicalNetwork()
    system = BlockSystem()
    if name == "F1"
        add_component!(network, "source", ACVoltageSource(; amplitude_V=SINGLE_AMPLITUDE_V, frequency_Hz=FREQUENCY_HZ),
            "s", "ground")
        add_component!(network, "resistor", Resistor(; resistance_Ohm=SINGLE_R_OHM), "s", "r")
        add_component!(network, "inductor", Inductor(; inductance_H=SINGLE_L_H, parallel_conductance_S=0), "r", "l")
        add_component!(network, "current", CurrentSensor(), "l", "m")
        add_component!(network, "load", Resistor(; resistance_Ohm=SINGLE_LOAD_OHM), "m", "ground")
        add_component!(network, "fault", Fault(; faulted_resistance_Ohm=SINGLE_FAULT_OHM, temporal=true,
            start_time_s=SINGLE_START_S, duration_s=SINGLE_DURATION_S), "m", "ground")
        add_block!(system, "net", NetworkBlock(network))
        return system
    end
    add_component!(network, "source", ThreePhaseVoltageSource(; line_voltage_rms_V=LINE_V, frequency_Hz=FREQUENCY_HZ,
        impedance=:none), "sa", "sb", "sc", "ground")
    for phase in ("a", "b", "c")
        add_component!(network, "resistor_$phase", Resistor(; resistance_Ohm=LINE_R_OHM), "s$phase", "r$phase")
        add_component!(network, "inductor_$phase", Inductor(; inductance_H=LINE_L_H, parallel_conductance_S=0),
            "r$phase", "l$phase")
        add_component!(network, "load_$phase", Resistor(; resistance_Ohm=LOAD_OHM), phase, "ground")
    end
    add_component!(network, "current_a", CurrentSensor(), "la", "a")
    add_component!(network, "current_b", CurrentSensor(), "lb", "b")
    add_component!(network, "current_c", CurrentSensor(), "lc", "c")
    if name == "F2"
        fault = FaultThreePhase(; failure_mode=:abg, external=true, resets=true)
    else
        fault = FaultThreePhase(; failure_mode=:abc, phase_neutral_resistance_Ohm=0.2, external=true, resets=false)
    end
    add_component!(network, "fault", fault, "a", "b", "c", "ground")
    add_block!(system, "control", SineWave(; amplitude=1, frequency_Hz=CONTROL_HZ))
    add_block!(system, "net", NetworkBlock(network))
    connect!(system, ("control", 1), ("net", 1))
    return system
end

# ---------------------------------------------------------------------------------------------------------------
# 기준해.

# F = sin(2π 10 t) > 0.5인 구간 [1/120 + k/10, 5/120 + k/10].
control_on(t) = mod(t * CONTROL_HZ, 1.0) >= 1 / 12 && mod(t * CONTROL_HZ, 1.0) < 5 / 12

function three_phase_fault_conductances(name, active)
    if !active
        return fill(UNFAULTED_S, 3), 0.0
    elseif name == "F2"
        return [1e3, 1e3, UNFAULTED_S], 1e3
    end
    return fill(1 / 0.2, 3), 0.0
end

# 선 전류 i로 마디 전압 v: (1/R_L + G_k) v_k − G_k Σ_j G_j v_j / ΣG = i_k (중성점 소거, 접지는 0 V).
function three_phase_node_voltages(name, currents, active)
    phase_S, ground_S = three_phase_fault_conductances(name, active)
    total_S = sum(phase_S) + ground_S
    admittance = Diagonal(fill(1 / LOAD_OHM, 3) .+ phase_S) - phase_S * phase_S' / total_S
    return admittance \ currents
end

# 구간 끝 시각들 (기록 점과 고장 시각).
function breakpoints(name, times_s)
    points = collect(times_s)
    if name == "F1"
        append!(points, [SINGLE_START_S, SINGLE_START_S + SINGLE_DURATION_S])
    else
        for k in 0:1
            append!(points, [1 / 120 + k / 10, 5 / 120 + k / 10])
        end
    end
    return sort(unique(filter(t -> t <= times_s[end], points)))
end

function fault_reference_outputs(name, times_s)
    active = false
    latched = false
    function rhs!(dx, x, t)
        if name == "F1"
            source_V = SINGLE_AMPLITUDE_V * sin(2pi * FREQUENCY_HZ * t)
            load_S = 1 / SINGLE_LOAD_OHM + (active ? 1 / SINGLE_FAULT_OHM : 0.0)
            dx[1] = (source_V - SINGLE_R_OHM * x[1] - x[1] / load_S) / SINGLE_L_H
            return nothing
        end
        node_V = three_phase_node_voltages(name, x, active)
        source_V = three_phase_source(t)
        for k in 1:3
            dx[k] = (source_V[k] - LINE_R_OHM * x[k] - node_V[k]) / LINE_L_H
        end
        return nothing
    end
    function output(x)
        flag = active ? 1.0 : 0.0
        if name == "F1"
            return [x[1], flag]
        end
        return [x[1], x[2], x[3], flag]
    end
    # 구간 시작 시각 t에서 고장 여부를 정한다.
    function update_mode!(t)
        if name == "F1"
            active = t >= SINGLE_START_S - 1e-12 && t < SINGLE_START_S + SINGLE_DURATION_S - 1e-12
        elseif name == "F2"
            active = control_on(t + 1e-12)
        else
            latched = latched || control_on(t + 1e-12)
            active = latched
        end
        return nothing
    end
    method = DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-12)
    state = name == "F1" ? [0.0] : zeros(3)
    points = breakpoints(name, times_s)
    update_mode!(points[1])
    values = reduce(hcat, [output(state)])
    record = 2
    for k in 2:length(points)
        update_mode!(points[k - 1])
        problem = ODEProblem(rhs!, state, (points[k - 1], points[k]))
        state = solve_ode(problem, method).x[:, end]
        if record <= length(times_s) && abs(points[k] - times_s[record]) < 1e-12
            # 기록 점의 X는 그 점에서 시작하는 구간의 모드다.
            update_mode!(points[k])
            values = hcat(values, output(state))
            record += 1
        end
    end
    return values
end

# 출력마다 따로 최대 크기로 나눈 상대 오차의 최댓값.
function fault_relative_error(result, reference)
    error = 0.0
    for row in axes(reference, 1)
        scale = max(1e-12, maximum(abs, reference[row, :]))
        error = max(error, maximum(abs, result[row, :] .- reference[row, :]) / scale)
    end
    return error
end

end
