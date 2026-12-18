# 작업 310f: 3상 가변 부하의 시험 모델 V1~V3과 기준해를 만든다.
#
# 원천은 3상 전압 원천 (임피던스 없음, 선간 400 V rms, 50 Hz)이고 부하 정격 전압도 400 V다. 입력 전력은
# P(t) = 5e3 + 3e3 sin(4π t) W (P_min 3e3 W이라 일부 구간에서 잘린다).
# - V1: Wye-Connected Variable Load (n 접지). 출력 [i_a, i_b]. 닫힌 식 i_k = v_k max(P, P_min)/V².
# - V2: Delta-Connected Variable Load. 출력 [선 a 전류, 선 b 전류]. 닫힌 식 i_a = (v_ab − v_ca) G, G = P̂/(3V²).
# - V3: Wye-Connected Variable Load (lagging), Q(t) = 2e3 + 1.5e3 sin(6π t + 0.3) var, Q_min 1e3, f 50 Hz,
#       G 1e-6 S. 기준해는 상 자속 식 dφ/dt = v − R φ/L을 NuriODE DOPRI5 (rtol 1e-12)로 푼 것이다.
# 모두 0.5 s, 기록 1000점.
module ElectricalVariableLoadsFixtures

using NuriNetwork
using NuriODE: DormandPrince, ODEProblem, solve_ode
using NuriSystem

export VARIABLE_LOAD_CASE_NAMES, VARIABLE_LOAD_CASES, variable_load_case_system, variable_load_reference_outputs,
    variable_load_relative_error

const VARIABLE_LOAD_CASE_NAMES = ("V1", "V2", "V3")
const VARIABLE_LOAD_CASES = Dict(name => (stop_s=0.5, steps=1000) for name in VARIABLE_LOAD_CASE_NAMES)

const LINE_V = 400.0
const FREQUENCY_HZ = 50.0
const MINIMUM_P = 3e3
const MINIMUM_Q = 1e3
const PARASITIC_S = 1e-6

power_W(t) = 5e3 + 3e3 * sin(4pi * t)
reactive_VA(t) = 2e3 + 1.5e3 * sin(6pi * t + 0.3)

function phase_voltages(t)
    peak = sqrt(2) * LINE_V / sqrt(3)
    angle = 2pi * FREQUENCY_HZ * t
    return [peak * sin(angle), peak * sin(angle - 2pi / 3), peak * sin(angle + 2pi / 3)]
end

function variable_load_case_system(name)
    network = PhysicalNetwork()
    add_component!(network, "supply", ThreePhaseVoltageSource(; line_voltage_rms_V=LINE_V, frequency_Hz=FREQUENCY_HZ,
        impedance=:none), "sa", "sb", "c", "ground")
    add_component!(network, "current_a", CurrentSensor(), "sa", "a")
    add_component!(network, "current_b", CurrentSensor(), "sb", "b")
    system = BlockSystem()
    add_block!(system, "power", SineWave(; amplitude=3e3, bias=5e3, frequency_Hz=2))
    if name == "V1"
        add_component!(network, "load", VariableLoadThreePhase(; rated_voltage_V=LINE_V, minimum_power_W=MINIMUM_P),
            "a", "b", "c", "ground")
    elseif name == "V2"
        add_component!(network, "load", VariableLoadThreePhase(; connection=:delta, rated_voltage_V=LINE_V,
            minimum_power_W=MINIMUM_P), "a", "b", "c")
    else
        add_component!(network, "load", VariableLoadLaggingThreePhase(; rated_voltage_V=LINE_V,
            frequency_Hz=FREQUENCY_HZ, minimum_power_W=MINIMUM_P, minimum_reactive_power_VA=MINIMUM_Q,
            parasitic_conductance_S=PARASITIC_S), "a", "b", "c", "ground")
        add_block!(system, "reactive", SineWave(; amplitude=1.5e3, bias=2e3, frequency_Hz=3, phase_rad=0.3))
    end
    add_block!(system, "net", NetworkBlock(network))
    connect!(system, ("power", 1), ("net", 1))
    if name == "V3"
        connect!(system, ("reactive", 1), ("net", 2))
    end
    return system
end

# ---------------------------------------------------------------------------------------------------------------
# 기준해.

function lagging_rl(t)
    power = max(power_W(t), MINIMUM_P)
    reactive = max(reactive_VA(t), MINIMUM_Q)
    scale = LINE_V^2 / (power^2 + reactive^2)
    return power * scale, reactive * scale / (2pi * FREQUENCY_HZ)
end

function variable_load_reference_outputs(name, times_s)
    if name == "V1"
        return reduce(hcat, [phase_voltages(t)[1:2] .* (max(power_W(t), MINIMUM_P) / LINE_V^2) for t in times_s])
    elseif name == "V2"
        function delta_currents(t)
            v = phase_voltages(t)
            conductance = max(power_W(t), MINIMUM_P) / (3 * LINE_V^2)
            return [(2v[1] - v[2] - v[3]) * conductance, (2v[2] - v[3] - v[1]) * conductance]
        end
        return reduce(hcat, [delta_currents(t) for t in times_s])
    end
    function rhs!(dx, x, t)
        resistance, inductance = lagging_rl(t)
        v = phase_voltages(t)
        for k in 1:3
            dx[k] = v[k] - resistance * x[k] / inductance
        end
        return nothing
    end
    function output(x, t)
        _, inductance = lagging_rl(t)
        v = phase_voltages(t)
        return [x[1] / inductance + PARASITIC_S * v[1], x[2] / inductance + PARASITIC_S * v[2]]
    end
    method = DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-12)
    state = zeros(3)
    values = reduce(hcat, [output(state, times_s[1])])
    for k in 2:length(times_s)
        problem = ODEProblem(rhs!, state, (times_s[k - 1], times_s[k]))
        state = solve_ode(problem, method).x[:, end]
        values = hcat(values, output(state, times_s[k]))
    end
    return values
end

# 출력마다 따로 최대 크기로 나눈 상대 오차의 최댓값.
function variable_load_relative_error(result, reference)
    error = 0.0
    for row in axes(reference, 1)
        scale = max(1e-12, maximum(abs, reference[row, :]))
        error = max(error, maximum(abs, result[row, :] .- reference[row, :]) / scale)
    end
    return error
end

end
