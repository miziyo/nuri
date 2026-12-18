# 작업 310k: Circuit Breaker (with arc)의 시험 모델 A1~A2와 기준해를 만든다.
#
# 회로: 교류 원천 v_s = V_m sin(2π 50 t) → 저항 R 1 Ω → 인덕터 L 10 mH → 차단기 (1–2, 2는 접지).
# 차단기 양끝에 커패시터 C 1 µF (과도 회복 전압 경로)가 있다. 제어 vT는 t_open에 0에서 1로 오른다 (Step).
# - A1: V_m 2 kV, τ 1e-5 s, P 30.9 kW, g₀ 1e4 S, t_open 4 ms. 전류가 0을 지난 뒤 아크가 꺼진다.
# - A2: V_m 1 kV, τ 5e-5 s, P 2e4 W, g₀ 1e3 S, t_open 2 ms.
# 문서 기본 τ 0.3 µs는 걸음 수가 너무 많아 시험에서는 키웠다. 출력 [인덕터 전류, 차단기 전압]. 0~20 ms, 2000점.
# 기준해는 블록 코드와 따로 쓴 상태 식 (i_L, v_C, x = ln g)을 NuriODE BDF (rtol 1e-12)로 기록 점 사이마다 푼 것이다
# (t_open은 기록 점 위에 있다).
module ElectricalArcBreakerFixtures

using NuriNetwork
using NuriODE: BDF, ODEProblem, solve_ode
using NuriSystem

export ARC_BREAKER_CASE_NAMES, ARC_BREAKER_CASES, arc_breaker_case_system, arc_breaker_reference_outputs,
    arc_breaker_relative_error

const ARC_BREAKER_CASE_NAMES = ("A1", "A2")
const ARC_BREAKER_CASES = Dict(name => (stop_s=0.02, steps=2000) for name in ARC_BREAKER_CASE_NAMES)
const PARAMETERS = Dict(
    "A1" => (amplitude_V=2e3, tau_s=1e-5, power_W=30900.0, g0_S=1e4, open_s=0.004),
    "A2" => (amplitude_V=1e3, tau_s=5e-5, power_W=2e4, g0_S=1e3, open_s=0.002))
const RESISTANCE_OHM = 1.0
const INDUCTANCE_H = 0.01
const CAPACITANCE_F = 1e-6
const FREQUENCY_HZ = 50.0

function arc_breaker_case_system(name)
    parameters = PARAMETERS[name]
    network = PhysicalNetwork()
    add_component!(network, "source", ACVoltageSource(; amplitude_V=parameters.amplitude_V, frequency_Hz=FREQUENCY_HZ),
        "s", "ground")
    add_component!(network, "resistor", Resistor(; resistance_Ohm=RESISTANCE_OHM), "s", "r")
    add_component!(network, "inductor", Inductor(; inductance_H=INDUCTANCE_H, parallel_conductance_S=0), "r", "l")
    add_component!(network, "current", CurrentSensor(), "l", "m")
    add_component!(network, "breaker", ArcCircuitBreaker(; time_constant_s=parameters.tau_s,
        cooling_power_W=parameters.power_W, initial_conductance_S=parameters.g0_S), "m", "ground")
    add_component!(network, "capacitor", Capacitor(; capacitance_F=CAPACITANCE_F, series_resistance_Ohm=0), "m",
        "ground")
    add_component!(network, "voltage", VoltageSensor(), "m", "ground")
    system = BlockSystem()
    add_block!(system, "control", Step(parameters.open_s, 0.0, 1.0; zero_crossing=true))
    add_block!(system, "net", NetworkBlock(network))
    connect!(system, ("control", 1), ("net", 1))
    return system
end

# ---------------------------------------------------------------------------------------------------------------
# 기준해: x = [i_L, v_C, ln g].

function arc_breaker_reference_outputs(name, times_s)
    parameters = PARAMETERS[name]
    # 여는 중인지는 구간 시작 시각으로 정한다 (t_open이 기록 점 위에 있어 구간 끝에서 식이 바뀌지 않게).
    opened = false
    function rhs!(dx, x, t)
        source_V = parameters.amplitude_V * sin(2pi * FREQUENCY_HZ * t)
        conductance_S = exp(x[3])
        dx[1] = (source_V - RESISTANCE_OHM * x[1] - x[2]) / INDUCTANCE_H
        dx[2] = (x[1] - conductance_S * x[2]) / CAPACITANCE_F
        # 닫힘은 dx/dt = 0, 여는 중은 Mayr 식.
        if !opened
            dx[3] = 0.0
        else
            dx[3] = (conductance_S * x[2]^2 / parameters.power_W - 1) / parameters.tau_s
        end
        return nothing
    end
    method = BDF(; relative_tolerance=1e-12, absolute_tolerance=1e-12)
    state = [0.0, 0.0, log(parameters.g0_S)]
    values = reduce(hcat, [state[1:2]])
    for k in 2:length(times_s)
        opened = times_s[k - 1] >= parameters.open_s - 1e-12
        problem = ODEProblem(rhs!, state, (times_s[k - 1], times_s[k]))
        state = solve_ode(problem, method).x[:, end]
        values = hcat(values, state[1:2])
    end
    return values
end

# 출력마다 따로 최대 크기로 나눈 상대 오차의 최댓값.
function arc_breaker_relative_error(result, reference)
    error = 0.0
    for row in axes(reference, 1)
        scale = max(1e-12, maximum(abs, reference[row, :]))
        error = max(error, maximum(abs, result[row, :] .- reference[row, :]) / scale)
    end
    return error
end

end
