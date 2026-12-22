# 작업 310v: Load Flow Source의 시험 모델과 기준해를 만든다.
#
# 회로: 원천 (a, b, c, n=접지) → 상마다 전류 센서 → R 10 Ω → L 10 mH → 접지. 출력 [i_a, i_b, i_c]. 60 ms, 기록 60 구간.
# 정격 선간 실효 400 V, 50 Hz. 기준해는 블록 코드와 따로 쓴 상 전압 식과 (L + L_s) di/dt = v − (R + R_s) i를
# NuriODE DOPRI5 (rtol 1e-12)로 푼 것이다.
# - W1: Swing, 단자 전압 1.02 pu, 위상 0, 임피던스 없음.
# - Z1: 직렬 임피던스 원천, 0.98 pu, 위상 20°, X/R 임피던스 (S_sc 1 MVA, X/R 15), 누설 G 0.
module ElectricalLoadFlowSourceFixtures

using NuriNetwork
using NuriODE: DormandPrince, ODEProblem, solve_ode
using NuriSystem

export LOAD_FLOW_CASE_NAMES, LOAD_FLOW_CASES, load_flow_case_system, load_flow_reference_outputs,
    load_flow_relative_error

const LOAD_FLOW_CASE_NAMES = ("W1", "Z1")
const LOAD_FLOW_CASES = Dict(name => (stop_s=0.06, steps=60) for name in LOAD_FLOW_CASE_NAMES)

const RATED_V = 400.0
const FREQUENCY_HZ = 50.0
const LOAD_OHM = 10.0
const LOAD_H = 0.01

const KEYWORDS = Dict(
    "W1" => (; source_type=:swing, terminal_voltage_pu=1.02),
    "Z1" => (; source_type=:series_impedance, source_voltage_pu=0.98, source_phase_deg=20, impedance=:xr_ratio,
        short_circuit_power_VA=1e6, xr_ratio=15))

function load_flow_case_system(name)
    network = PhysicalNetwork()
    source = LoadFlowSource(; line_voltage_rms_V=RATED_V, frequency_Hz=FREQUENCY_HZ, KEYWORDS[name]...)
    add_component!(network, "source", source, "a", "b", "c", "ground")
    for phase in ("a", "b", "c")
        add_component!(network, "current_$phase", CurrentSensor(), phase, "x_$phase")
        add_component!(network, "resistor_$phase", Resistor(; resistance_Ohm=LOAD_OHM), "x_$phase", "y_$phase")
        add_component!(network, "inductor_$phase", Inductor(; inductance_H=LOAD_H, parallel_conductance_S=0),
            "y_$phase", "ground")
    end
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    return system
end

function load_flow_reference_outputs(name, times_s)
    if name == "W1"
        magnitude = 1.02
        phase = 0.0
        source_R = 0.0
        source_L = 0.0
    else
        magnitude = 0.98
        phase = deg2rad(20)
        source_R = RATED_V^2 / (1e6 * sqrt(1 + 15^2))
        source_L = 15 * source_R / (2pi * FREQUENCY_HZ)
    end
    peak = sqrt(2 / 3) * magnitude * RATED_V
    offsets = (0.0, -2pi / 3, 2pi / 3)
    function rhs!(du, u, t)
        for k in 1:3
            voltage = peak * sin(2pi * FREQUENCY_HZ * t + phase + offsets[k])
            du[k] = (voltage - (LOAD_OHM + source_R) * u[k]) / (LOAD_H + source_L)
        end
        return nothing
    end
    state = zeros(3)
    values = zeros(3, length(times_s))
    method = DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-14)
    for k in 2:length(times_s)
        problem = ODEProblem(rhs!, state, (times_s[k - 1], times_s[k]))
        state = solve_ode(problem, method).x[:, end]
        values[:, k] = state
    end
    return values
end

function load_flow_relative_error(result, reference)
    error = 0.0
    for row in axes(reference, 1)
        scale = max(1e-12, maximum(abs, reference[row, :]))
        error = max(error, maximum(abs, result[row, :] .- reference[row, :]) / scale)
    end
    return error
end

end
