# 작업 309b: Coupled Lines (Pair), Coupled Lines (Three-Phase)의 시험 모델과 기준해를 만든다.
#
# 기준해는 손으로 쓴 선형 상태 방정식 (선로 전류 + 사인 원천 sin, cos)의 행렬 지수 함수다.
# - C1 쌍 (general): L (2, 3) mH, L_m 1.5 mH, R (0.5, 0.8) Ω, R_m 0.1 Ω, G (1e-3, 2e-3) S. 선로 1은
#   원천 5 sin(2π 200 t) V + 10 Ω이 1+를 구동하고, 선로 2의 2+는 20 Ω 부하, 음 포트는 접지. 20 ms.
# - C2 3상 (general): L (2, 2.5, 3) mH, L_m (ab 0.8, ac 0.5, bc 1.0) mH, R (0.4, 0.5, 0.6) Ω, R_m (0.05, 0.02, 0.08) Ω,
#   G 1e-3 S. 상 a만 원천 (C1과 같음)이 구동하고 b, c는 15 Ω, 25 Ω 부하.
# 기록: 원천 전류, 부하 선로 전압 (C2는 b, c).
module ElectricalCoupledLinesFixtures

using LinearAlgebra
using NuriNetwork
using NuriSystem

export COUPLED_LINE_CASE_NAMES, COUPLED_LINE_CASES, coupled_line_case_system, coupled_line_reference_outputs,
       coupled_line_relative_error

const COUPLED_LINE_CASE_NAMES = ("C1", "C2")
const COUPLED_LINE_CASES = Dict(name => (stop_s=20e-3, steps=400) for name in COUPLED_LINE_CASE_NAMES)

const SOURCE_OHM = 10.0
const C1_VALUES = (L=[2e-3 1.5e-3; 1.5e-3 3e-3], R=[0.5 0.1; 0.1 0.8], G=[1e-3, 2e-3], loads=[20.0])
const C2_VALUES = (L=[2e-3 0.8e-3 0.5e-3; 0.8e-3 2.5e-3 1e-3; 0.5e-3 1e-3 3e-3],
    R=[0.4 0.05 0.02; 0.05 0.5 0.08; 0.02 0.08 0.6], G=[1e-3, 1e-3, 1e-3], loads=[15.0, 25.0])

function coupled_line_case_system(name)
    network = PhysicalNetwork()
    system = BlockSystem()
    add_component!(network, "source", ControlledVoltageSource(), "s", "ground")
    add_component!(network, "series", Resistor(; resistance_Ohm=SOURCE_OHM), "s", "x")
    add_component!(network, "current", CurrentSensor(), "x", "line1")
    if name == "C1"
        lines = CoupledLinesPair(; parameterization=:general, line_inductances_H=(2e-3, 3e-3), mutual_inductance_H=1.5e-3,
            line_resistances_Ohm=(0.5, 0.8), mutual_resistance_Ohm=0.1, leakage_conductances_S=(1e-3, 2e-3))
        add_component!(network, "lines", lines, "line1", "ground", "line2", "ground")
        add_component!(network, "load_2", Resistor(; resistance_Ohm=20), "line2", "ground")
        add_component!(network, "voltage_2", VoltageSensor(), "line2", "ground")
    else
        lines = CoupledLinesThreePhase(; parameterization=:general, line_inductances_H=(2e-3, 2.5e-3, 3e-3),
            mutual_inductances_H=(0.8e-3, 0.5e-3, 1e-3), line_resistances_Ohm=(0.4, 0.5, 0.6),
            mutual_resistances_Ohm=(0.05, 0.02, 0.08), leakage_conductances_S=(1e-3, 1e-3, 1e-3))
        add_component!(network, "lines", lines, "line1", "line2", "line3", "ground", "ground", "ground")
        add_component!(network, "load_2", Resistor(; resistance_Ohm=15), "line2", "ground")
        add_component!(network, "load_3", Resistor(; resistance_Ohm=25), "line3", "ground")
        add_component!(network, "voltage_2", VoltageSensor(), "line2", "ground")
        add_component!(network, "voltage_3", VoltageSensor(), "line3", "ground")
    end
    add_block!(system, "source", SineWave(; amplitude=5, frequency_Hz=200))
    add_block!(system, "net", NetworkBlock(network))
    connect!(system, ("source", 1), ("net", 1))
    return system
end

# ---------------------------------------------------------------------------------------------------------------
# 기준해

values_of(name) = name == "C1" ? C1_VALUES : C2_VALUES

# 상태 [I₁ … I_n, sin, cos]에서 선로 양 포트 전압 u.
function terminal_voltages(name, x)
    values = values_of(name)
    n = size(values.L, 1)
    V = 5 * x[n + 1]
    u = zeros(n)
    # 선로 1: (V − u₁)/R_s = I₁ + G₁ u₁. 선로 k ≥ 2: −u_k/R_L = I_k + G_k u_k.
    u[1] = (V / SOURCE_OHM - x[1]) / (1 / SOURCE_OHM + values.G[1])
    for k in 2:n
        u[k] = -x[k] / (1 / values.loads[k - 1] + values.G[k])
    end
    return u
end

function coupled_rhs(name, x)
    values = values_of(name)
    n = size(values.L, 1)
    omega = 2pi * 200
    u = terminal_voltages(name, x)
    dx = zeros(n + 2)
    dx[1:n] = values.L \ (u - values.R * x[1:n])
    dx[n + 1] = omega * x[n + 2]
    dx[n + 2] = -omega * x[n + 1]
    return dx
end

function coupled_outputs(name, x)
    n = size(values_of(name).L, 1)
    u = terminal_voltages(name, x)
    V = 5 * x[n + 1]
    return vcat((V - u[1]) / SOURCE_OHM, u[2:end])
end

function coupled_line_reference_outputs(name, times_s)
    n = size(values_of(name).L, 1)
    size_x = n + 2
    A = zeros(size_x, size_x)
    for k in 1:size_x
        basis = zeros(size_x)
        basis[k] = 1.0
        A[:, k] = coupled_rhs(name, basis)
    end
    x0 = zeros(size_x)
    x0[end] = 1.0
    return reduce(hcat, [coupled_outputs(name, exp(A * t) * x0) for t in times_s])
end

# 행마다 그 행의 최대 크기로 나눈 오차의 최댓값.
function coupled_line_relative_error(result, reference)
    error = 0.0
    for row in axes(reference, 1)
        scale = max(1e-12, maximum(abs, reference[row, :]))
        error = max(error, maximum(abs, result[row, :] .- reference[row, :]) / scale)
    end
    return error
end

end
