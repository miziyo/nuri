# 작업 309a: Center-Tapped Transformer, Transmission Line (집중 정수)의 시험 모델과 기준해를 만든다.
#
# 기준해는 블록 코드와 따로 쓴 선형 상태 방정식이다. 사인 원천을 상태 둘 (sin, cos)로 묶고, 계수 행렬은 손으로 쓴
# 미분 함수에 단위 벡터를 넣어 얻은 뒤 (선형), 행렬 지수 함수로 푼다.
# - T1 이상 변압기 (n 2, T 0.4): 1차 10 sin(2π 60 t) V, 2차 위쪽 부하 20 Ω (2+ – c), 아래쪽 30 Ω (c – 2−), c 접지.
# - T2 비이상 (기본 R_w1, L₁, R_w2, L₂, R_m, L_m): T1과 같은 회로, 50 ms.
#   기록: 2+ 전압, 2− 전압, 1차 전류.
# - L1 선로 L 구간 3개, L2 π 구간 2개: Z₀ 40 Ω, C 1 µF/m (L = C Z₀²), R 0.5 Ω/m, G 1e-4 S/m, 길이 2 m.
#   원천 2 sin(2π 1 kHz t) V가 10 Ω을 거쳐 p1을 구동하고 p2에 60 Ω 부하, n1 접지. 기록: 원천 전류, p2 전압.
#   축전기 직렬 저항 1e-6 Ω (Foundation `Capacitor`)도 기준해에 넣는다.
module ElectricalTransformersLinesFixtures

using LinearAlgebra
using NuriNetwork
using NuriSystem

export TRANSFORMER_LINE_CASE_NAMES, TRANSFORMER_LINE_CASES, transformer_line_case_system,
       transformer_line_reference_outputs, transformer_line_relative_error

const TRANSFORMER_LINE_CASE_NAMES = ("T1", "T2", "L1", "L2")
const TRANSFORMER_LINE_CASES = Dict("T1" => (stop_s=50e-3, steps=400), "T2" => (stop_s=50e-3, steps=400),
    "L1" => (stop_s=3e-3, steps=300), "L2" => (stop_s=3e-3, steps=300))

const RATIO = 2.0
const TAP = 0.4
const LOAD_A = 20.0
const LOAD_B = 30.0
const LINE_SOURCE_OHM = 10.0
const LINE_LOAD_OHM = 60.0
const CAP_SERIES_OHM = 1e-6

line(name) = name == "L1" ? TransmissionLine(; model=:l_section, characteristic_impedance_Ohm=40, capacitance_F_m=1e-6,
    resistance_Ohm_m=0.5, conductance_S_m=1e-4, length_m=2, segments=3) :
    TransmissionLine(; model=:pi_section, characteristic_impedance_Ohm=40, capacitance_F_m=1e-6,
    resistance_Ohm_m=0.5, conductance_S_m=1e-4, length_m=2, segments=2)

function transformer_line_case_system(name)
    network = PhysicalNetwork()
    system = BlockSystem()
    if startswith(name, "T")
        modeling = name == "T1" ? :ideal : :non_ideal
        add_component!(network, "source", ControlledVoltageSource(), "s", "ground")
        add_component!(network, "current", CurrentSensor(), "s", "p")
        add_component!(network, "transformer", CenterTappedTransformer(; modeling=modeling, winding_ratio=RATIO,
            center_tap=TAP), "p", "ground", "top", "bottom", "ground")
        add_component!(network, "load_a", Resistor(; resistance_Ohm=LOAD_A), "top", "ground")
        add_component!(network, "load_b", Resistor(; resistance_Ohm=LOAD_B), "ground", "bottom")
        add_component!(network, "voltage_top", VoltageSensor(), "top", "ground")
        add_component!(network, "voltage_bottom", VoltageSensor(), "bottom", "ground")
        add_block!(system, "source", SineWave(; amplitude=10, frequency_Hz=60))
    else
        add_component!(network, "source", ControlledVoltageSource(), "s", "ground")
        add_component!(network, "series", Resistor(; resistance_Ohm=LINE_SOURCE_OHM), "s", "a")
        add_component!(network, "current", CurrentSensor(), "a", "p1")
        add_component!(network, "line", line(name), "p1", "ground", "p2", "shield2")
        add_component!(network, "load", Resistor(; resistance_Ohm=LINE_LOAD_OHM), "p2", "ground")
        add_component!(network, "voltage", VoltageSensor(), "p2", "ground")
        add_block!(system, "source", SineWave(; amplitude=2, frequency_Hz=1e3))
    end
    add_block!(system, "net", NetworkBlock(network))
    connect!(system, ("source", 1), ("net", 1))
    return system
end

# ---------------------------------------------------------------------------------------------------------------
# 기준해

# 비이상 변압기: 상태 [i₁, i_m, i_a, i_b, sin, cos]. i_a는 위쪽 부하 (2+ → c), i_b는 아래쪽 고리 (b → 2−) 전류.
function transformer_rhs(x)
    Rw1 = 0.01
    L1 = 1e-4
    Rw2 = 0.01
    L2 = 1e-4
    Rm = 100.0
    Lm = 0.04
    omega = 2pi * 60
    i1, im, ia, ib, s, c = x
    share = (1 - TAP)^2 + TAP^2
    L2a = L2 * (1 - TAP)^2 / share
    L2b = L2 * TAP^2 / share
    # 철심: n i_core + (1 − T)(−i_a) + T i_b = 0, i_core = i₁ − i_m − e/R_m.
    e = Rm * (i1 - im - ((1 - TAP) * ia - TAP * ib) / RATIO)
    V = 10 * s
    return [(V - Rw1 * i1 - e) / L1, e / Lm,
        ((1 - TAP) * e / RATIO - (Rw2 * (1 - TAP) + LOAD_A) * ia) / L2a,
        (-TAP * e / RATIO - (Rw2 * TAP + LOAD_B) * ib) / L2b, omega * c, -omega * s]
end

transformer_outputs(x) = [x[1], LOAD_A * x[3], LOAD_B * x[4]]

# 선로: 상태 [i_1 … i_N, v_C (병렬 마디마다), sin, cos].
function line_layout(name)
    segments = name == "L1" ? 3 : 2
    pi_section = name == "L2"
    nodes = pi_section ? collect(0:segments) : collect(1:segments)
    # 구간 값과 마디 j의 병렬 용량 비.
    scale = 2.0 / segments
    inductance = 1e-6 * 40^2 * scale
    resistance = 0.5 * scale
    capacitance = 1e-6 * scale
    conductance = 1e-4 * scale
    shares = [pi_section ? ((j == 0 || j == segments) ? 0.5 : 1.0) : 1.0 for j in nodes]
    return segments, nodes, shares, inductance, resistance, capacitance, conductance
end

function line_rhs(name, x)
    segments, nodes, shares, inductance, resistance, capacitance, conductance = line_layout(name)
    omega = 2pi * 1e3
    currents = x[1:segments]
    voltages = x[(segments + 1):(segments + length(nodes))]
    s = x[end - 1]
    c = x[end]
    V = 2 * s
    r = CAP_SERIES_OHM
    # 마디 전압 u_j (j = 0 … N)와 축전기 가지 전류.
    u = zeros(segments + 1)
    capacitor_currents = zeros(length(nodes))
    for (index, j) in enumerate(nodes)
        inflow = j == 0 ? 0.0 : currents[j]
        outflow = j == segments ? 0.0 : currents[j + 1]
        vc = voltages[index]
        if j == 0
            # (V − u)/R_s = i_C + i_1, u = v_C + r i_C.
            current = ((V - vc) / LINE_SOURCE_OHM - outflow) / (1 + r / LINE_SOURCE_OHM)
        elseif j == segments
            # i_N = i_C + u/R_L.
            current = (inflow - vc / LINE_LOAD_OHM) / (1 + r / LINE_LOAD_OHM)
        else
            current = inflow - outflow
        end
        capacitor_currents[index] = current
        u[j + 1] = vc + r * current
    end
    if nodes[1] != 0
        # L 구간: p1 마디에는 병렬 소자가 없다. u₀ = V − R_s i_1.
        u[1] = V - LINE_SOURCE_OHM * currents[1]
    end
    dx = zeros(length(x))
    for k in 1:segments
        dx[k] = (u[k] - u[k + 1] - resistance * currents[k]) / inductance
    end
    for (index, j) in enumerate(nodes)
        share = shares[index]
        dx[segments + index] = (capacitor_currents[index] - share * conductance * voltages[index]) /
            (share * capacitance)
    end
    dx[end - 1] = omega * c
    dx[end] = -omega * s
    return dx, u
end

function line_outputs(name, x)
    _, u = line_rhs(name, x)
    V = 2 * x[end - 1]
    return [(V - u[1]) / LINE_SOURCE_OHM, u[end]]
end

function linear_reference(rhs, outputs, size, times_s)
    A = zeros(size, size)
    for k in 1:size
        basis = zeros(size)
        basis[k] = 1.0
        A[:, k] = rhs(basis)
    end
    x0 = zeros(size)
    x0[end] = 1.0
    return reduce(hcat, [outputs(exp(A * t) * x0) for t in times_s])
end

function transformer_line_reference_outputs(name, times_s)
    if name == "T1"
        values = zeros(3, length(times_s))
        for (column, t) in enumerate(times_s)
            V = 10 * sin(2pi * 60 * t)
            top = (1 - TAP) * V / RATIO
            bottom = TAP * V / RATIO
            # 1차 전류 = ((1 − T) i_a + T i_b)/n, i_a = 위쪽 전압/R_a, i_b = 아래쪽 전압/R_b.
            values[:, column] = [((1 - TAP) * top / LOAD_A + TAP * bottom / LOAD_B) / RATIO, top, -bottom]
        end
        return values
    elseif name == "T2"
        return linear_reference(transformer_rhs, transformer_outputs, 6, times_s)
    end
    segments, nodes = line_layout(name)
    size = segments + length(nodes) + 2
    return linear_reference(x -> line_rhs(name, x)[1], x -> line_outputs(name, x), size, times_s)
end

# 행마다 그 행의 최대 크기로 나눈 오차의 최댓값.
function transformer_line_relative_error(result, reference)
    error = 0.0
    for row in axes(reference, 1)
        scale = max(1e-12, maximum(abs, reference[row, :]))
        error = max(error, maximum(abs, result[row, :] .- reference[row, :]) / scale)
    end
    return error
end

end
