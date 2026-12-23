# 작업 311p: Two-Winding Transformer (Three-Phase)의 시험 모델과 기준해를 만든다 (블록 코드와 따로 씀).
#
# 공통: S = 10 kVA, 60 Hz, 1차 400 V, 2차 200 V (선간 실효). 1차는 접지된 이상 사인 전압원 (상 전압 400·√(2/3) 진폭)에
# 상마다 전류 센서를 거쳐 잇는다. 2차 상마다 부하 저항을 접지로 잇는다. 0.05 s, 기록 300 구간.
# - X1: Yg–Yg, 3다리, 누설 0.02 pu·L_m 50 pu·R_m 100 pu 모두 포함, 불평형 부하 Z_b2 (1, 1.5, 2).
# - X2: Δ1–Yg, 기본 (누설·L_m·R_m 제외 = 이상 변압기 + 권선 저항), 평형 부하 Z_b2.
# - X3: Yg–Δ11, 5다리, 모두 포함 (X1과 같은 값), 불평형 부하.
# - X4: X1을 5다리로 (영상 자속이 귀환 다리와 그 맴돌이 고리를 지난다).
# 기록 (출력 순서): 1차 선전류 i_a1, i_b1, i_c1 (전원 → 변압기), 2차 상 전압 v_a2, v_b2, v_c2.
# 기준해: X1·X3·X4는 자기 회로에서 권선 (1차 3, 2차 3, 맴돌이 고리 3)의 인덕턴스 행렬 L을 수치로 세우고 L di/dt = v(i, t)를
# NuriODE DOPRI5 (rtol 1e-12)로 푼다. X2는 영상분이 없는 평형 회로라 상마다 닫힌 식이다.
module ElectricalTwoWindingTransformerFixtures

using LinearAlgebra
using NuriNetwork
using NuriSystem
using NuriODE: DormandPrince, ODEProblem, solve_ode

export TWO_WINDING_CASE_NAMES, TWO_WINDING_CASES, two_winding_case_system, two_winding_reference_outputs,
    two_winding_relative_error

const TWO_WINDING_CASE_NAMES = ("X1", "X2", "X3", "X4")
const TWO_WINDING_CASES = Dict(name => (stop_s=0.05, steps=300) for name in TWO_WINDING_CASE_NAMES)
const POWER, FREQ, V1, V2 = 10e3, 60.0, 400.0, 200.0
const OMEGA = 2pi * FREQ
const LEAK_PU, LM_PU, RM_PU, R_PU, X0_PU = 0.02, 50.0, 100.0, 0.01, 0.5
const PHASES = (0.0, -2pi / 3, 2pi / 3)

connections(name) = name in ("X1", "X4") ? (:wye_grounded, :wye_grounded) :
    (name == "X2" ? (:delta1, :wye_grounded) : (:wye_grounded, :delta11))
winding_voltage(V, c) = c in (:delta1, :delta11) ? V : V / sqrt(3)
base(V, c) = winding_voltage(V, c)^2 / (POWER / 3)
load_scale(name) = name == "X2" ? (1.0, 1.0, 1.0) : (1.0, 1.5, 2.0)

function transformer_block(name)
    w1, w2 = connections(name)
    if name == "X2"
        return TwoWindingTransformerThreePhase(; rated_power_VA=POWER, rated_frequency_Hz=FREQ, winding1=w1,
            primary_voltage_V=V1, winding2=w2, secondary_voltage_V=V2)
    end
    return TwoWindingTransformerThreePhase(; rated_power_VA=POWER, rated_frequency_Hz=FREQ, winding1=w1,
        primary_voltage_V=V1, winding2=w2, secondary_voltage_V=V2, core=name == "X1" ? :three_limb : :five_limb,
        leakage=true, primary_leakage_pu=LEAK_PU, secondary_leakage_pu=LEAK_PU, magnetizing_resistance=true,
        magnetizing_resistance_pu=RM_PU, magnetizing_reactance=true, magnetizing_reactance_pu=LM_PU,
        zero_sequence_reactance_pu=X0_PU)
end

source_voltage(k, t) = V1 * sqrt(2 / 3) * sin(OMEGA * t + PHASES[k])

"""
    two_winding_case_system(name)

시험 모델의 BlockSystem이다. 회로망 블록 이름은 "net"이다.
"""
function two_winding_case_system(name)
    network = PhysicalNetwork()
    load_base = base(V2, :wye_grounded)
    for (k, phase) in enumerate(("a", "b", "c"))
        add_component!(network, "source_$phase", WaveformVoltageSource(SineWaveform(; amplitude=V1 * sqrt(2 / 3),
            frequency_Hz=FREQ, phase_rad=PHASES[k])), "s$phase", "ground")
        add_component!(network, "current_$phase", CurrentSensor(), "s$phase", "p$phase")
        add_component!(network, "load_$phase", Resistor(; resistance_Ohm=load_scale(name)[k] * load_base),
            "q$phase", "ground")
    end
    add_component!(network, "transformer", transformer_block(name), "pa", "pb", "pc", "qa", "qb", "qc")
    for phase in ("a", "b", "c")
        add_component!(network, "voltage_$phase", VoltageSensor(), "q$phase", "ground")
    end
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    return system
end

# ---------------------------------------------------------------------------------------------------------------
# 기준해

# 자기 회로망을 풀어 원천 가지 (권선) 자속 φ = P F를 주는 P를 만든다.
# 가지: (a, b, 릴럭턴스) 또는 (a, b, :source, s). 마디 0은 기준 (아래 요크).
function flux_matrix(node_count, branches, source_count)
    reluctances = [b for b in branches if b[3] isa Number]
    sources = [b for b in branches if b[3] === :source]
    n = node_count + source_count
    A = zeros(n, n)
    B = zeros(n, source_count)
    # 마디 식: Σ 나가는 자속 = 0.
    for (a, b, R) in reluctances
        for (x, y, sgn) in ((a, b, 1.0), (b, a, 1.0))
            if x > 0
                A[x, x] += 1 / R
                if y > 0
                    A[x, y] -= 1 / R
                end
            end
        end
    end
    for (a, b, _, s) in sources
        if a > 0
            A[a, node_count + s] += 1
        end
        if b > 0
            A[b, node_count + s] -= 1
        end
        # u_a − u_b = F_s.
        if a > 0
            A[node_count + s, a] += 1
        end
        if b > 0
            A[node_count + s, b] -= 1
        end
        B[node_count + s, s] = 1
    end
    return (A \ B)[(node_count + 1):end, :]
end

# 권선 (1차 a,b,c, 2차 a,b,c, 맴돌이 a,b,c)의 인덕턴스 행렬과 맴돌이 저항.
function inductance_matrix(name)
    w1, w2 = connections(name)
    n1 = winding_voltage(V1, w1)
    n2 = winding_voltage(V2, w2)
    Zb1 = base(V1, w1)
    Zb2 = base(V2, w2)
    Lp = LEAK_PU * Zb1 / OMEGA
    Ls = LEAK_PU * Zb2 / OMEGA
    Lm = LM_PU * Zb1 / OMEGA
    R = n1^2 / Lm
    R0 = name == "X1" ? n1^2 / (3 * (X0_PU * Zb1 / OMEGA - Lp)) : R
    # 마디: T = 1, m_k = 1 + k, l_k = 4 + k, e_k = 7 + k, (5다리 귀환 다리 e0 = 11).
    five_limb = name != "X1"
    branches = Any[five_limb ? (1, 11, R0) : (1, 0, R0)]
    if five_limb
        push!(branches, (11, 0, :source, 10))
    end
    for k in 1:3
        m, l, e = 1 + k, 4 + k, 7 + k
        push!(branches, (1, m, :source, k), (m, l, :source, 3 + k), (e, 0, :source, 6 + k))
        push!(branches, (m, 1, n1^2 / Lp), (l, m, n2^2 / Ls), (l, e, R))
    end
    P = flux_matrix(five_limb ? 11 : 10, branches, five_limb ? 10 : 9)
    turns = Diagonal(vcat(fill(n1, 3), fill(n2, 3), ones(five_limb ? 4 : 3)))
    L = -turns * P * turns
    eddy_Ohm = 1 / (n1^2 / (RM_PU * Zb1))
    return Matrix(L), eddy_Ohm, n1, n2, Zb1, Zb2
end

# 권선 전압 v (9개)를 전류 i와 시각 t에서 구하고 기록값 [i_line(3); v_load(3)]도 돌려준다.
function winding_voltages(name, i, t, eddy_Ohm, Zb1, Zb2)
    w1, w2 = connections(name)
    r1 = R_PU * Zb1
    r2 = R_PU * Zb2
    loads = load_scale(name) .* base(V2, :wye_grounded)
    v = zeros(length(i))
    for k in 1:3
        v[k] = source_voltage(k, t) - r1 * i[k]
    end
    for k in 7:length(i)
        v[k] = -eddy_Ohm * i[k]
    end
    phase_V = zeros(3)
    if w2 === :wye_grounded
        for k in 1:3
            phase_V[k] = -loads[k] * i[3 + k]
            v[3 + k] = phase_V[k] - r2 * i[3 + k]
        end
    else
        # Δ11: 권선 k는 상 k → 상 k−1. 마디 k의 KCL: v_k = R_L (i_{k+1} − i_k).
        for k in 1:3
            phase_V[k] = loads[k] * (i[3 + mod1(k + 1, 3)] - i[3 + k])
        end
        for k in 1:3
            v[3 + k] = phase_V[k] - phase_V[mod1(k - 1, 3)] - r2 * i[3 + k]
        end
    end
    return v, vcat(i[1:3], phase_V)
end

function ode_reference(name, times_s)
    L, eddy_Ohm, _, _, Zb1, Zb2 = inductance_matrix(name)
    # 5다리는 네 맴돌이 고리 자속의 합이 0이라 L이 특이하다 (영공간 = 고리 전체를 도는 같은 mmf). 그 방향의 전류는
    # 저항 식 nᵀ v = 0에서 0이므로 i = Q y (Q는 영공간의 직교 여공간)로 줄여 푼다.
    decomposition = eigen(Symmetric((L + L') / 2))
    keep = findall(value -> value > 1e-12 * maximum(decomposition.values), decomposition.values)
    Q = decomposition.vectors[:, keep]
    factor = lu(Q' * L * Q)
    function rhs!(dy, y, t)
        v, _ = winding_voltages(name, Q * y, t, eddy_Ohm, Zb1, Zb2)
        dy .= factor \ (Q' * v)
        return nothing
    end
    method = DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-12)
    state = zeros(length(keep))
    values = reduce(hcat, [winding_voltages(name, Q * state, times_s[1], eddy_Ohm, Zb1, Zb2)[2]])
    for k in 2:length(times_s)
        state = solve_ode(ODEProblem(rhs!, state, (times_s[k - 1], times_s[k])), method).x[:, end]
        values = hcat(values, winding_voltages(name, Q * state, times_s[k], eddy_Ohm, Zb1, Zb2)[2])
    end
    return values
end

# X2: Δ1 1차 (권선 k는 상 k → k+1), 이상 변압기, 평형 Yg 부하.
function delta_reference(t)
    n1 = winding_voltage(V1, :delta1)
    n2 = winding_voltage(V2, :wye_grounded)
    ratio = n2 / n1
    r1 = R_PU * base(V1, :delta1)
    r2 = R_PU * base(V2, :wye_grounded)
    load = base(V2, :wye_grounded)
    winding_A = zeros(3)
    phase_V = zeros(3)
    for k in 1:3
        line_V = source_voltage(k, t) - source_voltage(mod1(k + 1, 3), t)
        v1 = line_V / (1 + r1 * ratio^2 / (r2 + load))
        v2 = ratio * v1
        winding_A[k] = ratio^2 * v1 / (r2 + load)
        phase_V[k] = load / (load + r2) * v2
    end
    line_A = [winding_A[k] - winding_A[mod1(k - 1, 3)] for k in 1:3]
    return vcat(line_A, phase_V)
end

"""
    two_winding_reference_outputs(name, times)

시각마다 [i_a1, i_b1, i_c1, v_a2, v_b2, v_c2] 열을 쌓은 행렬이다.
"""
function two_winding_reference_outputs(name, times_s)
    times_s = collect(times_s)
    if name == "X2"
        return reduce(hcat, [delta_reference(t) for t in times_s])
    end
    return ode_reference(name, times_s)
end

# 출력마다 따로 최대 크기로 나눈 상대 오차의 최댓값.
function two_winding_relative_error(result, reference)
    error = 0.0
    for row in axes(reference, 1)
        scale = max(1e-12, maximum(abs, reference[row, :]))
        error = max(error, maximum(abs, result[row, :] .- reference[row, :]) / scale)
    end
    return error
end

end
