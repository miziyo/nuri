# 작업 311q: Three-Winding Transformer (Three-Phase)의 시험 모델과 기준해를 만든다 (블록 코드와 따로 씀).
#
# 공통: S = 10 kVA, 60 Hz, 1차 400 V, 첫 2차 200 V, 둘째 2차 100 V (선간 실효). 누설 0.02 pu (세 권선), L_m 50 pu,
# R_m 100 pu, 권선 저항 0.01 pu, 영상 0.5 pu 모두 포함. 1차는 접지된 이상 사인 전압원 (상 전압 400·√(2/3) 진폭)에
# 상마다 전류 센서를 거쳐 잇는다. 2차 쪽마다 상마다 부하 저항을 접지로 잇는다 (불평형). 0.05 s, 기록 300 구간.
# - W1: Yg–Yg–Yg, 3다리.
# - W2: Yg–Yg–Δ1, 5다리 (귀환 다리 맴돌이 고리 포함).
# - W3: Yg–Δ11–Yg, 3다리.
# 기록 (출력 순서): 1차 선전류 i_a1, i_b1, i_c1 (전원 → 변압기), 첫 2차 상 전압 v_a2, v_b2, v_c2, 둘째 2차 v_a3, v_b3, v_c3.
# 기준해: 자기 회로에서 권선 (1차 3, 2차 3, 3차 3, 맴돌이 고리 3 또는 4)의 인덕턴스 행렬 L을 수치로 세우고
# L di/dt = v(i, t)를 L의 영공간을 뺀 좌표에서 NuriODE DOPRI5 (rtol 1e-12)로 푼다.
module ElectricalThreeWindingTransformerFixtures

using LinearAlgebra
using NuriNetwork
using NuriSystem
using NuriODE: DormandPrince, ODEProblem, solve_ode

export THREE_WINDING_CASE_NAMES, THREE_WINDING_CASES, three_winding_case_system, three_winding_reference_outputs,
    three_winding_relative_error

const THREE_WINDING_CASE_NAMES = ("W1", "W2", "W3")
const THREE_WINDING_CASES = Dict(name => (stop_s=0.05, steps=300) for name in THREE_WINDING_CASE_NAMES)
const POWER, FREQ = 10e3, 60.0
const VOLTAGES = (400.0, 200.0, 100.0)
const OMEGA = 2pi * FREQ
const LEAK_PU, LM_PU, RM_PU, R_PU, X0_PU = 0.02, 50.0, 100.0, 0.01, 0.5
const PHASES = (0.0, -2pi / 3, 2pi / 3)
const LOAD_SCALES = ((1.0, 1.5, 2.0), (2.0, 1.0, 1.5))

connections(name) = name == "W1" ? (:wye_grounded, :wye_grounded, :wye_grounded) :
    (name == "W2" ? (:wye_grounded, :wye_grounded, :delta1) : (:wye_grounded, :delta11, :wye_grounded))
five_limb(name) = name == "W2"
winding_voltage(V, c) = c in (:delta1, :delta11) ? V : V / sqrt(3)
base(V, c) = winding_voltage(V, c)^2 / (POWER / 3)

function transformer_block(name)
    w1, w2, w3 = connections(name)
    return ThreeWindingTransformerThreePhase(; rated_power_VA=POWER, rated_frequency_Hz=FREQ, winding1=w1,
        primary_voltage_V=VOLTAGES[1], winding2=w2, secondary_voltage_V=VOLTAGES[2], winding3=w3,
        tertiary_voltage_V=VOLTAGES[3], core=five_limb(name) ? :five_limb : :three_limb, leakage=true,
        primary_leakage_pu=LEAK_PU, secondary_leakage_pu=LEAK_PU, tertiary_leakage_pu=LEAK_PU,
        magnetizing_resistance=true, magnetizing_resistance_pu=RM_PU, magnetizing_reactance=true,
        magnetizing_reactance_pu=LM_PU, zero_sequence_reactance_pu=X0_PU)
end

source_voltage(k, t) = VOLTAGES[1] * sqrt(2 / 3) * sin(OMEGA * t + PHASES[k])

"""
    three_winding_case_system(name)

시험 모델의 BlockSystem이다. 회로망 블록 이름은 "net"이다.
"""
function three_winding_case_system(name)
    network = PhysicalNetwork()
    for (k, phase) in enumerate(("a", "b", "c"))
        add_component!(network, "source_$phase", WaveformVoltageSource(SineWaveform(;
            amplitude=VOLTAGES[1] * sqrt(2 / 3), frequency_Hz=FREQ, phase_rad=PHASES[k])), "s$phase", "ground")
        add_component!(network, "current_$phase", CurrentSensor(), "s$phase", "p$phase")
        for side in 2:3
            add_component!(network, "load$(side)_$phase",
                Resistor(; resistance_Ohm=LOAD_SCALES[side - 1][k] * base(VOLTAGES[side], :wye_grounded)),
                "q$(side)$phase", "ground")
        end
    end
    add_component!(network, "transformer", transformer_block(name), "pa", "pb", "pc", "q2a", "q2b", "q2c",
        "q3a", "q3b", "q3c")
    for side in 2:3, phase in ("a", "b", "c")
        add_component!(network, "voltage$(side)_$phase", VoltageSensor(), "q$(side)$phase", "ground")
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
    n = node_count + source_count
    A = zeros(n, n)
    B = zeros(n, source_count)
    for branch in branches
        a, b = branch[1], branch[2]
        if branch[3] === :source
            row = node_count + branch[4]
            # 마디 식: Σ 나가는 자속 = 0, 원천 식: u_a − u_b = F_s.
            for (x, sign) in ((a, 1.0), (b, -1.0))
                if x > 0
                    A[x, row] += sign
                    A[row, x] += sign
                end
            end
            B[row, branch[4]] = 1
        else
            g = 1 / branch[3]
            for (x, y) in ((a, b), (b, a))
                if x > 0
                    A[x, x] += g
                    if y > 0
                        A[x, y] -= g
                    end
                end
            end
        end
    end
    return (A \ B)[(node_count + 1):end, :]
end

# 권선 (1차, 2차, 3차 a,b,c, 맴돌이 a,b,c, (귀환))의 인덕턴스 행렬과 맴돌이 저항, 권선 기준 임피던스.
function inductance_matrix(name)
    cs = connections(name)
    turns = [winding_voltage(VOLTAGES[j], cs[j]) for j in 1:3]
    bases = [base(VOLTAGES[j], cs[j]) for j in 1:3]
    leak_reluctance = [turns[j]^2 / (LEAK_PU * bases[j] / OMEGA) for j in 1:3]
    R = turns[1]^2 / (LM_PU * bases[1] / OMEGA)
    R0 = five_limb(name) ? R : turns[1]^2 / (3 * (X0_PU * bases[1] / OMEGA - LEAK_PU * bases[1] / OMEGA))
    # 마디: T = 1, m_k = 1 + k, l_k = 4 + k, s_k = 7 + k, e_k = 10 + k, (귀환 e0 = 14).
    branches = Any[five_limb(name) ? (1, 14, R0) : (1, 0, R0)]
    if five_limb(name)
        push!(branches, (14, 0, :source, 13))
    end
    for k in 1:3
        chain = (1, 1 + k, 4 + k, 7 + k)
        for j in 1:3
            push!(branches, (chain[j], chain[j + 1], :source, 3 * (j - 1) + k))
            push!(branches, (chain[j + 1], chain[j], leak_reluctance[j]))
        end
        push!(branches, (7 + k, 10 + k, R), (10 + k, 0, :source, 9 + k))
    end
    sources = five_limb(name) ? 13 : 12
    P = flux_matrix(five_limb(name) ? 14 : 13, branches, sources)
    N = Diagonal(vcat(fill(turns[1], 3), fill(turns[2], 3), fill(turns[3], 3), ones(sources - 9)))
    L = -N * P * N
    eddy_Ohm = 1 / (turns[1]^2 / (RM_PU * bases[1]))
    return Matrix(L), eddy_Ohm, bases
end

# 권선 전압 v를 전류 i와 시각 t에서 구하고 기록값 [i_line(3); v2(3); v3(3)]도 돌려준다.
function winding_voltages(name, i, t, eddy_Ohm, bases)
    cs = connections(name)
    v = zeros(length(i))
    for k in 1:3
        v[k] = source_voltage(k, t) - R_PU * bases[1] * i[k]
    end
    for k in 10:length(i)
        v[k] = -eddy_Ohm * i[k]
    end
    records = collect(i[1:3])
    for side in 2:3
        offset = 3 * (side - 1)
        loads = LOAD_SCALES[side - 1] .* base(VOLTAGES[side], :wye_grounded)
        r = R_PU * bases[side]
        phase_V = zeros(3)
        if cs[side] === :wye_grounded
            for k in 1:3
                phase_V[k] = -loads[k] * i[offset + k]
                v[offset + k] = phase_V[k] - r * i[offset + k]
            end
        else
            # Δ1: 권선 k는 상 k → k+1, Δ11: 상 k → k−1. 마디 k로 들어오는 부하 전류는 권선 전류의 합이다.
            step = cs[side] === :delta1 ? 1 : -1
            for k in 1:3
                phase_V[k] = loads[k] * (i[offset + mod1(k - step, 3)] - i[offset + k])
            end
            for k in 1:3
                v[offset + k] = phase_V[k] - phase_V[mod1(k + step, 3)] - r * i[offset + k]
            end
        end
        append!(records, phase_V)
    end
    return v, records
end

function ode_reference(name, times_s)
    L, eddy_Ohm, bases = inductance_matrix(name)
    # 5다리는 네 맴돌이 고리 자속의 합이 0이라 L이 특이하다. 그 방향의 전류는 0이므로 영공간을 뺀 좌표 i = Q y로 푼다.
    decomposition = eigen(Symmetric((L + L') / 2))
    keep = findall(value -> value > 1e-12 * maximum(decomposition.values), decomposition.values)
    Q = decomposition.vectors[:, keep]
    factor = lu(Q' * L * Q)
    function rhs!(dy, y, t)
        v, _ = winding_voltages(name, Q * y, t, eddy_Ohm, bases)
        dy .= factor \ (Q' * v)
        return nothing
    end
    method = DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-12)
    state = zeros(length(keep))
    values = reshape(winding_voltages(name, Q * state, times_s[1], eddy_Ohm, bases)[2], :, 1)
    for k in 2:length(times_s)
        state = solve_ode(ODEProblem(rhs!, state, (times_s[k - 1], times_s[k])), method).x[:, end]
        values = hcat(values, winding_voltages(name, Q * state, times_s[k], eddy_Ohm, bases)[2])
    end
    return values
end

"""
    three_winding_reference_outputs(name, times)

시각마다 [i_a1, i_b1, i_c1, v_a2, v_b2, v_c2, v_a3, v_b3, v_c3] 열을 쌓은 행렬이다.
"""
three_winding_reference_outputs(name, times_s) = ode_reference(name, collect(times_s))

# 출력마다 따로 최대 크기로 나눈 상대 오차의 최댓값.
function three_winding_relative_error(result, reference)
    error = 0.0
    for row in axes(reference, 1)
        scale = max(1e-12, maximum(abs, reference[row, :]))
        error = max(error, maximum(abs, result[row, :] .- reference[row, :]) / scale)
    end
    return error
end

end
