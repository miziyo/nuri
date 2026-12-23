# 작업 311s: Zigzag-Delta-Wye Transformer의 시험 모델과 기준해를 만든다 (블록 코드와 따로 씀).
#
# 공통: S = 10 kVA, 60 Hz, 1차 400 V, Δ 200 V, Y 100 V. 저항 0.02/0.03/0.04 pu, 누설 0.05/0.07/0.09 pu,
# R_m 300 pu, X_m 200 pu (Simscape 측정과 같은 값). 1차는 접지된 이상 사인 전압원 (상 전압 400·√(2/3) 진폭)에
# 상마다 전류 센서를 거쳐 잇는다. Δ·Y 단자는 상마다 불평형 부하 저항을 접지로, n3는 접지로, 열린 끝 (1i)은
# 저항 V₁²/S로 접지한다. 0.05 s, 기록 300 구간.
# - Z1: Y와 Δ, Δ1, φ = −7.5°, 누설·L_m·R_m 모두 포함, 내부 중성점.
# - Z2: Y와 Δ, Δ11, φ = +7.5°, 누설·L_m.
# - Z3: Δ만, φ = −30°, 모두 포함, 열린 끝 (1i 포트).
# 기록 (출력 순서): 1차 선전류 i_a1, i_b1, i_c1, (Δ 단자 전압 v_a2, v_b2, v_c2), (Y 단자 전압 v_a3, v_b3, v_c3).
# 기준해: 자기 회로에서 권선·맴돌이 고리 인덕턴스 행렬 L을 수치로 세우고, 마디 접속 행렬 A로 가지 식
# L di/dt = Aᵀu − r i를 세운다. 내부 마디 KCL을 만족하는 전류 공간 (영공간)과 L의 영공간을 뺀 좌표에서 NuriODE DOPRI5
# (rtol 1e-12)로 푼다. 같은 모델로 단자 어드미턴스 Y(jω) = A (r + jωL)⁻¹ Aᵀ (내부 마디 소거)도 만든다.
module ElectricalZigzagTransformerFixtures

using LinearAlgebra
using NuriNetwork
using NuriSystem
using NuriODE: DormandPrince, ODEProblem, solve_ode

export ZIGZAG_CASE_NAMES, ZIGZAG_CASES, zigzag_case_system, zigzag_reference_outputs, zigzag_relative_error,
    zigzag_admittance, ZIGZAG_ADMITTANCE_CASES

const ZIGZAG_CASE_NAMES = ("Z1", "Z2", "Z3")
const ZIGZAG_CASES = Dict(name => (stop_s=0.05, steps=300) for name in ZIGZAG_CASE_NAMES)
const POWER, FREQ = 10e3, 60.0
const V1, V2, V3 = 400.0, 200.0, 100.0
const OMEGA = 2pi * FREQ
const PHASES = (0.0, -2pi / 3, 2pi / 3)
const LOAD_SCALES = ((1.0, 1.5, 2.0), (2.0, 1.0, 1.5))
const COMMON = (R1=0.02, R2=0.03, R3=0.04, X1=0.05, X2=0.07, X3=0.09, Rm=300.0, Xm=200.0, open=false,
    secondary=:wye_delta, delta=:delta1, leakage=true, rm=false, phi=-7.5)
# Simscape 측정 사례 (benchmarks/data/simscape_lib_electrical_zigzag_transformer_admittance.csv). LX = 누설 + L_m,
# RX = R_m + L_m (Simscape는 누설과 R_m을 함께 켜면 수치로 멈춰 측정 못 함).
const ZIGZAG_ADMITTANCE_CASES = Dict(
    "LX_m7.5" => merge(COMMON, (phi=-7.5,)), "RX_m7.5" => merge(COMMON, (leakage=false, rm=true, phi=-7.5)),
    "LX_m30" => merge(COMMON, (phi=-30.0,)), "LX_p7.5" => merge(COMMON, (phi=7.5,)),
    "RX_p7.5" => merge(COMMON, (leakage=false, rm=true, phi=7.5)), "LX_p45" => merge(COMMON, (phi=45.0,)),
    "LX_delta11" => merge(COMMON, (delta=:delta11,)), "LX_delta" => merge(COMMON, (secondary=:delta,)),
    "LX_wye" => merge(COMMON, (secondary=:wye,)), "LX_open_ends" => merge(COMMON, (open=true,)))

case_parameters(name) = name == "Z1" ? merge(COMMON, (rm=true,)) :
    (name == "Z2" ? merge(COMMON, (delta=:delta11, phi=7.5)) :
    merge(COMMON, (secondary=:delta, phi=-30.0, rm=true, open=true)))

has_delta(p) = p.secondary in (:delta, :wye_delta)
has_wye(p) = p.secondary in (:wye, :wye_delta)

function transformer_block(name)
    p = case_parameters(name)
    return ZigzagDeltaWyeTransformer(; rated_power_VA=POWER, rated_frequency_Hz=FREQ, primary_voltage_V=V1,
        interconnects=p.open ? :accessible : :internal, secondary=p.secondary, delta_connection=p.delta,
        delta_voltage_V=V2, wye_voltage_V=V3, phase_shift_deg=p.phi, primary_resistance_pu=p.R1,
        delta_resistance_pu=p.R2, wye_resistance_pu=p.R3, leakage=p.leakage, primary_leakage_pu=p.X1,
        delta_leakage_pu=p.X2, wye_leakage_pu=p.X3, magnetizing_resistance=p.rm, magnetizing_resistance_pu=p.Rm,
        magnetizing_reactance=true, magnetizing_reactance_pu=p.Xm)
end

source_voltage(k, t) = V1 * sqrt(2 / 3) * sin(OMEGA * t + PHASES[k])
load_Ohm(side, k) = LOAD_SCALES[side - 1][k] * (side == 2 ? V2 : V3)^2 / POWER
const OPEN_END_OHM = V1^2 / POWER

"""
    zigzag_case_system(name)

시험 모델의 BlockSystem이다. 회로망 블록 이름은 "net"이다.
"""
function zigzag_case_system(name)
    p = case_parameters(name)
    network = PhysicalNetwork()
    nodes = String[]
    for (k, phase) in enumerate(("a", "b", "c"))
        add_component!(network, "source_$phase", WaveformVoltageSource(SineWaveform(; amplitude=V1 * sqrt(2 / 3),
            frequency_Hz=FREQ, phase_rad=PHASES[k])), "s$phase", "ground")
        add_component!(network, "current_$phase", CurrentSensor(), "s$phase", "p$phase")
        push!(nodes, "p$phase")
    end
    if p.open
        for phase in ("a", "b", "c")
            add_component!(network, "open_$phase", Resistor(; resistance_Ohm=OPEN_END_OHM), "o$phase", "ground")
            push!(nodes, "o$phase")
        end
    end
    for side in 2:3
        if (side == 2 && has_delta(p)) || (side == 3 && has_wye(p))
            for (k, phase) in enumerate(("a", "b", "c"))
                add_component!(network, "load$(side)_$phase", Resistor(; resistance_Ohm=load_Ohm(side, k)),
                    "q$(side)$phase", "ground")
                push!(nodes, "q$(side)$phase")
            end
        end
    end
    if has_wye(p)
        push!(nodes, "ground")
    end
    add_component!(network, "transformer", transformer_block(name), nodes...)
    for side in 2:3
        if (side == 2 && has_delta(p)) || (side == 3 && has_wye(p))
            for phase in ("a", "b", "c")
                add_component!(network, "voltage$(side)_$phase", VoltageSensor(), "q$(side)$phase", "ground")
            end
        end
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

"""
    zigzag_model(p)

(L, r, A, names): 가지 (권선, 맴돌이 고리)의 인덕턴스 행렬과 저항, 마디 × 가지 접속 행렬 (가지 시작 +1, 끝 −1),
마디 이름 (단자가 앞, 블록 포트 순서; 그 뒤 내부 마디).
"""
function zigzag_model(p)
    Zb1 = V1^2 / POWER
    Zb2 = 3V2^2 / POWER
    Zb3 = V3^2 / POWER
    phi = p.phi
    phase_V = V1 / sqrt(3)
    N1 = 2 / sqrt(3) * phase_V * sind(60 - abs(phi))
    N2 = 2 / sqrt(3) * phase_V * sind(abs(phi))
    Nm = phi < 0 ? N1 : N1 + N2
    neighbor(k) = phi < 0 ? mod1(k + 1, 3) : mod1(k - 1, 3)
    letters = ("a", "b", "c")
    names = ["a1", "b1", "c1"]
    p.open && append!(names, ["a1i", "b1i", "c1i"])
    has_delta(p) && append!(names, ["a2", "b2", "c2"])
    has_wye(p) && append!(names, ["a3", "b3", "c3", "n3"])
    append!(names, ["x1", "x2", "x3"])
    p.open || push!(names, "neutral")
    index(name) = findfirst(==(name), names)
    # 권선: (시작 마디, 끝 마디, 부호 있는 권수, 다리, 사슬 위치, 저항, 누설 L).
    windings = Any[]
    for k in 1:3
        push!(windings, (index(letters[k] * "1"), index("x$k"), N1, k, 1, p.R1 * Zb1 * N1 / (N1 + N2),
            p.X1 * Zb1 / OMEGA * N1^2 / (N1^2 + N2^2)))
        push!(windings, (index("x$k"), index(p.open ? letters[k] * "1i" : "neutral"), -N2, neighbor(k), 2,
            p.R1 * Zb1 * N2 / (N1 + N2), p.X1 * Zb1 / OMEGA * N2^2 / (N1^2 + N2^2)))
        if has_delta(p)
            other = p.delta === :delta1 ? mod1(k + 1, 3) : mod1(k - 1, 3)
            push!(windings, (index(letters[k] * "2"), index(letters[other] * "2"), V2, k, 3, p.R2 * Zb2,
                p.X2 * Zb2 / OMEGA))
        end
        if has_wye(p)
            push!(windings, (index(letters[k] * "3"), index("n3"), V3 / sqrt(3), k, 4, p.R3 * Zb3, p.X3 * Zb3 / OMEGA))
        end
    end
    # 자기 마디: 1 = 위 요크 T, 그 뒤 차례로 만든다. 원천 순서 = 가지 순서.
    node_count = 1
    branches = Any[]
    order = Int[]
    reluctance = Nm^2 / (p.Xm * Zb1 / OMEGA)
    function limb!(upper)
        if p.rm
            node_count += 1
            push!(branches, (upper, node_count, reluctance))
            push!(order, 0)
            push!(branches, (node_count, 0, :source, length(order)))
        else
            push!(branches, (upper, 0, reluctance))
        end
    end
    for k in 1:3
        upper = 1
        for position in 1:4, (i, w) in enumerate(windings)
            if w[4] == k && w[5] == position
                node_count += 1
                push!(order, i)
                push!(branches, (upper, node_count, :source, length(order)))
                p.leakage && push!(branches, (node_count, upper, w[3]^2 / w[7]))
                upper = node_count
            end
        end
        limb!(upper)
    end
    limb!(1)
    P = flux_matrix(node_count, branches, length(order))
    N = Diagonal([j == 0 ? 1.0 : windings[j][3] for j in order])
    L = -N * P * N
    r = [j == 0 ? p.Rm * Zb1 / Nm^2 : windings[j][6] for j in order]
    A = zeros(length(names), length(order))
    for (column, j) in enumerate(order)
        if j > 0
            A[windings[j][1], column] = 1
            A[windings[j][2], column] = -1
        end
    end
    return L, r, A, names
end

terminal_count(p) = 3 + 3p.open + 3has_delta(p) + 4has_wye(p)

"""
    zigzag_admittance(p, frequency_Hz)

단자 어드미턴스 행렬 Y [S] (단자로 들어가는 전류 / 단자 전압, 블록 포트 순서)다. 내부 마디는 소거한다.
"""
function zigzag_admittance(p, frequency_Hz)
    L, r, A, _ = zigzag_model(p)
    nodal = A * inv(Diagonal(r) + im * 2pi * frequency_Hz * L) * A'
    t = 1:terminal_count(p)
    i = (terminal_count(p) + 1):size(nodal, 1)
    return nodal[t, t] - nodal[t, i] * (nodal[i, i] \ nodal[i, t])
end

function zigzag_reference_outputs(name, times_s)
    times_s = collect(times_s)
    p = case_parameters(name)
    L, r, A, names = zigzag_model(p)
    terminals = terminal_count(p)
    # 내부 마디 KCL: A_int i = 0 → i = C y.
    C = nullspace(A[(terminals + 1):end, :])
    M = Symmetric(C' * L * C)
    decomposition = eigen(M)
    keep = findall(value -> value > 1e-12 * maximum(decomposition.values), decomposition.values)
    Q = C * decomposition.vectors[:, keep]
    factor = lu(Q' * L * Q)
    load_nodes = Tuple{Int, Float64}[]
    for (row, node) in enumerate(names[1:terminals])
        if endswith(node, "1i")
            push!(load_nodes, (row, OPEN_END_OHM))
        elseif endswith(node, "2") || (endswith(node, "3") && node != "n3")
            push!(load_nodes, (row, load_Ohm(node[end] == '2' ? 2 : 3, findfirst(node[1:1], "abc")[1])))
        end
    end
    function node_voltages(i, t)
        u = zeros(size(A, 1))
        for k in 1:3
            u[k] = source_voltage(k, t)
        end
        currents = A * i
        for (row, resistance_Ohm) in load_nodes
            u[row] = -resistance_Ohm * currents[row]
        end
        return u
    end
    function record(z, t)
        i = Q * z
        u = node_voltages(i, t)
        return vcat((A * i)[1:3], [u[row] for (row, _) in load_nodes if !endswith(names[row], "1i")])
    end
    function rhs!(dz, z, t)
        i = Q * z
        dz .= factor \ (Q' * (A' * node_voltages(i, t) .- r .* i))
        return nothing
    end
    method = DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-12)
    state = zeros(length(keep))
    values = reshape(record(state, times_s[1]), :, 1)
    for k in 2:length(times_s)
        state = solve_ode(ODEProblem(rhs!, state, (times_s[k - 1], times_s[k])), method).x[:, end]
        values = hcat(values, record(state, times_s[k]))
    end
    return values
end

# 출력마다 따로 최대 크기로 나눈 상대 오차의 최댓값.
function zigzag_relative_error(result, reference)
    error = 0.0
    for row in axes(reference, 1)
        scale = max(1e-12, maximum(abs, reference[row, :]))
        error = max(error, maximum(abs, result[row, :] .- reference[row, :]) / scale)
    end
    return error
end

end
