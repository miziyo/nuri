# 작업 311u: Phase-Shifting Transformer의 시험 모델과 기준해를 만든다 (블록 코드와 따로 씀).
#
# 공통 (PC Simscape 측정과 같은 값): S = 10 kVA, 400 V, 60 Hz, 1차 저항 0.02 pu, 1차 누설 0.05 pu, 2차 저항 0.03 pu,
# 2차 누설 0.07 pu, R_m 300 pu, X_m 200 pu. 1차는 접지된 이상 사인 전압원 (상 진폭 400·√(2/3))에 상마다 전류 센서를 거쳐
# 잇는다. 2차 포트마다 상마다 부하 저항 n_s V²/S × (1, 1.5, 2)를 접지로 잇는다 (n_s = 2차 포트 수). 0.05 s, 기록 300 구간.
# - P12, P18, P24, P48: 펄스 수.
# 기록 (출력 순서): 1차 선전류 i_a1, i_b1, i_c1, 2차 포트 차례로 단자 전압 (a, b, c).
# 기준해: 권선 (주권선 구간, 보조 권선)과 다리 맴돌이 고리의 인덕턴스 행렬 L을 자기 회로에서 수치로 세우고, 마디 접속 행렬
# A로 L di/dt = Aᵀu − r i를 세워 내부 마디 KCL 영공간에서 NuriODE DOPRI5 (rtol 1e-12)로 푼다. 같은 모델로 단자
# 어드미턴스도 만든다 (Simscape 측정과 비교).
module ElectricalPhaseShiftingTransformerFixtures

using LinearAlgebra
using NuriNetwork
using NuriSystem
using NuriODE: DormandPrince, ODEProblem, solve_ode

export PHASE_SHIFTING_CASE_NAMES, PHASE_SHIFTING_CASES, phase_shifting_case_system, phase_shifting_reference_outputs,
    phase_shifting_relative_error, phase_shifting_admittance

const PHASE_SHIFTING_CASE_NAMES = ("P12", "P18", "P24", "P48")
const PHASE_SHIFTING_CASES = Dict(name => (stop_s=0.05, steps=300) for name in PHASE_SHIFTING_CASE_NAMES)
const POWER, VOLTAGE, FREQ = 10e3, 400.0, 60.0
const OMEGA = 2pi * FREQ
const PU = (R1=0.02, X1=0.05, R2=0.03, X2=0.07, Rm=300.0, Xm=200.0)
const PHASES = (0.0, -2pi / 3, 2pi / 3)
const LOAD_SCALES = (1.0, 1.5, 2.0)
const LETTERS = ("a", "b", "c")

case_pulses(name) = parse(Int, name[2:end])
angles(pulses) = pulses == 12 ? [15.0, -15.0] : pulses == 18 ? [20.0, 0.0, -20.0] :
    pulses == 24 ? [22.5, 7.5, -7.5, -22.5] : [26.25, 18.75, 11.25, 3.75, -3.75, -11.25, -18.75, -26.25]
load_Ohm(pulses, k) = length(angles(pulses)) * VOLTAGE^2 / POWER * LOAD_SCALES[k]

source_voltage(k, t) = VOLTAGE * sqrt(2 / 3) * sin(OMEGA * t + PHASES[k])

"""
    phase_shifting_case_system(name)

시험 모델의 BlockSystem이다. 회로망 블록 이름은 "net"이다.
"""
function phase_shifting_case_system(name)
    pulses = case_pulses(name)
    network = PhysicalNetwork()
    nodes = String[]
    for (k, phase) in enumerate(LETTERS)
        add_component!(network, "source_$phase", WaveformVoltageSource(SineWaveform(; amplitude=VOLTAGE * sqrt(2 / 3),
            frequency_Hz=FREQ, phase_rad=PHASES[k])), "s$phase", "ground")
        add_component!(network, "current_$phase", CurrentSensor(), "s$phase", "p$phase")
        push!(nodes, "p$phase")
    end
    for port in eachindex(angles(pulses)), (k, phase) in enumerate(LETTERS)
        add_component!(network, "load$(port)_$phase", Resistor(; resistance_Ohm=load_Ohm(pulses, k)), "q$(port)$phase",
            "ground")
        push!(nodes, "q$(port)$phase")
    end
    add_component!(network, "transformer", PhaseShiftingTransformer(; pulses=pulses, rated_power_VA=POWER,
        rated_frequency_Hz=FREQ, primary_voltage_V=VOLTAGE, primary_resistance_pu=PU.R1, primary_leakage_pu=PU.X1,
        secondary_resistance_pu=PU.R2, secondary_leakage_pu=PU.X2, magnetizing_resistance_pu=PU.Rm,
        magnetizing_reactance_pu=PU.Xm), nodes...)
    for port in eachindex(angles(pulses)), phase in LETTERS
        add_component!(network, "voltage$(port)_$phase", VoltageSensor(), "q$(port)$phase", "ground")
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

# 권선 [(시작, 끝, 부호 있는 권수, 다리, 주권선 여부)], 마디 이름 (단자가 앞), 주권선 전체 권수.
function windings(pulses)
    phase_V = VOLTAGE / sqrt(3)
    outputs = angles(pulses)
    names = [phase * string(port) for port in 1:(length(outputs) + 1) for phase in LETTERS]
    function node(name)
        index = findfirst(==(name), names)
        if index === nothing
            push!(names, name)
            return length(names)
        end
        return index
    end
    list = Any[]
    if pulses == 18
        s = 2sind(10)
        for k in 1:3
            push!(list, (node(LETTERS[k] * "1"), node("neutral"), phase_V, k, true))
        end
        for k in 1:3
            source = node(LETTERS[k] * "1")
            push!(list, (source, node(LETTERS[k] * "2"), -s * phase_V, mod1(k - 1, 3), false))
            push!(list, (source, node(LETTERS[k] * "3"), s^2 * phase_V, k, false))
            push!(list, (source, node(LETTERS[k] * "4"), -s * phase_V, mod1(k + 1, 3), false))
        end
        return list, names, phase_V
    end
    if pulses == 12
        turns = VOLTAGE * tand(15) / sqrt(3)
        for k in 1:3
            push!(list, (node(LETTERS[k] * "1"), node(LETTERS[mod1(k + 1, 3)] * "1"), VOLTAGE, k, true))
        end
        for k in 1:3
            push!(list, (node(LETTERS[k] * "1"), node(LETTERS[k] * "2"), turns, mod1(k + 1, 3), false))
            push!(list, (node(LETTERS[k] * "1"), node(LETTERS[k] * "3"), -turns, mod1(k + 1, 3), false))
        end
        return list, names, VOLTAGE
    end
    x(theta) = 2(1 - cosd(theta)) / 3
    y(theta) = phase_V * (sind(theta) - (1 - cosd(theta)) / sqrt(3))
    magnitudes = sort(unique(abs.(outputs)))
    fractions = sort(vcat(x.(magnitudes), 1 .- x.(magnitudes)))
    for k in 1:3
        points = vcat(0.0, fractions, 1.0)
        side = vcat(node(LETTERS[k] * "1"), [node("t$(k)_$j") for j in eachindex(fractions)],
            node(LETTERS[mod1(k + 1, 3)] * "1"))
        for j in 1:(length(points) - 1)
            push!(list, (side[j], side[j + 1], VOLTAGE * (points[j + 1] - points[j]), k, true))
        end
    end
    tap(side, fraction) = node("t$(side)_$(findfirst(value -> isapprox(value, fraction), fractions))")
    for k in 1:3, (port, theta) in enumerate(outputs)
        out = node(LETTERS[k] * string(port + 1))
        if theta < 0
            push!(list, (tap(k, x(-theta)), out, -y(-theta), mod1(k + 1, 3), false))
        else
            push!(list, (tap(mod1(k - 1, 3), 1 - x(theta)), out, y(theta), mod1(k + 1, 3), false))
        end
    end
    return list, names, VOLTAGE
end

# (L, r, A, names): 가지 (권선, 맴돌이 고리) 인덕턴스 행렬, 저항, 마디 × 가지 접속 행렬, 마디 이름.
function model(pulses)
    list, names, main_turns = windings(pulses)
    base1 = pulses == 18 ? VOLTAGE^2 / POWER : 3VOLTAGE^2 / POWER
    limb1(main) = [w for w in list if w[4] == 1 && w[5] == main]
    main_sum = sum(abs(w[3]) for w in limb1(true))
    main_squares = sum(w[3]^2 for w in limb1(true))
    aux_sum = sum(abs(w[3]) for w in limb1(false))
    aux_squares = sum(w[3]^2 for w in limb1(false))
    base2 = aux_sum^2 / (POWER / 3)
    resistance(w) = w[5] ? PU.R1 * base1 * abs(w[3]) / main_sum : PU.R2 * base2 * abs(w[3]) / aux_sum
    leakage(w) = w[5] ? PU.X1 * base1 / OMEGA * w[3]^2 / main_squares : PU.X2 * base2 / OMEGA * w[3]^2 / aux_squares
    branches = Any[]
    order = Int[]
    turns = Float64[]
    node_count = 0
    for limb in 1:3
        upper = 0
        for (i, w) in enumerate(list)
            if w[4] == limb
                node_count += 1
                push!(order, i)
                push!(turns, w[3])
                push!(branches, (upper, node_count, :source, length(order)), (node_count, upper, w[3]^2 / leakage(w)))
                upper = node_count
            end
        end
        node_count += 1
        push!(branches, (upper, node_count, main_turns^2 / (PU.Xm * base1 / OMEGA)))
        push!(order, 0)
        push!(turns, 1.0)
        push!(branches, (node_count, 0, :source, length(order)))
    end
    P = flux_matrix(node_count, branches, length(order))
    L = -Diagonal(turns) * P * Diagonal(turns)
    r = [j == 0 ? PU.Rm * base1 / main_turns^2 : resistance(list[j]) for j in order]
    A = zeros(length(names), length(order))
    for (column, j) in enumerate(order)
        if j > 0
            A[list[j][1], column] = 1
            A[list[j][2], column] = -1
        end
    end
    return L, r, A, names
end

terminal_count(pulses) = 3 * (1 + length(angles(pulses)))

"""
    phase_shifting_admittance(pulses, frequency_Hz, ports)

포트 목록 (1 = 1차, 2… = 2차)의 단자 (포트마다 a, b, c) 어드미턴스 행렬 Y [S]이다. 다른 단자는 열어 둔다.
"""
function phase_shifting_admittance(pulses, frequency_Hz, ports)
    L, r, A, _ = model(pulses)
    nodal = A * inv(Diagonal(r) + im * 2pi * frequency_Hz * L) * A'
    kept = [3(port - 1) + k for port in ports for k in 1:3]
    other = setdiff(1:size(nodal, 1), kept)
    if isempty(other)
        return nodal[kept, kept]
    end
    return nodal[kept, kept] - nodal[kept, other] * (nodal[other, other] \ nodal[other, kept])
end

function phase_shifting_reference_outputs(name, times_s)
    times_s = collect(times_s)
    pulses = case_pulses(name)
    L, r, A, _ = model(pulses)
    terminals = terminal_count(pulses)
    C = terminals < size(A, 1) ? nullspace(A[(terminals + 1):end, :]) : Matrix(1.0I, size(A, 2), size(A, 2))
    decomposition = eigen(Symmetric(C' * L * C))
    keep = findall(value -> value > 1e-12 * maximum(decomposition.values), decomposition.values)
    Q = C * decomposition.vectors[:, keep]
    factor = lu(Q' * L * Q)
    loads = [load_Ohm(pulses, mod1(row, 3)) for row in 4:terminals]
    function node_voltages(i, t)
        u = zeros(size(A, 1))
        currents = A * i
        for k in 1:3
            u[k] = source_voltage(k, t)
        end
        for (offset, resistance_Ohm) in enumerate(loads)
            u[3 + offset] = -resistance_Ohm * currents[3 + offset]
        end
        return u
    end
    function rhs!(dz, z, t)
        i = Q * z
        dz .= factor \ (Q' * (A' * node_voltages(i, t) .- r .* i))
        return nothing
    end
    record(z, t) = (i = Q * z; vcat((A * i)[1:3], node_voltages(i, t)[4:terminals]))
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
function phase_shifting_relative_error(result, reference)
    error = 0.0
    for row in axes(reference, 1)
        scale = max(1e-12, maximum(abs, reference[row, :]))
        error = max(error, maximum(abs, result[row, :] .- reference[row, :]) / scale)
    end
    return error
end

end
