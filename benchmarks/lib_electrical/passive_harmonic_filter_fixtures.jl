# 작업 310x: Passive Harmonic Filter (Three-Phase)의 시험 모델과 기준해를 만든다.
#
# 회로: 3상 원천 (선간 실효 4160 V, 60 Hz, 5·7·11차 고조파 각 4 %, 상마다 직렬 R 0.05 Ω + L 1 mH, n = 접지) → 상마다
# 전류 센서 → 필터 (정격 1 MVA). a상 마디 전압 센서. 출력 [i_a, i_b, i_c, v_a]. 50 ms, 기록 50 구간.
# - S1: 단일 동조 5차, Y 떠 있는 중성점, Q_f 20.
# - D1: 이중 동조 7·11차, 델타, Q_f 10.
# - H1: 2차 고역 7차, Y 접지 중성점, Q_f 5.
# - N1: 단일 동조 11차, Y 중성점 포트 → 2 Ω → 접지, Q_f 30.
#
# 기준해는 블록 코드와 따로 쓴 회로다. 소자 값 식을 다시 쓰고, R·L·C 연결표를 손으로 만든다. Inductor와 Capacitor 기본
# 기생 값 (L 병렬 G 1e-9 S, C 직렬 R 1e-6 Ω)도 넣는다. 상태는 인덕터 전류, 용량 내부 전압, 원천 진동자이고 마디 전압은
# 전류 법칙 (선형)으로 푼다. 계가 x' = A x인 선형 시불변 계라 기록 구간마다 행렬 지수로 정확히 푼다.
module ElectricalPassiveHarmonicFilterFixtures

using LinearAlgebra
using NuriNetwork
using NuriSystem

export FILTER_CASE_NAMES, FILTER_CASES, filter_case_system, filter_reference_outputs, filter_relative_error

const FILTER_CASE_NAMES = ("S1", "D1", "H1", "N1")
const FILTER_CASES = Dict(name => (stop_s=0.05, steps=50) for name in FILTER_CASE_NAMES)

const LINE_VOLTAGE_V = 4160.0
const FREQUENCY_HZ = 60.0
const HARMONIC_ORDERS = (5.0, 7.0, 11.0)
const HARMONIC_RATIO = 0.04
const SOURCE_OHM = 0.05
const SOURCE_H = 1e-3
# 원천 L 누설. 떠 있는 중성점·델타 필터는 접지로 가는 길이 이것뿐이라 0이면 공통 모드 전압이 정해지지 않는다.
const SOURCE_G = 1e-4
const NEUTRAL_OHM = 2.0
const REACTIVE_POWER_VAR = 1e6
const INDUCTOR_G = 1e-6
const CAPACITOR_R = 1e-4    # 바꿈 25: S1, D1 기록에 맞춘 추정값

const KEYWORDS = Dict(
    "S1" => (; filter_type=:single_tuned, connection=:wye_floating, tuned_order=5, quality_factor=20),
    "D1" => (; filter_type=:double_tuned, connection=:delta, tuned_order_1=7, tuned_order_2=11, quality_factor=10),
    "H1" => (; filter_type=:high_pass, connection=:wye_grounded, tuned_order=7, quality_factor=5),
    "N1" => (; filter_type=:single_tuned, connection=:wye_neutral, tuned_order=11, quality_factor=30))

function filter_case_system(name)
    network = PhysicalNetwork()
    add_component!(network, "source", ThreePhaseVoltageSource(; line_voltage_rms_V=LINE_VOLTAGE_V,
        frequency_Hz=FREQUENCY_HZ, impedance=:series_rl, resistance_Ohm=SOURCE_OHM, inductance_H=SOURCE_H,
        parasitic_conductance_S=SOURCE_G, harmonic_orders=collect(HARMONIC_ORDERS), harmonic_ratios=fill(HARMONIC_RATIO, 3)), "sa", "sb", "sc",
        "ground")
    for phase in ("a", "b", "c")
        add_component!(network, "current_$phase", CurrentSensor(), "s$phase", phase)
    end
    filter = PassiveHarmonicFilterThreePhase(; rated_reactive_power_var=REACTIVE_POWER_VAR,
        rated_voltage_V=LINE_VOLTAGE_V, frequency_Hz=FREQUENCY_HZ, capacitor_series_resistance_Ohm=CAPACITOR_R,
        inductor_parallel_conductance_S=INDUCTOR_G, KEYWORDS[name]...)
    if name == "N1"
        add_component!(network, "filter", filter, "a", "b", "c", "n")
        add_component!(network, "neutral", Resistor(; resistance_Ohm=NEUTRAL_OHM), "n", "ground")
    else
        add_component!(network, "filter", filter, "a", "b", "c")
    end
    add_component!(network, "voltage", VoltageSensor(), "a", "ground")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    return system
end

# ---------------------------------------------------------------------------------------------------------------
# 기준해: 소자 값과 연결표.

# 가지 하나의 (R, L, C, L2, C2). V는 가지 실효 전압, Q는 가지 무효 전력.
function branch_values(keywords, V, Q)
    w = 2pi * FREQUENCY_HZ
    Qf = keywords.quality_factor
    if keywords.filter_type === :double_tuned
        f1 = keywords.tuned_order_1 * FREQUENCY_HZ
        f2 = keywords.tuned_order_2 * FREQUENCY_HZ
        n1 = keywords.tuned_order_1
        n2 = keywords.tuned_order_2
        C = Q / (4pi * FREQUENCY_HZ * V^2) * ((n1^2 - 1) / n1^2 + (n2^2 - 1) / n2^2)
        L = V^2 / (Q * pi * FREQUENCY_HZ * (n1^2 + n2^2 - 2))
        fs = 1 / (2pi * sqrt(L * C))
        fp = f1 * f2 / fs
        L2 = (1 - f1^2 / fs^2) * (1 - f1^2 / fp^2) / (C * (2pi * f1)^2)
        C2 = 1 / (L2 * (2pi * fp)^2)
        R = 2pi * sqrt(f1 * f2) * L2 * Qf
        return (R, L, C, L2, C2)
    end
    n = keywords.tuned_order
    C = Q / (w * V^2) * (n^2 - 1) / n^2
    L = 1 / (C * (2pi * n * FREQUENCY_HZ)^2)
    if keywords.filter_type === :single_tuned
        R = 1 / (n * w * C * Qf)    # 바꿈 25: 동조 주파수의 리액턴스를 Q_f로 나눈다.
    else
        R = 2pi * n * FREQUENCY_HZ * L * Qf
    end
    return (R, L, C, 0.0, 0.0)
end

# 연결표: (종류, 값, 마디 1, 마디 2). 마디 0은 접지, 1~3은 a, b, c, 4~6은 원천 내부 (sa, sb, sc 앞).
function netlist(name)
    keywords = KEYWORDS[name]
    elements = Tuple{Symbol, Float64, Int, Int}[]
    for k in 1:3
        push!(elements, (:R, SOURCE_OHM, 6 + k, 3 + k))
        push!(elements, (:L, SOURCE_H, 3 + k, k))
    end
    delta = keywords.connection === :delta
    V = delta ? LINE_VOLTAGE_V : LINE_VOLTAGE_V / sqrt(3)
    values = branch_values(keywords, V, REACTIVE_POWER_VAR / 3)
    next_node = Ref(10)
    fresh() = (next_node[] += 1)
    if keywords.connection === :wye_floating
        neutral = fresh()
    elseif keywords.connection === :wye_neutral
        neutral = fresh()
        push!(elements, (:R, NEUTRAL_OHM, neutral, 0))
    else
        neutral = 0
    end
    ends = delta ? ((1, 2), (2, 3), (3, 1)) : ((1, neutral), (2, neutral), (3, neutral))
    for pair in ends
        start = pair[1]
        finish = pair[2]
        if keywords.filter_type === :single_tuned
            m1 = fresh()
            m2 = fresh()
            push!(elements, (:R, values[1], start, m1))
            push!(elements, (:L, values[2], m1, m2))
            push!(elements, (:C, values[3], m2, finish))
        elseif keywords.filter_type === :high_pass
            m1 = fresh()
            push!(elements, (:C, values[3], start, m1))
            push!(elements, (:R, values[1], m1, finish))
            push!(elements, (:L, values[2], m1, finish))
        else
            m1 = fresh()
            m2 = fresh()
            push!(elements, (:L, values[2], start, m1))
            push!(elements, (:C, values[3], m1, m2))
            push!(elements, (:R, values[1], m2, finish))
            push!(elements, (:L, values[4], m2, finish))
            push!(elements, (:C, values[5], m2, finish))
        end
    end
    return elements
end

# 원천 EMF 마디 (7~9)는 진동자 상태로 정해지는 고정 전압이다. 상태: 인덕터 전류, 용량 내부 전압, 진동자 (sin, cos) 4쌍.
const EMF_NODES = (7, 8, 9)
source_peak() = sqrt(2 / 3) * LINE_VOLTAGE_V
phase_offsets() = (0.0, -2pi / 3, 2pi / 3)

function model(name)
    elements = netlist(name)
    nodes = sort(unique(vcat([e[3] for e in elements], [e[4] for e in elements])))
    unknown = [node for node in nodes if node != 0 && !(node in EMF_NODES)]
    state_of = Dict{Int, Int}()
    count = 0
    for (index, element) in enumerate(elements)
        if element[1] === :L || element[1] === :C
            count += 1
            state_of[index] = count
        end
    end
    return (elements=elements, unknown=unknown, state_of=state_of, size=count + 8)
end

# 진동자 상태 (sin θ_h, cos θ_h), h = 1, 5, 7, 11 (θ_h = h ω t, 상 오프셋은 EMF에서 h θ_k로 더함).
const ORDERS = (1.0, HARMONIC_ORDERS...)

function emf(m, x, k)
    total = 0.0
    for (index, order) in enumerate(ORDERS)
        s = x[m.size - 8 + 2 * index - 1]
        c = x[m.size - 8 + 2 * index]
        ratio = index == 1 ? 1.0 : HARMONIC_RATIO
        shift = order * phase_offsets()[k]
        total += ratio * (s * cos(shift) + c * sin(shift))
    end
    return source_peak() * total
end

# 마디 전압과 상태로 (전류 법칙 잔차, 상태 미분, 원천 전류, a상 전압).
function circuit(m, x, unknown_V)
    T = promote_type(eltype(x), eltype(unknown_V))
    voltage = Dict{Int, T}(0 => zero(T))
    for k in 1:3
        voltage[EMF_NODES[k]] = emf(m, x, k)
    end
    for (index, node) in enumerate(m.unknown)
        voltage[node] = unknown_V[index]
    end
    leaving = Dict{Int, T}(node => zero(T) for node in keys(voltage))
    dx = zeros(T, m.size)
    source_current = zeros(T, 3)
    for (index, element) in enumerate(m.elements)
        kind = element[1]
        value = element[2]
        drop = voltage[element[3]] - voltage[element[4]]
        if kind === :R
            current = drop / value
        elseif kind === :L
            state = m.state_of[index]
            # 원천 L (연결표 앞 6개 소자)의 누설은 원천 parasitic_conductance_S다.
            leakage = index <= 6 ? SOURCE_G : INDUCTOR_G
            current = x[state] + leakage * drop
            dx[state] = drop / value
        else
            state = m.state_of[index]
            current = (drop - x[state]) / CAPACITOR_R
            dx[state] = current / value
        end
        leaving[element[3]] += current
        leaving[element[4]] -= current
        if kind === :R && element[3] in EMF_NODES
            source_current[element[3] - 6] = current
        end
    end
    omega = 2pi * FREQUENCY_HZ
    for (index, order) in enumerate(ORDERS)
        s_index = m.size - 8 + 2 * index - 1
        dx[s_index] = order * omega * x[s_index + 1]
        dx[s_index + 1] = -order * omega * x[s_index]
    end
    residual = [leaving[node] for node in m.unknown]
    return residual, dx, source_current, voltage[1]
end

function evaluate(m, x)
    # 전류 법칙은 마디 전압에 선형이고 계수는 상태와 무관하다. 큰 상태 값에서 차분하면 1e-9 S 항이 반올림에 묻히므로
    # 계수 행렬은 상태 0에서 만든다.
    count = length(m.unknown)
    T = eltype(x)
    zero_state = zeros(T, m.size)
    zero_base = circuit(m, zero_state, zeros(T, count))[1]
    matrix = zeros(T, count, count)
    for j in 1:count
        unit = zeros(T, count)
        unit[j] = 1.0
        matrix[:, j] = circuit(m, zero_state, unit)[1] .- zero_base
    end
    base = circuit(m, x, zeros(T, count))[1]
    unknown_V = -(matrix \ base)
    _, dx, source_current, va = circuit(m, x, unknown_V)
    return dx, [source_current; va]
end

function filter_reference_outputs(name, times_s)
    m = model(name)
    # 마디 행렬은 기생 값 (1e-4 Ω, 1e-6 S)과 원천 누설 때문에 조건수가 커서 Float64로 풀면 A가 1e-7 정도 틀린다.
    # A는 BigFloat (256 비트)로 만들고 Float64로 바꾼다. 출력도 BigFloat 상태에서 마디 전압을 풀어 구한다.
    A = zeros(m.size, m.size)
    for j in 1:m.size
        unit = zeros(BigFloat, m.size)
        unit[j] = 1
        A[:, j] = Float64.(evaluate(m, unit)[1])
    end
    state = zeros(m.size)
    # t = 0: sin 0 = 0, cos 0 = 1.
    for index in eachindex(ORDERS)
        state[m.size - 8 + 2 * index] = 1.0
    end
    outputs = zeros(4, length(times_s))
    outputs[:, 1] = Float64.(evaluate(m, BigFloat.(state))[2])
    for k in 2:length(times_s)
        state = exp(A * (times_s[k] - times_s[k - 1])) * state
        outputs[:, k] = Float64.(evaluate(m, BigFloat.(state))[2])
    end
    return outputs
end

function filter_relative_error(result, reference)
    error = 0.0
    for row in axes(reference, 1)
        scale = max(1e-12, maximum(abs, reference[row, :]))
        error = max(error, maximum(abs, result[row, :] .- reference[row, :]) / scale)
    end
    return error
end

end
