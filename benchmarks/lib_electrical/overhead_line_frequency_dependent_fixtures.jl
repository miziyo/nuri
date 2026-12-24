# 작업 312n: Frequency-Dependent Overhead Line (Three-Phase) 시험 모델, 가공선 이론, 기준해, Simscape 기록 읽기.
#
# 시험 모델 (PC Simscape 측정 lib_electrical_312n_probe.m과 같음, 블록 기본값):
# - step_<a|b|c> (150 km), step_<a|b|c>_half (75 km): 끝 1의 한 상에 0.1 ms부터 0.1 ms 동안 직선으로 1 V까지, 나머지
#   다섯 단자는 접지. 10 ms, 5000 걸음. 출력: 여섯 단자 전류 (선로로 들어가는 방향) [A].
# - load: 원천 선간 230 kV (실효값), 60 Hz, 상마다 1 Ω + 10 mH, 5 ms 동안 0에서 올림. 끝 2에 300 Ω (Y, 접지). 0.05 s,
#   2500 걸음. 출력: 여섯 단자 전류와 여섯 단자 전압.
#
# 비교:
# 1. 가공선 이론 (블록과 따로 쓴 식): 내부 임피던스 Bessel 식, 거울 상, Carson 적분, 전위 계수. 블록 사다리의 전파 모드
#    (Y₂₁ Y₁₁⁻¹ 고유값)가 이론과 맞는지 본다. PC가 쓴 이론과 같은 값을 낸다 (s = 1000에서 −0.88136, −0.88061, −0.80749).
# 2. 기준해: 같은 사다리 모델 (RL 맞춤 포함)을 따로 세우고 x' = M x + b u (u는 기록 구간마다 직선)를 행렬 지수로 푼다.
# 3. Simscape: 전파 모드, 먼 끝 도착 시각, 60 Hz 부하 사례의 마지막 주기 실효값.
module ElectricalOverheadLineFixtures

using LinearAlgebra
using NuriNetwork
using NuriSystem

export LINE_CASES, line_case_system, line_record, line_reference_outputs, line_relative_error, theory_line_modes,
       ladder_line_modes, record_line_modes, first_time_s, last_cycle_rms

const MU0 = 4pi * 1e-7
const EPS0 = 8.8541878128e-12
const X_M = (-6.0, 0.0, 6.0)
const HEIGHTS_M = (16.0, 26.0, 16.0)
const RADIUS_M = 0.017
const CONDUCTOR_RHO = 2.7e-8
const EARTH_RHO = 100.0
const RAMP_START_S = 1e-4
const RAMP_SPAN_S = 1e-4
const LOAD_RISE_S = 5e-3
const LINE_CASES = Dict("step_a" => (length_km=150.0, driven=1), "step_b" => (length_km=150.0, driven=2),
    "step_c" => (length_km=150.0, driven=3), "step_a_half" => (length_km=75.0, driven=1),
    "step_b_half" => (length_km=75.0, driven=2), "step_c_half" => (length_km=75.0, driven=3),
    "load" => (length_km=150.0, driven=0))
const TERMINALS = ("a1", "b1", "c1", "a2", "b2", "c2")

function line_case_system(name; keywords...)
    case = LINE_CASES[name]
    network = PhysicalNetwork()
    system = BlockSystem()
    outside = Dict(terminal => "ground" for terminal in TERMINALS)
    if case.driven == 0
        for (k, phase) in enumerate(("a", "b", "c"))
            outside["$(phase)1"] = "s$phase"
            add_component!(network, "source_$phase", ControlledVoltageSource(), "e$phase", "ground")
            add_component!(network, "source_r_$phase", Resistor(; resistance_Ohm=1.0), "e$phase", "m$phase")
            add_component!(network, "source_l_$phase", Inductor(; inductance_H=10e-3, parallel_conductance_S=0),
                "m$phase", "s$phase")
            outside["$(phase)2"] = "l$phase"
            add_component!(network, "load_$phase", Resistor(; resistance_Ohm=300.0), "l$phase", "ground")
        end
    else
        outside[TERMINALS[case.driven]] = "driven"
        add_component!(network, "source", ControlledVoltageSource(), "driven", "ground")
    end
    for terminal in TERMINALS
        add_component!(network, "sensor_$terminal", CurrentSensor(), outside[terminal], terminal)
    end
    add_component!(network, "line", OverheadLineFrequencyDependent(; length_km=case.length_km, keywords...),
        TERMINALS...)
    if case.driven == 0
        for terminal in TERMINALS
            add_component!(network, "voltage_$terminal", VoltageSensor(), terminal, "ground")
        end
    end
    add_block!(system, "net", NetworkBlock(network))
    if case.driven == 0
        add_block!(system, "ramp", Ramp(; slope=1 / LOAD_RISE_S))
        add_block!(system, "envelope", Saturation(; upper=1.0, lower=0.0))
        connect!(system, ("ramp", 1), ("envelope", 1))
        for (k, phase) in enumerate(("a", "b", "c"))
            add_block!(system, "sine_$phase", SineWave(; amplitude=230e3 * sqrt(2 / 3), frequency_Hz=60,
                phase_rad=-2pi / 3 * (k - 1)))
            add_block!(system, "product_$phase", Product(2))
            connect!(system, ("sine_$phase", 1), ("product_$phase", 1))
            connect!(system, ("envelope", 1), ("product_$phase", 2))
            connect!(system, ("product_$phase", 1), ("net", k))
        end
    else
        add_block!(system, "ramp", Ramp(; slope=1 / RAMP_SPAN_S, start_time_s=RAMP_START_S))
        add_block!(system, "envelope", Saturation(; upper=1.0, lower=0.0))
        connect!(system, ("ramp", 1), ("envelope", 1))
        connect!(system, ("envelope", 1), ("net", 1))
    end
    return system
end

function line_record(name)
    lines = readlines(joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_312n_$(name).csv"))
    header = split(lines[1], ',')
    rows = reduce(hcat, [parse.(Float64, split(line, ',')) for line in lines[2:end]])
    return Dict(String(header[k]) => rows[k, :] for k in eachindex(header))
end

# ---------------------------------------------------------------------------------------------------------------
# 가공선 이론 (실수 s).

function bessel_i(order, x)
    count = 600
    step = pi / count
    total = 0.0
    for k in 0:count
        weight = k == 0 || k == count ? 0.5 : 1.0
        total += weight * exp(x * cos(k * step)) * cos(order * k * step)
    end
    return total * step / pi
end

function internal_impedance(s)
    m = sqrt(s * MU0 / CONDUCTOR_RHO)
    if m * RADIUS_M < 1e-4
        return CONDUCTOR_RHO / (pi * RADIUS_M^2)
    end
    return CONDUCTOR_RHO * m / (2pi * RADIUS_M) * bessel_i(0, m * RADIUS_M) / bessel_i(1, m * RADIUS_M)
end

# Carson 적분 (λ = e^u, 사다리꼴, 블록보다 촘촘하게).
function carson(s, height_sum, horizontal)
    m_squared = s * MU0 / EARTH_RHO
    lower = -28.0
    upper = log(80 / height_sum)
    count = 8000
    step = (upper - lower) / count
    total = 0.0
    for k in 0:count
        weight = k == 0 || k == count ? 0.5 : 1.0
        lambda = exp(lower + k * step)
        total += weight * lambda * exp(-height_sum * lambda) * cos(horizontal * lambda) /
                 (lambda + sqrt(lambda^2 + m_squared))
    end
    return s * MU0 / pi * total * step
end

function theory_impedance(s)
    Z = zeros(3, 3)
    for i in 1:3, j in 1:3
        if i == j
            Z[i, i] = internal_impedance(s) + s * MU0 / (2pi) * log(2 * HEIGHTS_M[i] / RADIUS_M) +
                      carson(s, 2 * HEIGHTS_M[i], 0.0)
        else
            direct = hypot(X_M[i] - X_M[j], HEIGHTS_M[i] - HEIGHTS_M[j])
            image = hypot(X_M[i] - X_M[j], HEIGHTS_M[i] + HEIGHTS_M[j])
            Z[i, j] = s * MU0 / (2pi) * log(image / direct) + carson(s, HEIGHTS_M[i] + HEIGHTS_M[j], X_M[i] - X_M[j])
        end
    end
    return Z
end

function theory_capacitance()
    P = zeros(3, 3)
    for i in 1:3, j in 1:3
        if i == j
            P[i, i] = log(2 * HEIGHTS_M[i] / RADIUS_M)
        else
            P[i, j] = log(hypot(X_M[i] - X_M[j], HEIGHTS_M[i] + HEIGHTS_M[j]) /
                          hypot(X_M[i] - X_M[j], HEIGHTS_M[i] - HEIGHTS_M[j]))
        end
    end
    return inv(P ./ (2pi * EPS0))
end

"""
    theory_line_modes(s, length_m)

분포 정수 선로의 Y₂₁ Y₁₁⁻¹ 고유값 −sech(γ_k ℓ)를 크기 순으로.
"""
function theory_line_modes(s, length_m)
    propagation = sqrt.(complex.(eigvals(theory_impedance(s) * (s * theory_capacitance()))))
    return sort(real.(-sech.(propagation .* length_m)); by=value -> -abs(value))
end

# ---------------------------------------------------------------------------------------------------------------
# 블록 사다리 (블록 필드에서 상태식 행렬을 만든다).

function series_state_space(series)
    poles = series.poles_1_s
    K = length(poles)
    n = 3 + 3K
    inverse_L = reshape(series.inverse_inductance_1_H, 3, 3)
    A = zeros(n, n)
    E = zeros(n, 3)
    # L∞ di/dt = Δv − R₀ i − Σ a_k M_k (i − j_k).
    coupling = -series.resistance_Ohm .* Matrix(1.0I, 3, 3)
    for k in 1:K
        branch = reshape(series.branch_resistance_Ohm[(9 * (k - 1) + 1):(9 * k)], 3, 3)
        coupling .-= branch
        A[1:3, (3 + 3 * (k - 1) + 1):(3 + 3k)] .= inverse_L * branch
        rows = (3 + 3 * (k - 1) + 1):(3 + 3k)
        A[rows, 1:3] .= poles[k] .* Matrix(1.0I, 3, 3)
        A[rows, rows] .= -poles[k] .* Matrix(1.0I, 3, 3)
    end
    A[1:3, 1:3] .= inverse_L * coupling
    E[1:3, :] .= inverse_L
    return A, E
end

"""
    ladder_line_modes(line, s)

블록 사다리를 주파수 영역에서 풀어 Y₂₁ Y₁₁⁻¹ 고유값을 크기 순으로 돌려준다.
"""
function ladder_line_modes(line, s)
    A, E = series_state_space(line.series)
    G = hcat(Matrix(1.0I, 3, 3), zeros(3, size(A, 1) - 3))
    segment_admittance = G * ((s * I - A) \ E)
    nodes = line.segments + 1
    total = zeros(3 * nodes, 3 * nodes)
    for segment in 1:line.segments
        left = (3 * (segment - 1) + 1):(3 * segment)
        right = left .+ 3
        total[left, left] .+= segment_admittance
        total[right, right] .+= segment_admittance
        total[left, right] .-= segment_admittance
        total[right, left] .-= segment_admittance
    end
    for node in 1:nodes
        share = node == 1 || node == nodes ? 0.5 : 1.0
        block = (3 * (node - 1) + 1):(3 * node)
        total[block, block] .+= inv(2 * share * line.resistance_Ohm * I + inv(s * share .* line.capacitance_F))
    end
    ends = vcat(1:3, (3 * nodes - 2):(3 * nodes))
    inside = setdiff(1:(3 * nodes), ends)
    reduced = total[ends, ends] - total[ends, inside] * (total[inside, inside] \ total[inside, ends])
    return sort(real.(eigvals(reduced[4:6, 1:3] / reduced[1:3, 1:3])); by=value -> -abs(value))
end

function laplace_value(times_s, values, s)
    total = 0.0
    for j in 1:(length(times_s) - 1)
        total += (values[j] * exp(-s * times_s[j]) + values[j + 1] * exp(-s * times_s[j + 1])) / 2 *
                 (times_s[j + 1] - times_s[j])
    end
    return total
end

"""
    record_line_modes(s)

Simscape step_a, step_b, step_c (150 km)에서 Y₁₁(s), Y₂₁(s)를 구해 Y₂₁ Y₁₁⁻¹ 고유값을 크기 순으로.
입력 전압의 Laplace 변환은 경사 (0.1 ms부터 0.1 ms)의 변환이다.
"""
function record_line_modes(s)
    source = (exp(-s * RAMP_START_S) - exp(-s * (RAMP_START_S + RAMP_SPAN_S))) / (RAMP_SPAN_S * s^2)
    Y11 = zeros(3, 3)
    Y21 = zeros(3, 3)
    for (column, label) in enumerate(("a", "b", "c"))
        record = line_record("step_$label")
        for (row, phase) in enumerate(("a", "b", "c"))
            Y11[row, column] = laplace_value(record["t_s"], record["i_$(phase)1_A"], s) / source
            Y21[row, column] = laplace_value(record["t_s"], record["i_$(phase)2_A"], s) / source
        end
    end
    return sort(real.(eigvals(Y21 / Y11)); by=value -> -abs(value))
end

# ---------------------------------------------------------------------------------------------------------------
# 기준해 (계단 사례): 블록 사다리와 같은 모델을 따로 세운다. 마디 전압은 마디 용량 직렬 저항으로 바로 풀린다.

"""
    line_reference_outputs(name, times_s; segments=50)

상태 [구간마다 (i, j_k), 마디마다 용량 전압 w]의 선형 식. 가운데 마디 v = w + R (i_왼쪽 − i_오른쪽), 구동 끝 상
v = u, 접지 끝 v = 0. u는 기록 구간마다 직선이므로 [x; u; u̇]로 늘린 행렬의 지수로 정확히 푼다.
출력: 여섯 단자 전류 (선로로 들어가는 방향) = 끝 1: i_첫구간 + (v − w)/R, 끝 2: −i_끝구간 + (v − w)/R.
"""
function line_reference_outputs(name, times_s; segments=50)
    case = LINE_CASES[name]
    line = OverheadLineFrequencyDependent(; length_km=case.length_km, segments=segments)
    A, E = series_state_space(line.series)
    n = size(A, 1)
    nodes = segments + 1
    count = segments * n + 3 * nodes + 2
    input_index = count - 1
    rate_index = count
    series_index(segment) = ((segment - 1) * n + 1):((segment - 1) * n + 3)
    state_block(segment) = ((segment - 1) * n + 1):(segment * n)
    node_index(node) = (segments * n + 3 * (node - 1) + 1):(segments * n + 3 * node)
    # 마디 전압 = V x (u 칸 포함).
    function node_voltage(node)
        matrix = zeros(3, count)
        if node == 1
            matrix[case.driven, input_index] = 1.0
            return matrix
        elseif node == nodes
            return matrix
        end
        resistance = 2 * line.resistance_Ohm
        for k in 1:3
            matrix[k, node_index(node)[k]] = 1.0
        end
        matrix[:, series_index(node - 1)] .+= resistance .* Matrix(1.0I, 3, 3)
        matrix[:, series_index(node)] .-= resistance .* Matrix(1.0I, 3, 3)
        return matrix
    end
    voltages = [node_voltage(node) for node in 1:nodes]
    M = zeros(count, count)
    for segment in 1:segments
        rows = state_block(segment)
        M[rows, rows] .+= A
        M[rows, :] .+= E * (voltages[segment] - voltages[segment + 1])
    end
    for node in 1:nodes
        share = node == 1 || node == nodes ? 0.5 : 1.0
        resistance = 2 * share * line.resistance_Ohm
        rows = node_index(node)
        inverse_C = inv(share .* line.capacitance_F)
        M[rows, :] .+= inverse_C * (voltages[node] ./ resistance)
        M[rows, rows] .-= inverse_C ./ resistance
    end
    M[input_index, rate_index] = 1.0
    end_resistance = line.resistance_Ohm
    output = zeros(6, count)
    output[1:3, series_index(1)] .+= Matrix(1.0I, 3, 3)
    output[1:3, :] .+= voltages[1] ./ end_resistance
    output[1:3, node_index(1)] .-= Matrix(1.0I, 3, 3) ./ end_resistance
    output[4:6, series_index(segments)] .-= Matrix(1.0I, 3, 3)
    output[4:6, node_index(nodes)] .-= Matrix(1.0I, 3, 3) ./ end_resistance
    ramp_input(t) = clamp((t - RAMP_START_S) / RAMP_SPAN_S, 0.0, 1.0)
    outputs = zeros(6, length(times_s))
    state = zeros(count)
    cached_span = NaN
    propagator = zeros(count, count)
    for j in 2:length(times_s)
        span = times_s[j] - times_s[j - 1]
        if isnan(cached_span) || abs(span - cached_span) > 1e-12 * span
            propagator = exp(M .* span)
            cached_span = span
        end
        state[input_index] = ramp_input(times_s[j - 1])
        state[rate_index] = (ramp_input(times_s[j]) - ramp_input(times_s[j - 1])) / span
        state = propagator * state
        outputs[:, j] = output * state
    end
    return outputs
end

function line_relative_error(values, reference)
    worst = 0.0
    for k in 1:size(reference, 1)
        scale = maximum(abs, reference[k, :])
        worst = max(worst, maximum(abs, values[k, :] .- reference[k, :]) / scale)
    end
    return worst
end

# 크기가 처음으로 level에 닿는 시각 (선형 보간).
function first_time_s(times_s, values, level)
    j = findfirst(value -> abs(value) >= level, values)
    if j === nothing || j == 1
        return NaN
    end
    fraction = (level - abs(values[j - 1])) / (abs(values[j]) - abs(values[j - 1]))
    return times_s[j - 1] + fraction * (times_s[j] - times_s[j - 1])
end

# 마지막 한 주기 (1/60 s)의 실효값 (사다리꼴).
function last_cycle_rms(times_s, values)
    start = times_s[end] - 1 / 60
    keep = findall(t -> t >= start - 1e-12, times_s)
    total = 0.0
    for j in keep[1:(end - 1)]
        total += (values[j]^2 + values[j + 1]^2) / 2 * (times_s[j + 1] - times_s[j])
    end
    return sqrt(total / (times_s[keep[end]] - times_s[keep[1]]))
end

end
