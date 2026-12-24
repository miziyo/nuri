# 작업 312l: DC Cable 시험 모델, 동축 이론, 기준해, Simscape 기록 읽기.
#
# 시험 모델 (PC Simscape 측정 lib_electrical_312k_probe.m의 cable_100km, cable_50km와 같음): 블록 기본값, 심선 c+에
# 이상 전압 원천 (0.1 ms에 0 → 1 kV 계단), 시스와 외장의 네 끝은 접지, 심선 c−와 접지 사이 100 Ω. 10 ms, 5000 걸음.
# 출력: 보내는 끝 심선 전류 i₁ (원천 → c+), 부하 전류 i₂ (c− → 100 Ω) [A].
#
# 세 가지 비교:
# 1. 동축 이론 (Ametani 관 공식, 실수 Laplace 변수 s): 심선 Bessel 식, 시스·외장 관 식, 땅 Saad 식. 블록과 따로 쓴 식이다.
#    블록 껍질 분할의 직렬 임피던스가 이 이론에 수렴하는지 본다. PC가 쓴 이론과 같은 값 (주 모드 −0.76604)을 낸다.
# 2. 기준해: 블록 코드와 따로 세운 같은 사다리 회로 (껍질 인덕턴스는 가우스 적분, 마디 전압은 직렬 저항으로 바로 풀림).
#    선형 상미분 방정식 x' = A x + b u를 행렬 지수로 기록 점마다 정확히 푼다.
# 3. Simscape 기록: 단자 전류를 Laplace 변환해 Y₂₁ Y₁₁⁻¹ 고유값 (전파 모드)과 먼 끝 도착 시각을 구한다.
module ElectricalDCCableFixtures

using LinearAlgebra
using NuriNetwork
using NuriSystem

export CABLE_CASES, cable_case_system, cable_reference_outputs, cable_relative_error, cable_record, record_modes,
       theory_modes, ladder_modes, arrival_time_s

const MU0 = 4pi * 1e-7
const EPS0 = 8.8541878128e-12
const STOP_S = 10e-3
const STEPS = 5000
const STEP_TIME_S = 1e-4
const STEP_V = 1000.0
const LOAD_OHM = 100.0
const CABLE_CASES = Dict("C1" => (length_km=100.0, record="cable_100km"), "C2" => (length_km=50.0, record="cable_50km"))

# 블록 기본 층 바깥 반지름 [m]: 심선, 절연, 시스, 내부 외피, 외장, 서빙.
const RADII = cumsum([0.025, 0.020, 0.003, 0.005, 0.006, 0.005])
const RESISTIVITY = (core=2.1e-8, sheath=2.2e-7, armor=1.8e-7, earth=100.0)
const ARMOR_PERMEABILITY = 10.0
const PERMITTIVITY = (2.5, 2.4, 2.4)

function cable_case_system(name; keywords...)
    network = PhysicalNetwork()
    add_component!(network, "source", ControlledVoltageSource(), "u", "ground")
    add_component!(network, "sending", CurrentSensor(), "u", "c1")
    add_component!(network, "cable", DCCable(; length_km=CABLE_CASES[name].length_km, keywords...), "c1", "ground",
        "ground", "c2", "ground", "ground")
    add_component!(network, "receiving", CurrentSensor(), "c2", "l")
    add_component!(network, "load", Resistor(; resistance_Ohm=LOAD_OHM), "l", "ground")
    system = BlockSystem()
    add_block!(system, "step", Step(STEP_TIME_S, 0.0, STEP_V; zero_crossing=true))
    add_block!(system, "net", NetworkBlock(network))
    connect!(system, ("step", 1), ("net", 1))
    return system
end

# ---------------------------------------------------------------------------------------------------------------
# Simscape 기록.

function cable_record(record)
    lines = readlines(joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_312k_$(record).csv"))
    header = split(lines[1], ',')
    rows = reduce(hcat, [parse.(Float64, split(line, ',')) for line in lines[2:end]])
    return Dict(String(header[k]) => rows[k, :] for k in eachindex(header))
end

# ∫ x(t) e^{−st} dt (사다리꼴).
function laplace_value(times_s, values, s)
    total = 0.0
    for j in 1:(length(times_s) - 1)
        left = values[j] * exp(-s * times_s[j])
        right = values[j + 1] * exp(-s * times_s[j + 1])
        total += (left + right) / 2 * (times_s[j + 1] - times_s[j])
    end
    return total
end

"""
    record_modes(s)

Simscape 탐침 cable_step_c, _s, _a (한 도체 + 끝에 1 V 계단, 나머지 끝 접지)에서 Y₁₁(s), Y₂₁(s)를 구하고
Y₂₁ Y₁₁⁻¹의 고유값을 크기 순으로 돌려준다. 선로라면 고유값은 −sech(γ_k ℓ)이다.
"""
function record_modes(s)
    admittance_11 = zeros(3, 3)
    admittance_21 = zeros(3, 3)
    labels = ("c", "s", "a")
    source = exp(-s * STEP_TIME_S) / s
    for column in 1:3
        record = cable_record("cable_step_$(labels[column])")
        for row in 1:3
            admittance_11[row, column] = laplace_value(record["t_s"], record["i1_$(labels[row])_A"], s) / source
            admittance_21[row, column] = laplace_value(record["t_s"], record["i2_$(labels[row])_A"], s) / source
        end
    end
    return sort(real.(eigvals(admittance_21 / admittance_11)); by=value -> -abs(value))
end

# ---------------------------------------------------------------------------------------------------------------
# 동축 이론 (실수 s). 수정 Bessel 함수는 적분 표현을 사다리꼴로 계산한다 (주기 함수·빠른 감쇠라 지수 수렴).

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

function bessel_k(order, x)
    step = 0.005
    total = 0.0
    for k in 0:8000
        weight = k == 0 ? 0.5 : 1.0
        term = exp(-x * cosh(k * step)) * cosh(order * k * step)
        total += weight * term
        if term < 1e-300
            break
        end
    end
    return total * step
end

# 관 (안 반지름 q, 바깥 r)의 안 표면, 바깥 표면, 상호 임피던스 [Ω/m].
function tube_impedances(s, resistivity, permeability, q, r)
    m = sqrt(s * permeability * MU0 / resistivity)
    determinant = bessel_i(1, m * r) * bessel_k(1, m * q) - bessel_i(1, m * q) * bessel_k(1, m * r)
    inner = resistivity * m / (2pi * q * determinant) *
            (bessel_i(0, m * q) * bessel_k(1, m * r) + bessel_k(0, m * q) * bessel_i(1, m * r))
    outer = resistivity * m / (2pi * r * determinant) *
            (bessel_i(0, m * r) * bessel_k(1, m * q) + bessel_k(0, m * r) * bessel_i(1, m * q))
    mutual = resistivity / (2pi * q * r * determinant)
    return inner, outer, mutual
end

"""
    theory_impedance(s; depth_m=1)

동축 케이블 (심선 c, 시스 s, 외장 a)의 직렬 임피던스 행렬 Z(s) [Ω/m] (대지 귀로). 고리 임피던스

    z₁ = z_c + z_절연 + z_s,안,   z₂ = z_s,밖 + z_외피 + z_a,안,   z₃ = z_a,밖 + z_서빙 + z_땅
    z₁₂ = −z_s,상호,   z₂₃ = −z_a,상호
    z_땅 = (ρ m²/2π)[K₀(m R) + 2 e^{−2hm}/(4 + m² R²)]  (Saad)

에서 Z_cc = z₁ + 2z₁₂ + z₂ + 2z₂₃ + z₃, Z_cs = z₁₂ + z₂ + 2z₂₃ + z₃, Z_ss = z₂ + 2z₂₃ + z₃, Z_ca = Z_sa = z₂₃ + z₃,
Z_aa = z₃.
"""
function theory_impedance(s; depth_m=1.0)
    core_m = sqrt(s * MU0 / RESISTIVITY.core)
    core = RESISTIVITY.core * core_m / (2pi * RADII[1]) * bessel_i(0, core_m * RADII[1]) / bessel_i(1, core_m * RADII[1])
    sheath_inner, sheath_outer, sheath_mutual = tube_impedances(s, RESISTIVITY.sheath, 1.0, RADII[2], RADII[3])
    armor_inner, armor_outer, armor_mutual = tube_impedances(s, RESISTIVITY.armor, ARMOR_PERMEABILITY, RADII[4], RADII[5])
    insulation(inner, outer) = s * MU0 / (2pi) * log(outer / inner)
    earth_m = sqrt(s * MU0 / RESISTIVITY.earth)
    earth = RESISTIVITY.earth * earth_m^2 / (2pi) * (bessel_k(0, earth_m * RADII[6]) +
             2 * exp(-2 * depth_m * earth_m) / (4 + earth_m^2 * RADII[6]^2))
    loop_1 = core + insulation(RADII[1], RADII[2]) + sheath_inner
    loop_2 = sheath_outer + insulation(RADII[3], RADII[4]) + armor_inner
    loop_3 = armor_outer + insulation(RADII[5], RADII[6]) + earth
    mutual_12 = -sheath_mutual
    mutual_23 = -armor_mutual
    return [loop_1+2mutual_12+loop_2+2mutual_23+loop_3 mutual_12+loop_2+2mutual_23+loop_3 mutual_23+loop_3
        mutual_12+loop_2+2mutual_23+loop_3 loop_2+2mutual_23+loop_3 mutual_23+loop_3
        mutual_23+loop_3 mutual_23+loop_3 loop_3]
end

# 대지 기준 용량 행렬 [F/m].
function theory_capacitance()
    layer = [2pi * EPS0 * PERMITTIVITY[1] / log(RADII[2] / RADII[1]),
        2pi * EPS0 * PERMITTIVITY[2] / log(RADII[4] / RADII[3]),
        2pi * EPS0 * PERMITTIVITY[3] / log(RADII[6] / RADII[5])]
    return [layer[1] -layer[1] 0.0; -layer[1] layer[1]+layer[2] -layer[2]; 0.0 -layer[2] layer[2]+layer[3]]
end

"""
    theory_modes(s, length_m)

분포 정수 선로의 Y₂₁ Y₁₁⁻¹ 고유값 −sech(γ_k ℓ) (γ_k² = Z Y의 고유값, Y = s C)를 크기 순으로 돌려준다.
"""
function theory_modes(s, length_m)
    propagation = sqrt.(complex.(eigvals(theory_impedance(s) * (s * theory_capacitance()))))
    return sort(real.(-sech.(propagation .* length_m)); by=value -> -abs(value))
end

# ---------------------------------------------------------------------------------------------------------------
# 블록과 따로 세운 사다리 (같은 모델: 껍질 분할, μ₀/4π 지표면 항, π 사다리, 마디 용량 직렬 저항).

# 층 [a, b]의 껍질. 표면 (outer면 b) 두께 t에서 비 q로 두꺼워지고, 남은 두께가 걸음의 반 이하면 끝 껍질에 합친다.
function layer_edges(a, b, t, q, outer)
    edges = [outer ? b : a]
    step = t
    while true
        candidate = outer ? edges[end] - step : edges[end] + step
        if (outer ? candidate - a : b - candidate) <= step / 2
            break
        end
        push!(edges, candidate)
        step *= q
    end
    push!(edges, outer ? a : b)
    return outer ? reverse(edges) : edges
end

function reference_shells(; shell_thickness_m=1e-3, shell_growth=2.0, earth_shells=6, earth_radius_m=3000.0)
    shells = Tuple{Float64, Float64, Int, Float64}[]
    core = layer_edges(0.0, RADII[1], shell_thickness_m, shell_growth, true)
    for k in 1:(length(core) - 1)
        push!(shells, (core[k], core[k + 1], 1, RESISTIVITY.core))
    end
    for (inner, outer, index, resistivity) in ((RADII[2], RADII[3], 2, RESISTIVITY.sheath),
            (RADII[4], RADII[5], 3, RESISTIVITY.armor))
        middle = (inner + outer) / 2
        edges = vcat(layer_edges(inner, middle, shell_thickness_m, shell_growth, false),
            layer_edges(middle, outer, shell_thickness_m, shell_growth, true)[2:end])
        for k in 1:(length(edges) - 1)
            push!(shells, (edges[k], edges[k + 1], index, resistivity))
        end
    end
    earth = exp.(range(log(RADII[6]), log(earth_radius_m); length=earth_shells + 1))
    for k in 1:earth_shells
        push!(shells, (earth[k], earth[k + 1], 0, RESISTIVITY.earth))
    end
    return shells, earth_radius_m
end

function gauss_nodes(count)
    jacobi = SymTridiagonal(zeros(count), [k / sqrt(4k^2 - 1) for k in 1:(count - 1)])
    decomposition = eigen(jacobi)
    return decomposition.values, 2 .* decomposition.vectors[1, :] .^ 2
end

# 껍질 R [Ω/m], L [H/m]. L_pq = ∫ μ f_p f_q/(2π r) dr를 가우스 적분 (로그 변수)으로 계산한다.
function reference_shell_matrices(shells, earth_radius_m)
    n = length(shells)
    fraction(p, r) = r <= shells[p][1] ? 0.0 : r >= shells[p][2] ? 1.0 :
                     (r^2 - shells[p][1]^2) / (shells[p][2]^2 - shells[p][1]^2)
    permeability(r) = RADII[4] < r < RADII[5] ? ARMOR_PERMEABILITY * MU0 : MU0
    breaks = sort(unique(vcat([shell[1] for shell in shells], [shell[2] for shell in shells], RADII)))
    nodes, weights = gauss_nodes(12)
    inductance = zeros(n, n)
    for k in 1:(length(breaks) - 1)
        lower = breaks[k]
        upper = breaks[k + 1]
        if upper > earth_radius_m
            break
        end
        for (node, weight) in zip(nodes, weights)
            if lower == 0
                r = upper * (1 + node) / 2
                factor = upper / 2 * weight / r
            else
                u = (log(lower) + log(upper)) / 2 + (log(upper) - log(lower)) / 2 * node
                r = exp(u)
                factor = (log(upper) - log(lower)) / 2 * weight
            end
            values = [fraction(p, r) for p in 1:n]
            inductance .+= factor * permeability(r) / (2pi) .* (values * values')
        end
    end
    for p in 1:n, q in 1:n
        if shells[p][3] != 0 && shells[q][3] != 0
            inductance[p, q] += MU0 / (4pi)
        end
    end
    resistance = [shell[4] / (pi * (shell[2]^2 - shell[1]^2)) for shell in shells]
    return resistance, inductance
end

# 구간 직렬 상태식 dy/dt = A y + E Δv, 단자 전류 i = G y (y = 마지막 땅 껍질을 뺀 껍질 전류).
function reference_segment(segment_m; keywords...)
    shells, earth_radius = reference_shells(; keywords...)
    resistance, inductance = reference_shell_matrices(shells, earth_radius)
    n = length(shells)
    T = vcat(Matrix(1.0I, n - 1, n - 1), -ones(1, n - 1))
    grouping = zeros(3, n)
    for p in 1:n
        if shells[p][3] != 0
            grouping[shells[p][3], p] = 1.0
        end
    end
    reduced_L = segment_m .* (T' * inductance * T)
    reduced_R = segment_m .* (T' * Diagonal(resistance) * T)
    A = -(reduced_L \ reduced_R)
    E = reduced_L \ (T' * grouping')
    G = grouping * T
    return A, E, G
end

"""
    ladder_modes(cable, s, length_m)

블록 `DCCable`의 사다리 (구간 직렬 상태식, 마디 용량)를 주파수 영역에서 풀어 Y₂₁ Y₁₁⁻¹ 고유값을 돌려준다. 블록 필드를
그대로 쓰므로 블록이 낸 모델 자체의 전파 모드다 (구간 수에 따른 집중 정수 오차 포함).
"""
function ladder_modes(cable, s)
    series = cable.series
    n = series.shells - 1
    A = reshape(series.state_matrix, n, n)
    E = reshape(series.drop_matrix, n, 3)
    G = zeros(3, n)
    for j in 1:n
        if series.conductor[j] != 0
            G[series.conductor[j], j] = 1.0
        end
    end
    segment_admittance = G * ((s * I - A) \ E)
    nodes = cable.segments + 1
    total = zeros(3 * nodes, 3 * nodes)
    for segment in 1:cable.segments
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
        resistance = 2 * share * cable.resistance_Ohm
        total[block, block] .+= inv(resistance * I + inv(s * share .* cable.capacitance_F))
    end
    ends = vcat(1:3, (3 * nodes - 2):(3 * nodes))
    inside = setdiff(1:(3 * nodes), ends)
    reduced = total[ends, ends] - total[ends, inside] * (total[inside, inside] \ total[inside, ends])
    # 단자 전류는 케이블로 들어가는 방향이다. Y₂₁은 끝 2로 들어가는 전류.
    return sort(real.(eigvals(reduced[4:6, 1:3] / reduced[1:3, 1:3])); by=value -> -abs(value))
end

"""
    cable_reference_outputs(name, times_s; segments=100, parasitic_series_resistance_Ohm=1e-3)

시험 회로의 기준해 (i₁, i₂). 마디 k의 전압은 마디 용량 전압 w_k와 직렬 저항 R_k로 바로 풀린다:
가운데 마디 v = w + R (왼쪽 구간 전류 − 오른쪽 구간 전류), 원천 끝 심선 v = u, 접지 끝 v = 0,
부하 끝 심선 v = (i_왼쪽 + w/R)/(1/R + 1/R_L). 상태 [y (구간마다), w (마디마다)]의 선형 식 x' = M x + b u를
행렬 지수로 기록 점마다 푼다.
"""
function cable_reference_outputs(name, times_s; segments=100, parasitic_series_resistance_Ohm=1e-3, keywords...)
    length_m = CABLE_CASES[name].length_km * 1e3
    A, E, G = reference_segment(length_m / segments; keywords...)
    n = size(A, 1)
    capacitance = (length_m / segments) .* theory_capacitance()
    nodes = segments + 1
    count = segments * n + 3 * nodes
    series_index(segment) = ((segment - 1) * n + 1):(segment * n)
    node_index(node) = (segments * n + 3 * (node - 1) + 1):(segments * n + 3 * node)
    # 마디 전압 = V x + c u (3 × count, 3).
    function node_voltage(node)
        share = node == 1 || node == nodes ? 0.5 : 1.0
        resistance = 2 * share * parasitic_series_resistance_Ohm
        matrix = zeros(3, count)
        source = zeros(3)
        if node == 1
            source[1] = 1.0
            return matrix, source
        end
        if node == nodes
            # 심선만 부하로 풀린다. 시스, 외장은 접지 (0).
            denominator = 1 / resistance + 1 / LOAD_OHM
            matrix[1, series_index(segments)] .+= G[1, :] ./ denominator
            matrix[1, node_index(node)[1]] += 1 / (resistance * denominator)
            return matrix, source
        end
        for k in 1:3
            matrix[k, node_index(node)[k]] = 1.0
        end
        matrix[:, series_index(node - 1)] .+= resistance .* G
        matrix[:, series_index(node)] .-= resistance .* G
        return matrix, source
    end
    voltages = [node_voltage(node) for node in 1:nodes]
    M = zeros(count, count)
    b = zeros(count)
    for segment in 1:segments
        rows = series_index(segment)
        M[rows, rows] .+= A
        drop_matrix = voltages[segment][1] - voltages[segment + 1][1]
        drop_source = voltages[segment][2] - voltages[segment + 1][2]
        M[rows, :] .+= E * drop_matrix
        b[rows] .+= E * drop_source
    end
    for node in 1:nodes
        share = node == 1 || node == nodes ? 0.5 : 1.0
        resistance = 2 * share * parasitic_series_resistance_Ohm
        rows = node_index(node)
        # C dw/dt = (v − w)/R.
        inverse_C = inv(share .* capacitance)
        M[rows, :] .+= inverse_C * (voltages[node][1] ./ resistance)
        M[rows, rows] .-= inverse_C ./ resistance
        b[rows] .+= inverse_C * (voltages[node][2] ./ resistance)
    end
    # 출력: i₁ = 원천에서 c+로 들어가는 전류 = 끝 마디 1 용량 전류 + 첫 구간 심선 전류,
    # i₂ = 부하 전류 = v_c(끝)/R_L.
    first_resistance = parasitic_series_resistance_Ohm
    sending = zeros(count)
    sending[series_index(1)] .+= G[1, :]
    sending_source = 1 / first_resistance
    sending[node_index(1)[1]] -= 1 / first_resistance
    receiving = voltages[nodes][1][1, :] ./ LOAD_OHM
    outputs = zeros(2, length(times_s))
    state = zeros(count)
    # 기록 간격이 같으면 e^{Mh}와 M⁻¹ (e^{Mh} − I) b를 다시 쓴다.
    cached_span = NaN
    propagator = zeros(count, count)
    forcing = zeros(count)
    for j in 2:length(times_s)
        span = times_s[j] - times_s[j - 1]
        u = times_s[j - 1] >= STEP_TIME_S - 1e-15 ? STEP_V : 0.0
        if isnan(cached_span) || abs(span - cached_span) > 1e-12 * span
            propagator = exp(M .* span)
            forcing = M \ ((propagator - I) * b)
            cached_span = span
        end
        # x(t+h) = e^{Mh} x + M⁻¹ (e^{Mh} − I) b u.
        state = propagator * state + forcing .* u
        u_now = times_s[j] >= STEP_TIME_S - 1e-15 ? STEP_V : 0.0
        outputs[1, j] = dot(sending, state) + sending_source * u_now
        outputs[2, j] = dot(receiving, state)
    end
    return outputs
end

# 출력마다 최대 크기로 나눈 최대 오차.
function cable_relative_error(values, reference)
    worst = 0.0
    for k in 1:size(reference, 1)
        scale = maximum(abs, reference[k, :])
        worst = max(worst, maximum(abs, values[k, :] .- reference[k, :]) / scale)
    end
    return worst
end

"""
    arrival_time_s(times_s, current_A, level_A)

전류 크기가 처음으로 `level_A`에 닿는 시각 (선형 보간).
"""
function arrival_time_s(times_s, current_A, level_A)
    j = findfirst(value -> abs(value) >= level_A, current_A)
    if j === nothing || j == 1
        return NaN
    end
    fraction = (level_A - abs(current_A[j - 1])) / (abs(current_A[j]) - abs(current_A[j - 1]))
    return times_s[j - 1] + fraction * (times_s[j] - times_s[j - 1])
end

end
