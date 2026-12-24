# 작업 312n: Frequency-Dependent Overhead Line (Three-Phase).
#
# 식 출처: 가공선의 물리 이론 (도체 내부 임피던스 Bessel 식, 거울 상, Carson 땅 귀로 적분, 전위 계수). 블록 원본은
# 열지 않았다. 매개변수 이름과 기본값은 PC Simscape 측정 (docs/problems/312n-pc-probe.md)에서 읽었다. Simscape 블록이
# 쓰는 근사 식은 찾지 못했다 (전파 모드가 이 이론과 1.3 % 안). 그래서 Simscape와는 도착 시각, 전파 모드, 60 Hz 부하 값만
# 비교한다 (코디네이터의 DC Cable 결정과 같은 원칙).

"""
    ee_overhead_internal_impedance(s, radius_m, resistivity_Ohm_m)

둥근 도체의 내부 임피던스 [Ω/m] (실수 Laplace 변수 s): z = ρ m/(2π r) · I₀(m r)/I₁(m r), m = √(s μ₀/ρ).
"""
function ee_overhead_internal_impedance(s, radius_m, resistivity_Ohm_m)
    m = sqrt(s * EE_CABLE_MU0 / resistivity_Ohm_m)
    x = m * radius_m
    if x < 1e-3
        # 작은 x: I₀/I₁ ≈ 2/x (1 + x²/8) → z ≈ R_dc (1 + x²/8).
        return resistivity_Ohm_m / (pi * radius_m^2) * (1 + x^2 / 8)
    end
    return resistivity_Ohm_m * m / (2pi * radius_m) * ee_modified_bessel_i(0, x) / ee_modified_bessel_i(1, x)
end

# I_ν(x) = (1/π) ∫₀^π e^{x cos θ} cos νθ dθ. 주기 함수라 사다리꼴 적분이 지수로 수렴한다.
function ee_modified_bessel_i(order, x)
    count = 400
    step = pi / count
    total = 0.0
    for k in 0:count
        weight = k == 0 || k == count ? 0.5 : 1.0
        total += weight * exp(x * cos(k * step)) * cos(order * k * step)
    end
    return total * step / pi
end

"""
    ee_carson_correction(s, height_sum_m, horizontal_m, earth_resistivity_Ohm_m)

Carson 땅 귀로 항 [Ω/m]: (s μ₀/π) ∫₀^∞ e^{−H λ} cos(x λ)/(λ + √(λ² + m²)) dλ, m² = s μ₀/ρ_e, H = h_i + h_j.
λ = e^u로 바꿔 사다리꼴로 적분한다.
"""
function ee_carson_correction(s, height_sum_m, horizontal_m, earth_resistivity_Ohm_m)
    m_squared = s * EE_CABLE_MU0 / earth_resistivity_Ohm_m
    lower = -25.0
    upper = log(60 / height_sum_m)
    count = 4000
    step = (upper - lower) / count
    total = 0.0
    for k in 0:count
        weight = k == 0 || k == count ? 0.5 : 1.0
        lambda = exp(lower + k * step)
        total += weight * lambda * exp(-height_sum_m * lambda) * cos(horizontal_m * lambda) /
                 (lambda + sqrt(lambda^2 + m_squared))
    end
    return s * EE_CABLE_MU0 / pi * total * step
end

"""
    ee_overhead_impedance(s, x_m, heights_m, radius_m, conductor_resistivity, earth_resistivity)

가공선 직렬 임피던스 행렬 Z(s) [Ω/m] (3 × 3, 열 우선 벡터):

    Z_ii = z_int + (s μ₀/2π) ln(2h_i/r) + Carson(2h_i, 0)
    Z_ij = (s μ₀/2π) ln(D_ij/d_ij) + Carson(h_i + h_j, x_i − x_j)

D_ij는 거울 상까지, d_ij는 도체 사이 거리다.
"""
function ee_overhead_impedance(s, x_m, heights_m, radius_m, conductor_resistivity, earth_resistivity)
    impedance = zeros(9)
    for i in 1:3, j in 1:3
        if i == j
            value = ee_overhead_internal_impedance(s, radius_m, conductor_resistivity) +
                    s * EE_CABLE_MU0 / (2pi) * log(2 * heights_m[i] / radius_m) +
                    ee_carson_correction(s, 2 * heights_m[i], 0.0, earth_resistivity)
        else
            direct_m = hypot(x_m[i] - x_m[j], heights_m[i] - heights_m[j])
            image_m = hypot(x_m[i] - x_m[j], heights_m[i] + heights_m[j])
            value = s * EE_CABLE_MU0 / (2pi) * log(image_m / direct_m) +
                    ee_carson_correction(s, heights_m[i] + heights_m[j], x_m[i] - x_m[j], earth_resistivity)
        end
        impedance[(j - 1) * 3 + i] = value
    end
    return impedance
end

# Householder QR로 최소 제곱 해 min ‖A c − y‖ (A는 rows × columns, 열 우선 행렬).
function ee_least_squares(A::Matrix{Float64}, y::Vector{Float64})
    rows, columns = size(A)
    work = copy(A)
    rhs = copy(y)
    for k in 1:columns
        norm_value = sqrt(sum(abs2, work[k:rows, k]))
        if norm_value == 0
            throw(ArgumentError("least squares matrix is rank deficient"))
        end
        alpha = work[k, k] > 0 ? -norm_value : norm_value
        reflector = work[k:rows, k]
        reflector[1] -= alpha
        scale = sum(abs2, reflector)
        for j in k:columns
            projection = 2 * sum(reflector .* work[k:rows, j]) / scale
            work[k:rows, j] .-= projection .* reflector
        end
        projection = 2 * sum(reflector .* rhs[k:rows]) / scale
        rhs[k:rows] .-= projection .* reflector
    end
    solution = zeros(columns)
    for k in columns:-1:1
        value = rhs[k]
        for j in (k + 1):columns
            value -= work[k, j] * solution[j]
        end
        solution[k] = value / work[k, k]
    end
    return solution
end

# 3 × 3 대칭 행렬의 음의 고유값을 0으로 자른다 (Jacobi 회전). 행렬은 열 우선 벡터 9개.
function ee_clip_symmetric_3(matrix::Vector{Float64})
    a = reshape(copy(matrix), 3, 3)
    vectors = [1.0 0.0 0.0; 0.0 1.0 0.0; 0.0 0.0 1.0]
    for sweep in 1:50
        off = abs(a[1, 2]) + abs(a[1, 3]) + abs(a[2, 3])
        if off <= 1e-15 * (abs(a[1, 1]) + abs(a[2, 2]) + abs(a[3, 3]))
            break
        end
        for (p, q) in ((1, 2), (1, 3), (2, 3))
            if a[p, q] == 0
                continue
            end
            theta = (a[q, q] - a[p, p]) / (2 * a[p, q])
            t = sign(theta) / (abs(theta) + sqrt(theta^2 + 1))
            if theta == 0
                t = 1.0
            end
            c = 1 / sqrt(t^2 + 1)
            s = t * c
            rotation = [1.0 0.0 0.0; 0.0 1.0 0.0; 0.0 0.0 1.0]
            rotation[p, p] = c
            rotation[q, q] = c
            rotation[p, q] = s
            rotation[q, p] = -s
            a = rotation' * a * rotation
            vectors = vectors * rotation
        end
    end
    values = [max(a[k, k], 0.0) for k in 1:3]
    clipped = vectors * [values[1] 0.0 0.0; 0.0 values[2] 0.0; 0.0 0.0 values[3]] * vectors'
    return vec(clipped)
end

"""
    EEFosterLineSeries

선로 구간의 직렬 가지다. 포트 (a1, b1, c1, a2, b2, c2), 귀로는 대지 (기준 마디). 임피던스를 RL 형태로 맞춘다:

    Z(s) = R₀ + s L∞ + Σ_k s a_k M_k/(s + a_k)   (M_k ≥ 0)

상태는 직렬 전류 i (3)와 극마다 j_k (3):

    L∞ di/dt = Δv − R₀ i − Σ_k a_k M_k (i − j_k),   dj_k/dt = a_k (i − j_k)

이면 j_k = a_k/(s + a_k) i이고 위의 Z(s)가 된다.
"""
struct EEFosterLineSeries <: Component
    resistance_Ohm::Float64
    inverse_inductance_1_H::Vector{Float64}
    poles_1_s::Vector{Float64}
    # 극마다 a_k M_k [Ω] (3 × 3 열 우선, 이어 붙임).
    branch_resistance_Ohm::Vector{Float64}
end

port_domains(::EEFosterLineSeries) = ntuple(_ -> Electrical, 6)
component_states(component::EEFosterLineSeries) = 3 + 3 * length(component.poles_1_s)
initial_states(component::EEFosterLineSeries) = zeros(component_states(component))

@inline function evaluate!(residual, jacobian, component::EEFosterLineSeries, view, point, mode)
    for k in 1:3
        current_A = state(point, view, k)
        add_flow!(residual, view, k, current_A)
        add_flow!(residual, view, k + 3, -current_A)
    end
    return nothing
end

@inline function state_derivatives!(dx, component::EEFosterLineSeries, view, point, mode)
    drops = (across(point, view, 1) - across(point, view, 4) - component.resistance_Ohm * state(point, view, 1),
        across(point, view, 2) - across(point, view, 5) - component.resistance_Ohm * state(point, view, 2),
        across(point, view, 3) - across(point, view, 6) - component.resistance_Ohm * state(point, view, 3))
    drop_1, drop_2, drop_3 = drops
    for pole in eachindex(component.poles_1_s)
        offset = 3 + 3 * (pole - 1)
        base = 9 * (pole - 1)
        difference_1 = state(point, view, 1) - state(point, view, offset + 1)
        difference_2 = state(point, view, 2) - state(point, view, offset + 2)
        difference_3 = state(point, view, 3) - state(point, view, offset + 3)
        drop_1 -= component.branch_resistance_Ohm[base + 1] * difference_1 +
                  component.branch_resistance_Ohm[base + 4] * difference_2 +
                  component.branch_resistance_Ohm[base + 7] * difference_3
        drop_2 -= component.branch_resistance_Ohm[base + 2] * difference_1 +
                  component.branch_resistance_Ohm[base + 5] * difference_2 +
                  component.branch_resistance_Ohm[base + 8] * difference_3
        drop_3 -= component.branch_resistance_Ohm[base + 3] * difference_1 +
                  component.branch_resistance_Ohm[base + 6] * difference_2 +
                  component.branch_resistance_Ohm[base + 9] * difference_3
        pole_value = component.poles_1_s[pole]
        dx[view.states[offset + 1]] = pole_value * difference_1
        dx[view.states[offset + 2]] = pole_value * difference_2
        dx[view.states[offset + 3]] = pole_value * difference_3
    end
    inverse = component.inverse_inductance_1_H
    dx[view.states[1]] = inverse[1] * drop_1 + inverse[4] * drop_2 + inverse[7] * drop_3
    dx[view.states[2]] = inverse[2] * drop_1 + inverse[5] * drop_2 + inverse[8] * drop_3
    dx[view.states[3]] = inverse[3] * drop_1 + inverse[6] * drop_2 + inverse[9] * drop_3
    return nothing
end

"""
    OverheadLineFrequencyDependent(; length_km=150, x_m=(-6, 0, 6), heights_m=(16, 26, 16), radius_m=0.017,
        conductor_resistivity_Ohm_m=2.7e-8, earth_resistivity_Ohm_m=100, segments=50, poles=8,
        lowest_pole_1_s=1, highest_pole_1_s=1e7, parasitic_series_resistance_Ohm=1e-3)

Frequency-Dependent Overhead Line (Three-Phase) (Expanded ports, 접지 단자 숨김)이다. 포트 (a1, b1, c1, a2, b2, c2).

- 직렬 임피던스 Z(s): `ee_overhead_impedance` (표피 효과, 거울 상, Carson 땅 귀로).
- 병렬: 전위 계수 P_ii = ln(2h_i/r)/(2π ε₀), P_ij = ln(D_ij/d_ij)/(2π ε₀), 용량 C = P⁻¹ (대지 기준).
- 시간 영역: Z(s)를 실수 s 80점 (10⁰~10⁷ 1/s, 로그 간격)에서 R₀ = ρ/(π r²)와 극 `poles`개 (`lowest_pole_1_s`~
  `highest_pole_1_s` 로그 간격)의 RL 꼴 (`EEFosterLineSeries`)로 맞춘다 (원소마다 상대 가중 최소 제곱, M_k의 음의
  고유값은 0으로 잘라 수동성 유지). 길이 방향은 π 사다리 `segments`개, 마디 용량은 기생 직렬 저항과 직렬이다.
"""
struct OverheadLineFrequencyDependent <: CompositeComponent
    segments::Int
    series::EEFosterLineSeries
    capacitance_F::Matrix{Float64}
    resistance_Ohm::Float64
end

function OverheadLineFrequencyDependent(; length_km=150, x_m=(-6, 0, 6), heights_m=(16, 26, 16), radius_m=0.017,
        conductor_resistivity_Ohm_m=2.7e-8, earth_resistivity_Ohm_m=100, segments=50, poles=8,
        lowest_pole_1_s=1, highest_pole_1_s=1e7, parasitic_series_resistance_Ohm=1e-3)
    if length(x_m) != 3 || length(heights_m) != 3
        throw(ArgumentError("x_m and heights_m need three values"))
    end
    positions = [finite_electrical_parameter(value, :x_m) for value in x_m]
    heights = [ee_positive_parameter(value, :heights_m) for value in heights_m]
    radius = ee_positive_parameter(radius_m, :radius_m)
    conductor_resistivity = ee_positive_parameter(conductor_resistivity_Ohm_m, :conductor_resistivity_Ohm_m)
    earth_resistivity = ee_positive_parameter(earth_resistivity_Ohm_m, :earth_resistivity_Ohm_m)
    for i in 1:3
        if heights[i] <= radius
            throw(ArgumentError("conductor heights must exceed the radius"))
        end
        for j in (i + 1):3
            if hypot(positions[i] - positions[j], heights[i] - heights[j]) <= 2 * radius
                throw(ArgumentError("conductors must not touch"))
            end
        end
    end
    count = Int(ee_positive_parameter(segments, :segments))
    pole_count = Int(ee_positive_parameter(poles, :poles))
    lowest = ee_positive_parameter(lowest_pole_1_s, :lowest_pole_1_s)
    highest = ee_positive_parameter(highest_pole_1_s, :highest_pole_1_s)
    if highest <= lowest
        throw(ArgumentError("highest_pole_1_s must exceed lowest_pole_1_s"))
    end
    pole_values = pole_count == 1 ? [sqrt(lowest * highest)] :
                  [exp(log(lowest) + (log(highest) - log(lowest)) * (k - 1) / (pole_count - 1)) for k in 1:pole_count]
    # 맞춤: H(s) = (Z(s) − R₀)/s = L∞ + Σ M_k a_k/(s + a_k).
    dc_Ohm = conductor_resistivity / (pi * radius^2)
    samples = [exp(log(1.0) + log(1e7) * (k - 1) / 79) for k in 1:80]
    targets = [ee_overhead_impedance(s, positions, heights, radius, conductor_resistivity, earth_resistivity)
               for s in samples]
    design = zeros(length(samples), pole_count + 1)
    for (row, s) in enumerate(samples)
        design[row, 1] = 1.0
        for k in 1:pole_count
            design[row, k + 1] = pole_values[k] / (s + pole_values[k])
        end
    end
    inductance = zeros(9)
    branches = [zeros(9) for _ in 1:pole_count]
    for i in 1:3, j in i:3
        index = (j - 1) * 3 + i
        mirror = (i - 1) * 3 + j
        weights = [samples[row] / abs(targets[row][1] - dc_Ohm) for row in eachindex(samples)]
        values = [(targets[row][index] - (i == j ? dc_Ohm : 0.0)) / samples[row] * weights[row]
                  for row in eachindex(samples)]
        coefficients = ee_least_squares(design .* weights, values)
        inductance[index] = coefficients[1]
        inductance[mirror] = coefficients[1]
        for k in 1:pole_count
            branches[k][index] = coefficients[k + 1]
            branches[k][mirror] = coefficients[k + 1]
        end
    end
    segment_m = ee_positive_parameter(length_km, :length_km) * 1e3 / count
    branch_resistance = Float64[]
    for k in 1:pole_count
        append!(branch_resistance, segment_m * pole_values[k] .* ee_clip_symmetric_3(branches[k]))
    end
    series = EEFosterLineSeries(dc_Ohm * segment_m, ee_symmetric_inverse(segment_m .* inductance, 3), pole_values,
        branch_resistance)
    potential = zeros(9)
    for i in 1:3, j in 1:3
        if i == j
            value = log(2 * heights[i] / radius)
        else
            value = log(hypot(positions[i] - positions[j], heights[i] + heights[j]) /
                        hypot(positions[i] - positions[j], heights[i] - heights[j]))
        end
        potential[(j - 1) * 3 + i] = value / (2pi * EE_CABLE_EPS0)
    end
    capacitance = segment_m .* reshape(ee_symmetric_inverse(potential, 3), 3, 3)
    return OverheadLineFrequencyDependent(count, series, capacitance,
        ee_positive_parameter(parasitic_series_resistance_Ohm, :parasitic_series_resistance_Ohm))
end

composite_port_domains(::OverheadLineFrequencyDependent) = ntuple(_ -> Electrical, 6)

function ee_overhead_node(line::OverheadLineFrequencyDependent, node, phase)
    if node == 0
        return phase
    elseif node == line.segments
        return phase + 3
    end
    return "node_$(node)_$(phase)"
end

function composite_parts(line::OverheadLineFrequencyDependent)
    parts = Tuple{String, Component, Tuple}[]
    for segment in 1:line.segments
        left = ntuple(k -> ee_overhead_node(line, segment - 1, k), 3)
        right = ntuple(k -> ee_overhead_node(line, segment, k), 3)
        push!(parts, ("series_$segment", line.series, (left..., right...)))
    end
    for node in 0:line.segments
        share = node == 0 || node == line.segments ? 0.5 : 1.0
        phases = ntuple(k -> ee_overhead_node(line, node, k), 3)
        push!(parts, ("shunt_$node", ee_transmission_line_shunt(share .* line.capacitance_F,
            2 * share * line.resistance_Ohm), (phases..., "earth")))
    end
    push!(parts, ("earth", ElectricalReference(), ("earth",)))
    return parts
end
