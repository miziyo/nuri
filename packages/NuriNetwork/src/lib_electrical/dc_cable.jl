# 작업 312l: DC Cable (단극, 케이블 하나).
#
# 식 출처: 동축 케이블의 물리 이론 (Ametani 관 공식과 같은 극한). MathWorks 문서는 Dommel EMTP 식으로 직렬 임피던스와
# 병렬 어드미턴스를 구한다고만 적는다. 블록 원본 (.sscp)은 열지 않았다. 매개변수 기본값은 MathWorks 문서 값이다.
# Simscape 블록의 단자 어드미턴스는 비대칭·비수동적이라 따라 만들지 않는다 (docs/problems/312k-pc-probe.md 4절,
# 코디네이터 결정 2026-12-24). 도착 시각과 주 전파 모드만 Simscape와 비교한다.

const EE_CABLE_MU0 = 4pi * 1e-7
const EE_CABLE_EPS0 = 8.8541878128e-12

"""
    EECableSeries

케이블 구간 하나의 직렬 임피던스다. 포트 (c1, s1, a1, c2, s2, a2). 도체 (심선 c, 시스 s, 외장 a)와 땅을 얇은 동심
껍질로 나눈다. 껍질 p에는 고른 전류 x_p가 흐르고

    R x + L dx/dt = Bᵀ Δv + 1 λ,   Σ x = 0 (땅 껍질이 도체 전류를 되돌린다)

이다. Δv_k = v_k1 − v_k2, B는 껍질을 도체에 묶는 3 × n 행렬 (땅 껍질은 0), λ는 제약 힘이다. y = x_1..x_{n−1}
(x_n = −Σ y)로 λ를 없앤 식 dy/dt = L_y⁻¹ (B_yᵀ Δv − R_y y) = A y + E Δv를 상태로 쓴다.
단자 전류 i_k = Σ_{p ∈ k} x_p.
"""
struct EECableSeries <: Component
    shells::Int
    # A = −L_y⁻¹ R_y ((n−1) × (n−1)), E = L_y⁻¹ B_yᵀ ((n−1) × 3), 열 우선.
    state_matrix::Vector{Float64}
    drop_matrix::Vector{Float64}
    # y 성분 j의 도체 번호 (1~3) 또는 0 (땅). 마지막 땅 껍질은 y에 없다.
    conductor::Vector{Int}
end

port_domains(::EECableSeries) = ntuple(_ -> Electrical, 6)
component_states(component::EECableSeries) = component.shells - 1
initial_states(component::EECableSeries) = zeros(component.shells - 1)

@inline function evaluate!(residual, jacobian, component::EECableSeries, view, point, mode)
    for k in 1:3
        current_A = 0.0
        for j in eachindex(component.conductor)
            if component.conductor[j] == k
                current_A += state(point, view, j)
            end
        end
        add_flow!(residual, view, k, current_A)
        add_flow!(residual, view, k + 3, -current_A)
    end
    return nothing
end

@inline function state_derivatives!(dx, component::EECableSeries, view, point, mode)
    n = component.shells - 1
    drop_1 = across(point, view, 1) - across(point, view, 4)
    drop_2 = across(point, view, 2) - across(point, view, 5)
    drop_3 = across(point, view, 3) - across(point, view, 6)
    for row in 1:n
        # E Δv
        rate = component.drop_matrix[row] * drop_1 + component.drop_matrix[n + row] * drop_2 +
               component.drop_matrix[2n + row] * drop_3
        # A y
        for column in 1:n
            rate += component.state_matrix[(column - 1) * n + row] * state(point, view, column)
        end
        dx[view.states[row]] = rate
    end
    return nothing
end

"""
    DCCable(; length_km=100, earth_resistivity_Ohm_m=100, core_resistivity_Ohm_m=2.1e-8, core_permeability=1,
        insulation_permeability=1, insulation_permittivity=2.5, sheath_resistivity_Ohm_m=2.2e-7, sheath_permeability=1,
        inner_jacket_permeability=1, inner_jacket_permittivity=2.4, armor_resistivity_Ohm_m=1.8e-7, armor_permeability=10,
        serving_permeability=1, serving_permittivity=2.4, core_thickness_m=0.025, insulation_thickness_m=0.020,
        sheath_thickness_m=0.003, inner_jacket_thickness_m=0.005, armor_thickness_m=0.006, serving_thickness_m=0.005,
        segments=100, shell_thickness_m=1e-3, shell_growth=2, earth_shells=6, earth_radius_m=3000,
        parasitic_series_resistance_Ohm=1e-3)

DC Cable (Configuration = Single cable)이다. 포트 (c+, s+, a+, c−, s−, a−) (심선, 시스, 외장). 대지가 기준이다.

물리 모델 (단위 길이당):
- 직렬: `EECableSeries`. 껍질 p, q 사이 인덕턴스는 자기 에너지에서 L_pq = ∫ μ(r) f_p(r) f_q(r)/(2π r) dr
  (f_p = 반지름 r 안에 든 껍질 p 전류의 비율)이고 저항은 R_p = ρ/(π(b² − a²))다. 껍질이 얇아지면 표피 효과가 있는
  관 공식 (Bessel 함수)으로 수렴한다. 도체 껍질은 표면에서 `shell_thickness_m`으로 시작해 안쪽으로 `shell_growth`배씩
  두꺼워진다 (관은 양쪽 표면에서). 땅은 케이블 바깥 반지름부터 `earth_radius_m`까지 로그 간격 껍질 `earth_shells`개다
  (지표면 없는 동심 대지 = Saad 식의 K₀ 항). Saad 식의 지표면 항 (sμ₀/2π)·2e^{−2hm}/(4 + m²r²)는 h ≪ 땅 표피 깊이에서
  μ₀/(4π) 인덕턴스이므로 모든 도체 껍질 쌍에 더한다 (깊이 매개변수는 없다).
- 병렬: 절연·내부 외피·서빙 층 용량 C_i = 2π ε₀ ε_r/ln(r_out/r_in) (심선–시스, 시스–외장, 외장–대지). 유전 손실 없음.
- 길이 방향: 구간 `segments`개의 π 사다리. 마디 용량은 기생 직렬 저항 `parasitic_series_resistance_Ohm`과 직렬이다
  (가운데 마디 2R, 끝 마디 R). 기본 1e-3 Ω: 1e-6 Ω이면 구간 100개에서 이상 원천 계단 직후 BDF 걸음이 너무 작아진다.
  100 km, 100구간에서 주 전파 모드는 연속 이론과 s = 1000 1/s에서 0.08 %, 10000 1/s에서 1.2 % 다르다.

양극 (Double cable)은 없다.
"""
struct DCCable <: CompositeComponent
    segments::Int
    series::EECableSeries
    # 구간 하나의 대지 기준 용량 행렬 (3 × 3).
    capacitance_F::Matrix{Float64}
    resistance_Ohm::Float64
end

# 층 [a, b]를 표면 쪽 두께 t에서 비 q로 두꺼워지는 껍질로 나눈다 (outer = true면 b 쪽이 얇다).
function ee_cable_layer_shells(a, b, thickness, growth, outer)
    edges = Float64[]
    surface = outer ? b : a
    push!(edges, surface)
    step = thickness
    while true
        next_edge = outer ? edges[end] - step : edges[end] + step
        # 남은 두께가 한 걸음의 반보다 얇으면 끝낸다.
        remaining = outer ? next_edge - a : b - next_edge
        if remaining <= 0.5 * step
            break
        end
        push!(edges, next_edge)
        step *= growth
    end
    push!(edges, outer ? a : b)
    if outer
        reverse!(edges)
    end
    return [(edges[k], edges[k + 1]) for k in 1:(length(edges) - 1)]
end

function ee_cable_tube_shells(a, b, thickness, growth)
    middle = (a + b) / 2
    return vcat(ee_cable_layer_shells(a, middle, thickness, growth, false),
        ee_cable_layer_shells(middle, b, thickness, growth, true))
end

# 반지름 구간 [r1, r2]에서 껍질 비율 f = α + β r²의 계수.
function ee_cable_fraction(shell, r1, r2)
    a, b = shell
    if r2 <= a
        return 0.0, 0.0
    elseif r1 >= b
        return 1.0, 0.0
    end
    return -a^2 / (b^2 - a^2), 1 / (b^2 - a^2)
end

"""
    ee_cable_shell_matrices(shells, conductors, resistivities, boundaries, permeabilities)

껍질 (a, b)의 저항 R_p [Ω/m]와 인덕턴스 행렬 L [H/m] (n × n)을 돌려준다. `boundaries`와 `permeabilities`는 층 경계
반지름과 층마다 상대 투자율이다 (마지막 층 바깥은 μ₀). 적분 ∫ μ f_p f_q / (2π r) dr는 구간마다 닫힌 꼴이다.
"""
function ee_cable_shell_matrices(shells, resistivities, boundaries, permeabilities, outer_radius)
    n = length(shells)
    edges = sort(unique(vcat(0.0, [shell[1] for shell in shells], [shell[2] for shell in shells], boundaries,
        outer_radius)))
    inductance = zeros(n, n)
    for k in 1:(length(edges) - 1)
        r1 = edges[k]
        r2 = edges[k + 1]
        if r2 <= r1 || r1 >= outer_radius
            continue
        end
        layer = findfirst(boundary -> r2 <= boundary, boundaries)
        mu = EE_CABLE_MU0 * (layer === nothing ? 1.0 : permeabilities[layer])
        coefficients = [ee_cable_fraction(shell, r1, r2) for shell in shells]
        log_term = r1 > 0 ? log(r2 / r1) : 0.0
        square_term = (r2^2 - r1^2) / 2
        fourth_term = (r2^4 - r1^4) / 4
        for p in 1:n, q in p:n
            alpha_p, beta_p = coefficients[p]
            alpha_q, beta_q = coefficients[q]
            constant = alpha_p * alpha_q
            if constant != 0 && r1 == 0
                throw(ArgumentError("shell fraction must vanish at the axis"))
            end
            value = mu / (2pi) * (constant * log_term + (alpha_p * beta_q + beta_p * alpha_q) * square_term +
                beta_p * beta_q * fourth_term)
            inductance[p, q] += value
            if q != p
                inductance[q, p] += value
            end
        end
    end
    resistance = [resistivities[p] / (pi * (shells[p][2]^2 - shells[p][1]^2)) for p in 1:n]
    return resistance, inductance
end

function DCCable(; length_km=100, earth_resistivity_Ohm_m=100, core_resistivity_Ohm_m=2.1e-8, core_permeability=1,
        insulation_permeability=1, insulation_permittivity=2.5, sheath_resistivity_Ohm_m=2.2e-7, sheath_permeability=1,
        inner_jacket_permeability=1, inner_jacket_permittivity=2.4, armor_resistivity_Ohm_m=1.8e-7, armor_permeability=10,
        serving_permeability=1, serving_permittivity=2.4, core_thickness_m=0.025, insulation_thickness_m=0.020,
        sheath_thickness_m=0.003, inner_jacket_thickness_m=0.005, armor_thickness_m=0.006, serving_thickness_m=0.005,
        segments=100, shell_thickness_m=1e-3, shell_growth=2, earth_shells=6, earth_radius_m=3000,
        parasitic_series_resistance_Ohm=1e-3)
    thicknesses = (core_thickness_m, insulation_thickness_m, sheath_thickness_m, inner_jacket_thickness_m,
        armor_thickness_m, serving_thickness_m)
    names = (:core_thickness_m, :insulation_thickness_m, :sheath_thickness_m, :inner_jacket_thickness_m,
        :armor_thickness_m, :serving_thickness_m)
    boundaries = cumsum([ee_positive_parameter(thicknesses[k], names[k]) for k in 1:6])
    permeabilities = [ee_positive_parameter(value, name) for (value, name) in ((core_permeability, :core_permeability),
        (insulation_permeability, :insulation_permeability), (sheath_permeability, :sheath_permeability),
        (inner_jacket_permeability, :inner_jacket_permeability), (armor_permeability, :armor_permeability),
        (serving_permeability, :serving_permeability))]
    thickness = ee_positive_parameter(shell_thickness_m, :shell_thickness_m)
    growth = ee_positive_parameter(shell_growth, :shell_growth)
    if growth < 1
        throw(ArgumentError("shell_growth must be at least 1"))
    end
    count = Int(ee_positive_parameter(segments, :segments))
    earth_count = Int(ee_positive_parameter(earth_shells, :earth_shells))
    outer_radius = boundaries[6]
    earth_radius = ee_positive_parameter(earth_radius_m, :earth_radius_m)
    if earth_radius <= outer_radius
        throw(ArgumentError("earth_radius_m must exceed the cable radius"))
    end
    shells = Tuple{Float64, Float64}[]
    conductor = Int[]
    resistivities = Float64[]
    layers = ((ee_cable_layer_shells(0.0, boundaries[1], thickness, growth, true), 1, core_resistivity_Ohm_m),
        (ee_cable_tube_shells(boundaries[2], boundaries[3], thickness, growth), 2, sheath_resistivity_Ohm_m),
        (ee_cable_tube_shells(boundaries[4], boundaries[5], thickness, growth), 3, armor_resistivity_Ohm_m))
    for (layer_shells, index, resistivity) in layers
        value = ee_positive_parameter(resistivity, :resistivity_Ohm_m)
        for shell in layer_shells
            push!(shells, shell)
            push!(conductor, index)
            push!(resistivities, value)
        end
    end
    earth_edges = exp.(range(log(outer_radius), log(earth_radius); length=earth_count + 1))
    earth_value = ee_positive_parameter(earth_resistivity_Ohm_m, :earth_resistivity_Ohm_m)
    for k in 1:earth_count
        push!(shells, (earth_edges[k], earth_edges[k + 1]))
        push!(conductor, 0)
        push!(resistivities, earth_value)
    end
    resistance, inductance = ee_cable_shell_matrices(shells, resistivities, boundaries, permeabilities, earth_radius)
    # 지표면 항: 도체 껍질 쌍에 μ₀/(4π).
    for p in eachindex(shells), q in eachindex(shells)
        if conductor[p] != 0 && conductor[q] != 0
            inductance[p, q] += EE_CABLE_MU0 / (4pi)
        end
    end
    segment_m = ee_positive_parameter(length_km, :length_km) * 1e3 / count
    # y = x_1..x_{n−1}, x_n = −Σ y: L_y = Tᵀ L T, R_y = Tᵀ R T (T = [I; −1ᵀ]).
    n = length(shells) - 1
    reduced_L = zeros(n * n)
    reduced_R = zeros(n * n)
    last = n + 1
    for i in 1:n, j in 1:n
        reduced_L[(j - 1) * n + i] = segment_m * (inductance[i, j] - inductance[i, last] - inductance[last, j] +
            inductance[last, last])
        reduced_R[(j - 1) * n + i] = segment_m * ((i == j ? resistance[i] : 0.0) + resistance[last])
    end
    inverse_L = ee_symmetric_inverse(reduced_L, n)
    # A = −L_y⁻¹ R_y.
    state_matrix = zeros(n * n)
    for i in 1:n, j in 1:n
        value = 0.0
        for k in 1:n
            value -= inverse_L[(k - 1) * n + i] * reduced_R[(j - 1) * n + k]
        end
        state_matrix[(j - 1) * n + i] = value
    end
    # E = L_y⁻¹ B_yᵀ: 열 k는 도체 k 껍질 열의 합.
    drop_matrix = zeros(3n)
    for i in 1:n, j in 1:n
        k = conductor[j]
        if k != 0
            drop_matrix[(k - 1) * n + i] += inverse_L[(j - 1) * n + i]
        end
    end
    series = EECableSeries(n + 1, state_matrix, drop_matrix, conductor[1:n])
    layer_C = [2pi * EE_CABLE_EPS0 * ee_positive_parameter(insulation_permittivity, :insulation_permittivity) /
               log(boundaries[2] / boundaries[1]),
        2pi * EE_CABLE_EPS0 * ee_positive_parameter(inner_jacket_permittivity, :inner_jacket_permittivity) /
        log(boundaries[4] / boundaries[3]),
        2pi * EE_CABLE_EPS0 * ee_positive_parameter(serving_permittivity, :serving_permittivity) /
        log(boundaries[6] / boundaries[5])]
    capacitance = segment_m .* [layer_C[1] -layer_C[1] 0.0
        -layer_C[1] layer_C[1]+layer_C[2] -layer_C[2]
        0.0 -layer_C[2] layer_C[2]+layer_C[3]]
    return DCCable(count, series, capacitance,
        ee_positive_parameter(parasitic_series_resistance_Ohm, :parasitic_series_resistance_Ohm))
end

composite_port_domains(::DCCable) = ntuple(_ -> Electrical, 6)

function ee_cable_node(cable::DCCable, node, conductor)
    if node == 0
        return conductor
    elseif node == cable.segments
        return conductor + 3
    end
    return "node_$(node)_$(conductor)"
end

function composite_parts(cable::DCCable)
    parts = Tuple{String, Component, Tuple}[]
    for segment in 1:cable.segments
        left = ntuple(k -> ee_cable_node(cable, segment - 1, k), 3)
        right = ntuple(k -> ee_cable_node(cable, segment, k), 3)
        push!(parts, ("series_$segment", cable.series, (left..., right...)))
    end
    for node in 0:cable.segments
        share = node == 0 || node == cable.segments ? 0.5 : 1.0
        conductors = ntuple(k -> ee_cable_node(cable, node, k), 3)
        push!(parts, ("shunt_$node", ee_transmission_line_shunt(share .* cable.capacitance_F,
            2 * share * cable.resistance_Ohm), (conductors..., "earth")))
    end
    push!(parts, ("earth", ElectricalReference(), ("earth",)))
    return parts
end
