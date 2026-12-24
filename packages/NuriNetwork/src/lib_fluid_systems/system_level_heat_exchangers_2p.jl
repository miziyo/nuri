# 작업 508e: System-Level Heat Exchanger (2P-2P)와 System-Level Condenser Evaporator (2P-TL).
# 508b 부품 (`SystemLevelHeatExchanger`)에 2상 쪽을 더한다. 원본은 보호된 .sscp라 공개 문서 식과
# PC Simscape 블랙박스 기록 (2026-12-24, 포트 면적 1e-5 m² 기록 포함)으로 맞췄다 (docs/reports/508e-two-phase-system-level.md).
#
# 2상 쪽: 내부 압력 p 하나와 구간 내부 에너지 u_1, u_2, u_3 (N = 3 구간, 구간 부피 V/N).
# 구간 j (풍상 입구 상태 u_up, 구간 상태 u_j, 벽 온도 T_w):
# - 영역 (액 L, 혼합 M, 증기 V)마다 UA: 액·증기 UA = G a Re^b Pr^c k / N, 물성은 영역으로 자른 두 끝 상태
#   (액은 min(u, u_SL), 증기는 max(u, u_SV))의 T, μ, k, Pr 평균. 혼합은 UA_M = G a_M Re_SL^b CZ Pr_SL^c k_SL / N,
#   CZ = [(A x_o + 1)^(1+b) − (A x_i + 1)^(1+b)] / ((1 + b) A (x_o − x_i)), A = √(v_SV/v_SL) − 1, x = clamp(ũ, 0, 1).
#   Re = |ṁ̄| D_ref / (S_ref μ) (508b와 같은 기준 길이), 층류 바닥은 없다 (기록과 가장 잘 맞음).
# - 영역 무게: Δ_L = |min(h_o, h_SL) − min(h_i, h_SL)| UA_M UA_V, Δ_M = |clamp(h_o) − clamp(h_i)| UA_L UA_V,
#   Δ_V = |max(h_o, h_SV) − max(h_i, h_SV)| UA_L UA_M, w = Δ / ΣΔ (ΣΔ = 0이면 구간 상태의 영역 하나).
# - UA_j = Σ w UA, T̄_j = Σ w UA T / UA_j (혼합 T = 포화 온도), Q_j = UA_j (T_w − T̄_j).
# - 압력 손실·포트 안쪽 상태는 508b 꼴: p_X − p = K ṁ √(ṁ² + ṁ_th²) / (4 ρ̄), ρ̄ = 포트 안쪽 두 상태 밀도 평균,
#   h(u_X, p) = s h_node + (1 − s) h(u_end, p), s = (M + ṁ)/(2M), M = √(ṁ² + R²) (R: 2상 포트 대류 역류 문턱).
#   포트 대류는 Foundation 2P 식 (부품 쪽 전엔탈피 h(u_X, p) + (ṁ v_X / S)²/2).
# - 보존식: 구간 질량 m_j = V/(N v_j), d(m_j u_j)/dt = E_j, Σ dm_j/dt = ṁ_A + ṁ_B (밀도 기울기는 2상 표).
# - G는 명목점 정상 3구간 모델 (포트 섞임 없음)에서 |Q| = Q_nominal이 되게 맞춘다 (두 쪽 명목 입구 UA 같음).
# 포트 면적이 기본 0.01 m²이고 유량이 1 g/s 정도면 포트 역류 섞임 (R ≈ 14 g/s)이 열량을 크게 줄인다. Simscape도 같다.

"""
    SystemLevelTwoPhase

System-Level 열교환기 2상 쪽의 매질이다: 2상 물성, 동점성 표 μ (= ν/v), 혼합·증기 Nusselt 계수 a_M, a_V
(액 a_L은 쪽의 `nusselt_a`), 시작 구간 내부 에너지 [J/kg].
"""
struct SystemLevelTwoPhase
    fluid::TwoPhaseFluid
    dynamic_viscosity_Pa_s::Matrix{Float64}
    nusselt_a_mixture::Float64
    nusselt_a_vapor::Float64
    initial_energies_J_kg::NTuple{3, Float64}
end

const SystemLevelSide2P = SystemLevelSide{SystemLevelTwoPhase}
# 2상 쪽 내부 미지수: (ṁ_A, Φ_A, u_X,A, ṁ_B, Φ_B, u_X,B).
const SYSTEM_LEVEL_2P_INTERNALS = 6

system_level_side_nodes(::SystemLevelSide2P) = 4
system_level_side_internals(::SystemLevelSide2P) = SYSTEM_LEVEL_2P_INTERNALS
system_level_side_states(::SystemLevelSide2P) = SYSTEM_LEVEL_SEGMENTS + 1
system_level_side_outputs(::SystemLevelSide2P) = 0
system_level_port_domains(::SystemLevelSide2P) = TWO_PHASE_TWO_PORTS
system_level_port_suffixes(::SystemLevelSide2P) = TWO_PHASE_TWO_PORT_SUFFIXES

system_level_2p_medium(fluid::TwoPhaseFluid, a_mixture, a_vapor, energies) =
    SystemLevelTwoPhase(fluid, three_zone_viscosity_table(fluid), a_mixture, a_vapor, energies)

with_side_fluid(side::SystemLevelSide2P, fluid::TwoPhaseFluid) = SystemLevelSide(side.volume_m3, side.area_A_m2,
    side.area_B_m2, side.nominal_mass_flow_kg_s, side.loss_coefficient, side.nusselt_a, side.nusselt_b,
    side.nusselt_c, side.laminar_nusselt, side.blend_exponent, side.geometry_factor, side.initial_pressure_Pa,
    side.initial_temperature_K, system_level_2p_medium(fluid, side.fluid.nusselt_a_mixture,
        side.fluid.nusselt_a_vapor, side.fluid.initial_energies_J_kg))

# 이중수와 실수를 섞어도 되는 min, max (값으로 고른다).
@inline system_level_min(a, b) = b < a ? b + zero(a) : a + zero(b)
@inline system_level_max(a, b) = a < b ? b + zero(a) : a + zero(b)

# 2상 물성 (이중수 가능): ũ, v, h, T, 표 값.
@inline system_level_2p_unorm(fluid, u, p) = first(two_phase_normalized_energy(fluid, u, p))
@inline system_level_2p_volume(fluid, u, p) = two_phase_specific_volume(fluid, system_level_2p_unorm(fluid, u, p), p)
@inline system_level_2p_enthalpy(fluid, u, p) = u + p * system_level_2p_volume(fluid, u, p)
@inline system_level_2p_temperature(fluid, u, p) =
    two_phase_temperature(fluid, system_level_2p_unorm(fluid, u, p), p)

# 영역으로 자른 두 끝 상태의 (T, μ, k, Pr) 평균.
@inline function system_level_2p_zone(medium::SystemLevelTwoPhase, first_u, second_u, p)
    fluid = medium.fluid
    unorms = (system_level_2p_unorm(fluid, first_u, p), system_level_2p_unorm(fluid, second_u, p))
    mean(table) = (three_zone_lookup(fluid, table, unorms[1], p) + three_zone_lookup(fluid, table, unorms[2], p)) / 2
    temperature = (two_phase_temperature(fluid, unorms[1], p) + two_phase_temperature(fluid, unorms[2], p)) / 2
    return (temperature, mean(medium.dynamic_viscosity_Pa_s), mean(fluid.conductivity_W_mK), mean(fluid.prandtl))
end

"""
    system_level_2p_segment(side, mass_flow, upstream_u, segment_u, pressure) -> (UA_j [W/K], T̄_j [K])

2상 구간 하나의 영역 무게 UA와 대표 온도다. 식은 파일 머리말을 본다.
"""
function system_level_2p_segment(side::SystemLevelSide2P, mass_flow, upstream_u, segment_u, pressure)
    medium = side.fluid
    fluid = medium.fluid
    b = side.nusselt_b
    c = side.nusselt_c
    scale = side.geometry_factor / SYSTEM_LEVEL_SEGMENTS
    liquid_u, vapor_u = two_phase_saturation_energies(fluid, pressure)
    liquid_v = two_phase_specific_volume(fluid, 0.0, pressure)
    vapor_v = two_phase_specific_volume(fluid, 1.0, pressure)
    liquid_h = liquid_u + pressure * liquid_v
    vapor_h = vapor_u + pressure * vapor_v
    inlet_h = system_level_2p_enthalpy(fluid, upstream_u, pressure)
    outlet_h = system_level_2p_enthalpy(fluid, segment_u, pressure)
    # 단상 영역 (양 끝을 영역으로 자름).
    liquid = system_level_2p_zone(medium, system_level_min(upstream_u, liquid_u), system_level_min(segment_u, liquid_u),
        pressure)
    vapor = system_level_2p_zone(medium, system_level_max(upstream_u, vapor_u), system_level_max(segment_u, vapor_u),
        pressure)
    single(a, zone) = scale * a * system_level_reynolds(mass_flow, zone[2])^b * zone[4]^c * zone[3]
    liquid_UA = single(side.nusselt_a, liquid)
    vapor_UA = single(medium.nusselt_a_vapor, vapor)
    # 혼합 영역: 포화 액 물성과 Cavallini–Zecchin 적분.
    saturated_mu = three_zone_lookup(fluid, medium.dynamic_viscosity_Pa_s, 0.0, pressure)
    saturated_k = three_zone_lookup(fluid, fluid.conductivity_W_mK, 0.0, pressure)
    saturated_pr = three_zone_lookup(fluid, fluid.prandtl, 0.0, pressure)
    ratio = sqrt(vapor_v / liquid_v) - 1
    inlet_x = two_phase_vapor_quality(system_level_2p_unorm(fluid, upstream_u, pressure))
    outlet_x = two_phase_vapor_quality(system_level_2p_unorm(fluid, segment_u, pressure))
    span = outlet_x - inlet_x
    integral = abs(span) > 1e-7 ?
        ((ratio * outlet_x + 1)^(1 + b) - (ratio * inlet_x + 1)^(1 + b)) / ((1 + b) * ratio * span) :
        (ratio * (inlet_x + outlet_x) / 2 + 1)^b
    mixture_UA = scale * medium.nusselt_a_mixture * system_level_reynolds(mass_flow, saturated_mu)^b * integral *
                 saturated_pr^c * saturated_k
    saturation_K = two_phase_temperature(fluid, 0.0, pressure)
    # 영역 무게.
    liquid_change = abs(system_level_min(outlet_h, liquid_h) - system_level_min(inlet_h, liquid_h))
    mixture_change = abs(two_phase_clamp(outlet_h, liquid_h, vapor_h) - two_phase_clamp(inlet_h, liquid_h, vapor_h))
    vapor_change = abs(system_level_max(outlet_h, vapor_h) - system_level_max(inlet_h, vapor_h))
    liquid_weight = liquid_change * mixture_UA * vapor_UA
    mixture_weight = mixture_change * liquid_UA * vapor_UA
    vapor_weight = vapor_change * liquid_UA * mixture_UA
    total = liquid_weight + mixture_weight + vapor_weight
    if total <= 0
        # 엔탈피 변화가 없으면 구간 상태의 영역 하나.
        unorm = system_level_2p_unorm(fluid, segment_u, pressure)
        liquid_weight = unorm < 0 ? one(total) : zero(total)
        vapor_weight = unorm > 1 ? one(total) : zero(total)
        mixture_weight = 1 - liquid_weight - vapor_weight
        total = one(total)
    end
    liquid_weight /= total
    mixture_weight /= total
    vapor_weight /= total
    conductance = liquid_weight * liquid_UA + mixture_weight * mixture_UA + vapor_weight * vapor_UA
    mean_K = (liquid_weight * liquid_UA * liquid[1] + mixture_weight * mixture_UA * saturation_K +
              vapor_weight * vapor_UA * vapor[1]) / conductance
    return conductance, mean_K
end

# 2상 쪽 구간 값 ((UA_j, T̄_j) 묶음): 구간 입구 상태는 풍상 쪽 값 (508b와 같은 매끈한 무게).
function system_level_2p_segments(side::SystemLevelSide2P, flow_A, flow_B, port_A_u, port_B_u, energies, pressure)
    n = SYSTEM_LEVEL_SEGMENTS
    boundary(k) = flow_A - (k / n) * (flow_A + flow_B)
    return ntuple(Val(SYSTEM_LEVEL_SEGMENTS)) do segment
        mean_flow = (boundary(segment - 1) + boundary(segment)) / 2
        weight = system_level_weight(side, mean_flow)
        upstream_A = segment == 1 ? port_A_u : zero(port_A_u) + energies[segment - 1]
        upstream_B = segment == n ? port_B_u : zero(port_B_u) + energies[segment + 1]
        inlet = weight * upstream_A + (1 - weight) * upstream_B
        system_level_2p_segment(side, mean_flow, inlet, energies[segment], pressure)
    end
end

# ---- 회로망

system_level_initial_states(side::SystemLevelSide2P) = [side.initial_pressure_Pa; collect(side.fluid.initial_energies_J_kg)]

function system_level_initial_internals(side::SystemLevelSide2P)
    energies = side.fluid.initial_energies_J_kg
    return [0.0, 0.0, energies[1], 0.0, 0.0, energies[end]]
end

function system_level_limit_side!(side::SystemLevelSide2P, view, step, node_offset, internal_offset)
    for k in 1:2
        clip_newton_step!(step, port_node(view, node_offset + 2k), TWO_PHASE_NEWTON_ENERGY_STEP_J_KG)
        clip_newton_step!(step, view.internals[internal_offset + 3k], TWO_PHASE_NEWTON_ENERGY_STEP_J_KG)
    end
    return nothing
end

system_level_flow_limit(side::SystemLevelSide2P, view, point, state_offset) = 4 * side.nominal_mass_flow_kg_s

# 2상 쪽 상태 (p, u_j).
function system_level_2p_states(view, point, state_offset)
    pressure = state(point, view, state_offset + 1)
    energies = ntuple(segment -> state(point, view, state_offset + 1 + segment), Val(SYSTEM_LEVEL_SEGMENTS))
    return pressure, energies
end

function system_level_side_rows!(residual, jacobian, side::SystemLevelSide2P, view, point, columns, variables,
        offsets, walls)
    n = SYSTEM_LEVEL_SEGMENTS
    fluid = side.fluid.fluid
    node_offset, internal_offset, state_offset, _ = offsets
    pressure, energies = system_level_2p_states(view, point, state_offset)
    local_offset = length(columns) - length(view.internals) + internal_offset
    values = ntuple(k -> variables[local_offset + k], Val(SYSTEM_LEVEL_2P_INTERNALS))
    # 손실 밀도 ρ̄ = (1/v(u_X,A, p) + 1/v(u_X,B, p)) / 2.
    mean_density = (1 / system_level_2p_volume(fluid, values[3], pressure) +
                    1 / system_level_2p_volume(fluid, values[6], pressure)) / 2
    threshold = 1e-4 * side.nominal_mass_flow_kg_s
    rows = Vector{eltype(variables)}(undef, SYSTEM_LEVEL_2P_INTERNALS)
    for (k, area, end_segment) in ((1, side.area_A_m2, 1), (2, side.area_B_m2, n))
        mass_flow = values[3k - 2]
        energy_flow = values[3k - 1]
        port_u = values[3k]
        add_dual_port_flow!(residual, jacobian, view, node_offset + 2k - 1, columns, mass_flow)
        add_dual_port_flow!(residual, jacobian, view, node_offset + 2k, columns, energy_flow)
        node_pressure = variables[node_offset + 2k - 1]
        node_u = variables[node_offset + 2k]
        loss = side.loss_coefficient * mass_flow * sqrt(mass_flow^2 + threshold^2) / (4 * mean_density)
        rows[3k - 2] = node_pressure - pressure - loss
        port_volume = system_level_2p_volume(fluid, port_u, pressure)
        port_h = port_u + pressure * port_volume
        end_volume = system_level_2p_volume(fluid, energies[end_segment], pressure)
        inner_total = energies[end_segment] + pressure * end_volume + (mass_flow * end_volume / area)^2 / 2
        rows[3k - 1] = two_phase_port_convection(fluid, area, node_pressure, node_u, mass_flow, energy_flow,
            inner_total) / 1000
        # 포트 안쪽 상태: 들어오는 몫 s로 절점 엔탈피와 끝 구간 엔탈피를 섞는다.
        reversal = two_phase_reversal_flow(fluid, area, node_pressure)
        magnitude = sqrt(mass_flow^2 + reversal^2)
        share = (magnitude + mass_flow) / (2 * magnitude)
        node_h = system_level_2p_enthalpy(fluid, node_u, node_pressure)
        end_h = system_level_2p_enthalpy(fluid, energies[end_segment], pressure)
        rows[3k] = (port_h - (share * node_h + (1 - share) * end_h)) / 1000
    end
    internal_rows = ntuple(k -> view.internals[internal_offset + k], Val(SYSTEM_LEVEL_2P_INTERNALS))
    stamp_dual_rows!(residual, jacobian, internal_rows, columns, Tuple(rows))
    segments = system_level_2p_segments(side, values[1], values[4], values[3], values[6], energies, pressure)
    return ntuple(segment -> segments[segment][1] * (walls[segment] - segments[segment][2]),
        Val(SYSTEM_LEVEL_SEGMENTS))
end

function system_level_side_heats(side::SystemLevelSide2P, view, point, offsets, walls)
    _, internal_offset, state_offset, _ = offsets
    pressure, energies = system_level_2p_states(view, point, state_offset)
    value(k) = internal(point, view, internal_offset + k)
    segments = system_level_2p_segments(side, value(1), value(4), value(3), value(6), energies, pressure)
    return ntuple(segment -> segments[segment][1] * (walls[segment] - segments[segment][2]), Val(SYSTEM_LEVEL_SEGMENTS))
end

"""
    system_level_side_derivatives!(dx, side::SystemLevelSide2P, view, point, offsets, walls)

2상 쪽의 (ṗ, u̇_j)다. 구간 질량 m_j = V/(N v_j)의 변화율 r_j = V/N (ρ_p ṗ + ρ_u u̇_j) (2상 표의 밀도 기울기)로
구간 경계 유량을 질량 보존에서 정한다: ṁ_k = ṁ_A − Σ_(i≤k) r_i (A → B가 양), Σ r_j = ṁ_A + ṁ_B.
경계 k의 에너지 유량은 ṁ_k h̃_k, h̃_k = w h_k + (1 − w) h_(k+1) (풍상 무게 w는 선형 보간 유량
ṁ_A − (k/N)(ṁ_A + ṁ_B)로 고른다). 구간 에너지 식 m_j u̇_j + u_j r_j = 들어옴 − 나감 + Q_j와 질량 식을 함께 풀면
(ṗ, u̇_1, …, u̇_N)의 (N + 1)차 선형 연립이다. 구간 사이 유량을 선형 보간으로만 두면 구간 질량이 보존되지 않아
작은 증기 구간에 가짜 에너지가 쌓인다.
"""
function system_level_side_derivatives!(dx, side::SystemLevelSide2P, view, point, offsets, walls)
    n = SYSTEM_LEVEL_SEGMENTS
    fluid = side.fluid.fluid
    _, internal_offset, state_offset, _ = offsets
    pressure, energies = system_level_2p_states(view, point, state_offset)
    value(k) = internal(point, view, internal_offset + k)
    flow_A = value(1)
    flow_B = value(4)
    heats = system_level_side_heats(side, view, point, offsets, walls)
    enthalpies = map(u -> system_level_2p_enthalpy(fluid, u, pressure), energies)
    # 경계 k (1..N−1)의 풍상 엔탈피.
    interface_enthalpies = ntuple(Val(SYSTEM_LEVEL_SEGMENTS - 1)) do k
        estimate = flow_A - (k / n) * (flow_A + flow_B)
        weight = system_level_weight(side, estimate)
        weight * enthalpies[k] + (1 - weight) * enthalpies[k + 1]
    end
    segment_volume = side.volume_m3 / n
    # 미지수 (ṗ, u̇_1, …, u̇_N). 행 1..N: 구간 에너지 식, 행 N+1: 질량 식.
    matrix = zeros(n + 1, n + 1)
    rhs = zeros(n + 1)
    # r_j의 계수: r_j = mass_p[j] ṗ + mass_u[j] u̇_j.
    mass_p = zeros(n)
    mass_u = zeros(n)
    masses = zeros(n)
    for segment in 1:n
        unorm = system_level_2p_unorm(fluid, energies[segment], pressure)
        masses[segment] = segment_volume / two_phase_specific_volume(fluid, unorm, pressure)
        slope_p, slope_u = two_phase_density_slopes(fluid, unorm, pressure)
        mass_p[segment] = segment_volume * slope_p
        mass_u[segment] = segment_volume * slope_u
    end
    # 행 j에 c · r_i를 더한다.
    function add_rate!(row, segment, coefficient)
        matrix[row, 1] += coefficient * mass_p[segment]
        matrix[row, 1 + segment] += coefficient * mass_u[segment]
        return nothing
    end
    for segment in 1:n
        row = segment
        # m_j u̇_j + u_j r_j.
        matrix[row, 1 + segment] += masses[segment]
        add_rate!(row, segment, energies[segment])
        rhs[row] = heats[segment]
        # 들어옴: 경계 j−1 (A 포트면 Φ_A). ṁ_(j−1) h̃ = (ṁ_A − Σ_(i<j) r_i) h̃.
        if segment == 1
            rhs[row] += value(2)
        else
            enthalpy = interface_enthalpies[segment - 1]
            rhs[row] += flow_A * enthalpy
            for i in 1:(segment - 1)
                add_rate!(row, i, enthalpy)
            end
        end
        # 나감: 경계 j (B 포트면 −Φ_B). ṁ_j h̃ = (ṁ_A − Σ_(i≤j) r_i) h̃.
        if segment == n
            rhs[row] += value(5)
        else
            enthalpy = interface_enthalpies[segment]
            rhs[row] -= flow_A * enthalpy
            for i in 1:segment
                add_rate!(row, i, -enthalpy)
            end
        end
    end
    for segment in 1:n
        add_rate!(n + 1, segment, 1.0)
    end
    rhs[n + 1] = flow_A + flow_B
    rates = matrix \ rhs
    dx[view.states[state_offset + 1]] = rates[1]
    for segment in 1:n
        dx[view.states[state_offset + 1 + segment]] = rates[1 + segment]
    end
    return nothing
end

# ---- 정상 3구간 모델 (명목점 맞춤). 2상 쪽 입구는 (u_in, T_in), 미지수는 구간 u_j다.

system_level_inlet_temperature(side::SystemLevelSide2P, inlet) = inlet[2]
system_level_warm_fit(side::SystemLevelSide2P) = false
# 2상 구간 u의 Newton 걸음 한도 [J/kg] (영역 경계를 건너뛰지 않게).
system_level_steady_step_limits(side::SystemLevelSide2P) = fill(2e4, SYSTEM_LEVEL_SEGMENTS)

function system_level_steady_side!(rows, heats, side::SystemLevelSide2P, unknowns, walls, flow, inlet, pressure, order)
    fluid = side.fluid.fluid
    upstream_u = inlet[1]
    for segment in order
        segment_u = unknowns[segment]
        conductance, mean_K = system_level_2p_segment(side, flow, upstream_u, segment_u, pressure)
        heat = conductance * (walls[segment] - mean_K)
        heats[segment] = heat
        rows[segment] = (flow * (system_level_2p_enthalpy(fluid, upstream_u, pressure) -
                                 system_level_2p_enthalpy(fluid, segment_u, pressure)) + heat) / 1000
        upstream_u = segment_u
    end
    return rows
end

system_level_unit_conductance(side::SystemLevelSide2P, flow, inlet, pressure) =
    first(system_level_2p_segment(with_geometry(side, 1.0), flow, inlet[1], inlet[1], pressure))

# 명목 유량 용량 ṁ c_p [W/K] (이분법 범위, c_p = k Pr/μ).
function system_level_capacity(side::SystemLevelSide2P, flow, inlet, pressure)
    medium = side.fluid
    fluid = medium.fluid
    unorm = system_level_2p_unorm(fluid, inlet[1], pressure)
    specific_heat = three_zone_lookup(fluid, fluid.conductivity_W_mK, unorm, pressure) *
                    three_zone_lookup(fluid, fluid.prandtl, unorm, pressure) /
                    three_zone_lookup(fluid, medium.dynamic_viscosity_Pa_s, unorm, pressure)
    return flow * specific_heat
end

# 2상 쪽 손실 계수: Δp_nominal = 2 K ṁ √(ṁ² + ṁ_th²) / (4 ρ̄), ρ̄는 명목 입구·출구 상태 밀도 평균 (중간 압력).
function with_loss_fit(side::SystemLevelSide2P, nominal_pressure_drop_Pa, middle_pressure_Pa, inlet_u::Real,
        outlet_u::Real)
    fluid = side.fluid.fluid
    flow = side.nominal_mass_flow_kg_s
    density = (1 / system_level_2p_volume(fluid, inlet_u, middle_pressure_Pa) +
               1 / system_level_2p_volume(fluid, outlet_u, middle_pressure_Pa)) / 2
    threshold = 1e-4 * flow
    loss_coefficient = 2 * density * nominal_pressure_drop_Pa / (flow * sqrt(flow^2 + threshold^2))
    return SystemLevelSide(side.volume_m3, side.area_A_m2, side.area_B_m2, flow, loss_coefficient, side.nusselt_a,
        side.nusselt_b, side.nusselt_c, side.laminar_nusselt, side.blend_exponent, side.geometry_factor,
        side.initial_pressure_Pa, side.initial_temperature_K, side.fluid)
end

# 시작 상태를 명목 정상 해 (구간 u)로 둔 2상 쪽.
function with_initial_energies(side::SystemLevelSide2P, pressure_Pa, energies)
    fluid = side.fluid.fluid
    mean_K = sum(u -> system_level_2p_temperature(fluid, u, pressure_Pa), energies) / length(energies)
    medium = SystemLevelTwoPhase(fluid, side.fluid.dynamic_viscosity_Pa_s, side.fluid.nusselt_a_mixture,
        side.fluid.nusselt_a_vapor, Tuple(Float64.(energies)))
    return SystemLevelSide(side.volume_m3, side.area_A_m2, side.area_B_m2, side.nominal_mass_flow_kg_s,
        side.loss_coefficient, side.nusselt_a, side.nusselt_b, side.nusselt_c, side.laminar_nusselt,
        side.blend_exponent, side.geometry_factor, pressure_Pa, mean_K, medium)
end

# ---- 생성

const SYSTEM_LEVEL_2P_SIDE_KEYWORDS = ("volume_#_m3", "area_A#_m2", "area_B#_m2", "mdot_nominal_#_kg_s",
    "delta_p_nominal_#_Pa", "p_in_nominal_#_Pa", "pressure_spec_#", "T_sat_nominal_#_K", "inlet_spec_#", "h_in_nominal_#_J_kg", "T_in_nominal_#_K",
    "x_in_nominal_#", "a_liq_#", "a_mix_#", "a_vap_#", "b_#", "c_#")

const SYSTEM_LEVEL_2P_OUTLET_SPECS = (:enthalpy, :quality, :subcooling, :superheating)

# 2상 상태 지정 (방식, 값)에서 내부 에너지 [J/kg].
function system_level_2p_energy(fluid::TwoPhaseFluid, pressure, spec, value)
    if spec === :enthalpy
        return two_phase_initial_energy(fluid, pressure, :enthalpy, value)
    elseif spec === :quality
        return two_phase_initial_energy(fluid, pressure, :quality, value)
    elseif spec === :temperature
        return two_phase_initial_energy(fluid, pressure, :temperature, value)
    elseif spec === :subcooling
        return two_phase_initial_energy(fluid, pressure, :temperature, two_phase_temperature(fluid, 0.0, pressure) - value)
    elseif spec === :superheating
        return two_phase_initial_energy(fluid, pressure, :temperature, two_phase_temperature(fluid, 1.0, pressure) + value)
    end
    throw(ArgumentError("unknown two-phase state spec $spec"))
end

# 2상 쪽 (맞추기 전)과 명목 입구 (u_in, T_in), 입구 압력, Δp.
function system_level_2p_keywords_side(fluid::TwoPhaseFluid, index, keywords, defaults)
    pick(name, default) = get(keywords, side_keyword(name, index), default)
    pressure_spec = liquid_choice(pick("pressure_spec_#", :inlet_pressure), :pressure_spec,
        (:inlet_pressure, :saturation_temperature))
    pressure = positive_liquid_parameter(pick("p_in_nominal_#_Pa", defaults.pressure), :p_in_nominal_Pa)
    if pressure_spec === :saturation_temperature
        # 명목 입구 압력 = 명목 포화 온도의 포화 압력 (액 쪽 포화선).
        saturation_K = positive_liquid_parameter(pick("T_sat_nominal_#_K", defaults.saturation), :T_sat_nominal_K)
        pressure = first(two_phase_saturation_pressures(fluid, saturation_K))
    end
    drop = positive_liquid_parameter(pick("delta_p_nominal_#_Pa", 1000.0), :delta_p_nominal_Pa)
    spec = liquid_choice(pick("inlet_spec_#", :enthalpy), :inlet_spec, (:enthalpy, :temperature, :quality))
    value = spec === :enthalpy ? pick("h_in_nominal_#_J_kg", defaults.enthalpy) :
            spec === :temperature ? pick("T_in_nominal_#_K", defaults.temperature) : pick("x_in_nominal_#", defaults.quality)
    inlet_u = system_level_2p_energy(fluid, pressure, spec, value)
    medium = system_level_2p_medium(fluid, positive_liquid_parameter(pick("a_mix_#", 0.05), :a_mix),
        positive_liquid_parameter(pick("a_vap_#", 0.023), :a_vap), (inlet_u, inlet_u, inlet_u))
    side = SystemLevelSide(positive_liquid_parameter(pick("volume_#_m3", 0.001), :volume_m3),
        positive_liquid_parameter(pick("area_A#_m2", 0.01), :area_A_m2),
        positive_liquid_parameter(pick("area_B#_m2", 0.01), :area_B_m2),
        positive_liquid_parameter(pick("mdot_nominal_#_kg_s", 0.001), :mdot_nominal_kg_s), 0.0,
        positive_liquid_parameter(pick("a_liq_#", 0.023), :a_liq), liquid_parameter(pick("b_#", 0.8), :b),
        liquid_parameter(pick("c_#", 0.33), :c), 0.0, 1.0, 1.0, pressure,
        system_level_2p_temperature(fluid, inlet_u, pressure), medium)
    return side, (inlet_u, system_level_2p_temperature(fluid, inlet_u, pressure - drop / 2)), pressure, drop
end

# 공통 키워드와 블록마다 받는 키워드 (2P-2P: 두 쪽 2상, 2P-TL: 쪽 1 2상과 쪽 2 열액체).
const SYSTEM_LEVEL_2P_COMMON_KEYWORDS = [:flow_arrangement, :heat_nominal_W, :outlet_spec_1, :h_out_nominal_1_J_kg,
    :x_out_nominal_1, :delta_T_sub_nominal_1_K, :delta_T_sup_nominal_1_K]
const SYSTEM_LEVEL_2P2P_KEYWORDS = Set(vcat(SYSTEM_LEVEL_2P_COMMON_KEYWORDS,
    [side_keyword(name, index) for index in 1:2 for name in SYSTEM_LEVEL_2P_SIDE_KEYWORDS]))
const SYSTEM_LEVEL_2PTL_KEYWORDS = Set(vcat(SYSTEM_LEVEL_2P_COMMON_KEYWORDS, [:laminar_nusselt, :blend_exponent],
    [side_keyword(name, 1) for name in SYSTEM_LEVEL_2P_SIDE_KEYWORDS],
    [side_keyword(name, 2) for name in SYSTEM_LEVEL_SIDE_KEYWORDS]))

const SYSTEM_LEVEL_2PG_KEYWORDS = Set(vcat(SYSTEM_LEVEL_2P_COMMON_KEYWORDS, [:laminar_nusselt, :blend_exponent],
    [side_keyword(name, 1) for name in SYSTEM_LEVEL_2P_SIDE_KEYWORDS],
    [side_keyword(name, 2) for name in SYSTEM_LEVEL_SIDE_KEYWORDS]))
const SYSTEM_LEVEL_2PMA_KEYWORDS = Set(vcat(collect(SYSTEM_LEVEL_2PG_KEYWORDS),
    [side_keyword(name, 2) for name in SYSTEM_LEVEL_MA_SIDE_KEYWORDS]))

# 명목 열량: heat_nominal_W, 또는 쪽 1 (2상) 명목 출구 상태 (outlet_spec_1)로 Q = ṁ₁ |h_in − h_out| (출구 압력 p_in − Δp).
function system_level_2p_heat(side, inlet_u, pressure, drop, keywords)
    if haskey(keywords, :outlet_spec_1)
        spec = liquid_choice(keywords[:outlet_spec_1], :outlet_spec_1, SYSTEM_LEVEL_2P_OUTLET_SPECS)
        value = spec === :enthalpy ? get(keywords, :h_out_nominal_1_J_kg, 250e3) :
                spec === :quality ? get(keywords, :x_out_nominal_1, 0.0) :
                spec === :subcooling ? get(keywords, :delta_T_sub_nominal_1_K, 5.0) :
                get(keywords, :delta_T_sup_nominal_1_K, 5.0)
        fluid = side.fluid.fluid
        outlet_pressure = pressure - drop
        outlet_u = system_level_2p_energy(fluid, outlet_pressure, spec, value)
        change = system_level_2p_enthalpy(fluid, inlet_u, pressure) -
                 system_level_2p_enthalpy(fluid, outlet_u, outlet_pressure)
        return side.nominal_mass_flow_kg_s * abs(change)
    end
    return positive_liquid_parameter(get(keywords, :heat_nominal_W, 100.0), :heat_nominal_W)
end

function system_level_2p_build(fluids, defaults, allowed, keywords)
    for key in keys(keywords)
        if key ∉ allowed
            throw(ArgumentError("unknown System-Level two-phase heat exchanger keyword $key"))
        end
    end
    built = ntuple(2) do index
        fluid = fluids[index]
        if fluid isa TwoPhaseFluid
            return system_level_2p_keywords_side(fluid, index, keywords, defaults[index])
        end
        pressure = positive_liquid_parameter(get(keywords, side_keyword("p_in_nominal_#_Pa", index), 101325.0),
            :p_in_nominal_Pa)
        drop = positive_liquid_parameter(get(keywords, side_keyword("delta_p_nominal_#_Pa", index),
            defaults[index].drop), :delta_p_nominal_Pa)
        temperature = get(keywords, side_keyword("T_in_nominal_#_K", index), defaults[index].temperature)
        if fluid isa MoistAirProperties
            # 습공기 쪽: 명목 입구 비습도는 입구 압력에서 상대 습도로 정한다 (508c와 같음).
            side = system_level_ma_keywords_side(fluid, index, keywords, defaults[index].volume)
            humidity = moist_air_specific_humidity(fluid, pressure, temperature, :relative_humidity,
                get(keywords, side_keyword("RH_in_nominal_#", index), 0.5))
            return side, (temperature, humidity), pressure, drop
        end
        side = system_level_keywords_side(fluid, index, keywords, defaults[index].volume)
        return side, (temperature, 0.0), pressure, drop
    end
    sides = map(first, built)
    inlets = map(item -> item[2], built)
    pressures = map(item -> item[3], built)
    drops = map(item -> item[4], built)
    middle = ntuple(index -> pressures[index] - drops[index] / 2, 2)
    arrangement = liquid_choice(get(keywords, :flow_arrangement, :counter), :flow_arrangement,
        SYSTEM_LEVEL_FLOW_ARRANGEMENTS)
    heat = system_level_2p_heat(sides[1], inlets[1][1], pressures[1], drops[1], keywords)
    flows = ntuple(index -> sides[index].nominal_mass_flow_kg_s, 2)
    geometry_1, geometry_2, unknowns = system_level_moist_fit(sides, heat, flows, inlets, middle, arrangement)
    n = SYSTEM_LEVEL_SEGMENTS
    orders = (collect(1:n), arrangement === :parallel ? collect(1:n) : collect(n:-1:1))
    counts = map(system_level_steady_count, sides)
    side_unknowns = (unknowns[1:counts[1]], unknowns[counts[1] .+ (1:counts[2])])
    geometry = (geometry_1, geometry_2)
    fitted = ntuple(2) do index
        side = with_geometry(sides[index], geometry[index])
        outlet = system_level_steady_outlet(side, side_unknowns[index], orders[index])
        if side isa SystemLevelSideMA
            return with_loss_fit(side, drops[index], middle[index], inlets[index], outlet)
        end
        side = with_loss_fit(side, drops[index], middle[index], inlets[index][1], outlet[1])
        if side isa SystemLevelSide2P
            return with_initial_energies(side, middle[index], side_unknowns[index])
        end
        return side
    end
    return SystemLevelHeatExchanger(fitted[1], fitted[2])
end

const SYSTEM_LEVEL_2P_CONDENSER = (pressure=1e6, saturation=313.15, enthalpy=440e3, temperature=333.15, quality=1.0,
    volume=0.001, drop=1000.0)
const SYSTEM_LEVEL_2P_EVAPORATOR = (pressure=1e5, saturation=243.15, enthalpy=230e3, temperature=237.15, quality=0.1,
    volume=0.001, drop=1000.0)

"""
    SystemLevelHeatExchanger2P2P(; fluid=two_phase_predefined_fluid(:r134a), fluid_1=fluid, fluid_2=fluid, keywords...)

System-Level Heat Exchanger (2P-2P)다. 포트 (A1, A1 에너지, B1, B1 에너지, A2, A2 에너지, B2, B2 에너지),
상태 (p₁, u₁,₁..₃, p₂, u₂,₁..₃), 출력 (Q₁, Q₂) [W]. 쪽 i 키워드: `mdot_nominal_i_kg_s=0.001`,
`delta_p_nominal_i_Pa=1000`, `p_in_nominal_i_Pa` (1e6, 1e5) 또는 `pressure_spec_i=:saturation_temperature`와
`T_sat_nominal_i_K` (313.15, 243.15), `inlet_spec_i` (`:enthalpy`, `:temperature`, `:quality`),
`h_in_nominal_i_J_kg` (440e3, 230e3), `T_in_nominal_i_K`, `x_in_nominal_i`, `volume_i_m3=0.001`, `area_Ai_m2=0.01`,
`area_Bi_m2=0.01`, `a_liq_i=0.023`, `a_mix_i=0.05`, `a_vap_i=0.023`, `b_i=0.8`, `c_i=0.33`.
공통: `flow_arrangement=:counter` (`:parallel`), `heat_nominal_W=100` 또는 `outlet_spec_1`
(`:enthalpy` + `h_out_nominal_1_J_kg=250e3`, `:quality` + `x_out_nominal_1=0`, `:subcooling` +
`delta_T_sub_nominal_1_K=5`, `:superheating` + `delta_T_sup_nominal_1_K=5`). 시작 상태는 명목 정상 해다.
식은 파일 머리말을 본다.
"""
function SystemLevelHeatExchanger2P2P(; fluid=two_phase_predefined_fluid(:r134a), fluid_1=fluid, fluid_2=fluid,
        keywords...)
    return system_level_2p_build((fluid_1, fluid_2), (SYSTEM_LEVEL_2P_CONDENSER, SYSTEM_LEVEL_2P_EVAPORATOR),
        SYSTEM_LEVEL_2P2P_KEYWORDS, Dict(keywords))
end

"""
    SystemLevelCondenserEvaporator2PTL(; fluid=two_phase_predefined_fluid(:r134a),
        liquid=water_thermal_liquid_predefined(), keywords...)

System-Level Condenser Evaporator (2P-TL)다 (쪽 1 2상, 쪽 2 열액체). 쪽 1 키워드는
`SystemLevelHeatExchanger2P2P`와 같다. 쪽 2 키워드는 `SystemLevelHeatExchangerTLTL`의 쪽 키워드
(`mdot_nominal_2_kg_s=0.1`, `delta_p_nominal_2_Pa=10000`, `p_in_nominal_2_Pa=101325`, `T_in_nominal_2_K=293.15`,
`volume_2_m3=0.001`, `a_2`, `b_2`, `c_2` 등)다. 열액체 쪽은 Nu = (3² + (a Re^b Pr^c)²)^½ (508b와 같음).
"""
function SystemLevelCondenserEvaporator2PTL(; fluid=two_phase_predefined_fluid(:r134a),
        liquid=water_thermal_liquid_predefined(), keywords...)
    liquid_defaults = (pressure=101325.0, saturation=0.0, enthalpy=0.0, temperature=293.15, quality=0.0,
        volume=0.001, drop=10000.0)
    return system_level_2p_build((fluid, liquid), (SYSTEM_LEVEL_2P_CONDENSER, liquid_defaults),
        SYSTEM_LEVEL_2PTL_KEYWORDS, Dict(keywords))
end

# 기체·습공기 쪽 기본값 (Simscape 대화 상자: 0.1 kg/s, 1 kPa, 0.101325 MPa, 293.15 K, 부피 0.1 m³).
const SYSTEM_LEVEL_2P_AIR_DEFAULTS = (pressure=101325.0, saturation=0.0, enthalpy=0.0, temperature=293.15, quality=0.0,
    volume=0.1, drop=1000.0)

"""
    SystemLevelCondenserEvaporator2PG(; fluid=two_phase_predefined_fluid(:r134a), gas=DEFAULT_GAS, keywords...)

System-Level Condenser Evaporator (2P-G)다 (쪽 1 2상, 쪽 2 기체). 쪽 1 키워드는
`SystemLevelHeatExchanger2P2P`와 같다. 쪽 2 키워드는 `SystemLevelHeatExchangerGG`의 쪽 키워드
(`mdot_nominal_2_kg_s=0.1`, `delta_p_nominal_2_Pa=1000`, `p_in_nominal_2_Pa=101325`, `T_in_nominal_2_K=293.15`,
`volume_2_m3=0.1`, `a_2`, `b_2`, `c_2` 등)다. 명목점 맞춤은 `gas`로 하고, 회로망에서는 연결 묶음의 Gas Properties (G)를 쓴다.
"""
function SystemLevelCondenserEvaporator2PG(; fluid=two_phase_predefined_fluid(:r134a), gas=DEFAULT_GAS, keywords...)
    return system_level_2p_build((fluid, gas), (SYSTEM_LEVEL_2P_CONDENSER, SYSTEM_LEVEL_2P_AIR_DEFAULTS),
        SYSTEM_LEVEL_2PG_KEYWORDS, Dict(keywords))
end

"""
    SystemLevelCondenserEvaporator2PMA(; fluid=two_phase_predefined_fluid(:r134a), air=DEFAULT_MOIST_AIR, keywords...)

System-Level Condenser Evaporator (2P-MA)다 (쪽 1 2상, 쪽 2 습공기). 출력은 (Q₁, Q₂ [W], 응결 W₂ [kg/s])다.
키워드는 `SystemLevelCondenserEvaporator2PG`와 같고 쪽 2 습공기 키워드 (`RH_in_nominal_2=0.5`, `RH_init_2=0.5`,
`RH_ws_2=1`, `tau_condensation_2_s=1e-3`)가 더 있다 (`SystemLevelHeatExchangerMAMA`).
"""
function SystemLevelCondenserEvaporator2PMA(; fluid=two_phase_predefined_fluid(:r134a), air=DEFAULT_MOIST_AIR,
        keywords...)
    return system_level_2p_build((fluid, air), (SYSTEM_LEVEL_2P_CONDENSER, SYSTEM_LEVEL_2P_AIR_DEFAULTS),
        SYSTEM_LEVEL_2PMA_KEYWORDS, Dict(keywords))
end
