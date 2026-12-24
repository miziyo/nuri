# 작업 312x: N-Channel, P-Channel LDMOS FET (표면 전위 모델).
# 식은 PC 측정 docs/problems/312s-pc-probe.md 3절 (Simscape 블록을 밖에서 측정해 찾은 식, 원본 아님).

# 표면 전위 식 2의 평활 폭 [V].
const EE_LDMOS_SMOOTHING_V = 0.02
# 다이오드 접합 전하의 순방향 직선 연장 시작 (V_DB = −FC V_bi, SPICE FC와 같은 꼴, Simscape 값은 모름).
const EE_LDMOS_FORWARD_COEFFICIENT = 0.5

"""
    EELDMOSCore(polarity, thermal_V, channel, drift, oxide, diode)

LDMOS 안쪽 부품. 포트 (G', D', K, S', B): 리드 저항 안쪽 게이트·드레인·소스, 채널과 드리프트 영역 사이 K 점,
바디 B (바깥 소스 단자). P채널은 `polarity` −1로 전압과 전류의 부호만 바꾼다. 아래 식은 N채널 (바디 기준 전압).

채널 (K → S'), V_g = V_G'B − V_fb, V는 그 자리의 채널 전위:
- 공핍 전위 ψ_d: (V_g − ψ)² = γ² φ_T (e^(−ψ/φ_T) + ψ/φ_T − 1)
- 표면 전위 ψ(V): f₁ = [φ + V + ψ_d − √((ψ_d − φ − V)² + 4·0.02²)]/2, f₂ = f₁ + (ψ_d − f₁)/√(1 + ((ψ_d − f₁)/(4φ_T))²),
  ψ = f₁ + φ_T ln[((V_g − f₂)/γ)²/φ_T − f₁/φ_T + 2 − e^(−f₁/φ_T)]
- 반전 전하 q(ψ, V) = γ e/(√(b + e) + √b), e = φ_T e^((ψ − φ − V)/φ_T), b = ψ − φ_T
- 드레인 쪽 V_x = V_K/(1 + (V_K/V_sat)^(2m))^(1/(2m)), V_sat = ((ψ_d − φ)^m + (4φ_T)^m)^(1/m)
- I = β [(q₀ + q_L)/2 (ψ_L − ψ₀) + φ_T (q₀ − q_L)]

드리프트 영역 (D' → K), U = V_D'K: I = [U/R_drift + β_d Q(U)]/(1 + θ_d |U|),
Q(U) = ∫₀^U max(V_G'B − V_fb,d − V_KB − u, 0) du.

바디 다이오드 (B → D'): I = I_s (e^(V_BD'/(n φ_T)) − 1).

전하 (상태 x = (v_G'B, v_D'B, v_KB), 내부 변수 w = C_ox ẋ [A], 포트 전류 = (∂Q/∂x / C_ox) w; 소스 쪽 V_S'B는 0):
w를 V/s로 두면 nF 용량에서 값이 작아 회로망 Newton 수렴 문턱 (1e-12 max|z|)을 반올림으로 못 넘는다.
- 채널 게이트 Q_G/C_ox = V_g − ψ_m + d²/(12H), K에 Ward-Dutton 드레인 전하 −C_ox [q_m/2 − (z d/12)(1 − x − x²/5)]
  (ψ_m = (ψ₀ + ψ_L)/2, d = ψ_L − ψ₀, z = 1 + γ/(2√(ψ_m − φ_T)), q_m = (q₀ + q_L)/2, H = q_m/z + φ_T, x = d/(2H))
- 드리프트 산화막: Q = C_ox,d [V_g' − (ψ_s(V_KB) + ψ_s(V_D'B))/2], V_g' = V_G'B − V_fb,d, ψ_s(V) = min(V, max(V_g', −φ_d))
  (두 끝의 평균, 각 절반은 K와 D'의 전하). V_K = V_D' = 0이면 PC 측정 (V_a, 0, V_a + φ)이고, 나머지는 Simscape i_G 기록에서 찾았다.
- 겹침 C_gso (G'–B), C_gdo (G'–D'), 다이오드 접합 Q_j = 2 C_j0 V_bi √(1 + V_D'B/V_bi) (D'–B), 확산 TT·I (B–D')
- K–D' 기생 용량 `drift_parasitic_F` (기본 10 pF, Nuri가 더함): 채널이 포화되고 V_K > V_g'이면 K 마디에 전하가 거의 없어
  상태 v_KB의 변화율이 정해지지 않는다 (1 pF면 ln_out_5에서 회로망 특이). 드리프트 공핍 전하 (λ, γ_d 항)는 PC가 식을 찾지 않았다.
- 나머지 전하 (전하 합 0)는 B로 간다.
"""
struct EELDMOSCore <: Component
    polarity::Float64
    thermal_V::Float64
    channel_beta_A_V2::Float64
    channel_flatband_V::Float64
    channel_gamma_sqrtV::Float64
    channel_phi_V::Float64
    saturation_exponent::Float64
    drift_beta_A_V2::Float64
    drift_flatband_V::Float64
    drift_phi_V::Float64
    drift_theta_1_V::Float64
    drift_resistance_Ohm::Float64
    channel_oxide_F::Float64
    drift_oxide_F::Float64
    gate_source_overlap_F::Float64
    gate_drain_overlap_F::Float64
    diode_saturation_A::Float64
    diode_emission::Float64
    diode_builtin_V::Float64
    diode_junction_F::Float64
    diode_transit_s::Float64
    drift_parasitic_F::Float64
end

port_domains(::EELDMOSCore) = (Electrical, Electrical, Electrical, Electrical, Electrical)
component_states(::EELDMOSCore) = 3
component_internals(::EELDMOSCore) = 3
initial_states(::EELDMOSCore) = [0.0, 0.0, 0.0]
is_linear(::EELDMOSCore) = false

# 공핍 전위 함수 G(ψ) = V_g − ψ − sign(ψ) γ √(φ_T g(ψ)), g = e^(−ψ/φ_T) + ψ/φ_T − 1 (ψ에 대해 줄어든다).
function ee_ldmos_depletion_balance(gamma, thermal_V, gate_V, surface_V)
    x = surface_V / thermal_V
    shape = expm1(-x) + x
    return gate_V - surface_V - sign(surface_V) * gamma * sqrt(thermal_V * max(shape, 0.0))
end

"""
    ee_ldmos_depletion_V(gamma, thermal_V, gate_V)

공핍 전위 ψ_d. (V_g − ψ)² = γ² φ_T (e^(−ψ/φ_T) + ψ/φ_T − 1)의 해 (V_g < 0이면 축적, ψ < 0)를 이분법으로 풀고,
이중수 `gate_V`에는 음함수 미분 ∂ψ/∂V_g = 1/(1 + γ √φ_T g'/(2√g))를 붙인다.
"""
function ee_ldmos_depletion_V(gamma, thermal_V, gate_V)
    value_V = dual_value(gate_V)
    low_V = min(value_V, 0.0)
    high_V = max(value_V, 0.0)
    for _ in 1:100
        middle_V = (low_V + high_V) / 2
        if middle_V <= low_V || middle_V >= high_V
            break
        end
        if ee_ldmos_depletion_balance(gamma, thermal_V, value_V, middle_V) > 0
            low_V = middle_V
        else
            high_V = middle_V
        end
    end
    surface_V = (low_V + high_V) / 2
    # ∂G/∂ψ (ψ = 0 근처는 g ≈ x²/2 극한).
    x = surface_V / thermal_V
    shape = expm1(-x) + x
    if abs(x) < 1e-8 || shape <= 0
        slope = -1 - gamma / sqrt(2 * thermal_V)
    else
        slope = -1 - sign(surface_V) * gamma * sqrt(thermal_V) * (-expm1(-x)) / thermal_V / (2 * sqrt(shape))
    end
    # 값은 그대로 두고 V_g의 미분만 옮긴다: ψ = ψ* − (V_g − V_g*)/slope.
    return surface_V - (gate_V - value_V) / slope
end

# 표면 전위 ψ(V) (식 2~4). 축적 (V_g < 0)에서도 같은 식이 ψ ≈ ψ_d를 준다 (V_g = 0에서 끊기지 않게 같은 식을 쓴다).
function ee_ldmos_surface_V(core::EELDMOSCore, gate_V, depletion_V, channel_V)
    phi = core.channel_phi_V
    thermal_V = core.thermal_V
    difference_V = depletion_V - phi - channel_V
    first_V = (phi + channel_V + depletion_V - sqrt(difference_V^2 + 4 * EE_LDMOS_SMOOTHING_V^2)) / 2
    gap_V = depletion_V - first_V
    second_V = first_V + gap_V / sqrt(1 + (gap_V / (4 * thermal_V))^2)
    # Newton 반복 중 물리 범위 밖 (채널 전위가 크게 음수) 값에서 지수가 넘치지 않게 f₁ ≥ −20 φ_T로 자른다.
    first_V = max(first_V, -20 * thermal_V)
    argument = ((gate_V - second_V) / core.channel_gamma_sqrtV)^2 / thermal_V - first_V / thermal_V + 2 -
        exp(-first_V / thermal_V)
    return first_V + thermal_V * log(max(argument, 1e-300))
end

# 반전 전하 q (V 단위).
function ee_ldmos_inversion_V(core::EELDMOSCore, surface_V, channel_V)
    thermal_V = core.thermal_V
    excess = thermal_V * exp((surface_V - core.channel_phi_V - channel_V) / thermal_V)
    base = surface_V - thermal_V
    # b < 0 (약한 반전 아래)이면 b = 0으로 둔다 (√0의 미분은 무한이라 이중수에 넣지 않는다).
    if dual_value(base) <= 0
        return core.channel_gamma_sqrtV * excess / sqrt(excess)
    end
    return core.channel_gamma_sqrtV * excess / (sqrt(base + excess) + sqrt(base))
end

# 채널 양 끝의 (ψ₀, ψ_L, q₀, q_L)과 공핍 전위. V₀ = V_S'B, V_K = V_KB (모두 바디 기준).
function ee_ldmos_channel_ends(core::EELDMOSCore, gate_bulk_V, source_V, k_V)
    gate_V = gate_bulk_V - core.channel_flatband_V
    depletion_V = ee_ldmos_depletion_V(core.channel_gamma_sqrtV, core.thermal_V, gate_V)
    m = core.saturation_exponent
    # 포화 전압 V_sat = ((ψ_d − φ)^m + (4φ_T)^m)^(1/m) (문턱 아래는 4φ_T).
    above_V = max(depletion_V - core.channel_phi_V, 0.0)
    saturation_V = (above_V^m + (4 * core.thermal_V)^m)^(1 / m)
    relative_V = k_V - source_V
    drain_V = source_V + relative_V / (1 + (abs(relative_V) / saturation_V)^(2m))^(1 / (2m))
    source_surface_V = ee_ldmos_surface_V(core, gate_V, depletion_V, source_V)
    drain_surface_V = ee_ldmos_surface_V(core, gate_V, depletion_V, drain_V)
    source_charge_V = ee_ldmos_inversion_V(core, source_surface_V, source_V)
    drain_charge_V = ee_ldmos_inversion_V(core, drain_surface_V, drain_V)
    return gate_V, depletion_V, source_surface_V, drain_surface_V, source_charge_V, drain_charge_V
end

"""
    ee_ldmos_channel_A(core, gate_bulk_V, source_V, k_V)

채널 전류 (K → S', N채널 방향) I = β [(q₀ + q_L)/2 (ψ_L − ψ₀) + φ_T (q₀ − q_L)].
"""
function ee_ldmos_channel_A(core::EELDMOSCore, gate_bulk_V, source_V, k_V)
    _, _, source_surface_V, drain_surface_V, source_charge_V, drain_charge_V =
        ee_ldmos_channel_ends(core, gate_bulk_V, source_V, k_V)
    return core.channel_beta_A_V2 * ((source_charge_V + drain_charge_V) / 2 * (drain_surface_V - source_surface_V) +
        core.thermal_V * (source_charge_V - drain_charge_V))
end

# ∫₀^U max(V_a − u, 0) du. 원시 함수 F(u) = V_a u − u²/2 (u ≤ V_a), V_a²/2 (u > V_a).
function ee_ldmos_accumulation_V2(accumulation_V, drop_V)
    antiderivative(u) = u <= accumulation_V ? accumulation_V * u - u^2 / 2 : accumulation_V^2 / 2
    return antiderivative(drop_V) - antiderivative(0.0 * drop_V)
end

"""
    ee_ldmos_drift_A(core, gate_bulk_V, k_V, drain_V)

드리프트 영역 전류 (D' → K) I = [U/R_drift + β_d Q(U)]/(1 + θ_d |U|), U = V_D'B − V_KB.
"""
function ee_ldmos_drift_A(core::EELDMOSCore, gate_bulk_V, k_V, drain_V)
    drop_V = drain_V - k_V
    accumulation_V = gate_bulk_V - core.drift_flatband_V - k_V
    charge_V2 = ee_ldmos_accumulation_V2(accumulation_V, drop_V)
    return (drop_V / core.drift_resistance_Ohm + core.drift_beta_A_V2 * charge_V2) /
        (1 + core.drift_theta_1_V * abs(drop_V))
end

# 바디 다이오드 전류 (B → D'). 지수는 x = 40 위에서 접선 (넘침 방지).
function ee_ldmos_diode_A(core::EELDMOSCore, bulk_drain_V)
    x = bulk_drain_V / (core.diode_emission * core.thermal_V)
    exponential = x > EE_IGBT_EXPONENT_LIMIT ? (x - EE_IGBT_EXPONENT_LIMIT + 1) * exp(EE_IGBT_EXPONENT_LIMIT) : exp(x)
    return core.diode_saturation_A * (exponential - 1)
end

# 접합 전하 Q_j(V_DB) = 2 C_j0 V_bi √(1 + V/V_bi). V < −FC V_bi이면 용량을 직선으로 연장한다.
function ee_ldmos_junction_C(core::EELDMOSCore, drain_bulk_V)
    builtin_V = core.diode_builtin_V
    capacitance_F = core.diode_junction_F
    start_V = -EE_LDMOS_FORWARD_COEFFICIENT * builtin_V
    if drain_bulk_V >= start_V
        return 2 * capacitance_F * builtin_V * sqrt(1 + drain_bulk_V / builtin_V)
    end
    ratio = 1 + start_V / builtin_V
    start_C = 2 * capacitance_F * builtin_V * sqrt(ratio)
    start_F = capacitance_F / sqrt(ratio)
    slope_F_V = -capacitance_F / (2 * builtin_V * ratio^1.5)
    step_V = drain_bulk_V - start_V
    return start_C + start_F * step_V + slope_F_V * step_V^2 / 2
end

# 드리프트 산화막 전하 Q/C_ox = V_g' − (ψ_s(V_K) + ψ_s(V_D'))/2 (V_g' = V_GB − V_fb,d, 바디 기준): 두 끝의 평균이다.
# 표면 전위 ψ_s(V) = min(V, max(V_g', −φ)): 축적 (V_g' > V)이면 V, 공핍이면 V_g' (전하 0), 정공 반전 (V_g' < −φ)이면 −φ에 묶인다.
# - V_K = V_D' = 0이면 PC 측정 (V_a, 0, V_a + φ)과 같다.
# - Simscape 기록 i_G에서 찾았다: 한쪽 끝만 축적이면 결합 용량이 C_ox/2 (ln_out_5, ln_drift), 두 끝 모두 V > V_g'이면 0 (ln_out_3).
#   각 끝의 절반은 그 마디 (K, D')의 전하로 둔다.
# min·max는 √((a−b)² + ε²)로 매끄럽게 한다. ε² 1.2e-3 V²는 ln_out_3 꼬리 (C ≈ C_ox ε²/(4V_a²))에 맞춘 값이다.
const EE_LDMOS_OXIDE_SMOOTHING_V2 = 1.2e-3
ee_ldmos_smooth_min(a, b) = (a + b - sqrt((a - b)^2 + EE_LDMOS_OXIDE_SMOOTHING_V2)) / 2
"""
    ee_ldmos_drift_oxide_V(gate_V, k_V, drain_V, phi_V) -> (K 쪽, D' 쪽)

드리프트 산화막 전하 / C_ox의 두 끝 몫 (각각 전체의 절반).
"""
function ee_ldmos_drift_oxide_V(gate_V, k_V, drain_V, phi_V)
    pinned_V = -ee_ldmos_smooth_min(-gate_V, phi_V)
    return (gate_V - ee_ldmos_smooth_min(k_V, pinned_V)) / 2, (gate_V - ee_ldmos_smooth_min(drain_V, pinned_V)) / 2
end

"""
    ee_ldmos_charges(core, gate_bulk_V, drain_bulk_V, k_V) -> (Q_G', Q_D', Q_K)

N채널 방향 전하 [C]. 바디 전하는 −(합)이다 (`EELDMOSCore` 식).
"""
function ee_ldmos_charges(core::EELDMOSCore, gate_bulk_V, drain_bulk_V, k_V)
    source_V = 0.0 * k_V
    gate_V, depletion_V, source_surface_V, drain_surface_V, source_charge_V, drain_charge_V =
        ee_ldmos_channel_ends(core, gate_bulk_V, source_V, k_V)
    thermal_V = core.thermal_V
    oxide_F = core.channel_oxide_F
    middle_V = (source_surface_V + drain_surface_V) / 2
    span_V = drain_surface_V - source_surface_V
    # z = 1 + γ/(2√(ψ_m − φ_T)). 약한 반전 아래 (ψ_m ≤ φ_T)는 √ 안을 매끄럽게 양수로 둔다 (전하가 거의 0인 곳).
    above_V = middle_V - thermal_V
    positive_V = (above_V + sqrt(above_V^2 + 1e-6)) / 2
    slope = 1 + core.channel_gamma_sqrtV / (2 * sqrt(positive_V))
    mean_charge_V = (source_charge_V + drain_charge_V) / 2
    spread_V = mean_charge_V / slope + thermal_V
    x = span_V / (2 * spread_V)
    channel_gate_C = oxide_F * (gate_V - middle_V + span_V^2 / (12 * spread_V))
    channel_drain_C = -oxide_F * (mean_charge_V / 2 - slope * span_V / 12 * (1 - x - x^2 / 5))
    drift_k_V, drift_drain_V = ee_ldmos_drift_oxide_V(gate_bulk_V - core.drift_flatband_V, k_V, drain_bulk_V,
        core.drift_phi_V)
    drift_k_C = core.drift_oxide_F * drift_k_V
    drift_drain_C = core.drift_oxide_F * drift_drain_V
    source_overlap_C = core.gate_source_overlap_F * gate_bulk_V
    drain_overlap_C = core.gate_drain_overlap_F * (gate_bulk_V - drain_bulk_V)
    junction_C = ee_ldmos_junction_C(core, drain_bulk_V)
    diffusion_C = core.diode_transit_s * ee_ldmos_diode_A(core, -drain_bulk_V)
    parasitic_C = core.drift_parasitic_F * (k_V - drain_bulk_V)
    gate_C = channel_gate_C + drift_k_C + drift_drain_C + source_overlap_C + drain_overlap_C
    drain_C = -drain_overlap_C - drift_drain_C + junction_C - diffusion_C - parasitic_C
    k_C = channel_drain_C - drift_k_C + parasitic_C
    return gate_C, drain_C, k_C
end

@inline function evaluate!(residual, jacobian, component::EELDMOSCore, view, point, mode)
    polarity = component.polarity
    # 정적 전류: 마디 전압 5개에 대한 이중수 (N채널 방향 전압 = polarity × 마디 전압).
    gate, drain, k, source, bulk = seed_duals((across(point, view, 1), across(point, view, 2), across(point, view, 3),
        across(point, view, 4), across(point, view, 5)))
    gate_bulk_V = polarity * (gate - bulk)
    drain_bulk_V = polarity * (drain - bulk)
    k_bulk_V = polarity * (k - bulk)
    source_bulk_V = polarity * (source - bulk)
    channel_A = ee_ldmos_channel_A(component, gate_bulk_V, source_bulk_V, k_bulk_V)
    drift_A = ee_ldmos_drift_A(component, gate_bulk_V, k_bulk_V, drain_bulk_V)
    diode_A = ee_ldmos_diode_A(component, -drain_bulk_V)
    # 포트로 들어가는 전류 (G', D', K, S', B).
    static_flows = (0.0 * gate, polarity * (drift_A - diode_A), polarity * (channel_A - drift_A), -polarity * channel_A,
        polarity * diode_A)
    # 전하: 상태 3개에 대한 이중수로 ∂Q/∂x를 구한다. 포트 전류 = ∂Q/∂x w (P채널은 polarity²=1).
    state_gate, state_drain, state_k = seed_duals((polarity * state(point, view, 1), polarity * state(point, view, 2),
        polarity * state(point, view, 3)))
    charges = ee_ldmos_charges(component, state_gate, state_drain, state_k)
    rates = (internal(point, view, 1), internal(point, view, 2), internal(point, view, 3))
    charge_rows = (charges[1], charges[2], charges[3])
    nodes = (port_node(view, 1), port_node(view, 2), port_node(view, 3), port_node(view, 4), port_node(view, 5))
    for port in 1:5
        flow_A = dual_value(static_flows[port])
        # 전하 전류: G', D', K는 자기 전하, S'는 0, B는 −(합).
        for j in 1:3
            coefficient = ee_ldmos_charge_coefficient(charge_rows, port, j) / component.channel_oxide_F
            flow_A += coefficient * rates[j]
            add_jacobian!(jacobian, nodes[port], view.internals[j], coefficient)
        end
        add_flow!(residual, view, port, flow_A)
        for column in 1:5
            add_jacobian!(jacobian, nodes[port], nodes[column], static_flows[port].partials[column])
        end
    end
    # 상태 = 단자 전압 (바디 기준).
    add_equation!(residual, view, 1, across(point, view, 1) - across(point, view, 5) - state(point, view, 1))
    stamp_across_difference!(jacobian, view, 1, 1, 5)
    add_equation!(residual, view, 2, across(point, view, 2) - across(point, view, 5) - state(point, view, 2))
    stamp_across_difference!(jacobian, view, 2, 2, 5)
    add_equation!(residual, view, 3, across(point, view, 3) - across(point, view, 5) - state(point, view, 3))
    stamp_across_difference!(jacobian, view, 3, 3, 5)
    return nothing
end

# 포트 port의 ∂Q/∂x_j (G', D', K는 자기 전하, S'는 0, B는 −(세 전하 합)).
function ee_ldmos_charge_coefficient(charge_rows, port, j)
    if port <= 3
        return charge_rows[port].partials[j]
    elseif port == 4
        return 0.0
    end
    return -(charge_rows[1].partials[j] + charge_rows[2].partials[j] + charge_rows[3].partials[j])
end

@inline function state_derivatives!(dx, component::EELDMOSCore, view, point, mode)
    dx[view.states[1]] = internal(point, view, 1) / component.channel_oxide_F
    dx[view.states[2]] = internal(point, view, 2) / component.channel_oxide_F
    dx[view.states[3]] = internal(point, view, 3) / component.channel_oxide_F
    return nothing
end

# Newton 보정 z ← z − s Δz에서 다이오드 순방향 전압 V_BD'가 1 V를 넘어 0.2 V보다 크게 오르면 s를 줄인다.
function newton_step_scale(component::EELDMOSCore, view, point, step)
    drain_change = -ee_igbt_step_entry(view, step, 2)
    bulk_change = -ee_igbt_step_entry(view, step, 5)
    forward_V = component.polarity * (across(point, view, 5) - across(point, view, 2))
    scale = ee_igbt_junction_scale(forward_V, component.polarity * (bulk_change - drain_change))
    return max(scale, 1e-3)
end

"""
    LDMOSFET(; polarity=:n, channel_beta_A_V2=11.6, channel_flatband_V=-1.05, channel_gamma_sqrtV=3.4,
             channel_phi_V=0.95, saturation_exponent=8, drift_beta_A_V2=0.01, drift_flatband_V=-0.1,
             drift_phi_V=0.95, drift_theta_1_V=0.1, gate_resistance_Ohm=8.4, drain_resistance_Ohm=0.07,
             source_resistance_Ohm=1e-4, drift_resistance_Ohm=0.1, channel_oxide_F=1600e-12, drift_oxide_F=1000e-12,
             gate_source_overlap_F=15e-12, gate_drain_overlap_F=15e-12, diode_saturation_A=1e-13, diode_emission=1,
             diode_builtin_V=0.6, diode_junction_F=1800e-12, diode_transit_s=50e-9, drift_parasitic_F=1e-11,
             measurement_temperature_K=298.15, temperature_K=298.15)

N-Channel·P-Channel LDMOS FET (합성 부품, 포트 G, D, S). 회로는 G − R_G − G', D − R_D − D' − (드리프트) − K −
(채널) − S' − R_S − S, 바디 다이오드와 전하는 `EELDMOSCore`. 기본값은 Simscape 블록 기본값 (PC 측정 6절).
P채널 (`polarity=:p`)도 매개변수는 양수 그대로 넣는다.

온도 (r = T/T_m, ΔT = T − T_m, PC 측정 3절): β r^(−1.3) (채널, 드리프트), V_fb + 0.0005 ΔT, φ − 8.5e-4 ΔT,
R_D·R_S·R_drift r^(−0.95) (온도가 오르면 작아진다, Simscape대로), θ_d r^(−1.04), φ_T = kT/q.
"""
struct LDMOSFET <: CompositeComponent
    parts::Vector{Tuple{String, Component, Tuple}}
    core::EELDMOSCore
end

composite_port_domains(::LDMOSFET) = (Electrical, Electrical, Electrical)
composite_parts(component::LDMOSFET) = component.parts

function LDMOSFET(; polarity=:n, channel_beta_A_V2=11.6, channel_flatband_V=-1.05, channel_gamma_sqrtV=3.4,
        channel_phi_V=0.95, saturation_exponent=8, drift_beta_A_V2=0.01, drift_flatband_V=-0.1, drift_phi_V=0.95,
        drift_theta_1_V=0.1, gate_resistance_Ohm=8.4, drain_resistance_Ohm=0.07, source_resistance_Ohm=1e-4,
        drift_resistance_Ohm=0.1, channel_oxide_F=1600e-12, drift_oxide_F=1000e-12, gate_source_overlap_F=15e-12,
        gate_drain_overlap_F=15e-12, diode_saturation_A=1e-13, diode_emission=1, diode_builtin_V=0.6,
        diode_junction_F=1800e-12, diode_transit_s=50e-9, drift_parasitic_F=1e-11, measurement_temperature_K=298.15,
        temperature_K=298.15)
    if polarity == :n
        polarity_sign = 1.0
    elseif polarity == :p
        polarity_sign = -1.0
    else
        throw(ArgumentError("polarity must be :n or :p"))
    end
    measured_K = ee_positive_parameter(measurement_temperature_K, :measurement_temperature_K)
    device_K = ee_positive_parameter(temperature_K, :temperature_K)
    ratio = device_K / measured_K
    rise_K = device_K - measured_K
    resistance_factor = ratio^-0.95
    beta_factor = ratio^-1.3
    core = EELDMOSCore(polarity_sign, ee_igbt_thermal_V(device_K),
        beta_factor * ee_positive_parameter(channel_beta_A_V2, :channel_beta_A_V2),
        Float64(channel_flatband_V) + 0.0005 * rise_K,
        ee_positive_parameter(channel_gamma_sqrtV, :channel_gamma_sqrtV),
        ee_positive_parameter(channel_phi_V, :channel_phi_V) - 8.5e-4 * rise_K,
        ee_positive_parameter(saturation_exponent, :saturation_exponent),
        beta_factor * ee_nonnegative_parameter(drift_beta_A_V2, :drift_beta_A_V2),
        Float64(drift_flatband_V) + 0.0005 * rise_K,
        ee_positive_parameter(drift_phi_V, :drift_phi_V) - 8.5e-4 * rise_K,
        ratio^-1.04 * ee_nonnegative_parameter(drift_theta_1_V, :drift_theta_1_V),
        resistance_factor * ee_positive_parameter(drift_resistance_Ohm, :drift_resistance_Ohm),
        ee_positive_parameter(channel_oxide_F, :channel_oxide_F),
        ee_nonnegative_parameter(drift_oxide_F, :drift_oxide_F),
        ee_nonnegative_parameter(gate_source_overlap_F, :gate_source_overlap_F),
        ee_nonnegative_parameter(gate_drain_overlap_F, :gate_drain_overlap_F),
        ee_positive_parameter(diode_saturation_A, :diode_saturation_A),
        ee_positive_parameter(diode_emission, :diode_emission),
        ee_positive_parameter(diode_builtin_V, :diode_builtin_V),
        ee_nonnegative_parameter(diode_junction_F, :diode_junction_F),
        ee_nonnegative_parameter(diode_transit_s, :diode_transit_s),
        ee_positive_parameter(drift_parasitic_F, :drift_parasitic_F))
    parts = Tuple{String, Component, Tuple}[
        ("gate_resistor", Resistor(; resistance_Ohm=ee_positive_parameter(gate_resistance_Ohm, :gate_resistance_Ohm)),
            (1, "gate")),
        ("drain_resistor", Resistor(; resistance_Ohm=resistance_factor *
            ee_positive_parameter(drain_resistance_Ohm, :drain_resistance_Ohm)), (2, "drain")),
        ("source_resistor", Resistor(; resistance_Ohm=resistance_factor *
            ee_positive_parameter(source_resistance_Ohm, :source_resistance_Ohm)), ("source", 3)),
        ("core", core, ("gate", "drain", "k", "source", 3))]
    return LDMOSFET(parts, core)
end

"""
    NChannelLDMOS(; keywords...)

Simscape 블록 N-Channel LDMOS FET. `LDMOSFET(; polarity=:n, keywords...)`와 같다.
"""
NChannelLDMOS(; keywords...) = LDMOSFET(; polarity=:n, keywords...)

"""
    PChannelLDMOS(; keywords...)

Simscape 블록 P-Channel LDMOS FET. `LDMOSFET(; polarity=:p, keywords...)`와 같다. 매개변수는 양수 그대로 넣는다.
"""
PChannelLDMOS(; keywords...) = LDMOSFET(; polarity=:p, keywords...)
