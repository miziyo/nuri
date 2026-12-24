# 작업 312y: SPICE NIGBT (Hefner IGBT 모델).
# 식은 PC 측정 docs/problems/312s-pc-probe.md 4절 (Simscape 블록을 밖에서 측정해 공개 Hefner 식과 맞춘 것, 원본 아님).

# 상수 (PC 측정 4절, 300.15 K). k는 SPICE2 값 (V_ebd 기록과 1e-6 V 안에서 맞음, k 1.3806503e-23이면 1.4e-5 V 차이).
const EE_NIGBT_CHARGE_C = 1.6021918e-19
const EE_NIGBT_BOLTZMANN_J_K = 1.3806226e-23
const EE_NIGBT_PERMITTIVITY_F_M = 1.0359e-10
const EE_NIGBT_INTRINSIC_M3 = 1.45e16
const EE_NIGBT_TEMPERATURE_K = 300.15
# 용량 상태 변화율의 척도 [F] (내부 변수 w = C_ref ẋ [A]).
const EE_NIGBT_RATE_F = 1e-9
# 상태 y (접합 전압) 변화율의 척도 [F] (w₃ = C_y ẏ).
const EE_NIGBT_JUNCTION_RATE_F = 1e-9
# 이미터 접합의 최소 용량 [F] (Nuri가 더함): Q ≈ 0에서 ∂Q/∂y가 1e-18 F까지 작아져 회로망 Newton이 실패한다.
const EE_NIGBT_JUNCTION_MINIMUM_F = 1e-12
# P₀ 지수의 상한 (y/φ_T).
const EE_NIGBT_EXPONENT_LIMIT = 40.0
# 접합 전압 V + 0.6의 하한 [V]. 그 아래 공핍 폭·전하는 직선으로 잇는다.
const EE_NIGBT_JUNCTION_FLOOR_V = 0.06

"""
    EENIGBTCore(...)

SPICE NIGBT 안쪽 부품 (Hefner 모델). 포트 (G, C, E, B): 게이트, 컬렉터 (애노드), 이미터 (캐소드), 안쪽 베이스 B
(MOSFET 드레인). 전압은 V_ge = V_G − V_E, V_bc = V_B − V_E (MOSFET V_ds), V_cb = V_C − V_B.

- 공핍 폭 W₀ = √(2ε(V_bc + 0.6)/(q N_B)), W_bcj = [W₀ + W_B − √((W_B − W₀)² + 0.01 W_B²)]/2, W = W_B − W_bcj,
  Q_B = q A W N_B, C_bcj = εA/W_bcj
- b = μ_n/μ_p, D_p = μ_p φ_T, D = 2φ_T μ_n μ_p/(μ_n + μ_p), L = √(D τ)
- P₀ = Q/(q A L tanh(W/2L)), V_ebd = φ_T ln[(P₀/n_i² + 1/N_B)(N_B + P₀)] − (D/μ_n) ln((P₀ + N_B)/N_B)
- V_ae = I_T R_b, R_b = W/(q A μ_eff n_eff), μ_eff = μ_n + μ_p P_m/(P_m + N_B), P_m = P₀/(2cosh(W/2L)),
  n_eff = (W/2L) R/atanh[R tanh(W/2L)/(N_B + c tanh(W/2L))], c = P₀/sinh(W/L), R = √(N_B² + c²)
- 그래서 I_T = (V_cb − V_ebd)/R_b (V_CE = V_ae + V_ebd + V_bc)
- I_css = I_T/(1 + b) + 4b D_p Q/((1 + b)W²), I_bss = Q/τ + (4N_B²/n_i²)(Q/Q_B)² J_sne A,
  I_ccer = C_bcj Q/(3Q_B) dV_bc/dt, dQ/dt = I_T − I_css − I_bss − I_ccer
- MOSFET (B → E): V_ds < (V_gs − V_T)/K_F이면 K_P K_F ((V_gs − V_T)V_ds − K_F V_ds²/2)/(1 + θ(V_gs − V_T)),
  아니면 K_P (V_gs − V_T)²/2/(1 + θ(V_gs − V_T)), V_gs ≤ V_T이면 0
- 증배 I_mult = (M − 1)(I_mos + I_css + I_ccer) (B → E), M = 1/(1 − (V_bc/BV)^BVN), BV = BVF 5.34e13 N_B[1/cm³]^(−0.75)
  (증배가 들어가는 곳은 sn_high 기록의 I_bss − I_mos에서 찾았다)
- 전하: C_gs v_ge (G–E), 게이트-드레인 Q_dg (드레인 쪽): V_gd > V_TD이면 −C_ox V_gd, 아니면
  q N_B ε A_gd/C_oxd [x − ln(1 + x)] − C_ox V_TD, x = (C_oxd/ε)√(2ε(V_TD − V_gd)/(q N_B)), C_ox = C_oxd A_gd;
  드레인-소스 Q_ds = q N_B (A − A_gd) √(2ε(V_bc + 0.6)/(q N_B)) (B–E)

상태 (v_ge, v_bc, y), 내부 변수 (C_ref v̇_ge, C_ref v̇_bc, C_y ẏ) [A]. y는 이미터 접합 전압으로
P₀ = (n_i²/N_B)(e^(y/φ_T) − 1)이다 (`ee_nigbt_carrier`). Q를 상태로 두면 Q ≈ 0에서 V_ebd의 로그가 특이해 BDF 걸음이
실패한다. V_bc + 0.6 < 0.06 V 아래 공핍 폭·전하는 직선 연장, P₀ < 0이면 V_ae는 P₀ = 0 값이다 (Nuri가 정함).
전자-정공 산란에 의한 이동도 감소 (PC 측정 0.03 %), 생성 전류, 온도 의존은 없다.
"""
struct EENIGBTCore <: Component
    area_m2::Float64
    gate_drain_area_m2::Float64
    electron_mobility::Float64
    hole_mobility::Float64
    base_doping_m3::Float64
    base_width_m::Float64
    lifetime_s::Float64
    emitter_saturation_A_m2::Float64
    transconductance_A_V2::Float64
    linear_factor::Float64
    threshold_V::Float64
    theta_1_V::Float64
    breakdown_V::Float64
    breakdown_exponent::Float64
    gate_source_F::Float64
    gate_drain_oxide_F_m2::Float64
    gate_drain_threshold_V::Float64
    thermal_V::Float64
    initial_junction_V::Float64
end

port_domains(::EENIGBTCore) = (Electrical, Electrical, Electrical, Electrical)
component_states(::EENIGBTCore) = 3
component_internals(::EENIGBTCore) = 3
initial_states(component::EENIGBTCore) = [0.0, 0.0, component.initial_junction_V]
is_linear(::EENIGBTCore) = false

# atanh, cosh, sinh (LocalDual에는 exp, log만 있다).
ee_nigbt_atanh(y) = log((1 + y) / (1 - y)) / 2
ee_nigbt_cosh(y) = (exp(y) + exp(-y)) / 2
ee_nigbt_sinh(y) = (exp(y) - exp(-y)) / 2

# √(2ε(V + 0.6)/(q N_B)) (V + 0.6 아래쪽은 하한에서 직선 연장).
function ee_nigbt_depletion_m(core::EENIGBTCore, junction_V)
    scale = 2 * EE_NIGBT_PERMITTIVITY_F_M / (EE_NIGBT_CHARGE_C * core.base_doping_m3)
    shifted_V = junction_V + 0.6
    floor_V = EE_NIGBT_JUNCTION_FLOOR_V
    if dual_value(shifted_V) >= floor_V
        return sqrt(scale * shifted_V)
    end
    root = sqrt(scale * floor_V)
    return root + scale / (2 * root) * (shifted_V - floor_V)
end

"""
    ee_nigbt_base(core, base_emitter_V) -> (W, W_bcj, Q_B, C_bcj)

준중성 베이스 폭 W [m], 공핍 폭 W_bcj, 배경 전하 Q_B [C], 접합 용량 C_bcj [F].
"""
function ee_nigbt_base(core::EENIGBTCore, base_emitter_V)
    width = core.base_width_m
    zero_width = ee_nigbt_depletion_m(core, base_emitter_V)
    junction_width = (zero_width + width - sqrt((width - zero_width)^2 + 0.01 * width^2)) / 2
    neutral_width = width - junction_width
    background_C = EE_NIGBT_CHARGE_C * core.area_m2 * neutral_width * core.base_doping_m3
    junction_F = EE_NIGBT_PERMITTIVITY_F_M * core.area_m2 / junction_width
    return neutral_width, junction_width, background_C, junction_F
end

function ee_nigbt_diffusion(core::EENIGBTCore)
    electron = core.electron_mobility
    hole = core.hole_mobility
    ambipolar = 2 * core.thermal_V * electron * hole / (electron + hole)
    return ambipolar, sqrt(ambipolar * core.lifetime_s)
end

"""
    ee_nigbt_carrier(core, junction_V) -> P₀ [1/m³]

상태 접합 전압 y에서 P₀ = (n_i²/N_B)(e^(y/φ_T) − 1). 그러면 V_ebd = y + (φ_T − D/μ_n) ln(1 + P₀/N_B)다
(Hefner의 V_ebd 식을 P₀에 대해 푼 꼴). y < 0이면 P₀는 −n_i²/N_B에 가깝게 작아져 Q가 자연스럽게 막힌다.
"""
function ee_nigbt_carrier(core::EENIGBTCore, junction_V)
    scale = EE_NIGBT_INTRINSIC_M3^2 / core.base_doping_m3
    x = junction_V / core.thermal_V
    # x > 40 (y ≈ 1 V, P₀ ≈ 2e29 1/m³)은 접선으로 잇는다 (BDF 예측값이 넘쳐도 유한하게).
    if x > EE_NIGBT_EXPONENT_LIMIT
        return scale * (expm1(EE_NIGBT_EXPONENT_LIMIT) + exp(EE_NIGBT_EXPONENT_LIMIT) * (x - EE_NIGBT_EXPONENT_LIMIT))
    end
    return scale * expm1(x)
end

# dP₀/dy [1/(m³·V)].
function ee_nigbt_carrier_slope(core::EENIGBTCore, junction_V)
    scale = EE_NIGBT_INTRINSIC_M3^2 / core.base_doping_m3
    x = min(junction_V / core.thermal_V, EE_NIGBT_EXPONENT_LIMIT)
    return scale * exp(x) / core.thermal_V
end

"""
    ee_nigbt_charge(core, junction_V, base_emitter_V) -> Q [C]

베이스 초과 전하 Q = P₀ q A L tanh(W/2L).
"""
function ee_nigbt_charge(core::EENIGBTCore, junction_V, base_emitter_V)
    return ee_nigbt_carrier(core, junction_V) * ee_nigbt_charge_per_carrier(core, base_emitter_V)
end

# Q/P₀ = q A L tanh(W/2L) [C·m³].
function ee_nigbt_charge_per_carrier(core::EENIGBTCore, base_emitter_V)
    neutral_width = ee_nigbt_base(core, base_emitter_V)[1]
    length_m = ee_nigbt_diffusion(core)[2]
    return EE_NIGBT_CHARGE_C * core.area_m2 * length_m * tanh(neutral_width / (2 * length_m))
end

"""
    ee_nigbt_currents(core, gate_emitter_V, base_emitter_V, collector_base_V, base_rate_V_s, junction_V, charge_C)
        -> (I_T, I_css, I_bss, I_ccer, I_mos, I_mult)

`EENIGBTCore`의 전류 [A]. 단자 전압과 dV_bc/dt는 이중수여도 된다. y (junction_V)와 Q는 상태 값이다.
"""
function ee_nigbt_currents(core::EENIGBTCore, gate_emitter_V, base_emitter_V, collector_base_V, base_rate_V_s,
        junction_V, charge_C)
    q = EE_NIGBT_CHARGE_C
    doping = core.base_doping_m3
    intrinsic = EE_NIGBT_INTRINSIC_M3
    thermal_V = core.thermal_V
    neutral_width, _, background_C, junction_F = ee_nigbt_base(core, base_emitter_V)
    ambipolar, length_m = ee_nigbt_diffusion(core)
    half = neutral_width / (2 * length_m)
    half_tanh = tanh(half)
    carrier = ee_nigbt_carrier(core, junction_V)
    emitter_V = junction_V + (thermal_V - ambipolar / core.electron_mobility) * log1p(carrier / doping)
    # V_ae는 P₀ ≥ 0만 쓴다 (P₀ < 0은 −n_i²/N_B 정도로 작다).
    positive = max(carrier, 0.0)
    middle = positive / (2 * ee_nigbt_cosh(half))
    mobility = core.electron_mobility + core.hole_mobility * middle / (middle + doping)
    edge = positive / ee_nigbt_sinh(2 * half)
    root = sqrt(doping^2 + edge^2)
    effective = half * root / ee_nigbt_atanh(root * half_tanh / (doping + edge * half_tanh))
    base_Ohm = neutral_width / (q * core.area_m2 * mobility * effective)
    total_A = (collector_base_V - emitter_V) / base_Ohm
    ratio = core.electron_mobility / core.hole_mobility
    hole_diffusion = core.hole_mobility * thermal_V
    collector_A = total_A / (1 + ratio) + 4 * ratio * hole_diffusion * charge_C / ((1 + ratio) * neutral_width^2)
    base_A = charge_C / core.lifetime_s +
             4 * doping^2 / intrinsic^2 * (charge_C / background_C)^2 * core.emitter_saturation_A_m2 * core.area_m2
    displacement_A = junction_F * charge_C / (3 * background_C) * base_rate_V_s
    mos_A = ee_nigbt_mos_A(core, gate_emitter_V, base_emitter_V)
    ratio_V = max(base_emitter_V, 0.0) / core.breakdown_V
    ratio_V = ratio_V < 0.99 ? ratio_V : 0.99 + 0.0 * ratio_V
    # M − 1 = r^n/(1 − r^n) (1/(1 − r^n) − 1은 작은 r에서 소거 오차가 크다).
    power = ratio_V^core.breakdown_exponent
    multiplied_A = power / (1 - power) * (mos_A + collector_A + displacement_A)
    return total_A, collector_A, base_A, displacement_A, mos_A, multiplied_A
end

function ee_nigbt_mos_A(core::EENIGBTCore, gate_V, drain_V)
    overdrive_V = gate_V - core.threshold_V
    if dual_value(overdrive_V) <= 0
        return 0.0 * (gate_V + drain_V)
    end
    divisor = 1 + core.theta_1_V * overdrive_V
    factor = core.linear_factor
    if dual_value(drain_V) < dual_value(overdrive_V) / factor
        return core.transconductance_A_V2 * factor * (overdrive_V * drain_V - factor * drain_V^2 / 2) / divisor
    end
    return core.transconductance_A_V2 * overdrive_V^2 / 2 / divisor
end

"""
    ee_nigbt_charges(core, gate_emitter_V, base_emitter_V) -> (Q_G, Q_B)

게이트와 안쪽 베이스 전하 [C]. 이미터 전하는 −(합).
"""
function ee_nigbt_charges(core::EENIGBTCore, gate_emitter_V, base_emitter_V)
    q = EE_NIGBT_CHARGE_C
    permittivity = EE_NIGBT_PERMITTIVITY_F_M
    doping = core.base_doping_m3
    oxide_F = core.gate_drain_oxide_F_m2 * core.gate_drain_area_m2
    gate_drain_V = gate_emitter_V - base_emitter_V
    threshold_V = core.gate_drain_threshold_V
    if dual_value(gate_drain_V) > threshold_V
        drain_side_C = -oxide_F * gate_drain_V
    else
        x = core.gate_drain_oxide_F_m2 / permittivity * sqrt(2 * permittivity * (threshold_V - gate_drain_V) / (q * doping))
        drain_side_C = q * doping * permittivity * core.gate_drain_area_m2 / core.gate_drain_oxide_F_m2 * (x - log(1 + x)) -
                       oxide_F * threshold_V
    end
    source_side_C = q * doping * (core.area_m2 - core.gate_drain_area_m2) * ee_nigbt_depletion_m(core, base_emitter_V)
    return core.gate_source_F * gate_emitter_V - drain_side_C, drain_side_C + source_side_C
end

@inline function evaluate!(residual, jacobian, component::EENIGBTCore, view, point, mode)
    gate, collector, emitter, base, base_rate = seed_duals((across(point, view, 1), across(point, view, 2),
        across(point, view, 3), across(point, view, 4), internal(point, view, 2) / EE_NIGBT_RATE_F))
    junction_V = state(point, view, 3)
    # Q(y, v_bc)와 편미분 (상태로 계산).
    state_base_dual = seed_duals((state(point, view, 2),))[1]
    charge = ee_nigbt_charge(component, junction_V, state_base_dual)
    charge_C = dual_value(charge)
    charge_base_F = charge.partials[1]
    carrier_slope = ee_nigbt_carrier_slope(component, junction_V)
    charge_per_carrier = ee_nigbt_charge_per_carrier(component, state(point, view, 2))
    charge_junction_F = charge_per_carrier * carrier_slope + EE_NIGBT_JUNCTION_MINIMUM_F
    total_A, collector_A, base_A, displacement_A, mos_A, multiplied_A =
        ee_nigbt_currents(component, gate - emitter, base - emitter, collector - base, base_rate, junction_V, charge_C)
    # 이중수 5번째는 dV_bc/dt = w₂/C_ref.
    sink_A = mos_A + multiplied_A
    static_flows = (0.0 * gate, total_A, -collector_A - displacement_A - sink_A, -total_A + collector_A + displacement_A + sink_A)
    state_gate, state_base = seed_duals((state(point, view, 1), state(point, view, 2)))
    charges = ee_nigbt_charges(component, state_gate, state_base)
    rows = (charges[1].partials, (-(charges[1].partials[1] + charges[2].partials[1]),
        -(charges[1].partials[2] + charges[2].partials[2])), charges[2].partials)
    # 포트 1 G, 2 C, 3 E, 4 B. 전하 행: G = Q_G, C = 0, E = −(Q_G + Q_B), B = Q_B.
    charge_rows = (rows[1], (0.0, 0.0), rows[2], rows[3])
    rates = (internal(point, view, 1), internal(point, view, 2))
    nodes = (port_node(view, 1), port_node(view, 2), port_node(view, 3), port_node(view, 4))
    for port in 1:4
        flow = static_flows[port]
        flow_A = dual_value(flow)
        for j in 1:2
            coefficient = charge_rows[port][j] / EE_NIGBT_RATE_F
            flow_A += coefficient * rates[j]
            add_jacobian!(jacobian, nodes[port], view.internals[j], coefficient)
        end
        add_flow!(residual, view, port, flow_A)
        for column in 1:4
            add_jacobian!(jacobian, nodes[port], nodes[column], flow.partials[column])
        end
        add_jacobian!(jacobian, nodes[port], view.internals[2], flow.partials[5] / EE_NIGBT_RATE_F)
    end
    # 상태 = 단자 전압, dQ/dt = I_T − I_css − I_bss − I_ccer.
    add_equation!(residual, view, 1, across(point, view, 1) - across(point, view, 3) - state(point, view, 1))
    stamp_across_difference!(jacobian, view, 1, 1, 3)
    add_equation!(residual, view, 2, across(point, view, 4) - across(point, view, 3) - state(point, view, 2))
    stamp_across_difference!(jacobian, view, 2, 4, 3)
    # dQ/dt = ∂Q/∂y ẏ + ∂Q/∂v_bc v̇_bc = I_T − I_css − I_bss − I_ccer (ẏ = w₃/C_y, v̇_bc = w₂/C_ref).
    rate_charge_A = charge_junction_F * internal(point, view, 3) / EE_NIGBT_JUNCTION_RATE_F +
                    charge_base_F * internal(point, view, 2) / EE_NIGBT_RATE_F
    equation = rate_charge_A - (total_A - collector_A - base_A - displacement_A)
    add_equation!(residual, view, 3, dual_value(equation))
    row = view.internals[3]
    for column in 1:4
        add_jacobian!(jacobian, row, nodes[column], equation.partials[column])
    end
    add_jacobian!(jacobian, row, view.internals[2], equation.partials[5] / EE_NIGBT_RATE_F + charge_base_F / EE_NIGBT_RATE_F)
    add_jacobian!(jacobian, row, row, charge_junction_F / EE_NIGBT_JUNCTION_RATE_F)
    return nothing
end

@inline function state_derivatives!(dx, component::EENIGBTCore, view, point, mode)
    dx[view.states[1]] = internal(point, view, 1) / EE_NIGBT_RATE_F
    dx[view.states[2]] = internal(point, view, 2) / EE_NIGBT_RATE_F
    dx[view.states[3]] = internal(point, view, 3) / EE_NIGBT_JUNCTION_RATE_F
    return nothing
end

"""
    SpiceNIGBT(; AGD=5e-6, AREA=1e-5, MUN=1500, MUP=450, NB=2e14, KF=1, KP=0.38, VT=4.7, THETA=0.02, TAU=7.1e-6,
               WB=90e-6, JSNE=6.5e-13, BVF=1, BVN=4, CGS=1.24e-8, COXD=3.5e-8, VTD=1e-3, initial_charge_C=0)

Simscape SPICE NIGBT (Hefner 모델, 포트 G, C, E). 단위는 Simscape 블록 기본 단위다: AGD·AREA [m²], WB [m],
MUN·MUP [cm²/(V·s)], NB [1/cm³], JSNE [A/cm²], CGS·COXD [F/cm²], KP [A/V²], VT·VTD [V], THETA [1/V], TAU [s].
식은 `EENIGBTCore`. 소자 온도는 300.15 K로 고정이다 (온도 의존은 PC가 재지 않았다).
`initial_charge_C`는 t = 0의 베이스 전하 Q₀ [C]다 (용량 전압은 0에서 시작한다). Simscape는 Q를 시작 때 따로 맞춰
(전도 중이면 Q ≠ 0) 시작한다. 이 값을 주면 같은 시작에서 비교할 수 있다.
"""
struct SpiceNIGBT <: CompositeComponent
    parts::Vector{Tuple{String, Component, Tuple}}
    core::EENIGBTCore
end

composite_port_domains(::SpiceNIGBT) = (Electrical, Electrical, Electrical)
composite_parts(component::SpiceNIGBT) = component.parts

function SpiceNIGBT(; AGD=5e-6, AREA=1e-5, MUN=1500, MUP=450, NB=2e14, KF=1, KP=0.38, VT=4.7, THETA=0.02,
        TAU=7.1e-6, WB=90e-6, JSNE=6.5e-13, BVF=1, BVN=4, CGS=1.24e-8, COXD=3.5e-8, VTD=1e-3, initial_charge_C=0)
    area = ee_positive_parameter(AREA, :AREA)
    gate_drain_area = ee_nonnegative_parameter(AGD, :AGD)
    if gate_drain_area >= area
        throw(ArgumentError("AGD must be smaller than AREA"))
    end
    doping_cm3 = ee_positive_parameter(NB, :NB)
    breakdown_V = ee_positive_parameter(BVF, :BVF) * 5.34e13 * doping_cm3^-0.75
    core = EENIGBTCore(area, gate_drain_area, 1e-4 * ee_positive_parameter(MUN, :MUN),
        1e-4 * ee_positive_parameter(MUP, :MUP), 1e6 * doping_cm3, ee_positive_parameter(WB, :WB),
        ee_positive_parameter(TAU, :TAU), 1e4 * ee_nonnegative_parameter(JSNE, :JSNE), ee_positive_parameter(KP, :KP),
        ee_positive_parameter(KF, :KF), Float64(VT), ee_nonnegative_parameter(THETA, :THETA), breakdown_V,
        ee_positive_parameter(BVN, :BVN), 1e4 * ee_nonnegative_parameter(CGS, :CGS) * (area - gate_drain_area),
        1e4 * ee_positive_parameter(COXD, :COXD), Float64(VTD),
        EE_NIGBT_BOLTZMANN_J_K * EE_NIGBT_TEMPERATURE_K / EE_NIGBT_CHARGE_C, 0.0)
    # Q₀에서 y₀ = φ_T ln(1 + P₀ N_B/n_i²) (v_bc = 0).
    charge_C = ee_nonnegative_parameter(initial_charge_C, :initial_charge_C)
    if charge_C > 0
        carrier = charge_C / ee_nigbt_charge_per_carrier(core, 0.0)
        junction_V = core.thermal_V * log1p(carrier * core.base_doping_m3 / EE_NIGBT_INTRINSIC_M3^2)
        core = EENIGBTCore((getfield(core, name) for name in fieldnames(EENIGBTCore)[1:(end - 1)])..., junction_V)
    end
    parts = Tuple{String, Component, Tuple}[("core", core, (1, 2, 3, "base"))]
    return SpiceNIGBT(parts, core)
end
