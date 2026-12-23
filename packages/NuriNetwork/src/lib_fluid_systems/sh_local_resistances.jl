# Simscape Fluids (Hydraulics, SH) 라이브러리의 국부 저항 6개: Elbow, Gradual Area Change, Local Resistance,
# Pipe Bend, Sudden Area Change, T-junction. 유압 (Hydraulic) 분야, 압력은 계기 압력, 유량은 부피 유량 [m³/s]다.
# 원본은 보호된 파일이라 식은 PC의 Simscape 탐침에서 찾았다 (docs/reports/505h-sh-local-resistances-probe.md).
# 여섯 블록은 공통 저항 식 하나 (`sh_resistance_flow`)와 블록별 손실 계수로 만든다.

# SH 블록의 Crane 완전 난류 마찰 계수 표 (지름 [mm], f_T). Fluids (IL) 표와 절점이 다르다 (70, 525 mm).
const SH_FRICTION_DIAMETERS_MM = (5.0, 10.0, 15.0, 20.0, 25.0, 32.0, 40.0, 50.0, 70.0, 100.0, 125.0, 150.0, 225.0,
    350.0, 525.0)
const SH_FRICTION_FACTORS = (0.035, 0.029, 0.027, 0.025, 0.023, 0.022, 0.021, 0.019, 0.018, 0.017, 0.016, 0.015,
    0.014, 0.013, 0.012)
# 90° 굽은 관의 K/f_T와 굽힘 반지름 비 R/D (SH, 1 ≤ R/D ≤ 20).
const SH_BEND_RADIUS_RATIOS = (1.0, 1.5, 2.0, 3.0, 4.0, 6.0, 8.0, 10.0, 12.0, 14.0, 16.0, 20.0)
const SH_BEND_LOSS_RATIOS = (20.0, 14.0, 12.0, 12.0, 14.0, 17.0, 24.0, 30.0, 34.0, 38.0, 42.0, 50.0)
# 표 방식의 유량 문턱 q_th [m³/s].
const SH_TABLE_FLOW_THRESHOLD_M3_S = 1e-6
# 기본 Re-K 표 (Local Resistance, Sudden Area Change). 전역 가변 배열을 두지 않도록 부를 때마다 새 배열을 만든다.
sh_local_reynolds_table() = [-4000, -3000, -2000, -1000, -500, -200, -100, -50, -40, -30, -20, -15, -10, 10, 20, 30,
    40, 50, 100, 200, 500, 1000, 2000, 4000, 5000, 10000]
sh_local_loss_table() = [0.25, 0.3, 0.65, 0.9, 0.65, 0.75, 0.9, 1.15, 1.35, 1.65, 2.3, 2.8, 3.1, 5, 2.7, 1.8, 1.46,
    1.3, 0.9, 0.65, 0.42, 0.3, 0.2, 0.4, 0.42, 0.25]
# 기본 Re-K 표 (Gradual Area Change).
sh_gradual_reynolds_table() = [-10000, -5000, -4000, -2000, -1000, -500, -200, -100, -50, -40, -30, -20, -10, 10,
    20, 30, 40, 50, 100, 200, 500, 1000, 2000, 4000, 5000, 10000]
sh_gradual_loss_table() = [0.05, 0.05, 0.06, 0.09, 0.15, 0.26, 0.4, 0.61, 0.91, 1.12, 1.48, 2.23, 4.4, 4, 1.9,
    1.26, 0.94, 0.76, 0.52, 0.48, 0.42, 0.36, 0.24, 0.4, 0.42, 0.35]

"""
    SHResistanceLaw(area_m2, diameter_m, forward_loss, reverse_loss, laminar_spec, laminar_pressure_ratio,
        critical_reynolds)

SH 국부 저항의 공통 식이다. A [m²], D_h = √(4A/π) [m], K_d (A → B), K_r (B → A).
- q = A √(2/(ρ K)) Δp/(Δp² + p_cr²)^(1/4), Δp = p_A − p_B.
- K = (K_d + K_r)/2 + (K_d − K_r)/2 · tanh(3 Δp/p_cr) (방향이 바뀌는 곳에서 매끈하다).
- p_cr: `:pressure_ratio`이면 ((p_A + p_B)/2 + p_atm)(1 − B_lam) (계기 압력, 절댓값 없음),
  `:reynolds`이면 (K_d + K_r)/2 · ρ/2 · (Re_cr ν/D_h)².
"""
struct SHResistanceLaw
    area_m2::Float64
    diameter_m::Float64
    forward_loss::Float64
    reverse_loss::Float64
    laminar_spec::Symbol
    laminar_pressure_ratio::Float64
    critical_reynolds::Float64
end

"""
    SHTableLaw(curve, area_m2, diameter_m)

SH 국부 저항의 표 방식이다. Δp = K(Re) ρ/(2A²) q √(q² + q_th²), Re = q D_h/(A ν) (부호 있음), q_th = 1e-6 m³/s.
K(Re)는 `TabulatedCurve` (선형) 또는 `SmoothCurve` (수정 Akima)이고 표 밖은 선형 외삽 또는 끝값이다.
"""
struct SHTableLaw{C}
    curve::C
    area_m2::Float64
    diameter_m::Float64
end

# 원 단면 지름 D_h = √(4A/π).
sh_hydraulic_diameter(area_m2) = sqrt(4 * area_m2 / π)

function sh_laminar_parameters(laminar_spec, laminar_pressure_ratio, critical_reynolds)
    return orifice_laminar_parameters(laminar_spec, laminar_pressure_ratio, critical_reynolds)
end

function SHResistanceLaw(area_m2, forward_loss, reverse_loss, laminar_spec, laminar_pressure_ratio,
        critical_reynolds)
    laminar_spec, laminar_pressure_ratio, critical_reynolds =
        sh_laminar_parameters(laminar_spec, laminar_pressure_ratio, critical_reynolds)
    return SHResistanceLaw(area_m2, sh_hydraulic_diameter(area_m2), forward_loss, reverse_loss, laminar_spec,
        laminar_pressure_ratio, critical_reynolds)
end

# 표 방식 K(Re) 곡선. interpolation :linear | :smooth, extrapolation :linear | :nearest.
function sh_loss_curve(reynolds_table, loss_table, interpolation, extrapolation)
    interpolation = liquid_choice(interpolation, :interpolation, (:linear, :smooth))
    extrapolation = liquid_choice(extrapolation, :extrapolation, (:linear, :nearest))
    if interpolation === :linear
        return TabulatedCurve(reynolds_table, loss_table; extrapolation)
    end
    return SmoothCurve(reynolds_table, loss_table; extrapolation)
end

"""
    sh_resistance_flow(law, fluid, pressure_a, pressure_b)

공통 저항 식 (`SHResistanceLaw`)의 부피 유량 q [m³/s]다. 압력은 계기 압력 [Pa]이고 이중수여도 된다.
"""
function sh_resistance_flow(law::SHResistanceLaw, fluid, pressure_a, pressure_b)
    density = fluid.density_kg_m3
    drop = pressure_a - pressure_b
    mean_loss = (law.forward_loss + law.reverse_loss) / 2
    if law.laminar_spec === :pressure_ratio
        # p_cr = (p_avg + p_atm)(1 − B_lam), p_avg는 계기 압력의 평균.
        transition = ((pressure_a + pressure_b) / 2 + HYDRAULIC_ATMOSPHERIC_PRESSURE_PA) *
            (1 - law.laminar_pressure_ratio)
    else
        # p_cr = K̄ ρ/2 (Re_cr ν/D_h)² (K의 평균을 쓴다).
        velocity = law.critical_reynolds * fluid.kinematic_viscosity_m2_s / law.diameter_m
        transition = zero(drop) + mean_loss * density / 2 * velocity^2
    end
    # K = K̄ + (K_d − K_r)/2 tanh(3 Δp/p_cr).
    loss = mean_loss + (law.forward_loss - law.reverse_loss) / 2 * tanh(3 * drop / transition)
    return law.area_m2 * sqrt(2 / (density * loss)) * drop / (drop^2 + transition^2)^(1 / 4)
end

"""
    sh_table_pressure_drop(law, fluid, flow)

표 방식 (`SHTableLaw`)의 압력 차 Δp [Pa]와 dΔp/dq다.
"""
function sh_table_pressure_drop(law::SHTableLaw, fluid, flow)
    density = fluid.density_kg_m3
    area = law.area_m2
    reynolds_per_flow = law.diameter_m / (area * fluid.kinematic_viscosity_m2_s)
    loss, loss_slope = curve_value_slope(law.curve, reynolds_per_flow * flow)
    scale = density / (2 * area^2)
    magnitude = sqrt(flow^2 + SH_TABLE_FLOW_THRESHOLD_M3_S^2)
    drop = loss * scale * flow * magnitude
    # dΔp/dq = c [K' (D_h/(A ν)) q s + K (s + q²/s)].
    drop_slope = scale * (loss_slope * reynolds_per_flow * flow * magnitude + loss * (magnitude + flow^2 / magnitude))
    return drop, drop_slope
end

# 공통 저항 두 포트 부품 (명시 꼴): 유량 q(p_A, p_B)와 야코비안.
@inline function evaluate_sh_resistance!(residual, jacobian, law::SHResistanceLaw, fluid, view, point)
    pressure_a, pressure_b = seed_duals((across(point, view, 1), across(point, view, 2)))
    flow = sh_resistance_flow(law, fluid, pressure_a, pressure_b)
    return evaluate_liquid_flow!(residual, jacobian, view, flow.value, flow.partials[1], flow.partials[2])
end

# 표 방식 두 포트 부품 (암시 꼴): 내부 미지수 q, 식 p_A − p_B − Δp(q) = 0.
@inline function evaluate_sh_resistance!(residual, jacobian, law::SHTableLaw, fluid, view, point)
    flow = internal(point, view, 1)
    evaluate_through_source!(residual, view, flow)
    stamp_internal_flow!(jacobian, view, 1, 2, 1, 1.0)
    drop, drop_slope = sh_table_pressure_drop(law, fluid, flow)
    add_equation!(residual, view, 1, across_difference(point, view) - drop)
    stamp_across_difference!(jacobian, view, 1, 1, 2)
    add_jacobian!(jacobian, view.internals[1], view.internals[1], -drop_slope)
    return nothing
end

sh_law_internals(::SHResistanceLaw) = 0
sh_law_internals(::SHTableLaw) = 1

"""
    HydraulicElbow(; elbow_type=:smooth, diameter_m=0.01, angle_deg=90, laminar_spec=:pressure_ratio,
        laminar_pressure_ratio=0.999, critical_reynolds=80)

SH Elbow다. A = π D²/4, K_d = K_r = K. `:smooth`: K = 30 f_T(D) g(θ), g(θ) = 0.0148 θ − 3.9716e-5 θ²
(g(90) = 1.0103, 1로 맞추지 않는다). `:miter`: K = f_T(D) m(θ), m은 θ = 0, 15, …, 90에서 2, 4, 8, 15, 25, 40, 60
(선형). f_T는 SH Crane 표 (선형, 표 밖 끝값). 유량은 `sh_resistance_flow`다.
검사: 5 mm ≤ D ≤ 100 mm, 0 < θ ≤ 90.
"""
struct HydraulicElbow <: Component
    law::SHResistanceLaw
    fluid::HydraulicFluid
end

function HydraulicElbow(; elbow_type=:smooth, diameter_m=0.01, angle_deg=90, laminar_spec=:pressure_ratio,
        laminar_pressure_ratio=0.999, critical_reynolds=80)
    elbow_type = liquid_choice(elbow_type, :elbow_type, (:smooth, :miter))
    diameter_m = positive_liquid_parameter(diameter_m, :diameter_m)
    if diameter_m < 0.005 || diameter_m > 0.1
        throw(ArgumentError("diameter_m must be between 0.005 and 0.1"))
    end
    angle_deg = positive_liquid_parameter(angle_deg, :angle_deg)
    if angle_deg > 90
        throw(ArgumentError("angle_deg must not exceed 90"))
    end
    friction_factor = fitting_table_lookup(SH_FRICTION_DIAMETERS_MM, SH_FRICTION_FACTORS, 1000 * diameter_m)
    if elbow_type === :smooth
        loss = 30 * friction_factor * keller_angle_correction(angle_deg)
    else
        loss = friction_factor * fitting_table_lookup(CRANE_MITER_ANGLES_DEG, CRANE_MITER_LOSS_RATIOS, angle_deg)
    end
    law = SHResistanceLaw(π * diameter_m^2 / 4, loss, loss, laminar_spec, laminar_pressure_ratio, critical_reynolds)
    return HydraulicElbow(law, DEFAULT_HYDRAULIC_FLUID)
end

"""
    HydraulicLocalResistance(; model=:constant, area_m2=1e-4, forward_loss=2, reverse_loss=2,
        laminar_spec=:pressure_ratio, laminar_pressure_ratio=0.999, critical_reynolds=150,
        reynolds_table=sh_local_reynolds_table(), loss_table=sh_local_loss_table(), interpolation=:smooth,
        extrapolation=:nearest)

SH Local Resistance다. `:constant`는 공통 저항 식 (K_d, K_r), `:tabulated`는 표 방식 (`SHTableLaw`)이다.
검사: A > 0, K_d, K_r > 0, 표는 같은 길이의 증가하는 Re.
"""
struct HydraulicLocalResistance{L} <: Component
    law::L
    fluid::HydraulicFluid
end

function HydraulicLocalResistance(; model=:constant, area_m2=1e-4, forward_loss=2, reverse_loss=2,
        laminar_spec=:pressure_ratio, laminar_pressure_ratio=0.999, critical_reynolds=150,
        reynolds_table=sh_local_reynolds_table(), loss_table=sh_local_loss_table(), interpolation=:smooth,
        extrapolation=:nearest)
    model = liquid_choice(model, :model, (:constant, :tabulated))
    area_m2 = positive_liquid_parameter(area_m2, :area_m2)
    if model === :tabulated
        curve = sh_loss_curve(reynolds_table, loss_table, interpolation, extrapolation)
        return HydraulicLocalResistance(SHTableLaw(curve, area_m2, sh_hydraulic_diameter(area_m2)),
            DEFAULT_HYDRAULIC_FLUID)
    end
    forward_loss = positive_liquid_parameter(forward_loss, :forward_loss)
    reverse_loss = positive_liquid_parameter(reverse_loss, :reverse_loss)
    law = SHResistanceLaw(area_m2, forward_loss, reverse_loss, laminar_spec, laminar_pressure_ratio, critical_reynolds)
    return HydraulicLocalResistance(law, DEFAULT_HYDRAULIC_FLUID)
end

# 단면 변화의 면적 (작은 쪽 A_S)과 면적비 r = A_S/A_L.
function sh_area_ratio(small_diameter_m, large_diameter_m)
    small_diameter_m = positive_liquid_parameter(small_diameter_m, :small_diameter_m)
    large_diameter_m = positive_liquid_parameter(large_diameter_m, :large_diameter_m)
    if large_diameter_m <= small_diameter_m
        throw(ArgumentError("large_diameter_m must be greater than small_diameter_m"))
    end
    small_area = π * small_diameter_m^2 / 4
    return small_area, (small_diameter_m / large_diameter_m)^2
end

"""
    HydraulicGradualAreaChange(; model=:semi_empirical, small_diameter_m=0.01, large_diameter_m=0.02,
        cone_angle_deg=30, correction_factor=1, laminar_spec=:pressure_ratio, laminar_pressure_ratio=0.999,
        critical_reynolds=350, reynolds_table=sh_gradual_reynolds_table(), loss_table=sh_gradual_loss_table(),
        interpolation=:linear, extrapolation=:linear)

SH Gradual Area Change다. 포트 A가 작은 쪽 (양의 유량 = 확대), A = A_S, r = A_S/A_L, α = 원뿔 각, k = 보정 계수.
- α < 45°: K_d = k 2.6 sin(α/2)(1 − r)², K_r = k 1.6 sin(α/2) 0.5 (1 − r)^0.75.
- α ≥ 45°: K_d = k (1 − r)², K_r = k √(sin(α/2)) 0.5 (1 − r)^0.75 (45°에서 이어지지 않는다).
`:tabulated`는 표 방식이다 (보정 계수를 곱하지 않는다. Simscape에서 k ≠ 1과의 조합은 확인하지 않았다).
검사: 큰 지름 > 작은 지름, 0 < α < 180.
"""
struct HydraulicGradualAreaChange{L} <: Component
    law::L
    fluid::HydraulicFluid
end

function HydraulicGradualAreaChange(; model=:semi_empirical, small_diameter_m=0.01, large_diameter_m=0.02,
        cone_angle_deg=30, correction_factor=1, laminar_spec=:pressure_ratio, laminar_pressure_ratio=0.999,
        critical_reynolds=350, reynolds_table=sh_gradual_reynolds_table(), loss_table=sh_gradual_loss_table(),
        interpolation=:linear, extrapolation=:linear)
    model = liquid_choice(model, :model, (:semi_empirical, :tabulated))
    small_area, ratio = sh_area_ratio(small_diameter_m, large_diameter_m)
    if model === :tabulated
        curve = sh_loss_curve(reynolds_table, loss_table, interpolation, extrapolation)
        return HydraulicGradualAreaChange(SHTableLaw(curve, small_area, sh_hydraulic_diameter(small_area)),
            DEFAULT_HYDRAULIC_FLUID)
    end
    cone_angle_deg = positive_liquid_parameter(cone_angle_deg, :cone_angle_deg)
    if cone_angle_deg >= 180
        throw(ArgumentError("cone_angle_deg must be less than 180"))
    end
    correction_factor = positive_liquid_parameter(correction_factor, :correction_factor)
    half_angle_sine = sin(deg2rad(cone_angle_deg) / 2)
    if cone_angle_deg < 45
        expansion = correction_factor * 2.6 * half_angle_sine * (1 - ratio)^2
        contraction = correction_factor * 1.6 * half_angle_sine * 0.5 * (1 - ratio)^0.75
    else
        expansion = correction_factor * (1 - ratio)^2
        contraction = correction_factor * sqrt(half_angle_sine) * 0.5 * (1 - ratio)^0.75
    end
    law = SHResistanceLaw(small_area, expansion, contraction, laminar_spec, laminar_pressure_ratio, critical_reynolds)
    return HydraulicGradualAreaChange(law, DEFAULT_HYDRAULIC_FLUID)
end

"""
    HydraulicSuddenAreaChange(; model=:semi_empirical, small_diameter_m=0.01, large_diameter_m=0.02,
        correction_factor=1, laminar_spec=:pressure_ratio, laminar_pressure_ratio=0.999, critical_reynolds=110,
        reynolds_table=sh_local_reynolds_table(), loss_table=sh_local_loss_table(), interpolation=:smooth,
        extrapolation=:nearest)

SH Sudden Area Change다. 포트 A가 작은 쪽, A = A_S, r = A_S/A_L.
K_d = k (1 − r)² (확대), K_r = k 0.5 (1 − r)^0.75 (축소). `:tabulated`는 표 방식이다.
검사: 큰 지름 > 작은 지름.
"""
struct HydraulicSuddenAreaChange{L} <: Component
    law::L
    fluid::HydraulicFluid
end

function HydraulicSuddenAreaChange(; model=:semi_empirical, small_diameter_m=0.01, large_diameter_m=0.02,
        correction_factor=1, laminar_spec=:pressure_ratio, laminar_pressure_ratio=0.999, critical_reynolds=110,
        reynolds_table=sh_local_reynolds_table(), loss_table=sh_local_loss_table(), interpolation=:smooth,
        extrapolation=:nearest)
    model = liquid_choice(model, :model, (:semi_empirical, :tabulated))
    small_area, ratio = sh_area_ratio(small_diameter_m, large_diameter_m)
    if model === :tabulated
        curve = sh_loss_curve(reynolds_table, loss_table, interpolation, extrapolation)
        return HydraulicSuddenAreaChange(SHTableLaw(curve, small_area, sh_hydraulic_diameter(small_area)),
            DEFAULT_HYDRAULIC_FLUID)
    end
    correction_factor = positive_liquid_parameter(correction_factor, :correction_factor)
    expansion = correction_factor * (1 - ratio)^2
    contraction = correction_factor * 0.5 * (1 - ratio)^0.75
    law = SHResistanceLaw(small_area, expansion, contraction, laminar_spec, laminar_pressure_ratio, critical_reynolds)
    return HydraulicSuddenAreaChange(law, DEFAULT_HYDRAULIC_FLUID)
end

# 공통 저항 식 하나로 된 두 포트 SH 블록.
const SHTwoPortResistance = Union{HydraulicElbow, HydraulicLocalResistance, HydraulicGradualAreaChange,
    HydraulicSuddenAreaChange}

with_domain_parameters(component::HydraulicElbow, port_parameters) = HydraulicElbow(component.law, port_parameters[1])
with_domain_parameters(component::HydraulicLocalResistance, port_parameters) =
    HydraulicLocalResistance(component.law, port_parameters[1])
with_domain_parameters(component::HydraulicGradualAreaChange, port_parameters) =
    HydraulicGradualAreaChange(component.law, port_parameters[1])
with_domain_parameters(component::HydraulicSuddenAreaChange, port_parameters) =
    HydraulicSuddenAreaChange(component.law, port_parameters[1])

port_domains(::SHTwoPortResistance) = (Hydraulic, Hydraulic)
component_internals(component::SHTwoPortResistance) = sh_law_internals(component.law)
is_linear(::SHTwoPortResistance) = false

@inline function evaluate!(residual, jacobian, component::SHTwoPortResistance, view, point, mode)
    return evaluate_sh_resistance!(residual, jacobian, component.law, component.fluid, view, point)
end

"""
    HydraulicTJunction(; main_diameter_m=0.01, branch_diameter_m=0.01, laminar_spec=:pressure_ratio,
        laminar_pressure_ratio=0.999, critical_reynolds=120, loss_ab=1.12, loss_ba=1.12, loss_aa1=1.36,
        loss_a1a=1.65, loss_a1b=1.6, loss_ba1=1.8)

SH T-junction이다. 포트 (A, A1, B). 공통 저항 3개를 삼각형으로 잇는다 (내부 절점, 부피 없음):
A → B (주관 지름, K_d = loss_ab, K_r = loss_ba), A → A1 (가지 지름, loss_aa1, loss_a1a),
A1 → B (가지 지름, loss_a1b, loss_ba1). 세 경로는 서로 영향을 주지 않는다.
검사: 지름 > 0, 손실 계수 > 0.
"""
struct HydraulicTJunction <: Component
    main::SHResistanceLaw
    branch::SHResistanceLaw
    branch_to_b::SHResistanceLaw
    fluid::HydraulicFluid
end

function HydraulicTJunction(; main_diameter_m=0.01, branch_diameter_m=0.01, laminar_spec=:pressure_ratio,
        laminar_pressure_ratio=0.999, critical_reynolds=120, loss_ab=1.12, loss_ba=1.12, loss_aa1=1.36,
        loss_a1a=1.65, loss_a1b=1.6, loss_ba1=1.8)
    main_area = π * positive_liquid_parameter(main_diameter_m, :main_diameter_m)^2 / 4
    branch_area = π * positive_liquid_parameter(branch_diameter_m, :branch_diameter_m)^2 / 4
    losses = (positive_liquid_parameter(loss_ab, :loss_ab), positive_liquid_parameter(loss_ba, :loss_ba),
        positive_liquid_parameter(loss_aa1, :loss_aa1), positive_liquid_parameter(loss_a1a, :loss_a1a),
        positive_liquid_parameter(loss_a1b, :loss_a1b), positive_liquid_parameter(loss_ba1, :loss_ba1))
    main = SHResistanceLaw(main_area, losses[1], losses[2], laminar_spec, laminar_pressure_ratio, critical_reynolds)
    branch = SHResistanceLaw(branch_area, losses[3], losses[4], laminar_spec, laminar_pressure_ratio,
        critical_reynolds)
    branch_to_b = SHResistanceLaw(branch_area, losses[5], losses[6], laminar_spec, laminar_pressure_ratio,
        critical_reynolds)
    return HydraulicTJunction(main, branch, branch_to_b, DEFAULT_HYDRAULIC_FLUID)
end

with_domain_parameters(component::HydraulicTJunction, port_parameters) =
    HydraulicTJunction(component.main, component.branch, component.branch_to_b, port_parameters[1])

port_domains(::HydraulicTJunction) = (Hydraulic, Hydraulic, Hydraulic)
is_linear(::HydraulicTJunction) = false

# 포트 from에서 to로 흐르는 공통 저항 하나의 유량을 절점 식과 야코비안에 더한다.
@inline function stamp_sh_path!(residual, jacobian, law, fluid, view, point, from_port, to_port)
    pressure_from, pressure_to = seed_duals((across(point, view, from_port), across(point, view, to_port)))
    flow = sh_resistance_flow(law, fluid, pressure_from, pressure_to)
    add_flow!(residual, view, from_port, flow.value)
    add_flow!(residual, view, to_port, -flow.value)
    node_from = port_node(view, from_port)
    node_to = port_node(view, to_port)
    add_jacobian!(jacobian, node_from, node_from, flow.partials[1])
    add_jacobian!(jacobian, node_from, node_to, flow.partials[2])
    add_jacobian!(jacobian, node_to, node_from, -flow.partials[1])
    add_jacobian!(jacobian, node_to, node_to, -flow.partials[2])
    return nothing
end

@inline function evaluate!(residual, jacobian, component::HydraulicTJunction, view, point, mode)
    fluid = component.fluid
    # 포트 번호: 1 = A, 2 = A1, 3 = B.
    stamp_sh_path!(residual, jacobian, component.main, fluid, view, point, 1, 3)
    stamp_sh_path!(residual, jacobian, component.branch, fluid, view, point, 1, 2)
    stamp_sh_path!(residual, jacobian, component.branch_to_b, fluid, view, point, 2, 3)
    return nothing
end
