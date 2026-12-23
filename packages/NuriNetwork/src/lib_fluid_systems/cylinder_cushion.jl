# 작업 502g (lib_fluid_systems): Cylinder Cushion (IL). 실린더 행정 끝에서 배출 유량을 줄이는 쿠션이다.
# 구조 (PC가 Simscape 블록 안을 확인, 2026-12-23): A–B 사이에 병렬 저항 3개.
#   1. 쿠션 오리피스: 고정 면적 S_co.
#   2. 플런저 틈: 면적 S_leak → S_pl (선형), 열림 λ = (o x − L_pl)/(D/4), D = √(4 S_pl/π).
#   3. 체크 밸브 A → B: 면적 S_cv,leak → S_cv,max, 열림 λ = (p_A − p_B − p_crack)/(p_max − p_crack).
# 세 저항 모두 C_d 0.64, Re_c 150, 포트 면적 ∞, 압력 회복 없음이다. 열림 λ는 Simscape 조각 다항식으로 매끈하게 한다.
# 플런저 위치 x = x_R − x_C는 x0에서 시작해 적분하고, 쿠션은 힘을 내지 않는다.

const CUSHION_DISCHARGE_COEFFICIENT = 0.64
const CUSHION_CRITICAL_REYNOLDS = 150.0

"""
    cushion_smoothed_opening(fraction, smoothing_factor)

Simscape 밸브의 매끈한 열림 비 λ_s와 dλ_s/dλ를 반환한다. w = f/2,
λ ≤ 0이면 0, λ < w이면 λ²/(2w(1 − w)), λ ≤ 1 − w이면 (λ − w/2)/(1 − w), λ < 1이면 1 − (1 − λ)²/(2w(1 − w)),
그 밖은 1이다. f = 0이면 [0, 1]로 자른다.
"""
function cushion_smoothed_opening(fraction, smoothing_factor)
    if fraction <= 0
        return 0.0, 0.0
    elseif fraction >= 1
        return 1.0, 0.0
    elseif smoothing_factor == 0
        return fraction, 1.0
    end
    half = smoothing_factor / 2
    curvature = 2 * half * (1 - half)
    if fraction < half
        return fraction^2 / curvature, 2 * fraction / curvature
    elseif fraction <= 1 - half
        return (fraction - half / 2) / (1 - half), 1 / (1 - half)
    end
    return 1 - (1 - fraction)^2 / curvature, 2 * (1 - fraction) / curvature
end

"""
    cushion_orifice_flow(fluid, area_m2, pressure_a_Pa, pressure_b_Pa)

쿠션 저항 하나의 질량 유량 ṁ [kg/s] (A → B), (∂ṁ/∂p_A, ∂ṁ/∂p_B), ∂ṁ/∂S를 반환한다.
식은 `liquid_orifice_mass_flow` (C_d 0.64, Re_c 150, 포트 면적 ∞, 회복 없음)다.
ṁ ∝ S Δp (Δp² + Δp_c²)^(−1/4), Δp_c ∝ 1/S이므로 ∂ṁ/∂S = (ṁ/S)(1 + Δp_c²/(2(Δp² + Δp_c²)))다.
"""
function cushion_orifice_flow(fluid, area_m2, pressure_a_Pa, pressure_b_Pa)
    mass_flow_kg_s, slope_a, slope_b = liquid_orifice_mass_flow(fluid, area_m2, Inf, CUSHION_DISCHARGE_COEFFICIENT,
        CUSHION_CRITICAL_REYNOLDS, false, pressure_a_Pa, pressure_b_Pa)
    average_density = (liquid_density(fluid, pressure_a_Pa) + liquid_density(fluid, pressure_b_Pa)) / 2
    velocity_scale = CUSHION_CRITICAL_REYNOLDS * fluid.kinematic_viscosity_m2_s / CUSHION_DISCHARGE_COEFFICIENT
    critical_Pa = π / 4 / (2 * area_m2) * velocity_scale^2 * average_density
    difference_Pa = pressure_a_Pa - pressure_b_Pa
    critical_share = critical_Pa^2 / (2 * (difference_Pa^2 + critical_Pa^2))
    slope_area = mass_flow_kg_s / area_m2 * (1 + critical_share)
    return mass_flow_kg_s, slope_a, slope_b, slope_area
end

"""
    CylinderCushionIL(; plunger_area_m2=1e-4, plunger_length_m=1e-3, initial_position_m=0, orientation=:positive,
        cushion_orifice_area_m2=1e-6, plunger_leakage_area_m2=1e-7, cracking_pressure_Pa=1e4,
        maximum_pressure_Pa=1e5, check_valve_maximum_area_m2=1e-4, check_valve_leakage_area_m2=1e-10,
        smoothing_factor=0.01)

Simscape Cylinder Cushion (IL)이다. 포트 순서 (A, B, C, R). 기본값은 Simscape 대화 상자 값이다 (PC 확인).
상태는 플런저 위치 x [m] (dx/dt = v_R − v_C, 시작 x0)다. A에서 B로 흐르는 유량은 세 저항의 합이다:
쿠션 오리피스 (S_co), 플런저 틈 (S_leak + (S_pl − S_leak) λ_s, λ = (o x − L_pl)/(D/4)),
체크 밸브 (S_cv,leak + (S_cv,max − S_cv,leak) λ_s, λ = (p_A − p_B − p_crack)/(p_max − p_crack)).
o는 `orientation` (:positive 1, :negative −1)이다. 기계 포트에는 힘이 흐르지 않는다.
검사: 면적, 길이 > 0, 틈 면적 < 플런저 면적, 체크 밸브 누설 < 최대 면적, p_max > p_crack, 0 ≤ f ≤ 1.
"""
struct CylinderCushionIL <: Component
    plunger_area_m2::Float64
    plunger_length_m::Float64
    initial_position_m::Float64
    orientation::Float64
    cushion_orifice_area_m2::Float64
    plunger_leakage_area_m2::Float64
    cracking_pressure_Pa::Float64
    maximum_pressure_Pa::Float64
    check_valve_maximum_area_m2::Float64
    check_valve_leakage_area_m2::Float64
    smoothing_factor::Float64
    fluid::IsothermalLiquidFluid
end

function CylinderCushionIL(; plunger_area_m2=1e-4, plunger_length_m=1e-3, initial_position_m=0, orientation=:positive,
        cushion_orifice_area_m2=1e-6, plunger_leakage_area_m2=1e-7, cracking_pressure_Pa=1e4,
        maximum_pressure_Pa=1e5, check_valve_maximum_area_m2=1e-4, check_valve_leakage_area_m2=1e-10,
        smoothing_factor=0.01)
    plunger_area_m2 = positive_liquid_parameter(plunger_area_m2, :plunger_area_m2)
    plunger_length_m = positive_liquid_parameter(plunger_length_m, :plunger_length_m)
    initial_position_m = finite_mechanical_parameter(initial_position_m, :initial_position_m)
    cushion_orifice_area_m2 = positive_liquid_parameter(cushion_orifice_area_m2, :cushion_orifice_area_m2)
    plunger_leakage_area_m2 = positive_liquid_parameter(plunger_leakage_area_m2, :plunger_leakage_area_m2)
    if plunger_leakage_area_m2 >= plunger_area_m2
        throw(ArgumentError("plunger_leakage_area_m2 must be less than plunger_area_m2"))
    end
    cracking_pressure_Pa = finite_mechanical_parameter(cracking_pressure_Pa, :cracking_pressure_Pa)
    maximum_pressure_Pa = finite_mechanical_parameter(maximum_pressure_Pa, :maximum_pressure_Pa)
    if maximum_pressure_Pa <= cracking_pressure_Pa
        throw(ArgumentError("maximum_pressure_Pa must be greater than cracking_pressure_Pa"))
    end
    check_valve_maximum_area_m2 = positive_liquid_parameter(check_valve_maximum_area_m2, :check_valve_maximum_area_m2)
    check_valve_leakage_area_m2 = positive_liquid_parameter(check_valve_leakage_area_m2, :check_valve_leakage_area_m2)
    if check_valve_leakage_area_m2 >= check_valve_maximum_area_m2
        throw(ArgumentError("check_valve_leakage_area_m2 must be less than check_valve_maximum_area_m2"))
    end
    smoothing_factor = finite_mechanical_parameter(smoothing_factor, :smoothing_factor)
    if smoothing_factor < 0 || smoothing_factor > 1
        throw(ArgumentError("smoothing_factor must be in [0, 1]"))
    end
    return CylinderCushionIL(plunger_area_m2, plunger_length_m, initial_position_m,
        actuator_orientation_sign(orientation), cushion_orifice_area_m2, plunger_leakage_area_m2,
        cracking_pressure_Pa, maximum_pressure_Pa, check_valve_maximum_area_m2, check_valve_leakage_area_m2,
        smoothing_factor, DEFAULT_ISOTHERMAL_LIQUID)
end

with_domain_parameters(component::CylinderCushionIL, port_parameters) = replace_valve_fluid(component, port_parameters[1])
port_domains(::CylinderCushionIL) = (IsothermalLiquid, IsothermalLiquid, MechanicalTranslational, MechanicalTranslational)
component_states(::CylinderCushionIL) = 1
is_linear(::CylinderCushionIL) = false
initial_states(component::CylinderCushionIL) = [component.initial_position_m]

"""
    cylinder_cushion_flow(component, position_m, pressure_a_Pa, pressure_b_Pa)

세 저항의 합 ṁ [kg/s] (A → B)와 (∂ṁ/∂p_A, ∂ṁ/∂p_B)를 반환한다.
"""
function cylinder_cushion_flow(component::CylinderCushionIL, position_m, pressure_a_Pa, pressure_b_Pa)
    fluid = component.fluid
    smoothing = component.smoothing_factor
    # 1. 쿠션 오리피스 (고정 면적).
    total, slope_a, slope_b, _ = cushion_orifice_flow(fluid, component.cushion_orifice_area_m2, pressure_a_Pa,
        pressure_b_Pa)
    # 2. 플런저 틈. 면적은 위치에만 달려 압력 기울기가 없다.
    diameter = sqrt(4 * component.plunger_area_m2 / π)
    plunger_fraction = (component.orientation * position_m - component.plunger_length_m) / (diameter / 4)
    plunger_opening, _ = cushion_smoothed_opening(plunger_fraction, smoothing)
    plunger_area = component.plunger_leakage_area_m2 +
        (component.plunger_area_m2 - component.plunger_leakage_area_m2) * plunger_opening
    flow, flow_slope_a, flow_slope_b, _ = cushion_orifice_flow(fluid, plunger_area, pressure_a_Pa, pressure_b_Pa)
    total += flow
    slope_a += flow_slope_a
    slope_b += flow_slope_b
    # 3. 체크 밸브. 면적이 Δp에 달리므로 ∂ṁ/∂S dS/dΔp를 더한다.
    span_Pa = component.maximum_pressure_Pa - component.cracking_pressure_Pa
    valve_fraction = (pressure_a_Pa - pressure_b_Pa - component.cracking_pressure_Pa) / span_Pa
    valve_opening, valve_opening_slope = cushion_smoothed_opening(valve_fraction, smoothing)
    area_span = component.check_valve_maximum_area_m2 - component.check_valve_leakage_area_m2
    valve_area = component.check_valve_leakage_area_m2 + area_span * valve_opening
    flow, flow_slope_a, flow_slope_b, flow_slope_area = cushion_orifice_flow(fluid, valve_area, pressure_a_Pa,
        pressure_b_Pa)
    area_slope = flow_slope_area * area_span * valve_opening_slope / span_Pa
    total += flow
    slope_a += flow_slope_a + area_slope
    slope_b += flow_slope_b - area_slope
    return total, slope_a, slope_b
end

# 명시 꼴 ṁ(Δp) ∝ sign(Δp) √|Δp|는 유량이 정해진 회로에서 Newton이 Δp 부호를 번갈아 뒤집으며 돌 수 있다.
# 걸음이 Δp = p_A − p_B의 부호를 바꾸고 |Δp| > 1 Pa이면 두 포트 압력 걸음을 같은 비율로 줄여 새 Δp = Δp/4로 둔다.
function limit_newton_step!(component::CylinderCushionIL, view, p, step)
    old_drop = across(p, view, 1) - across(p, view, 2)
    drop_step = node_value(step, view, 1) - node_value(step, view, 2)
    new_drop = old_drop - drop_step
    if abs(old_drop) <= 1.0
        return nothing
    end
    if new_drop * old_drop >= 0
        return nothing
    end
    ratio = (old_drop - old_drop / 4) / drop_step
    for port in 1:2
        node = port_node(view, port)
        if node != 0
            step[node] *= ratio
        end
    end
    return nothing
end

@inline function evaluate!(residual, jacobian, component::CylinderCushionIL, view, point, mode)
    mass_flow_kg_s, slope_a, slope_b = cylinder_cushion_flow(component, state(point, view, 1), across(point, view, 1),
        across(point, view, 2))
    return evaluate_liquid_flow!(residual, jacobian, view, mass_flow_kg_s, slope_a, slope_b)
end

@inline function state_derivatives!(dx, component::CylinderCushionIL, view, point, mode)
    # x = x_R − x_C, 포트 3 = C, 4 = R.
    dx[view.states[1]] = across(point, view, 4) - across(point, view, 3)
    return nothing
end

"""
    CylinderCushionILPB(; plunger_area_m2=1e-4, plunger_length_m=1e-3, cushion_orifice_area_m2=1e-6,
        plunger_leakage_area_m2=1e-7, cracking_pressure_Pa=1e4, maximum_pressure_Pa=1e5,
        check_valve_maximum_area_m2=1e-4, check_valve_leakage_area_m2=1e-10, smoothing_factor=0.01)

Simscape Cylinder Cushion (IL-PB)이다. 포트 순서 (Af, Bf, B, F). 식은 `CylinderCushionIL`과 같고 A, B 자리에 Af, Bf가 온다
(체크 밸브는 Af → Bf로 열린다). 플런저 위치는 블록 길이 x = x_F − x_B [m]이고 (PC 확인: 피스톤 쪽 배치와 상관없이 같은 부호),
상태 x는 망의 시작 길이에서 시작한다. 시작 위치와 방향 매개변수는 없다.
"""
struct CylinderCushionILPB <: Component
    cushion::CylinderCushionIL
end

function CylinderCushionILPB(; plunger_area_m2=1e-4, plunger_length_m=1e-3, cushion_orifice_area_m2=1e-6,
        plunger_leakage_area_m2=1e-7, cracking_pressure_Pa=1e4, maximum_pressure_Pa=1e5,
        check_valve_maximum_area_m2=1e-4, check_valve_leakage_area_m2=1e-10, smoothing_factor=0.01)
    cushion = CylinderCushionIL(; plunger_area_m2, plunger_length_m, cushion_orifice_area_m2, plunger_leakage_area_m2,
        cracking_pressure_Pa, maximum_pressure_Pa, check_valve_maximum_area_m2, check_valve_leakage_area_m2,
        smoothing_factor)
    return CylinderCushionILPB(cushion)
end

with_domain_parameters(component::CylinderCushionILPB, port_parameters) =
    CylinderCushionILPB(replace_valve_fluid(component.cushion, port_parameters[1]))
port_domains(::CylinderCushionILPB) =
    (IsothermalLiquid, IsothermalLiquid, MechanicalTranslationalPB, MechanicalTranslationalPB)
component_states(::CylinderCushionILPB) = 1
is_linear(::CylinderCushionILPB) = false

# 시작 길이 x(0) = s_F − s_B (포트 3 = B, 4 = F).
initial_states(::CylinderCushionILPB, port_displacements) = [port_displacements[4] - port_displacements[3]]

limit_newton_step!(component::CylinderCushionILPB, view, p, step) = limit_newton_step!(component.cushion, view, p, step)

@inline function evaluate!(residual, jacobian, component::CylinderCushionILPB, view, point, mode)
    mass_flow_kg_s, slope_a, slope_b = cylinder_cushion_flow(component.cushion, state(point, view, 1),
        across(point, view, 1), across(point, view, 2))
    return evaluate_liquid_flow!(residual, jacobian, view, mass_flow_kg_s, slope_a, slope_b)
end

@inline function state_derivatives!(dx, component::CylinderCushionILPB, view, point, mode)
    # dx/dt = v_F − v_B
    dx[view.states[1]] = across(point, view, 4) - across(point, view, 3)
    return nothing
end
