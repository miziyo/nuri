# Flow Divider (H): 고정 오리피스, 둥근 구멍 가변 오리피스, 서보 실린더로 만든 유량 분배 밸브.
# 내부 연결은 Simscape R2026a의 내부 절점 값으로 확인했다 (docs/reports/410-flow-dividers.md).

"""
    FlowDividerH(; area_A_m2=1e-4, area_B_m2=1e-4, discharge_coefficient=0.7, hole_diameter_m=5e-3, hole_count=4,
        hole_discharge_coefficient=0.65, initial_opening_A_m=2.5e-3, initial_opening_B_m=2.5e-3,
        leakage_area_m2=1e-9, laminar_spec=:pressure_ratio, laminar_pressure_ratio=0.999, critical_reynolds=10,
        cylinder_area_m2=1.6e-4, stroke_m=5e-3, spring_rate_N_m=1e3, damping_N_s_m=150, stop_coefficient=1e12,
        initial_position_m=0)

유량 분배 밸브 (H). 포트 P, A, B. 내부 절점 A₁, B₁ (내부 미지수 p_A₁, p_B₁)와 스풀 위치 x (상태)를 둔다.

    P → 고정 오리피스 S_A → A₁ → 둥근 구멍 오리피스 (h_A = h_A0 + x) → A
    P → 고정 오리피스 S_B → B₁ → 둥근 구멍 오리피스 (h_B = h_B0 − x) → B
    서보 실린더 (포트 A = A₁, 포트 B = B₁): b v + F_s = A_c (p_A₁ − p_B₁) − k x,  dx/dt = v

내부 절점 질량 보존: q_SA − q_A − A_c v = 0, q_SB − q_B + A_c v = 0.
둥근 구멍 면적은 S = Z S_hole(h) + S_leak (`round_hole_area`), 유량은 모두 `hydraulic_orifice_flow`다.
"""
struct FlowDividerH <: Component
    area_A_m2::Float64
    area_B_m2::Float64
    discharge_coefficient::Float64
    hole_diameter_m::Float64
    hole_count::Int
    hole_discharge_coefficient::Float64
    initial_opening_A_m::Float64
    initial_opening_B_m::Float64
    leakage_area_m2::Float64
    laminar_spec::Symbol
    laminar_pressure_ratio::Float64
    critical_reynolds::Float64
    cylinder::ServoCylinder{Hydraulic}
    fluid::HydraulicFluid
end

function FlowDividerH(; area_A_m2=1e-4, area_B_m2=1e-4, discharge_coefficient=0.7, hole_diameter_m=5e-3,
        hole_count=4, hole_discharge_coefficient=0.65, initial_opening_A_m=2.5e-3, initial_opening_B_m=2.5e-3,
        leakage_area_m2=1e-9, laminar_spec=:pressure_ratio, laminar_pressure_ratio=0.999, critical_reynolds=10,
        cylinder_area_m2=1.6e-4, stroke_m=5e-3, spring_rate_N_m=1e3, damping_N_s_m=150, stop_coefficient=1e12,
        initial_position_m=0)
    area_A_m2 = positive_valve_parameter(area_A_m2, :area_A_m2)
    area_B_m2 = positive_valve_parameter(area_B_m2, :area_B_m2)
    discharge_coefficient, laminar_spec, laminar_pressure_ratio, critical_reynolds =
        hydraulic_orifice_settings(discharge_coefficient, laminar_spec, laminar_pressure_ratio, critical_reynolds)
    hole_diameter_m = positive_valve_parameter(hole_diameter_m, :hole_diameter_m)
    hole_count = hole_count_parameter(hole_count)
    hole_discharge_coefficient = positive_valve_parameter(hole_discharge_coefficient, :hole_discharge_coefficient)
    initial_opening_A_m = valve_parameter(initial_opening_A_m, :initial_opening_A_m)
    initial_opening_B_m = valve_parameter(initial_opening_B_m, :initial_opening_B_m)
    leakage_area_m2 = positive_valve_parameter(leakage_area_m2, :leakage_area_m2)
    cylinder = DoubleActingServoCylinderH(; piston_area_m2=cylinder_area_m2, stroke_m, spring_rate_N_m, damping_N_s_m,
        stop_coefficient, initial_position_m)
    return FlowDividerH(area_A_m2, area_B_m2, discharge_coefficient, hole_diameter_m, hole_count,
        hole_discharge_coefficient, initial_opening_A_m, initial_opening_B_m, leakage_area_m2, laminar_spec,
        laminar_pressure_ratio, critical_reynolds, cylinder, DEFAULT_HYDRAULIC_FLUID)
end

with_domain_parameters(component::FlowDividerH, port_parameters) = replace_valve_fluid(component, port_parameters[1])
port_domains(::FlowDividerH) = (Hydraulic, Hydraulic, Hydraulic)
component_internals(::FlowDividerH) = 2
component_states(::FlowDividerH) = 1
component_outputs(::FlowDividerH) = 1
initial_states(component::FlowDividerH) = [component.cylinder.initial_position_m]
is_linear(::FlowDividerH) = false

"""
    divider_orifice_flow(component, area_m2, discharge_coefficient, pressure_a_Pa, pressure_b_Pa)

분배 밸브 안 오리피스 하나의 부피 유량 q와 (∂q/∂p_a, ∂q/∂p_b)다 (`hydraulic_orifice_flow`).
"""
function divider_orifice_flow(component::FlowDividerH, area_m2, discharge_coefficient, pressure_a_Pa, pressure_b_Pa)
    return hydraulic_orifice_flow(component.fluid, area_m2, discharge_coefficient, component.laminar_spec,
        component.laminar_pressure_ratio, component.critical_reynolds, pressure_a_Pa, pressure_b_Pa)
end

"""
    divider_hole_area(component, opening_m)

둥근 구멍 가변 오리피스 면적 S = Z S_hole(h) + S_leak [m²]이다.
"""
function divider_hole_area(component::FlowDividerH, opening_m)
    return component.hole_count * round_hole_area(component.hole_diameter_m, opening_m) + component.leakage_area_m2
end

@inline function evaluate!(residual, jacobian, component::FlowDividerH, view, point, mode)
    pressure_p = across(point, view, 1)
    pressure_a = across(point, view, 2)
    pressure_b = across(point, view, 3)
    pressure_a1 = internal(point, view, 1)
    pressure_b1 = internal(point, view, 2)
    position_m = state(point, view, 1)
    # 오리피스 네 개의 유량과 기울기.
    fixed_a, fixed_a_p, fixed_a_a1 = divider_orifice_flow(component, component.area_A_m2,
        component.discharge_coefficient, pressure_p, pressure_a1)
    fixed_b, fixed_b_p, fixed_b_b1 = divider_orifice_flow(component, component.area_B_m2,
        component.discharge_coefficient, pressure_p, pressure_b1)
    area_a = divider_hole_area(component, component.initial_opening_A_m + position_m)
    area_b = divider_hole_area(component, component.initial_opening_B_m - position_m)
    hole_a, hole_a_a1, hole_a_a = divider_orifice_flow(component, area_a, component.hole_discharge_coefficient,
        pressure_a1, pressure_a)
    hole_b, hole_b_b1, hole_b_b = divider_orifice_flow(component, area_b, component.hole_discharge_coefficient,
        pressure_b1, pressure_b)
    # 서보 실린더 유량 q_c = A_c v, ∂q_c/∂(p_A₁ − p_B₁) = A_c²/b_eff.
    cylinder = component.cylinder
    velocity_m_s, mobility = servo_cylinder_velocity(cylinder, position_m, pressure_a1 - pressure_b1)
    cylinder_flow = cylinder.piston_area_m2 * velocity_m_s
    cylinder_slope = cylinder.piston_area_m2^2 * mobility
    # 포트 흐름: P에서 들어와 A, B로 나간다.
    add_flow!(residual, view, 1, fixed_a + fixed_b)
    add_flow!(residual, view, 2, -hole_a)
    add_flow!(residual, view, 3, -hole_b)
    # 내부 절점 A₁, B₁의 부피 보존.
    add_equation!(residual, view, 1, fixed_a - hole_a - cylinder_flow)
    add_equation!(residual, view, 2, fixed_b - hole_b + cylinder_flow)
    node_p = port_node(view, 1)
    node_a = port_node(view, 2)
    node_b = port_node(view, 3)
    row_a1 = view.internals[1]
    row_b1 = view.internals[2]
    # P 행.
    add_jacobian!(jacobian, node_p, node_p, fixed_a_p + fixed_b_p)
    add_jacobian!(jacobian, node_p, row_a1, fixed_a_a1)
    add_jacobian!(jacobian, node_p, row_b1, fixed_b_b1)
    # A, B 행.
    add_jacobian!(jacobian, node_a, row_a1, -hole_a_a1)
    add_jacobian!(jacobian, node_a, node_a, -hole_a_a)
    add_jacobian!(jacobian, node_b, row_b1, -hole_b_b1)
    add_jacobian!(jacobian, node_b, node_b, -hole_b_b)
    # A₁ 행.
    add_jacobian!(jacobian, row_a1, node_p, fixed_a_p)
    add_jacobian!(jacobian, row_a1, row_a1, fixed_a_a1 - hole_a_a1 - cylinder_slope)
    add_jacobian!(jacobian, row_a1, node_a, -hole_a_a)
    add_jacobian!(jacobian, row_a1, row_b1, cylinder_slope)
    # B₁ 행.
    add_jacobian!(jacobian, row_b1, node_p, fixed_b_p)
    add_jacobian!(jacobian, row_b1, row_b1, fixed_b_b1 - hole_b_b1 - cylinder_slope)
    add_jacobian!(jacobian, row_b1, node_b, -hole_b_b)
    add_jacobian!(jacobian, row_b1, row_a1, cylinder_slope)
    return nothing
end

@inline function state_derivatives!(dx, component::FlowDividerH, view, point, mode)
    pressure_drop = internal(point, view, 1) - internal(point, view, 2)
    velocity_m_s, _ = servo_cylinder_velocity(component.cylinder, state(point, view, 1), pressure_drop)
    dx[view.states[1]] = velocity_m_s
    return nothing
end

@inline function component_outputs!(y, component::FlowDividerH, view, point, mode)
    y[view.outputs[1]] = state(point, view, 1)
    return nothing
end

"""
    FlowDividerCombinerH(; orifice_area_m2=1.5e-5, discharge_coefficient=0.7, piston_area_m2=2e-4, stroke_m=5e-3,
        stop_coefficient=1e12, spring_A_rate_N_m=1e3, spring_A_preload_m=0.1, damping_A_N_s_m=150,
        spring_B_rate_N_m=1e3, spring_B_preload_m=-0.1, damping_B_N_s_m=150, coupling_rate_N_m=500,
        coupling_damping_N_s_m=150, hole_diameter_m=2.5e-3, hole_count=4, hole_discharge_coefficient=0.7,
        initial_opening_A_m=2.5e-3, initial_opening_B_m=-2.5e-3, leakage_area_m2=1e-9, laminar_spec=:pressure_ratio,
        laminar_pressure_ratio=0.999, critical_reynolds=10, gap_lower_m=1e-3, gap_upper_m=5.1e-3,
        gap_stop_stiffness_N_m=1e8, gap_stop_damping_N_s_m=150, initial_position_A_m=0, initial_position_B_m=0)

유량 분배·합류 밸브 (H). 포트 P, A, B. 내부 절점 A₁, B₁ (내부 미지수)와 피스톤 위치 x_A, x_B (상태)를 둔다.

    P → 고정 오리피스 → A₁ → 둥근 구멍 오리피스 (h_A = h_A0 + x_A) → A,  B쪽도 같다 (h_B = h_B0 + x_B)
    피스톤 A (A₁과 P 사이, x_A ∈ [−S, 0]), 피스톤 B (B₁과 P 사이, x_B ∈ [0, S])

관성 없는 힘 평형 (d = x_B − x_A, 간격 정지 F_g는 d < d_lo이면 k_g (d_lo − d) + b_g ḋ로 벌리고 d > d_hi이면 좁힌다):

    A_p (p_P − p_A₁) − k_A (x_A + x_A,pre) + k_AB d + b_AB ḋ − b_A v_A − F_g − F_sA = 0
    A_p (p_B₁ − p_P) − k_B (x_B + x_B,pre) − k_AB d − b_AB ḋ − b_B v_B + F_g − F_sB = 0

F_sA, F_sB는 피스톤 행정 끝의 점성 침투 K_p δ v다. 부피 보존: q_SA + A_p v_A − q_A = 0, q_SB − A_p v_B − q_B = 0.
피스톤 방향과 용수철 부호는 Simscape R2026a 정상 상태 값으로 정했다.
"""
struct FlowDividerCombinerH <: Component
    orifice_area_m2::Float64
    discharge_coefficient::Float64
    piston_area_m2::Float64
    stroke_m::Float64
    stop_coefficient::Float64
    spring_A_rate_N_m::Float64
    spring_A_preload_m::Float64
    damping_A_N_s_m::Float64
    spring_B_rate_N_m::Float64
    spring_B_preload_m::Float64
    damping_B_N_s_m::Float64
    coupling_rate_N_m::Float64
    coupling_damping_N_s_m::Float64
    hole_diameter_m::Float64
    hole_count::Int
    hole_discharge_coefficient::Float64
    initial_opening_A_m::Float64
    initial_opening_B_m::Float64
    leakage_area_m2::Float64
    laminar_spec::Symbol
    laminar_pressure_ratio::Float64
    critical_reynolds::Float64
    gap_lower_m::Float64
    gap_upper_m::Float64
    gap_stop_stiffness_N_m::Float64
    gap_stop_damping_N_s_m::Float64
    initial_position_A_m::Float64
    initial_position_B_m::Float64
    fluid::HydraulicFluid
end

function FlowDividerCombinerH(; orifice_area_m2=1.5e-5, discharge_coefficient=0.7, piston_area_m2=2e-4,
        stroke_m=5e-3, stop_coefficient=1e12, spring_A_rate_N_m=1e3, spring_A_preload_m=0.1, damping_A_N_s_m=150,
        spring_B_rate_N_m=1e3, spring_B_preload_m=-0.1, damping_B_N_s_m=150, coupling_rate_N_m=500,
        coupling_damping_N_s_m=150, hole_diameter_m=2.5e-3, hole_count=4, hole_discharge_coefficient=0.7,
        initial_opening_A_m=2.5e-3, initial_opening_B_m=-2.5e-3, leakage_area_m2=1e-9, laminar_spec=:pressure_ratio,
        laminar_pressure_ratio=0.999, critical_reynolds=10, gap_lower_m=1e-3, gap_upper_m=5.1e-3,
        gap_stop_stiffness_N_m=1e8, gap_stop_damping_N_s_m=150, initial_position_A_m=0, initial_position_B_m=0)
    orifice_area_m2 = positive_valve_parameter(orifice_area_m2, :orifice_area_m2)
    discharge_coefficient, laminar_spec, laminar_pressure_ratio, critical_reynolds =
        hydraulic_orifice_settings(discharge_coefficient, laminar_spec, laminar_pressure_ratio, critical_reynolds)
    piston_area_m2 = positive_valve_parameter(piston_area_m2, :piston_area_m2)
    stroke_m = positive_valve_parameter(stroke_m, :stroke_m)
    stop_coefficient = positive_valve_parameter(stop_coefficient, :stop_coefficient)
    spring_A_rate_N_m = nonnegative_valve_parameter(spring_A_rate_N_m, :spring_A_rate_N_m)
    spring_A_preload_m = valve_parameter(spring_A_preload_m, :spring_A_preload_m)
    damping_A_N_s_m = positive_valve_parameter(damping_A_N_s_m, :damping_A_N_s_m)
    spring_B_rate_N_m = nonnegative_valve_parameter(spring_B_rate_N_m, :spring_B_rate_N_m)
    spring_B_preload_m = valve_parameter(spring_B_preload_m, :spring_B_preload_m)
    damping_B_N_s_m = positive_valve_parameter(damping_B_N_s_m, :damping_B_N_s_m)
    coupling_rate_N_m = nonnegative_valve_parameter(coupling_rate_N_m, :coupling_rate_N_m)
    coupling_damping_N_s_m = nonnegative_valve_parameter(coupling_damping_N_s_m, :coupling_damping_N_s_m)
    hole_diameter_m = positive_valve_parameter(hole_diameter_m, :hole_diameter_m)
    hole_count = hole_count_parameter(hole_count)
    hole_discharge_coefficient = positive_valve_parameter(hole_discharge_coefficient, :hole_discharge_coefficient)
    initial_opening_A_m = valve_parameter(initial_opening_A_m, :initial_opening_A_m)
    initial_opening_B_m = valve_parameter(initial_opening_B_m, :initial_opening_B_m)
    leakage_area_m2 = positive_valve_parameter(leakage_area_m2, :leakage_area_m2)
    gap_lower_m = valve_parameter(gap_lower_m, :gap_lower_m)
    gap_upper_m = valve_parameter(gap_upper_m, :gap_upper_m)
    if gap_upper_m <= gap_lower_m
        throw(ArgumentError("gap_upper_m must be greater than gap_lower_m"))
    end
    gap_stop_stiffness_N_m = positive_valve_parameter(gap_stop_stiffness_N_m, :gap_stop_stiffness_N_m)
    gap_stop_damping_N_s_m = nonnegative_valve_parameter(gap_stop_damping_N_s_m, :gap_stop_damping_N_s_m)
    initial_position_A_m = valve_parameter(initial_position_A_m, :initial_position_A_m)
    initial_position_B_m = valve_parameter(initial_position_B_m, :initial_position_B_m)
    return FlowDividerCombinerH(orifice_area_m2, discharge_coefficient, piston_area_m2, stroke_m, stop_coefficient,
        spring_A_rate_N_m, spring_A_preload_m, damping_A_N_s_m, spring_B_rate_N_m, spring_B_preload_m,
        damping_B_N_s_m, coupling_rate_N_m, coupling_damping_N_s_m, hole_diameter_m, hole_count,
        hole_discharge_coefficient, initial_opening_A_m, initial_opening_B_m, leakage_area_m2, laminar_spec,
        laminar_pressure_ratio, critical_reynolds, gap_lower_m, gap_upper_m, gap_stop_stiffness_N_m,
        gap_stop_damping_N_s_m, initial_position_A_m, initial_position_B_m, DEFAULT_HYDRAULIC_FLUID)
end

with_domain_parameters(component::FlowDividerCombinerH, port_parameters) =
    replace_valve_fluid(component, port_parameters[1])
port_domains(::FlowDividerCombinerH) = (Hydraulic, Hydraulic, Hydraulic)
component_internals(::FlowDividerCombinerH) = 2
component_states(::FlowDividerCombinerH) = 2
component_outputs(::FlowDividerCombinerH) = 2
initial_states(component::FlowDividerCombinerH) = [component.initial_position_A_m, component.initial_position_B_m]
is_linear(::FlowDividerCombinerH) = false

"""
    combiner_velocities(component, position_A_m, position_B_m, pressure_p, pressure_a1, pressure_b1)

관성 없는 두 피스톤 힘 평형 M v = F를 풀어 (v_A, v_B)와 M⁻¹ (2×2, 행 우선 네 값)을 반환한다.
"""
function combiner_velocities(component::FlowDividerCombinerH, position_A_m, position_B_m, pressure_p, pressure_a1,
        pressure_b1)
    area_m2 = component.piston_area_m2
    gap_m = position_B_m - position_A_m
    # 압력, 용수철, 결합 용수철에 의한 힘.
    force_A = area_m2 * (pressure_p - pressure_a1) -
        component.spring_A_rate_N_m * (position_A_m + component.spring_A_preload_m) + component.coupling_rate_N_m * gap_m
    force_B = area_m2 * (pressure_b1 - pressure_p) -
        component.spring_B_rate_N_m * (position_B_m + component.spring_B_preload_m) - component.coupling_rate_N_m * gap_m
    coupling_damping = component.coupling_damping_N_s_m
    # 간격 정지: 벌리는 힘을 B에 +, A에 −로 건다.
    if gap_m < component.gap_lower_m
        gap_force = component.gap_stop_stiffness_N_m * (component.gap_lower_m - gap_m)
        force_A -= gap_force
        force_B += gap_force
        coupling_damping += component.gap_stop_damping_N_s_m
    end
    if gap_m > component.gap_upper_m
        gap_force = component.gap_stop_stiffness_N_m * (gap_m - component.gap_upper_m)
        force_A += gap_force
        force_B -= gap_force
        coupling_damping += component.gap_stop_damping_N_s_m
    end
    # 피스톤 행정 끝의 점성 침투 (A: 0 위, B: 0 아래 또는 S 위).
    # 정지 감쇠는 피스톤이 더 깊이 들어가는 방향으로 움직일 때만 건다. 방향은 정지 감쇠 없이 푼 결합 속도로 정한다.
    free_A, free_B, _ = combiner_damping_solve(component.damping_A_N_s_m, component.damping_B_N_s_m,
        coupling_damping, force_A, force_B)
    damping_A = component.damping_A_N_s_m
    damping_B = component.damping_B_N_s_m
    stroke_m = component.stroke_m
    if position_A_m > 0 && free_A > 0
        damping_A += component.stop_coefficient * position_A_m
    end
    if position_A_m < -stroke_m && free_A < 0
        damping_A += component.stop_coefficient * (-stroke_m - position_A_m)
    end
    if position_B_m < 0 && free_B < 0
        damping_B += component.stop_coefficient * (-position_B_m)
    end
    if position_B_m > stroke_m && free_B > 0
        damping_B += component.stop_coefficient * (position_B_m - stroke_m)
    end
    velocity_A, velocity_B, inverse = combiner_damping_solve(damping_A, damping_B, coupling_damping, force_A, force_B)
    return velocity_A, velocity_B, inverse
end

"""
    combiner_damping_solve(damping_A, damping_B, coupling_damping, force_A, force_B)

감쇠 연립식 (b_A + b_c) v_A − b_c v_B = F_A, −b_c v_A + (b_B + b_c) v_B = F_B의 해 (v_A, v_B)와
역행렬 (네 성분)이다.
"""
function combiner_damping_solve(damping_A, damping_B, coupling_damping, force_A, force_B)
    m11 = damping_A + coupling_damping
    m22 = damping_B + coupling_damping
    m12 = -coupling_damping
    determinant = m11 * m22 - m12^2
    inverse = (m22 / determinant, -m12 / determinant, -m12 / determinant, m11 / determinant)
    velocity_A = inverse[1] * force_A + inverse[2] * force_B
    velocity_B = inverse[3] * force_A + inverse[4] * force_B
    return velocity_A, velocity_B, inverse
end

"""
    combiner_orifice_flow(component, area_m2, discharge_coefficient, pressure_a_Pa, pressure_b_Pa)

분배·합류 밸브 안 오리피스 하나의 부피 유량 q와 (∂q/∂p_a, ∂q/∂p_b)다.
"""
function combiner_orifice_flow(component::FlowDividerCombinerH, area_m2, discharge_coefficient, pressure_a_Pa,
        pressure_b_Pa)
    return hydraulic_orifice_flow(component.fluid, area_m2, discharge_coefficient, component.laminar_spec,
        component.laminar_pressure_ratio, component.critical_reynolds, pressure_a_Pa, pressure_b_Pa)
end

@inline function evaluate!(residual, jacobian, component::FlowDividerCombinerH, view, point, mode)
    pressure_p = across(point, view, 1)
    pressure_a = across(point, view, 2)
    pressure_b = across(point, view, 3)
    pressure_a1 = internal(point, view, 1)
    pressure_b1 = internal(point, view, 2)
    position_A_m = state(point, view, 1)
    position_B_m = state(point, view, 2)
    fixed_a, fixed_a_p, fixed_a_a1 = combiner_orifice_flow(component, component.orifice_area_m2,
        component.discharge_coefficient, pressure_p, pressure_a1)
    fixed_b, fixed_b_p, fixed_b_b1 = combiner_orifice_flow(component, component.orifice_area_m2,
        component.discharge_coefficient, pressure_p, pressure_b1)
    hole_area_a = component.hole_count * round_hole_area(component.hole_diameter_m,
        component.initial_opening_A_m + position_A_m) + component.leakage_area_m2
    hole_area_b = component.hole_count * round_hole_area(component.hole_diameter_m,
        component.initial_opening_B_m + position_B_m) + component.leakage_area_m2
    hole_a, hole_a_a1, hole_a_a = combiner_orifice_flow(component, hole_area_a, component.hole_discharge_coefficient,
        pressure_a1, pressure_a)
    hole_b, hole_b_b1, hole_b_b = combiner_orifice_flow(component, hole_area_b, component.hole_discharge_coefficient,
        pressure_b1, pressure_b)
    velocity_A, velocity_B, inverse = combiner_velocities(component, position_A_m, position_B_m, pressure_p,
        pressure_a1, pressure_b1)
    area_m2 = component.piston_area_m2
    piston_A_flow = area_m2 * velocity_A
    piston_B_flow = area_m2 * velocity_B
    # 피스톤 유량의 압력 기울기: ∂F_A/∂(p_P, p_A₁) = A_p (1, −1), ∂F_B/∂(p_B₁, p_P) = A_p (1, −1).
    flow_A_p = area_m2^2 * (inverse[1] - inverse[2])
    flow_A_a1 = -area_m2^2 * inverse[1]
    flow_A_b1 = area_m2^2 * inverse[2]
    flow_B_p = area_m2^2 * (inverse[3] - inverse[4])
    flow_B_a1 = -area_m2^2 * inverse[3]
    flow_B_b1 = area_m2^2 * inverse[4]
    # 포트 흐름: P에서 들어오는 양 = 두 고정 오리피스 + 피스톤 A − 피스톤 B.
    add_flow!(residual, view, 1, fixed_a + fixed_b + piston_A_flow - piston_B_flow)
    add_flow!(residual, view, 2, -hole_a)
    add_flow!(residual, view, 3, -hole_b)
    add_equation!(residual, view, 1, fixed_a + piston_A_flow - hole_a)
    add_equation!(residual, view, 2, fixed_b - piston_B_flow - hole_b)
    node_p = port_node(view, 1)
    node_a = port_node(view, 2)
    node_b = port_node(view, 3)
    row_a1 = view.internals[1]
    row_b1 = view.internals[2]
    # P 행.
    add_jacobian!(jacobian, node_p, node_p, fixed_a_p + fixed_b_p + flow_A_p - flow_B_p)
    add_jacobian!(jacobian, node_p, row_a1, fixed_a_a1 + flow_A_a1 - flow_B_a1)
    add_jacobian!(jacobian, node_p, row_b1, fixed_b_b1 + flow_A_b1 - flow_B_b1)
    # A, B 행.
    add_jacobian!(jacobian, node_a, row_a1, -hole_a_a1)
    add_jacobian!(jacobian, node_a, node_a, -hole_a_a)
    add_jacobian!(jacobian, node_b, row_b1, -hole_b_b1)
    add_jacobian!(jacobian, node_b, node_b, -hole_b_b)
    # A₁ 행.
    add_jacobian!(jacobian, row_a1, node_p, fixed_a_p + flow_A_p)
    add_jacobian!(jacobian, row_a1, row_a1, fixed_a_a1 + flow_A_a1 - hole_a_a1)
    add_jacobian!(jacobian, row_a1, row_b1, flow_A_b1)
    add_jacobian!(jacobian, row_a1, node_a, -hole_a_a)
    # B₁ 행.
    add_jacobian!(jacobian, row_b1, node_p, fixed_b_p - flow_B_p)
    add_jacobian!(jacobian, row_b1, row_a1, -flow_B_a1)
    add_jacobian!(jacobian, row_b1, row_b1, fixed_b_b1 - flow_B_b1 - hole_b_b1)
    add_jacobian!(jacobian, row_b1, node_b, -hole_b_b)
    return nothing
end

@inline function state_derivatives!(dx, component::FlowDividerCombinerH, view, point, mode)
    velocity_A, velocity_B, _ = combiner_velocities(component, state(point, view, 1), state(point, view, 2),
        across(point, view, 1), internal(point, view, 1), internal(point, view, 2))
    dx[view.states[1]] = velocity_A
    dx[view.states[2]] = velocity_B
    return nothing
end

@inline function component_outputs!(y, component::FlowDividerCombinerH, view, point, mode)
    y[view.outputs[1]] = state(point, view, 1)
    y[view.outputs[2]] = state(point, view, 2)
    return nothing
end
