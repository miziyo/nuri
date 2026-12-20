# 압축성과 누설을 생략한 단동·복동 유압 실린더다. 로드 R과 하우징 C는 모두 움직일 수 있다.
struct SimpleHydraulicCylinder{N} <: Component
    gains_m2::NTuple{N,Float64}
    start_m::Float64
    lower_m::Float64
    upper_m::Float64
    penetration_N_s_m2::Float64
end

"""
    SingleActingHydraulicCylinderSimple(; area_m2=5e-4, stroke_m=0.1, initial_distance_m=0, ...)

포트 A, R, C인 단동 유압 실린더. 입력 초기 거리는 피스톤과 캡 사이의 양의 길이다.
출력 x [m]는 설치 방향 ε에 따라 부호를 갖는다. q_A = ε A (v_R − v_C) [m³/s]다.
"""
const SingleActingHydraulicCylinderSimple = SimpleHydraulicCylinder{1}

"""
    DoubleActingHydraulicCylinderSimple(; area_a_m2=1e-3, area_b_m2=5e-4, stroke_m=0.1, ...)

포트 A, B, R, C인 복동 유압 실린더. 유체 구동력은 ε(A_A p_A − A_B p_B) [N]이다.
행정 밖으로 더 움직일 때만 침투 깊이에 비례한 감쇠가 생긴다. 복귀할 때는 감쇠가 없다.
"""
const DoubleActingHydraulicCylinderSimple = SimpleHydraulicCylinder{2}

function simple_hydraulic_cylinder(gains; stroke_m=0.1, initial_distance_m=0,
        orientation=:positive, penetration_N_s_m2=1e12)
    direction = cushion_direction(orientation)
    distance = nonnegative_valve_parameter(initial_distance_m, :initial_distance_m)
    bounds = actuator_travel_bounds(orientation, stroke_m, direction * distance)
    coefficient = positive_liquid_parameter(penetration_N_s_m2, :penetration_N_s_m2)
    return SimpleHydraulicCylinder(direction .* gains, bounds.start, bounds.lower, bounds.upper, coefficient)
end

function SingleActingHydraulicCylinderSimple(; area_m2=5e-4, settings...)
    area = positive_liquid_parameter(area_m2, :area_m2)
    return simple_hydraulic_cylinder((area,); settings...)
end

function DoubleActingHydraulicCylinderSimple(; area_a_m2=1e-3, area_b_m2=5e-4, settings...)
    area_a = positive_liquid_parameter(area_a_m2, :area_a_m2)
    area_b = positive_liquid_parameter(area_b_m2, :area_b_m2)
    return simple_hydraulic_cylinder((area_a, -area_b); settings...)
end

port_domains(::SingleActingHydraulicCylinderSimple) =
    (Hydraulic, MechanicalTranslational, MechanicalTranslational)
port_domains(::DoubleActingHydraulicCylinderSimple) =
    (Hydraulic, Hydraulic, MechanicalTranslational, MechanicalTranslational)
component_states(::SimpleHydraulicCylinder) = 1
initial_states(component::SimpleHydraulicCylinder) = [component.start_m]
component_outputs(::SingleActingHydraulicCylinderSimple) = 1
is_linear(::SimpleHydraulicCylinder) = false

@inline function component_outputs!(y, ::SingleActingHydraulicCylinderSimple, view, point, mode)
    y[view.outputs[1]] = state(point, view, 1)
    return nothing
end

@inline function state_derivatives!(dx, ::SimpleHydraulicCylinder{N}, view, point, mode) where {N}
    dx[view.states[1]] = across(point, view, N + 1) - across(point, view, N + 2)
    return nothing
end

@inline function evaluate!(residual, jacobian, component::SimpleHydraulicCylinder{N}, view, point, mode) where {N}
    rod = N + 1
    housing = N + 2
    velocity = across(point, view, rod) - across(point, view, housing)
    x = state(point, view, 1)
    depth = velocity > 0 ? max(x - component.upper_m, 0.0) : max(component.lower_m - x, 0.0)
    damping = component.penetration_N_s_m2 * depth
    force = damping * velocity
    for k in 1:N
        gain = component.gains_m2[k]
        force -= gain * across(point, view, k)
        add_flow!(residual, view, k, gain * velocity)
        inlet = port_node(view, k)
        for (node, slope) in ((port_node(view, rod), gain), (port_node(view, housing), -gain))
            add_jacobian!(jacobian, inlet, node, slope)
            add_jacobian!(jacobian, node, inlet, -slope)
        end
    end
    add_flow!(residual, view, rod, force)
    add_flow!(residual, view, housing, -force)
    stamp_conductance!(jacobian, view, rod, housing, damping)
    return nothing
end

const SIMPLE_HYDRAULIC_KEYS = (stroke=:stroke_m, init_pos=:initial_distance_m,
    penetr_coeff=:penetration_N_s_m2, or=:orientation)
register_network_component!("single_acting_hydraulic_cylinder_simple", SingleActingHydraulicCylinderSimple,
    (; area=:area_m2, SIMPLE_HYDRAULIC_KEYS...); symbol_keywords=(:orientation,))
register_network_component!("double_acting_hydraulic_cylinder_simple", DoubleActingHydraulicCylinderSimple,
    (; area_A=:area_a_m2, area_B=:area_b_m2, SIMPLE_HYDRAULIC_KEYS...); symbol_keywords=(:orientation,))
