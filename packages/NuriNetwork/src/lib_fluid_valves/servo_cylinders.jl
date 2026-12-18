# Double-Acting Servo Cylinder (H), Double-Acting Servo Valve Actuator (IL): 관성 없는 복동 서보 실린더.
# 식은 Simscape R2026a 수치로 확인했다 (docs/reports/409-hydraulic-valve-extras.md).

"""
    ServoCylinder

관성 없는 복동 서보 실린더. 포트 A, B (유체), 출력 x [m] (피스톤 위치). 힘 평형과 유량은

    b v + F_s = A (p_A − p_B) − k x,  dx/dt = v,  q_A = A v,  q_B = −A v

이다. 정지 힘 F_s는 행정 S의 양 끝 ±S/2 밖으로 들어간 깊이 δ에서 생긴다.

- 유압 (H, `:viscous`): F_s = K_p δ v (들어가는 쪽으로 움직일 때만). v = F/(b + K_p δ).
- 등온 액체 (IL, `:spring_damper`): F_s = k_s δ + b_s v (δ > 0일 때). 질량 유량은 ṁ = ρ(p_nom) q다
  (동적 압축성 끔, ρ는 공칭 압력의 밀도).

H는 부피 유량 [m³/s], IL은 질량 유량 [kg/s]을 포트에 넣는다.
"""
struct ServoCylinder{D} <: Component
    piston_area_m2::Float64
    stroke_m::Float64
    spring_rate_N_m::Float64
    damping_N_s_m::Float64
    stop_model::Symbol
    stop_stiffness::Float64
    stop_damping_N_s_m::Float64
    initial_position_m::Float64
    nominal_pressure_a_Pa::Float64
    nominal_pressure_b_Pa::Float64
    fluid::IsothermalLiquidFluid
end

"""
    servo_cylinder(domain; piston_area_m2, stroke_m, spring_rate_N_m, damping_N_s_m, stop_model, stop_stiffness,
        stop_damping_N_s_m, initial_position_m, nominal_pressure_a_Pa, nominal_pressure_b_Pa)

`ServoCylinder`의 매개변수를 검사해 만든다. 검사: A, S, b, 정지 계수 > 0, k, b_s ≥ 0, p_nom > 0.
"""
function servo_cylinder(domain; piston_area_m2, stroke_m, spring_rate_N_m, damping_N_s_m, stop_model,
        stop_stiffness, stop_damping_N_s_m, initial_position_m, nominal_pressure_a_Pa, nominal_pressure_b_Pa)
    piston_area_m2 = positive_valve_parameter(piston_area_m2, :piston_area_m2)
    stroke_m = positive_valve_parameter(stroke_m, :stroke_m)
    spring_rate_N_m = nonnegative_valve_parameter(spring_rate_N_m, :spring_rate_N_m)
    damping_N_s_m = positive_valve_parameter(damping_N_s_m, :damping_N_s_m)
    stop_stiffness = positive_valve_parameter(stop_stiffness, :stop_stiffness)
    stop_damping_N_s_m = nonnegative_valve_parameter(stop_damping_N_s_m, :stop_damping_N_s_m)
    initial_position_m = valve_parameter(initial_position_m, :initial_position_m)
    nominal_pressure_a_Pa = positive_valve_parameter(nominal_pressure_a_Pa, :nominal_pressure_a_Pa)
    nominal_pressure_b_Pa = positive_valve_parameter(nominal_pressure_b_Pa, :nominal_pressure_b_Pa)
    return ServoCylinder{domain}(piston_area_m2, stroke_m, spring_rate_N_m, damping_N_s_m, stop_model, stop_stiffness,
        stop_damping_N_s_m, initial_position_m, nominal_pressure_a_Pa, nominal_pressure_b_Pa,
        DEFAULT_ISOTHERMAL_LIQUID)
end

"""
    DoubleActingServoCylinderH(; piston_area_m2=1e-4, stroke_m=5e-3, spring_rate_N_m=1e3, damping_N_s_m=150,
        stop_coefficient=1e12, initial_position_m=0)

Double-Acting Servo Cylinder (H). 정지는 점성 침투 F_s = K_p δ v다 (K_p [N s/m²]).
"""
function DoubleActingServoCylinderH(; piston_area_m2=1e-4, stroke_m=5e-3, spring_rate_N_m=1e3, damping_N_s_m=150,
        stop_coefficient=1e12, initial_position_m=0)
    return servo_cylinder(Hydraulic; piston_area_m2, stroke_m, spring_rate_N_m, damping_N_s_m, stop_model=:viscous,
        stop_stiffness=stop_coefficient, stop_damping_N_s_m=0, initial_position_m, nominal_pressure_a_Pa=101325,
        nominal_pressure_b_Pa=101325)
end

"""
    DoubleActingServoValveActuatorIL(; piston_area_m2=1e-4, stroke_m=5e-3, spring_rate_N_m=1e3, damping_N_s_m=150,
        stop_stiffness_N_m=1e10, stop_damping_N_s_m=150, initial_position_m=0, nominal_pressure_a_Pa=101325,
        nominal_pressure_b_Pa=101325)

Double-Acting Servo Valve Actuator (IL). 정지는 용수철·감쇠 F_s = k_s δ + b_s v다. Simscape의 매끄러운 전이 구간
(0.1 mm)과 동적 압축성 (기본 끔)은 넣지 않았다.
"""
function DoubleActingServoValveActuatorIL(; piston_area_m2=1e-4, stroke_m=5e-3, spring_rate_N_m=1e3,
        damping_N_s_m=150, stop_stiffness_N_m=1e10, stop_damping_N_s_m=150, initial_position_m=0,
        nominal_pressure_a_Pa=101325, nominal_pressure_b_Pa=101325)
    return servo_cylinder(IsothermalLiquid; piston_area_m2, stroke_m, spring_rate_N_m, damping_N_s_m,
        stop_model=:spring_damper, stop_stiffness=stop_stiffness_N_m, stop_damping_N_s_m, initial_position_m,
        nominal_pressure_a_Pa, nominal_pressure_b_Pa)
end

function with_domain_parameters(component::ServoCylinder{IsothermalLiquid}, port_parameters)
    return replace_valve_fluid(component, port_parameters[1])
end

port_domains(::ServoCylinder{D}) where {D} = (D, D)
component_states(::ServoCylinder) = 1
component_outputs(::ServoCylinder) = 1
initial_states(component::ServoCylinder) = [component.initial_position_m]
is_linear(::ServoCylinder) = false

"""
    servo_cylinder_velocity(component, position_m, pressure_drop_Pa)

관성 없는 힘 평형에서 피스톤 속도 v [m/s]와 v = F/b_eff의 1/b_eff [m/(N s)]를 반환한다.
"""
function servo_cylinder_velocity(component::ServoCylinder, position_m, pressure_drop_Pa)
    driving_N = component.piston_area_m2 * pressure_drop_Pa - component.spring_rate_N_m * position_m
    half_stroke_m = component.stroke_m / 2
    upper_depth_m = position_m - half_stroke_m
    lower_depth_m = -position_m - half_stroke_m
    damping = component.damping_N_s_m
    if component.stop_model === :viscous
        # 정지 안으로 들어가는 쪽일 때만 K_p δ를 감쇠에 더한다.
        if upper_depth_m > 0 && driving_N > 0
            damping += component.stop_stiffness * upper_depth_m
        end
        if lower_depth_m > 0 && driving_N < 0
            damping += component.stop_stiffness * lower_depth_m
        end
        return driving_N / damping, 1 / damping
    end
    # 용수철·감쇠 정지: 들어간 깊이만큼 되미는 힘과 감쇠.
    if upper_depth_m > 0
        driving_N -= component.stop_stiffness * upper_depth_m
        damping += component.stop_damping_N_s_m
    end
    if lower_depth_m > 0
        driving_N += component.stop_stiffness * lower_depth_m
        damping += component.stop_damping_N_s_m
    end
    return driving_N / damping, 1 / damping
end

@inline function evaluate!(residual, jacobian, component::ServoCylinder{Hydraulic}, view, point, mode)
    area_m2 = component.piston_area_m2
    velocity_m_s, mobility = servo_cylinder_velocity(component, state(point, view, 1), across_difference(point, view))
    flow_m3_s = area_m2 * velocity_m_s
    add_flow!(residual, view, 1, flow_m3_s)
    add_flow!(residual, view, 2, -flow_m3_s)
    # ∂q/∂p_A = A²/b_eff, ∂q/∂p_B = −A²/b_eff.
    stamp_conductance!(jacobian, view, 1, 2, area_m2^2 * mobility)
    return nothing
end

@inline function evaluate!(residual, jacobian, component::ServoCylinder{IsothermalLiquid}, view, point, mode)
    area_m2 = component.piston_area_m2
    velocity_m_s, mobility = servo_cylinder_velocity(component, state(point, view, 1), across_difference(point, view))
    flow_m3_s = area_m2 * velocity_m_s
    density_a = liquid_density(component.fluid, component.nominal_pressure_a_Pa)
    density_b = liquid_density(component.fluid, component.nominal_pressure_b_Pa)
    add_flow!(residual, view, 1, density_a * flow_m3_s)
    add_flow!(residual, view, 2, -density_b * flow_m3_s)
    slope = area_m2^2 * mobility
    node_a = port_node(view, 1)
    node_b = port_node(view, 2)
    add_jacobian!(jacobian, node_a, node_a, density_a * slope)
    add_jacobian!(jacobian, node_a, node_b, -density_a * slope)
    add_jacobian!(jacobian, node_b, node_a, -density_b * slope)
    add_jacobian!(jacobian, node_b, node_b, density_b * slope)
    return nothing
end

@inline function state_derivatives!(dx, component::ServoCylinder, view, point, mode)
    velocity_m_s, _ = servo_cylinder_velocity(component, state(point, view, 1), across_difference(point, view))
    dx[view.states[1]] = velocity_m_s
    return nothing
end

@inline function component_outputs!(y, component::ServoCylinder, view, point, mode)
    y[view.outputs[1]] = state(point, view, 1)
    return nothing
end
