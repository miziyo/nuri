# 회전축 보조 부품의 속도 입력은 rad/s다. 두 블록 모두 강체 회전만 다룬다.
"""
    RotatingChannelIL(; area_m2=1e-3, radius_m=0.01, discharge_coefficient=0.64, critical_reynolds=150)

회전 통로의 포트는 등온 액체 (A, B)다. 각속도 ω를 입력받아 A 쪽 압력을
p* = p_A + ρ(p_A) ω² r_B²/2 로 두고 p*와 p_B 사이의 오리피스 유량을 구한다.
관성은 무시한다.
"""
struct RotatingChannelIL <: Component
    area_m2::Float64
    radius_m::Float64
    discharge_coefficient::Float64
    critical_reynolds::Float64
    fluid::IsothermalLiquidFluid
end

function RotatingChannelIL(; area_m2=1e-3, radius_m=0.01, discharge_coefficient=0.64, critical_reynolds=150)
    return RotatingChannelIL(positive_liquid_parameter(area_m2, :area_m2),
        positive_liquid_parameter(radius_m, :radius_m),
        positive_liquid_parameter(discharge_coefficient, :discharge_coefficient),
        positive_liquid_parameter(critical_reynolds, :critical_reynolds), DEFAULT_ISOTHERMAL_LIQUID)
end

port_domains(::RotatingChannelIL) = (IsothermalLiquid, IsothermalLiquid)
component_inputs(::RotatingChannelIL) = 1
is_linear(::RotatingChannelIL) = false

function with_domain_parameters(component::RotatingChannelIL, parameters)
    return RotatingChannelIL(component.area_m2, component.radius_m, component.discharge_coefficient,
        component.critical_reynolds, parameters[1])
end

@inline function evaluate!(residual, jacobian, component::RotatingChannelIL, view, point, mode)
    fluid = component.fluid
    pressure_a = across(point, view, 1)
    pressure_b = across(point, view, 2)
    head = (input(point, view, 1) * component.radius_m)^2 / 2
    upstream = pressure_a + liquid_density(fluid, pressure_a) * head
    # 오리피스 입구의 밀도도 상승한 압력으로 계산한다. 체인 법칙으로 p_A의 미분을 복원한다.
    flow, slope_upstream, slope_b = liquid_orifice_mass_flow(fluid, component.area_m2, Inf,
        component.discharge_coefficient, component.critical_reynolds, false, upstream, pressure_b)
    slope_a = slope_upstream * (1 + liquid_density_slope(fluid, pressure_a) * head)
    return evaluate_liquid_flow!(residual, jacobian, view, flow, slope_a, slope_b)
end

"""
    RotatingCylinderForceIL(; outer_radius_m=0.1, inner_radius_m=0.05, entry_radius_m=0.06, orientation=:positive)

회전 실린더의 포트는 밀도 측정점 X와 병진축 R, C다. X의 질량 유량은 0이다.
양의 방향에서 R을 미는 힘은 ρ(p_X) π ω² (r_o² − r_i²)(r_o² + r_i² − 2r_p²)/4 이다.
반대 방향에서는 힘의 부호만 바꾼다. 정압에 의한 힘은 별도의 액추에이터가 담당한다.
"""
struct RotatingCylinderForceIL <: Component
    signed_factor_m4::Float64
    fluid::IsothermalLiquidFluid
end

function RotatingCylinderForceIL(; outer_radius_m=0.1, inner_radius_m=0.05, entry_radius_m=0.06,
        orientation=:positive)
    outer = positive_liquid_parameter(outer_radius_m, :outer_radius_m)
    inner = positive_liquid_parameter(inner_radius_m, :inner_radius_m)
    entry = positive_liquid_parameter(entry_radius_m, :entry_radius_m)
    # 환형 단면에서 적분한 추가 원심력이 양수가 되는 반경만 허용한다.
    limit = sqrt((inner^2 + outer^2) / 2)
    if inner >= outer || entry < inner || entry >= limit
        throw(ArgumentError("require inner radius ≤ entry radius < sqrt((inner² + outer²)/2)"))
    end
    orientation = liquid_choice(orientation, :orientation, (:positive, :negative))
    direction = orientation === :positive ? 1.0 : -1.0
    factor = direction * (π / 4) * (outer^2 - inner^2) * (outer^2 + inner^2 - 2 * entry^2)
    return RotatingCylinderForceIL(factor, DEFAULT_ISOTHERMAL_LIQUID)
end

port_domains(::RotatingCylinderForceIL) = (IsothermalLiquid, MechanicalTranslational, MechanicalTranslational)
component_inputs(::RotatingCylinderForceIL) = 1
is_linear(::RotatingCylinderForceIL) = false

function with_domain_parameters(component::RotatingCylinderForceIL, parameters)
    return RotatingCylinderForceIL(component.signed_factor_m4, parameters[1])
end

@inline function evaluate!(residual, jacobian, component::RotatingCylinderForceIL, view, point, mode)
    return evaluate_rotating_force!(residual, jacobian, component, view, point, 1, 2, 3)
end

@inline function evaluate_rotating_force!(residual, jacobian, component, view, point, pressure_port, rod, housing)
    pressure = across(point, view, pressure_port)
    scale = component.signed_factor_m4 * input(point, view, 1)^2
    force = scale * liquid_density(component.fluid, pressure)
    slope = scale * liquid_density_slope(component.fluid, pressure)
    add_flow!(residual, view, rod, -force)
    add_flow!(residual, view, housing, force)
    add_jacobian!(jacobian, port_node(view, rod), port_node(view, pressure_port), -slope)
    add_jacobian!(jacobian, port_node(view, housing), port_node(view, pressure_port), slope)
    return nothing
end

register_network_component!("rotating_channel_il", RotatingChannelIL,
    (channel_area=:area_m2, r_B=:radius_m, Cd=:discharge_coefficient, Re_c=:critical_reynolds))
register_network_component!("rotating_cylinder_force_il", RotatingCylinderForceIL,
    (r_outer=:outer_radius_m, r_inner=:inner_radius_m, r_fluid=:entry_radius_m, mech_orientation=:orientation);
    symbol_keywords=(:orientation,))
