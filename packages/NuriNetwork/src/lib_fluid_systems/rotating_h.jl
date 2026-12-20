# 구형 유압의 회전관과 환형 피스톤에 작용하는 원심력이다. 입력은 축 각속도 [rad/s]다.
"""
    RotatingPipeH(; area_m2=1e-4, radius_m=0.03, discharge_coefficient=0.6, critical_reynolds=12)

축 A에서 바깥쪽 B로 흐르는 짧은 유압 통로다. p* = p_A + ρ (r_B ω)²/2 [Pa]로 두고
p*에서 p_B로 가는 고정 오리피스 유량 [m³/s]을 계산한다. 구형 R2026a는 Re_cr을 바꿔도
같은 압력비 0.999로 천이하므로 critical_reynolds는 호환을 위해 읽고 저장만 한다.
"""
struct RotatingPipeH <: Component
    area_m2::Float64
    radius_m::Float64
    discharge_coefficient::Float64
    critical_reynolds::Float64
    fluid::HydraulicFluid
end

function RotatingPipeH(; area_m2=1e-4, radius_m=0.03, discharge_coefficient=0.6, critical_reynolds=12)
    area = positive_liquid_parameter(area_m2, :area_m2)
    radius = positive_liquid_parameter(radius_m, :radius_m)
    coefficient = positive_liquid_parameter(discharge_coefficient, :discharge_coefficient)
    reynolds = positive_liquid_parameter(critical_reynolds, :critical_reynolds)
    return RotatingPipeH(area, radius, coefficient, reynolds, DEFAULT_HYDRAULIC_FLUID)
end

port_domains(::RotatingPipeH) = (Hydraulic, Hydraulic)
component_inputs(::RotatingPipeH) = 1
is_linear(::RotatingPipeH) = false
with_domain_parameters(c::RotatingPipeH, ports) = replace_valve_fluid(c, ports[1])

@inline function evaluate!(residual, jacobian, c::RotatingPipeH, view, point, mode)
    speed = input(point, view, 1)
    head = c.fluid.density_kg_m3 * (speed * c.radius_m)^2 / 2
    pressure_a = across(point, view, 1) + head
    pressure_b = across(point, view, 2)
    result = hydraulic_orifice_flow(c.fluid, c.area_m2, c.discharge_coefficient, :pressure_ratio,
        0.999, c.critical_reynolds, pressure_a, pressure_b)
    return evaluate_liquid_flow!(residual, jacobian, view, result...)
end

"""
    CentrifugalForceH(; outer_radius_m=0.1, inner_radius_m=0.05, entry_radius_m=0.06,
        density_kg_m3=880, orientation=:positive)

구형 회전 실린더에서 로드 R과 하우징 C를 서로 반대로 미는 힘 [N]이다.
F = ±ρ π ω² (r_o² − r_i²)(r_o² + r_i² − 2r_p²)/4. 이 부품의 밀도 [kg/m³]는 별도 상수다.
"""
struct CentrifugalForceH <: Component
    signed_factor_m4::Float64
    density_kg_m3::Float64
end

function CentrifugalForceH(; outer_radius_m=0.1, inner_radius_m=0.05, entry_radius_m=0.06,
        density_kg_m3=880, orientation=:positive)
    density = positive_liquid_parameter(density_kg_m3, :density_kg_m3)
    geometry = RotatingCylinderForceIL(; outer_radius_m, inner_radius_m, entry_radius_m, orientation)
    return CentrifugalForceH(geometry.signed_factor_m4, density)
end

port_domains(::CentrifugalForceH) = (MechanicalTranslational, MechanicalTranslational)
component_inputs(::CentrifugalForceH) = 1
is_linear(::CentrifugalForceH) = false

@inline function evaluate!(residual, jacobian, c::CentrifugalForceH, view, point, mode)
    force = c.density_kg_m3 * c.signed_factor_m4 * input(point, view, 1)^2
    add_flow!(residual, view, 1, -force)
    add_flow!(residual, view, 2, force)
    return nothing
end

register_network_component!("rotating_pipe_h", RotatingPipeH,
    (area=:area_m2, r_B=:radius_m, C_d=:discharge_coefficient, Re_cr=:critical_reynolds))
register_network_component!("centrifugal_force_h", CentrifugalForceH,
    (r_o=:outer_radius_m, r_i=:inner_radius_m, r_p=:entry_radius_m, density=:density_kg_m3, or=:orientation);
    symbol_keywords=(:orientation,))
