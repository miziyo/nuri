# 작업 502d (lib_fluid_systems): 회전하는 실린더의 등온 액체 부품. Rotating Channel (IL), Rotating Cylinder Force (IL),
# Rotating Single-Acting Actuator (IL). 축이 각속도 W [rad/s]로 돌 때 원심 효과를 더한다.
# 문서에 식이 하나씩만 있다. 나머지 (오리피스 위치, 밀도를 재는 곳, 힘의 방향·크기)는 Simscape 블록 원본과 기록으로 확인했다.

"""
    rotating_channel_flow(fluid, area_m2, discharge_coefficient, critical_reynolds, radius_m, pressure_a_Pa,
        pressure_b_Pa, speed_rad_s)

A (축, 반지름 0)에서 B (반지름 r_B)로 가는 질량 유량 ṁ [kg/s]과 (∂ṁ/∂p_A, ∂ṁ/∂p_B)를 반환한다.
압력원 P = ρ(p_A) W² r_B² / 2 (A 쪽)와 국부 저항 (고정 면적, 포트 면적 ∞, 압력 회복 없음)의 직렬이다.
저항은 p_A + P와 p_B 사이에 있다 (Simscape 원본으로 확인).
"""
function rotating_channel_flow(fluid, area_m2, discharge_coefficient, critical_reynolds, radius_m, pressure_a_Pa,
        pressure_b_Pa, speed_rad_s)
    lift_factor = speed_rad_s^2 * radius_m^2 / 2
    lift_Pa = liquid_density(fluid, pressure_a_Pa) * lift_factor
    lift_slope = liquid_density_slope(fluid, pressure_a_Pa) * lift_factor
    mass_flow_kg_s, slope_inner, slope_b = liquid_orifice_mass_flow(fluid, area_m2, Inf, discharge_coefficient,
        critical_reynolds, false, pressure_a_Pa + lift_Pa, pressure_b_Pa)
    # 저항 입구 압력 p_A + P(p_A)의 p_A 미분은 1 + P′이다.
    return mass_flow_kg_s, slope_inner * (1 + lift_slope), slope_b
end

"""
    rotating_cylinder_force(fluid, outer_radius_m, inner_radius_m, fluid_radius_m, pressure_Pa, speed_rad_s)

원심 압력 분포가 피스톤 고리 면 (r_i ~ r_o)에 더하는 축 힘 F [N]과 ∂F/∂p를 반환한다 (문서 식).

    F = ρ π W² / 4 (r_o⁴ − r_i⁴ − 2 r_p² (r_o² − r_i²))

ρ는 포트 X의 압력에서 잰 밀도다. 크기는 문서 식 그대로이고 방향은 방 압력이 미는 쪽이다 (Simscape 원본으로 확인).
"""
function rotating_cylinder_force(fluid, outer_radius_m, inner_radius_m, fluid_radius_m, pressure_Pa, speed_rad_s)
    geometry = outer_radius_m^4 - inner_radius_m^4 - 2 * fluid_radius_m^2 * (outer_radius_m^2 - inner_radius_m^2)
    factor = π * speed_rad_s^2 / 4 * geometry
    return liquid_density(fluid, pressure_Pa) * factor, liquid_density_slope(fluid, pressure_Pa) * factor
end

function rotating_radii(outer_radius_m, inner_radius_m, fluid_radius_m)
    outer_radius_m = positive_liquid_parameter(outer_radius_m, :outer_radius_m)
    inner_radius_m = positive_liquid_parameter(inner_radius_m, :inner_radius_m)
    fluid_radius_m = positive_liquid_parameter(fluid_radius_m, :fluid_radius_m)
    if inner_radius_m >= outer_radius_m
        throw(ArgumentError("inner_radius_m must be less than outer_radius_m"))
    end
    # Simscape 검사: r_i ≤ r_p < √((r_i² + r_o²)/2) (원심 힘이 양수인 범위).
    if fluid_radius_m < inner_radius_m
        throw(ArgumentError("fluid_radius_m must be at least inner_radius_m"))
    end
    if fluid_radius_m >= sqrt((inner_radius_m^2 + outer_radius_m^2) / 2)
        throw(ArgumentError("fluid_radius_m must be less than sqrt((inner_radius_m^2 + outer_radius_m^2)/2)"))
    end
    return outer_radius_m, inner_radius_m, fluid_radius_m
end

"""
    RotatingChannelIL(; channel_area_m2=1e-3, radius_B_m=0.01, discharge_coefficient=0.64, critical_reynolds=150)

Simscape Rotating Channel (IL)이다. 포트 순서 (A, B), 입력 W [rad/s]. 질량 유량 A → B는 `rotating_channel_flow`다.
"""
struct RotatingChannelIL <: Component
    channel_area_m2::Float64
    radius_B_m::Float64
    discharge_coefficient::Float64
    critical_reynolds::Float64
    fluid::IsothermalLiquidFluid
end

function RotatingChannelIL(; channel_area_m2=1e-3, radius_B_m=0.01, discharge_coefficient=0.64, critical_reynolds=150)
    channel_area_m2 = positive_liquid_parameter(channel_area_m2, :channel_area_m2)
    radius_B_m = positive_liquid_parameter(radius_B_m, :radius_B_m)
    discharge_coefficient = positive_liquid_parameter(discharge_coefficient, :discharge_coefficient)
    critical_reynolds = positive_liquid_parameter(critical_reynolds, :critical_reynolds)
    return RotatingChannelIL(channel_area_m2, radius_B_m, discharge_coefficient, critical_reynolds,
        DEFAULT_ISOTHERMAL_LIQUID)
end

with_domain_parameters(component::RotatingChannelIL, port_parameters) = replace_valve_fluid(component, port_parameters[1])
port_domains(::RotatingChannelIL) = (IsothermalLiquid, IsothermalLiquid)
component_inputs(::RotatingChannelIL) = 1
is_linear(::RotatingChannelIL) = false

@inline function evaluate!(residual, jacobian, component::RotatingChannelIL, view, point, mode)
    mass_flow_kg_s, slope_a, slope_b = rotating_channel_flow(component.fluid, component.channel_area_m2,
        component.discharge_coefficient, component.critical_reynolds, component.radius_B_m, across(point, view, 1),
        across(point, view, 2), input(point, view, 1))
    return evaluate_liquid_flow!(residual, jacobian, view, mass_flow_kg_s, slope_a, slope_b)
end

"""
    RotatingCylinderForceIL(; outer_radius_m=0.1, inner_radius_m=0.05, fluid_radius_m=0.06, orientation=:positive)

Simscape Rotating Cylinder Force (IL)이다. 포트 순서 (X, R, C), 입력 W [rad/s]. X로는 유량이 흐르지 않고 압력만 읽는다.
힘 F (`rotating_cylinder_force`)는 방향 s로 R을 C에 대해 민다 (압력과 같은 방향): R에서 C로 흐르는 힘은 −s F다.
"""
struct RotatingCylinderForceIL <: Component
    outer_radius_m::Float64
    inner_radius_m::Float64
    fluid_radius_m::Float64
    orientation::Float64
    fluid::IsothermalLiquidFluid
end

function RotatingCylinderForceIL(; outer_radius_m=0.1, inner_radius_m=0.05, fluid_radius_m=0.06, orientation=:positive)
    outer_radius_m, inner_radius_m, fluid_radius_m = rotating_radii(outer_radius_m, inner_radius_m, fluid_radius_m)
    return RotatingCylinderForceIL(outer_radius_m, inner_radius_m, fluid_radius_m,
        actuator_orientation_sign(orientation), DEFAULT_ISOTHERMAL_LIQUID)
end

with_domain_parameters(component::RotatingCylinderForceIL, port_parameters) =
    replace_valve_fluid(component, port_parameters[1])
port_domains(::RotatingCylinderForceIL) = (IsothermalLiquid, MechanicalTranslational, MechanicalTranslational)
component_inputs(::RotatingCylinderForceIL) = 1
is_linear(::RotatingCylinderForceIL) = false

# 포트 x (액체), r, c (기계)에 원심 힘을 더한다.
@inline function add_rotating_force!(residual, jacobian, view, point, fluid, outer, inner, radius, sign, x, r, c)
    force, slope = rotating_cylinder_force(fluid, outer, inner, radius, across(point, view, x), input(point, view, 1))
    add_flow!(residual, view, r, -sign * force)
    add_flow!(residual, view, c, sign * force)
    column = port_node(view, x)
    add_jacobian!(jacobian, port_node(view, r), column, -sign * slope)
    add_jacobian!(jacobian, port_node(view, c), column, sign * slope)
    return nothing
end

@inline function evaluate!(residual, jacobian, component::RotatingCylinderForceIL, view, point, mode)
    return add_rotating_force!(residual, jacobian, view, point, component.fluid, component.outer_radius_m,
        component.inner_radius_m, component.fluid_radius_m, component.orientation, 1, 2, 3)
end

"""
    RotatingChannelForceIL

Rotating Single-Acting Actuator (IL) 안에서 회전 관과 원심 힘을 한 입력 W로 묶은 부품이다.
포트 순서 (A, X, R, C): A → X는 `RotatingChannelIL` (r_B = r_p), X, R, C는 `RotatingCylinderForceIL`과 같다.
"""
struct RotatingChannelForceIL <: Component
    channel::RotatingChannelIL
    force::RotatingCylinderForceIL
end

function with_domain_parameters(component::RotatingChannelForceIL, port_parameters)
    fluid = port_parameters[1]
    return RotatingChannelForceIL(replace_valve_fluid(component.channel, fluid), replace_valve_fluid(component.force, fluid))
end

port_domains(::RotatingChannelForceIL) =
    (IsothermalLiquid, IsothermalLiquid, MechanicalTranslational, MechanicalTranslational)
component_inputs(::RotatingChannelForceIL) = 1
is_linear(::RotatingChannelForceIL) = false

@inline function evaluate!(residual, jacobian, component::RotatingChannelForceIL, view, point, mode)
    channel = component.channel
    mass_flow_kg_s, slope_a, slope_x = rotating_channel_flow(channel.fluid, channel.channel_area_m2,
        channel.discharge_coefficient, channel.critical_reynolds, channel.radius_B_m, across(point, view, 1), across(point, view, 2),
        input(point, view, 1))
    evaluate_liquid_flow!(residual, jacobian, view, mass_flow_kg_s, slope_a, slope_x)
    force = component.force
    return add_rotating_force!(residual, jacobian, view, point, force.fluid, force.outer_radius_m, force.inner_radius_m,
        force.fluid_radius_m, force.orientation, 2, 3, 4)
end

"""
    RotatingSingleActingActuatorIL(; outer_radius_m=0.1, inner_radius_m=0.05, fluid_radius_m=0.06,
        channel_area_m2=1e-3, discharge_coefficient=0.64, critical_reynolds=150, kwargs...)

Simscape Rotating Single-Acting Actuator (IL)이다. 포트 순서 (A, R, C), 입력 W [rad/s].
문서 구성: Rotating Channel (IL) (A → 방, r_B = r_p) + Single-Acting Actuator (IL) (피스톤 면적 π (r_o² − r_i²))
+ Rotating Cylinder Force (IL). 나머지 키워드 (stroke_m, dead_volume_m3, orientation, 멈춤, 시작값 등)는
`SingleActingActuatorIL`에 넘긴다.
"""
struct RotatingSingleActingActuatorIL{A}
    rotation::RotatingChannelForceIL
    actuator::A
end

function RotatingSingleActingActuatorIL(; outer_radius_m=0.1, inner_radius_m=0.05, fluid_radius_m=0.06,
        channel_area_m2=1e-3, discharge_coefficient=0.64, critical_reynolds=150, orientation=:positive, kwargs...)
    outer_radius_m, inner_radius_m, fluid_radius_m = rotating_radii(outer_radius_m, inner_radius_m, fluid_radius_m)
    channel = RotatingChannelIL(; channel_area_m2, radius_B_m=fluid_radius_m, discharge_coefficient, critical_reynolds)
    force = RotatingCylinderForceIL(; outer_radius_m, inner_radius_m, fluid_radius_m, orientation)
    piston_area_m2 = π * (outer_radius_m^2 - inner_radius_m^2)
    actuator = SingleActingActuatorIL(; piston_area_m2, orientation, kwargs...)
    return RotatingSingleActingActuatorIL(RotatingChannelForceIL(channel, force), actuator)
end

"""
    add_component!(network::PhysicalNetwork, name, actuator::RotatingSingleActingActuatorIL, a, r, c)

회전 관·원심 힘 `name/rotation` (입력 W 하나)과 작동기 (`name/actuator/A`, `name/actuator/stop`)로 펼친다.
방 절점은 `name/chamber`다. 더한 부품 번호의 벡터를 반환한다.
"""
function add_component!(network::PhysicalNetwork, name::AbstractString, actuator::RotatingSingleActingActuatorIL,
        a::AbstractString, r::AbstractString, c::AbstractString)
    chamber = "$name/chamber"
    indices = [add_component!(network, "$name/rotation", actuator.rotation, a, chamber, r, c)]
    append!(indices, add_component!(network, "$name/actuator", actuator.actuator, chamber, r, c))
    return indices
end
