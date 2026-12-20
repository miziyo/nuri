# 505a 열액체와 등온 액체(또는 구형 유압) 사이에서는 질량을 보존하고 온도 조건을 따로 둔다.
"""
    InterfaceTLIL(; domain=:tl_il, temperature_spec=:constant, temperature_K=293.15, area_m2=0.01)

포트 (TL, IL)에서 p_TL = p_IL [Pa], ṁ_TL + ṁ_IL = 0 [kg/s]이다.
`:tl_h`는 절대 압력 p_TL = p_H + p_atm과 체적 유량 ρ_H q_H = −ṁ_TL을 쓴다.
TL로 되돌아오는 유동에만 경계의 온도 [K]가 적용된다. `:controlled`이면 온도를 입력으로 받는다.
"""
struct InterfaceTLIL{D} <: Component
    temperature_input::Bool
    temperature_K::Float64
    area_m2::Float64
    fluid::ThermalLiquidFluid
    hydraulic_density_kg_m3::Float64
end

function InterfaceTLIL(; domain=:tl_il, temperature_spec=:constant, temperature_K=293.15, area_m2=0.01)
    connection = liquid_choice(domain, :domain, (:tl_il, :tl_h))
    controlled = liquid_choice(temperature_spec, :temperature_spec, (:constant, :controlled)) == :controlled
    temperature = positive_liquid_parameter(temperature_K, :temperature_K)
    area = positive_area_parameter(area_m2, :area_m2)
    fluid = DEFAULT_THERMAL_LIQUID
    if connection === :tl_h
        return InterfaceTLIL{Hydraulic}(controlled, temperature, area, fluid, DEFAULT_HYDRAULIC_FLUID.density_kg_m3)
    end
    return InterfaceTLIL{IsothermalLiquid}(controlled, temperature, area, fluid, 1.0)
end

function with_domain_parameters(component::InterfaceTLIL{D}, parameters) where {D}
    fluid = parameters[1]
    if !component.temperature_input && !(fluid.minimum_temperature_K <= component.temperature_K <= fluid.maximum_temperature_K)
        throw(ArgumentError("interface temperature outside the thermal liquid range"))
    end
    density = D === Hydraulic ? parameters[3].density_kg_m3 : 1.0
    return InterfaceTLIL{D}(component.temperature_input, component.temperature_K, component.area_m2, fluid, density)
end

port_domains(::InterfaceTLIL{D}) where {D} = (TL_PORT..., D)
port_node_suffixes(::InterfaceTLIL) = (TL_PORT_SUFFIXES..., "")
component_internals(::InterfaceTLIL) = 4
component_inputs(component::InterfaceTLIL) = Int(component.temperature_input)
is_linear(::InterfaceTLIL) = false

function initial_internals(component::InterfaceTLIL)
    return [0.0, 0.0, component.fluid.atmospheric_temperature_K, tl_atmospheric_energy(component.fluid)]
end

function limit_newton_step!(component::InterfaceTLIL, view, point, step)
    clip_port_temperature_steps!(step, view, 1)
    clip_newton_step!(step, view.internals[3], TL_NEWTON_TEMPERATURE_STEP_K)
    clip_newton_step!(step, view.internals[4], thermal_liquid_energy_step_limit(component.fluid))
    return nothing
end

# 두 유체의 절점에 같은 질량 유량을 반대 부호로 더한다.
@inline function stamp_interface_mass!(residual, jacobian, view, column, flow, ratio)
    add_flow!(residual, view, 1, flow)
    add_flow!(residual, view, 3, -ratio * flow)
    add_jacobian!(jacobian, port_node(view, 1), column, 1.0)
    add_jacobian!(jacobian, port_node(view, 3), column, -ratio)
    return nothing
end

@inline function evaluate!(residual, jacobian, component::InterfaceTLIL{D}, view, point, mode) where {D}
    fluid = component.fluid
    flow, power, port_temperature, energy = view.internals
    pressure = across(point, view, 1)
    stamp_interface_mass!(residual, jacobian, view, flow, point.z[flow], inv(component.hydraulic_density_kg_m3))
    add_flow!(residual, view, 2, point.z[power])
    add_jacobian!(jacobian, port_node(view, 2), power, 1.0)
    offset = D === Hydraulic ? fluid.atmospheric_pressure_Pa : 0.0
    residual[flow] += pressure - across(point, view, 3) - offset
    add_jacobian!(jacobian, flow, port_node(view, 1), 1.0)
    add_jacobian!(jacobian, flow, port_node(view, 3), -1.0)
    # 온도가 주어져도 내부 에너지는 압력에 의존하므로 별도 열로 미분한다.
    temperature = component.temperature_K
    if component.temperature_input
        temperature = clamp(input(point, view, 1), fluid.minimum_temperature_K, fluid.maximum_temperature_K)
    end
    inner = tl_internal_energy(fluid, temperature, pressure)
    residual[energy] += point.z[energy] - inner.value
    add_jacobian!(jacobian, energy, energy, 1.0)
    add_jacobian!(jacobian, energy, port_node(view, 1), -inner.slope_p)
    columns = ConvectionColumns(flow, power, port_temperature, energy)
    evaluate_port_convection!(residual, jacobian, fluid, port_conductance(fluid, component.area_m2), view, point,
        columns, 1.0, point.z[flow], point.z[power], point.z[port_temperature], point.z[energy], power,
        port_temperature, 1, 2)
    return nothing
end

register_network_component!("interface_tl_il", InterfaceTLIL,
    (interface_domain_spec=:domain, temperature_spec=:temperature_spec, T_interface=:temperature_K, area_TL=:area_m2);
    symbol_keywords=(:domain, :temperature_spec))
