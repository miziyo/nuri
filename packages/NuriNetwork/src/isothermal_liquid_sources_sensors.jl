# 등온 액체의 압력·유량 원천과 압력·유량 센서를 정의한다.

"""
    PressureSourceIL(; source_type=:controlled, pressure_differential_Pa=0)

포트 사이 압력 차 p_B − p_A를 정한다. `:constant`는 pressure_differential_Pa, `:controlled`는 입력 u [Pa]다.
A로 들어가는 질량 유량 ṁ (내부 미지수)은 B에서 나간다: ṁ_A + ṁ_B = 0.
"""
struct PressureSourceIL <: Component
    controlled::Bool
    pressure_differential_Pa::Float64

    function PressureSourceIL(; source_type=:controlled, pressure_differential_Pa=0)
        source_type = liquid_choice(source_type, :source_type, (:constant, :controlled))
        pressure_differential_Pa = liquid_parameter(pressure_differential_Pa, :pressure_differential_Pa)
        return new(source_type === :controlled, pressure_differential_Pa)
    end
end

port_domains(::PressureSourceIL) = (IsothermalLiquid, IsothermalLiquid)
component_internals(::PressureSourceIL) = 1
component_inputs(component::PressureSourceIL) = component.controlled ? 1 : 0

@inline function evaluate!(residual, jacobian, component::PressureSourceIL, view, point, mode)
    if component.controlled
        differential_Pa = input(point, view, 1)
    else
        differential_Pa = component.pressure_differential_Pa
    end
    # evaluate_across_source!는 p_A − p_B = 값이므로 부호를 바꿔 넘긴다.
    return evaluate_across_source!(residual, jacobian, view, point, -differential_Pa)
end

"""
    FlowRateSourceIL(; source_type=:controlled, flow_type=:mass, mass_flow_kg_s=0, volumetric_flow_m3_s=0)

포트 A에서 부품으로 들어가 B로 나가는 질량 유량 ṁ_A = −ṁ_B를 정한다.
`:mass`는 ṁ_A = 지정값 [kg/s]다. `:volumetric`은 부피 유량 V [m³/s]로 V ≥ 0이면 ṁ_A = V ρ(p_B),
V < 0이면 ṁ_A = V ρ(p_A)다. `:constant`는 매개변수, `:controlled`는 입력 u를 쓴다.
"""
struct FlowRateSourceIL <: Component
    controlled::Bool
    volumetric::Bool
    flow_value::Float64
    fluid::IsothermalLiquidFluid
end

function FlowRateSourceIL(; source_type=:controlled, flow_type=:mass, mass_flow_kg_s=0, volumetric_flow_m3_s=0)
    source_type = liquid_choice(source_type, :source_type, (:constant, :controlled))
    flow_type = liquid_choice(flow_type, :flow_type, (:mass, :volumetric))
    mass_flow_kg_s = liquid_parameter(mass_flow_kg_s, :mass_flow_kg_s)
    volumetric_flow_m3_s = liquid_parameter(volumetric_flow_m3_s, :volumetric_flow_m3_s)
    volumetric = flow_type === :volumetric
    flow_value = volumetric ? volumetric_flow_m3_s : mass_flow_kg_s
    return FlowRateSourceIL(source_type === :controlled, volumetric, flow_value, DEFAULT_ISOTHERMAL_LIQUID)
end

function with_domain_parameters(component::FlowRateSourceIL, port_parameters)
    return FlowRateSourceIL(component.controlled, component.volumetric, component.flow_value, port_parameters[1])
end

port_domains(::FlowRateSourceIL) = (IsothermalLiquid, IsothermalLiquid)
component_inputs(component::FlowRateSourceIL) = component.controlled ? 1 : 0
is_linear(component::FlowRateSourceIL) = !component.volumetric

@inline function evaluate!(residual, jacobian, component::FlowRateSourceIL, view, point, mode)
    if component.controlled
        flow_value = input(point, view, 1)
    else
        flow_value = component.flow_value
    end
    if !component.volumetric
        return evaluate_through_source!(residual, view, flow_value)
    end
    # 부피 유량은 흘러 들어가는 쪽 (V ≥ 0이면 B, 아니면 A)의 밀도로 질량 유량이 된다.
    if flow_value >= 0
        pressure_Pa = across(point, view, 2)
        mass_flow_kg_s = flow_value * liquid_density(component.fluid, pressure_Pa)
        slope = flow_value * liquid_density_slope(component.fluid, pressure_Pa)
        return evaluate_liquid_flow!(residual, jacobian, view, mass_flow_kg_s, 0.0, slope)
    end
    pressure_Pa = across(point, view, 1)
    mass_flow_kg_s = flow_value * liquid_density(component.fluid, pressure_Pa)
    slope = flow_value * liquid_density_slope(component.fluid, pressure_Pa)
    return evaluate_liquid_flow!(residual, jacobian, view, mass_flow_kg_s, slope, 0.0)
end

"""
    PressureSensorIL(; pressure_measure=:difference)

질량 유량은 0 kg/s다. `:difference`는 포트 A, B로 y = p_A − p_B [Pa]를,
`:absolute`는 포트 A 하나로 y = p_A를, `:gauge`는 포트 A 하나로 y = p_A − p_atm을 출력한다.
"""
struct PressureSensorIL <: Component
    pressure_measure::Symbol
    fluid::IsothermalLiquidFluid
end

function PressureSensorIL(; pressure_measure=:difference)
    pressure_measure = liquid_choice(pressure_measure, :pressure_measure, (:difference, :absolute, :gauge))
    return PressureSensorIL(pressure_measure, DEFAULT_ISOTHERMAL_LIQUID)
end

function with_domain_parameters(component::PressureSensorIL, port_parameters)
    return PressureSensorIL(component.pressure_measure, port_parameters[1])
end

function port_domains(component::PressureSensorIL)
    if component.pressure_measure === :difference
        return (IsothermalLiquid, IsothermalLiquid)
    end
    return (IsothermalLiquid,)
end

component_outputs(::PressureSensorIL) = 1
evaluate!(residual, jacobian, ::PressureSensorIL, view, point, mode) = nothing

@inline function component_outputs!(y, component::PressureSensorIL, view, point, mode)
    pressure_Pa = across(point, view, 1)
    if component.pressure_measure === :difference
        y[view.outputs[1]] = pressure_Pa - across(point, view, 2)
    elseif component.pressure_measure === :absolute
        y[view.outputs[1]] = pressure_Pa
    else
        y[view.outputs[1]] = pressure_Pa - component.fluid.atmospheric_pressure_Pa
    end
    return nothing
end

"""
    FlowRateSensorIL(; sensor_type=:mass)

p_A = p_B를 유지하며 A에서 B로 흐르는 질량 유량 ṁ (내부 미지수)를 잰다.
`:mass`는 y = ṁ [kg/s], `:volumetric`은 y = ṁ/ρ(p_A) [m³/s], `:mass_volumetric`은 두 출력 (ṁ, ṁ/ρ(p_A))이다.
"""
struct FlowRateSensorIL <: Component
    sensor_type::Symbol
    fluid::IsothermalLiquidFluid
end

function FlowRateSensorIL(; sensor_type=:mass)
    sensor_type = liquid_choice(sensor_type, :sensor_type, (:mass, :volumetric, :mass_volumetric))
    return FlowRateSensorIL(sensor_type, DEFAULT_ISOTHERMAL_LIQUID)
end

function with_domain_parameters(component::FlowRateSensorIL, port_parameters)
    return FlowRateSensorIL(component.sensor_type, port_parameters[1])
end

port_domains(::FlowRateSensorIL) = (IsothermalLiquid, IsothermalLiquid)
component_internals(::FlowRateSensorIL) = 1
component_outputs(component::FlowRateSensorIL) = component.sensor_type === :mass_volumetric ? 2 : 1

@inline function evaluate!(residual, jacobian, ::FlowRateSensorIL, view, point, mode)
    return evaluate_across_source!(residual, jacobian, view, point, 0.0)
end

@inline function component_outputs!(y, component::FlowRateSensorIL, view, point, mode)
    mass_flow_kg_s = internal(point, view, 1)
    if component.sensor_type === :mass
        y[view.outputs[1]] = mass_flow_kg_s
        return nothing
    end
    volumetric_flow_m3_s = mass_flow_kg_s / liquid_density(component.fluid, across(point, view, 1))
    if component.sensor_type === :volumetric
        y[view.outputs[1]] = volumetric_flow_m3_s
        return nothing
    end
    y[view.outputs[1]] = mass_flow_kg_s
    y[view.outputs[2]] = volumetric_flow_m3_s
    return nothing
end
