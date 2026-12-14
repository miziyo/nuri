# 유압 분야의 압력·유량 원천, 압력·유량 센서, 등온 액체와의 연결 (Interface (H-IL))을 정의한다.
# 원천의 포트 순서는 (T, P)다. 부피 유량 q [m³/s]는 T에서 원천을 지나 P로 흐르는 방향이 양이다.

function hydraulic_source_value(component, view, point)
    if component.controlled
        return input(point, view, 1)
    end
    return component.value
end

"""
    HydraulicPressureSource(; source_type=:controlled, pressure_Pa=1e6)

p_P − p_T = 값이다. `:controlled`는 입력 u [Pa], `:constant`는 pressure_Pa (Hydraulic Constant Pressure Source)다.
T에서 P로 흐르는 q는 내부 미지수다.
"""
struct HydraulicPressureSource <: Component
    controlled::Bool
    value::Float64

    function HydraulicPressureSource(; source_type=:controlled, pressure_Pa=1e6)
        source_type = liquid_choice(source_type, :source_type, (:constant, :controlled))
        pressure_Pa = liquid_parameter(pressure_Pa, :pressure_Pa)
        return new(source_type === :controlled, pressure_Pa)
    end
end

port_domains(::HydraulicPressureSource) = (Hydraulic, Hydraulic)
component_internals(::HydraulicPressureSource) = 1
component_inputs(component::HydraulicPressureSource) = component.controlled ? 1 : 0

@inline function evaluate!(residual, jacobian, component::HydraulicPressureSource, view, point, mode)
    # evaluate_across_source!는 p_T − p_P = 값이므로 부호를 바꿔 넘긴다.
    return evaluate_across_source!(residual, jacobian, view, point, -hydraulic_source_value(component, view, point))
end

"""
    HydraulicFlowRateSource(; source_type=:controlled, flow_rate_m3_s=0)

T에서 P로 흐르는 부피 유량 q = 값 [m³/s]다. `:controlled`는 입력 u,
`:constant`는 flow_rate_m3_s (Hydraulic Constant Flow Rate Source)다.
"""
struct HydraulicFlowRateSource <: Component
    controlled::Bool
    value::Float64

    function HydraulicFlowRateSource(; source_type=:controlled, flow_rate_m3_s=0)
        source_type = liquid_choice(source_type, :source_type, (:constant, :controlled))
        flow_rate_m3_s = liquid_parameter(flow_rate_m3_s, :flow_rate_m3_s)
        return new(source_type === :controlled, flow_rate_m3_s)
    end
end

port_domains(::HydraulicFlowRateSource) = (Hydraulic, Hydraulic)
component_inputs(component::HydraulicFlowRateSource) = component.controlled ? 1 : 0

@inline function evaluate!(residual, jacobian, component::HydraulicFlowRateSource, view, point, mode)
    return evaluate_through_source!(residual, view, hydraulic_source_value(component, view, point))
end

"""
    HydraulicMassFlowRateSource(; source_type=:controlled, mass_flow_kg_s=0)

T에서 P로 흐르는 부피 유량 q = ṁ/ρ [m³/s]다. ṁ [kg/s]는 `:controlled`이면 입력 u,
`:constant`이면 mass_flow_kg_s (Hydraulic Constant Mass Flow Rate Source)다.
"""
struct HydraulicMassFlowRateSource <: Component
    controlled::Bool
    value::Float64
    fluid::HydraulicFluid
end

function HydraulicMassFlowRateSource(; source_type=:controlled, mass_flow_kg_s=0)
    source_type = liquid_choice(source_type, :source_type, (:constant, :controlled))
    mass_flow_kg_s = liquid_parameter(mass_flow_kg_s, :mass_flow_kg_s)
    return HydraulicMassFlowRateSource(source_type === :controlled, mass_flow_kg_s, DEFAULT_HYDRAULIC_FLUID)
end

function with_domain_parameters(component::HydraulicMassFlowRateSource, port_parameters)
    return HydraulicMassFlowRateSource(component.controlled, component.value, port_parameters[1])
end

port_domains(::HydraulicMassFlowRateSource) = (Hydraulic, Hydraulic)
component_inputs(component::HydraulicMassFlowRateSource) = component.controlled ? 1 : 0

@inline function evaluate!(residual, jacobian, component::HydraulicMassFlowRateSource, view, point, mode)
    mass_flow_kg_s = hydraulic_source_value(component, view, point)
    return evaluate_through_source!(residual, view, mass_flow_kg_s / component.fluid.density_kg_m3)
end

"""
    HydraulicPressureSensor()

포트 A, B 사이의 유량은 0이다. 출력 y = p_A − p_B [Pa].
"""
struct HydraulicPressureSensor <: Component end

port_domains(::HydraulicPressureSensor) = (Hydraulic, Hydraulic)
component_outputs(::HydraulicPressureSensor) = 1
evaluate!(residual, jacobian, ::HydraulicPressureSensor, view, point, mode) = nothing

@inline function component_outputs!(y, ::HydraulicPressureSensor, view, point, mode)
    y[view.outputs[1]] = across_difference(point, view)
    return nothing
end

"""
    HydraulicFlowRateSensor()

p_A = p_B를 유지하며 A에서 B로 흐르는 부피 유량 q (내부 미지수)를 잰다.
출력은 (q [m³/s], ρ q [kg/s]) 순이다.
"""
struct HydraulicFlowRateSensor <: Component
    fluid::HydraulicFluid
end

HydraulicFlowRateSensor() = HydraulicFlowRateSensor(DEFAULT_HYDRAULIC_FLUID)
with_domain_parameters(::HydraulicFlowRateSensor, port_parameters) = HydraulicFlowRateSensor(port_parameters[1])

port_domains(::HydraulicFlowRateSensor) = (Hydraulic, Hydraulic)
component_internals(::HydraulicFlowRateSensor) = 1
component_outputs(::HydraulicFlowRateSensor) = 2

@inline function evaluate!(residual, jacobian, ::HydraulicFlowRateSensor, view, point, mode)
    return evaluate_across_source!(residual, jacobian, view, point, 0.0)
end

@inline function component_outputs!(y, component::HydraulicFlowRateSensor, view, point, mode)
    flow_m3_s = internal(point, view, 1)
    y[view.outputs[1]] = flow_m3_s
    y[view.outputs[2]] = component.fluid.density_kg_m3 * flow_m3_s
    return nothing
end

"""
    InterfaceHIL()

유압 포트 H와 등온 액체 포트 IL을 잇는다. 포트 순서는 (H, IL)이다.
절대 압력 p_IL = p_H + 101325 Pa (계기 압력 + 1 atm)이고, H로 들어가는 부피 유량 q (내부 미지수)에 대해
IL로 들어가는 질량 유량은 −ρ_H q [kg/s]다. ρ_H는 유압 유체의 밀도다.
"""
struct InterfaceHIL <: Component
    fluid::HydraulicFluid
end

InterfaceHIL() = InterfaceHIL(DEFAULT_HYDRAULIC_FLUID)
with_domain_parameters(::InterfaceHIL, port_parameters) = InterfaceHIL(port_parameters[1])

port_domains(::InterfaceHIL) = (Hydraulic, IsothermalLiquid)
component_internals(::InterfaceHIL) = 1

@inline function evaluate!(residual, jacobian, component::InterfaceHIL, view, point, mode)
    flow_m3_s = internal(point, view, 1)
    density_kg_m3 = component.fluid.density_kg_m3
    column = view.internals[1]
    # 유량 보존: H로 들어간 부피 유량은 질량 유량 ρ_H q로 IL에서 나간다.
    add_flow!(residual, view, 1, flow_m3_s)
    add_flow!(residual, view, 2, -density_kg_m3 * flow_m3_s)
    add_jacobian!(jacobian, port_node(view, 1), column, 1.0)
    add_jacobian!(jacobian, port_node(view, 2), column, -density_kg_m3)
    # 압력: p_IL − p_H − p_atm = 0.
    add_equation!(residual, view, 1, across(point, view, 2) - across(point, view, 1) - HYDRAULIC_ATMOSPHERIC_PRESSURE_PA)
    add_jacobian!(jacobian, column, port_node(view, 2), 1.0)
    add_jacobian!(jacobian, column, port_node(view, 1), -1.0)
    return nothing
end
