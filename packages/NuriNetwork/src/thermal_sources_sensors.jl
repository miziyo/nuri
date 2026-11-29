# 열 회로망의 원천과 측정 출력을 정의한다.

"""
    HeatFlowRateSource(; heat_flow_W=0)

열유량 Q [W]를 정해 포트 A와 B에 각각 q_A = Q, q_B = −Q를 더한다.
양의 Q는 B 절점으로 열을 보낸다.
"""
struct HeatFlowRateSource <: Component
    heat_flow_W::Float64

    function HeatFlowRateSource(; heat_flow_W=0)
        return new(finite_thermal_parameter(heat_flow_W, :heat_flow_W))
    end
end

port_domains(::HeatFlowRateSource) = (Thermal, Thermal)

@inline function evaluate!(residual, jacobian, component::HeatFlowRateSource, view, point, mode)
    return evaluate_through_source!(residual, view, component.heat_flow_W)
end

"""
    ControlledHeatFlowRateSource()

입력 u [W]로 A에서 B로 흐르는 열유량 Q = u를 정한다.
"""
struct ControlledHeatFlowRateSource <: Component end

port_domains(::ControlledHeatFlowRateSource) = (Thermal, Thermal)
component_inputs(::ControlledHeatFlowRateSource) = 1

@inline function evaluate!(residual, jacobian, ::ControlledHeatFlowRateSource, view, point, mode)
    return evaluate_through_source!(residual, view, input(point, view, 1))
end

"""
    TemperatureSource(; temperature_K=293.15)

기준 0 K에 대해 포트 A의 온도 T_A = temperature_K [K]를 정한다.
포트로 들어가는 열유량 q [W]는 내부 미지수다.
"""
struct TemperatureSource <: Component
    temperature_K::Float64

    function TemperatureSource(; temperature_K=293.15)
        return new(finite_thermal_parameter(temperature_K, :temperature_K))
    end
end

port_domains(::TemperatureSource) = (Thermal,)
component_internals(::TemperatureSource) = 1

@inline function evaluate!(residual, jacobian, component::TemperatureSource, view, point, mode)
    return evaluate_across_source!(residual, jacobian, view, point, component.temperature_K)
end

"""
    ControlledTemperatureSource()

입력 u [K]로 온도차 T_B − T_A = u를 정한다. 내부 미지수 q [W]는
B에서 A로 흐르는 열유량이다.
"""
struct ControlledTemperatureSource <: Component end

port_domains(::ControlledTemperatureSource) = (Thermal, Thermal)
component_internals(::ControlledTemperatureSource) = 1
component_inputs(::ControlledTemperatureSource) = 1

@inline function evaluate!(residual, jacobian, ::ControlledTemperatureSource, view, point, mode)
    heat_flow_W = internal(point, view, 1)
    evaluate_through_source!(residual, view, -heat_flow_W)
    stamp_internal_flow!(jacobian, view, 2, 1, 1, 1.0)

    difference_K = across(point, view, 2) - across(point, view, 1)
    add_equation!(residual, view, 1, difference_K - input(point, view, 1))
    return stamp_across_difference!(jacobian, view, 1, 2, 1)
end

"""
    HeatFlowRateSensor()

온도차 T_A − T_B = 0을 유지하며 A에서 B로 흐르는 열유량 Q [W]를 출력한다.
"""
struct HeatFlowRateSensor <: Component end

port_domains(::HeatFlowRateSensor) = (Thermal, Thermal)
component_internals(::HeatFlowRateSensor) = 1
component_outputs(::HeatFlowRateSensor) = 1

@inline function evaluate!(residual, jacobian, ::HeatFlowRateSensor, view, point, mode)
    return evaluate_across_source!(residual, jacobian, view, point, 0.0)
end

@inline function component_outputs!(y, ::HeatFlowRateSensor, view, point, mode)
    y[view.outputs[1]] = internal(point, view, 1)
    return nothing
end

"""
    TemperatureSensor()

열유량은 0 W이고 온도차 y = T_A − T_B [K]를 출력한다.
B를 기준 절점에 연결하면 A의 절대 온도를 읽는다.
"""
struct TemperatureSensor <: Component end

port_domains(::TemperatureSensor) = (Thermal, Thermal)
component_outputs(::TemperatureSensor) = 1
evaluate!(residual, jacobian, ::TemperatureSensor, view, point, mode) = nothing

@inline function component_outputs!(y, ::TemperatureSensor, view, point, mode)
    y[view.outputs[1]] = across_difference(point, view)
    return nothing
end
