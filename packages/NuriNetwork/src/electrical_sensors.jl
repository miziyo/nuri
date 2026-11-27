# 회로의 단자 전압 또는 가지 전류를 출력 신호로 읽는다.

"""
    VoltageSensor()

전류 i = 0인 상태에서 단자 전압 y₁ = v₊ − v₋ [V]를 읽는다.
"""
struct VoltageSensor <: Component end

port_domains(::VoltageSensor) = (Electrical, Electrical)
component_outputs(::VoltageSensor) = 1
evaluate!(F, J, ::VoltageSensor, view, p, mode) = nothing

@inline function component_outputs!(y, component::VoltageSensor, view, p, mode)
    y[view.outputs[1]] = across_difference(p, view)
    return nothing
end

"""
    CurrentSensor()

직렬로 연결한다. v₊ − v₋ = 0이고 출력 y₁ = i [A]는 + 포트에서 − 포트로 흐르는 전류다.
"""
struct CurrentSensor <: Component end

port_domains(::CurrentSensor) = (Electrical, Electrical)
component_internals(::CurrentSensor) = 1
component_outputs(::CurrentSensor) = 1

@inline function evaluate!(F, J, component::CurrentSensor, view, p, mode)
    return evaluate_across_source!(F, J, view, p, 0.0)
end

@inline function component_outputs!(y, component::CurrentSensor, view, p, mode)
    y[view.outputs[1]] = internal(p, view, 1)
    return nothing
end
