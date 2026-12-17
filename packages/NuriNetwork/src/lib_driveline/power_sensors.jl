# Driveline의 일률 센서 2종 (회전, 병진)을 조립한다.

"""
    PowerSensor

두 포트의 위치량이 같고 (e₁ = e₂) 포트 1에서 2로 흐르는 흐름량 q를 내부 미지수로 둔다.
출력은 일률 P = q e₁ [W]이다. 생성자는 `RotationalPowerSensor`, `TranslationalPowerSensor`이다.
"""
struct PowerSensor{D<:Domain} <: Component end

"""
    RotationalPowerSensor()

Simscape Driveline Rotational Power Sensor. ω_B = ω_F이고 B에서 F로 전달되는 토크 τ [N·m]로
일률 P = τ ω_B [W]를 출력한다.
"""
RotationalPowerSensor() = PowerSensor{MechanicalRotational}()

"""
    TranslationalPowerSensor()

Simscape Driveline Translational Power Sensor. v_R = v_C이고 R에서 C로 전달되는 힘 F [N]로
일률 P = F v_R [W]를 출력한다.
"""
TranslationalPowerSensor() = PowerSensor{MechanicalTranslational}()

port_domains(::PowerSensor{D}) where {D} = (D, D)
component_internals(::PowerSensor) = 1
component_outputs(::PowerSensor) = 1

@inline function evaluate!(residual, jacobian, ::PowerSensor, view, point, mode)
    return evaluate_across_source!(residual, jacobian, view, point, 0.0)
end

@inline function component_outputs!(y, ::PowerSensor, view, point, mode)
    # P = q e₁. 포트 2의 위치량도 e₁과 같다.
    y[view.outputs[1]] = internal(point, view, 1) * across(point, view, 1)
    return nothing
end
