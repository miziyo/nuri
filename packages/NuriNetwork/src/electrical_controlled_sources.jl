# 입력 단자쌍의 전압이나 전류로 출력 단자쌍을 구동하는 원천을 정의한다.

"""
    VoltageControlledVoltageSource(; gain=1)

포트 순서는 (in+, in−, out+, out−)다. 입력 전류 i₁ = 0 [A]다.
단자쌍 전압은 v₂ = K v₁ [V]이고, 이득 K는 무차원이다.
출력 전류 i₂ [A]는 out+로 들어가는 방향이 양이다.
"""
struct VoltageControlledVoltageSource <: Component
    gain::Float64

    function VoltageControlledVoltageSource(; gain=1)
        return new(finite_electrical_parameter(gain, :gain))
    end
end

port_domains(::VoltageControlledVoltageSource) = (Electrical, Electrical, Electrical, Electrical)
component_internals(::VoltageControlledVoltageSource) = 1

@inline function evaluate!(residual, jacobian, component::VoltageControlledVoltageSource, view, point, mode)
    output_current_A = internal(point, view, 1)
    add_flow!(residual, view, 3, output_current_A)
    add_flow!(residual, view, 4, -output_current_A)
    stamp_internal_flow!(jacobian, view, 3, 4, 1, 1.0)

    input_voltage_V = across_difference(point, view)
    output_voltage_V = across(point, view, 3) - across(point, view, 4)
    add_equation!(residual, view, 1, output_voltage_V - component.gain * input_voltage_V)
    stamp_across_difference!(jacobian, view, 1, 3, 4)
    stamp_scaled_across_difference!(jacobian, view, 1, 1, 2, -component.gain)
    return nothing
end

"""
    VoltageControlledCurrentSource(; transconductance_S=1)

포트 순서는 (in+, in−, out+, out−)다. 입력 전류 i₁ = 0 [A]다.
출력 전류 i₂ = K v₁ [A]는 out−에서 부품으로 들어가 out+로 나간다.
입력 전압 v₁의 단위는 V, 상호 컨덕턴스 K의 단위는 S다.
"""
struct VoltageControlledCurrentSource <: Component
    transconductance_S::Float64

    function VoltageControlledCurrentSource(; transconductance_S=1)
        return new(finite_electrical_parameter(transconductance_S, :transconductance_S))
    end
end

port_domains(::VoltageControlledCurrentSource) = (Electrical, Electrical, Electrical, Electrical)

@inline function evaluate!(residual, jacobian, component::VoltageControlledCurrentSource, view, point, mode)
    input_voltage_V = across_difference(point, view)
    output_current_A = component.transconductance_S * input_voltage_V
    add_flow!(residual, view, 3, -output_current_A)
    add_flow!(residual, view, 4, output_current_A)
    stamp_cross_conductance!(jacobian, view, 3, 4, 1, 2, -component.transconductance_S)
    return nothing
end

# 전류 제어 원천의 입력은 전압차가 0인 단락이며 입력 전류는 내부 미지수다.
@inline function evaluate_current_control_input!(residual, jacobian, view, point)
    input_current_A = internal(point, view, 1)
    evaluate_through_source!(residual, view, input_current_A)
    stamp_internal_flow!(jacobian, view, 1, 2, 1, 1.0)
    add_equation!(residual, view, 1, across_difference(point, view))
    stamp_across_difference!(jacobian, view, 1, 1, 2)
    return input_current_A
end

"""
    CurrentControlledVoltageSource(; transresistance_Ohm=1)

포트 순서는 (in+, in−, out+, out−)다. 입력 전압 v₁ = 0 [V], 출력 전압
v₂ = K i₁ [V]다. 상호 저항 K의 단위는 Ω이다. 내부 전류 i₁, i₂ [A]는
각각 in+, out+로 들어가는 방향이 양이다.
"""
struct CurrentControlledVoltageSource <: Component
    transresistance_Ohm::Float64

    function CurrentControlledVoltageSource(; transresistance_Ohm=1)
        return new(finite_electrical_parameter(transresistance_Ohm, :transresistance_Ohm))
    end
end

port_domains(::CurrentControlledVoltageSource) = (Electrical, Electrical, Electrical, Electrical)
component_internals(::CurrentControlledVoltageSource) = 2

@inline function evaluate!(residual, jacobian, component::CurrentControlledVoltageSource, view, point, mode)
    input_current_A = evaluate_current_control_input!(residual, jacobian, view, point)

    output_current_A = internal(point, view, 2)
    add_flow!(residual, view, 3, output_current_A)
    add_flow!(residual, view, 4, -output_current_A)
    stamp_internal_flow!(jacobian, view, 3, 4, 2, 1.0)

    output_voltage_V = across(point, view, 3) - across(point, view, 4)
    add_equation!(residual, view, 2, output_voltage_V - component.transresistance_Ohm * input_current_A)
    stamp_across_difference!(jacobian, view, 2, 3, 4)
    add_jacobian!(jacobian, view.internals[2], view.internals[1], -component.transresistance_Ohm)
    return nothing
end

"""
    CurrentControlledCurrentSource(; gain=1)

포트 순서는 (in+, in−, out+, out−)다. 입력 전압 v₁ = 0 [V]이며
입력 전류 i₁ [A]는 in+로 들어간다. 출력 전류 i₂ = K i₁ [A]는 out−에서
부품으로 들어가 out+로 나간다. 이득 K는 무차원이다.
"""
struct CurrentControlledCurrentSource <: Component
    gain::Float64

    function CurrentControlledCurrentSource(; gain=1)
        return new(finite_electrical_parameter(gain, :gain))
    end
end

port_domains(::CurrentControlledCurrentSource) = (Electrical, Electrical, Electrical, Electrical)
component_internals(::CurrentControlledCurrentSource) = 1

@inline function evaluate!(residual, jacobian, component::CurrentControlledCurrentSource, view, point, mode)
    input_current_A = evaluate_current_control_input!(residual, jacobian, view, point)

    output_current_A = component.gain * input_current_A
    add_flow!(residual, view, 3, -output_current_A)
    add_flow!(residual, view, 4, output_current_A)
    stamp_internal_flow!(jacobian, view, 3, 4, 1, -component.gain)
    return nothing
end
