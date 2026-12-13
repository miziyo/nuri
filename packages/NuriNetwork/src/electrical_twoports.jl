# 두 단자쌍의 이상 결합과 연산 증폭기의 식을 조립한다.

# 두 포트의 흐름량에 다른 포트 쌍의 위치량 차이가 미치는 영향을 더한다.
@inline function stamp_cross_conductance!(jacobian, view, flow_positive, flow_negative,
        across_positive, across_negative, coefficient)
    positive_row = port_node(view, flow_positive)
    negative_row = port_node(view, flow_negative)
    positive_column = port_node(view, across_positive)
    negative_column = port_node(view, across_negative)
    add_jacobian!(jacobian, positive_row, positive_column, coefficient)
    add_jacobian!(jacobian, positive_row, negative_column, -coefficient)
    add_jacobian!(jacobian, negative_row, positive_column, -coefficient)
    add_jacobian!(jacobian, negative_row, negative_column, coefficient)
    return nothing
end

# 부품 식에 들어가는 위치량 차이의 계수가 1이 아닐 때 쓰는 편미분이다.
@inline function stamp_scaled_across_difference!(jacobian, view, equation, positive_port, negative_port, coefficient)
    row = view.internals[equation]
    add_jacobian!(jacobian, row, port_node(view, positive_port), coefficient)
    add_jacobian!(jacobian, row, port_node(view, negative_port), -coefficient)
    return nothing
end

"""
    Gyrator(; conductance_S=1)

포트 순서는 (1+, 1−, 2+, 2−)다. 각 전압은 vₖ = e₊ₖ − e₋ₖ [V]다.
각 쌍의 + 포트로 들어가는 전류는 i₁ = G v₂, i₂ = −G v₁ [A]다. G [S] > 0이다.
"""
struct Gyrator <: Component
    conductance_S::Float64

    function Gyrator(; conductance_S=1)
        conductance = finite_electrical_parameter(conductance_S, :conductance_S)
        if conductance <= 0
            throw(ArgumentError("conductance_S must be positive"))
        end
        return new(conductance)
    end
end

port_domains(::Gyrator) = (Electrical, Electrical, Electrical, Electrical)

@inline function evaluate!(residual, jacobian, component::Gyrator, view, point, mode)
    conductance_S = component.conductance_S
    primary_voltage_V = across_difference(point, view)
    secondary_voltage_V = across(point, view, 3) - across(point, view, 4)
    primary_current_A = conductance_S * secondary_voltage_V
    secondary_current_A = -conductance_S * primary_voltage_V

    evaluate_through_source!(residual, view, primary_current_A)
    add_flow!(residual, view, 3, secondary_current_A)
    add_flow!(residual, view, 4, -secondary_current_A)
    stamp_cross_conductance!(jacobian, view, 1, 2, 3, 4, conductance_S)
    stamp_cross_conductance!(jacobian, view, 3, 4, 1, 2, -conductance_S)
    return nothing
end

# 전기 쪽 전류 하나로 두 쌍의 흐름량을 조립하고 위치량 비를 식으로 둔다.
@inline function evaluate_electrical_coupling!(residual, jacobian, view, point, coupling)
    primary_current_A = internal(point, view, 1)
    secondary_flow = -coupling * primary_current_A
    evaluate_through_source!(residual, view, primary_current_A)
    add_flow!(residual, view, 3, secondary_flow)
    add_flow!(residual, view, 4, -secondary_flow)
    stamp_internal_flow!(jacobian, view, 1, 2, 1, 1.0)
    stamp_internal_flow!(jacobian, view, 3, 4, 1, -coupling)

    primary_voltage_V = across_difference(point, view)
    secondary_across = across(point, view, 3) - across(point, view, 4)
    add_equation!(residual, view, 1, primary_voltage_V - coupling * secondary_across)
    stamp_across_difference!(jacobian, view, 1, 1, 2)
    stamp_scaled_across_difference!(jacobian, view, 1, 3, 4, -coupling)
    return nothing
end

"""
    IdealTransformer(; winding_ratio=1)

포트 순서는 (1+, 1−, 2+, 2−)다. 단자쌍 전압 [V]과 + 포트 유입 전류 [A]는
v₁ = n v₂, i₂ = −n i₁을 만족한다. 권선비 n은 무차원 양수다.
"""
struct IdealTransformer <: Component
    winding_ratio::Float64

    function IdealTransformer(; winding_ratio=1)
        ratio = finite_electrical_parameter(winding_ratio, :winding_ratio)
        if ratio <= 0
            throw(ArgumentError("winding_ratio must be positive"))
        end
        return new(ratio)
    end
end

port_domains(::IdealTransformer) = (Electrical, Electrical, Electrical, Electrical)
component_internals(::IdealTransformer) = 1

@inline function evaluate!(residual, jacobian, component::IdealTransformer, view, point, mode)
    return evaluate_electrical_coupling!(residual, jacobian, view, point, component.winding_ratio)
end

"""
    RotationalElectromechanicalConverter(; constant_V_s_rad=0.1)

포트 순서는 전기 (+, −), 회전 (R, C)다. 전압은 v = K(ω_R − ω_C) [V]다.
+ 포트로 들어가는 전류 i [A]에 대해 R에서 C로 흐르는 토크는 τ = −K i [N·m]다.
각속도 ω의 단위는 rad/s, 변환 상수 K의 단위는 V·s/rad이다.
"""
struct RotationalElectromechanicalConverter <: Component
    constant_V_s_rad::Float64

    function RotationalElectromechanicalConverter(; constant_V_s_rad=0.1)
        return new(finite_electrical_parameter(constant_V_s_rad, :constant_V_s_rad))
    end
end

port_domains(::RotationalElectromechanicalConverter) =
    (Electrical, Electrical, MechanicalRotational, MechanicalRotational)
component_internals(::RotationalElectromechanicalConverter) = 1

@inline function evaluate!(residual, jacobian, component::RotationalElectromechanicalConverter, view, point, mode)
    return evaluate_electrical_coupling!(residual, jacobian, view, point, component.constant_V_s_rad)
end

"""
    TranslationalElectromechanicalConverter(; constant_V_s_m=0.1)

포트 순서는 전기 (+, −), 직선 (R, C)다. 전압은 v = K(v_R − v_C) [V]다.
+ 포트로 들어가는 전류 i [A]에 대해 R에서 C로 흐르는 힘은 f = −K i [N]이다.
속도 v_R, v_C의 단위는 m/s, 변환 상수 K의 단위는 V·s/m이다.
"""
struct TranslationalElectromechanicalConverter <: Component
    constant_V_s_m::Float64

    function TranslationalElectromechanicalConverter(; constant_V_s_m=0.1)
        return new(finite_electrical_parameter(constant_V_s_m, :constant_V_s_m))
    end
end

port_domains(::TranslationalElectromechanicalConverter) =
    (Electrical, Electrical, MechanicalTranslational, MechanicalTranslational)
component_internals(::TranslationalElectromechanicalConverter) = 1

@inline function evaluate!(residual, jacobian, component::TranslationalElectromechanicalConverter, view, point, mode)
    return evaluate_electrical_coupling!(residual, jacobian, view, point, component.constant_V_s_m)
end

"""
    OpAmp()

포트 순서는 (+, −, out)이다. 입력 전압차 e₊ − e₋ = 0 [V], 입력 전류는 0 [A]다.
out에서 부품으로 들어가 절대 기준으로 흐르는 출력 전류 i_out [A]는 내부 미지수다.
"""
struct OpAmp <: Component end

port_domains(::OpAmp) = (Electrical, Electrical, Electrical)
component_internals(::OpAmp) = 1

@inline function evaluate!(residual, jacobian, ::OpAmp, view, point, mode)
    add_flow!(residual, view, 3, internal(point, view, 1))
    add_jacobian!(jacobian, port_node(view, 3), view.internals[1], 1.0)

    add_equation!(residual, view, 1, across_difference(point, view))
    stamp_across_difference!(jacobian, view, 1, 1, 2)
    return nothing
end
