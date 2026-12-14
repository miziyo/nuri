# 위치 기반 병진 영역을 기존 병진 영역에 연결하고 영역의 중력 매개변수를 정의한다.

"""
    TranslationalInterfacePB(; position_based_port=:B)

:B이면 (Bpb, F), :F이면 (B, Fpb) 순서다. v_B = v_F [m/s]이고 힘 f [N]는 B에서
F로 그대로 흐른다. 상태와 시작 길이 L = x_F − x_B [m]의 연결은 없으며, g와 β를
다른 분야로 넘기지 않는다.
"""
struct TranslationalInterfacePB <: Component
    position_based_port::Symbol

    function TranslationalInterfacePB(; position_based_port=:B)
        if position_based_port !== :B && position_based_port !== :F
            throw(ArgumentError("position_based_port must be :B or :F"))
        end
        return new(position_based_port)
    end
end

function port_domains(component::TranslationalInterfacePB)
    if component.position_based_port === :B
        return (MechanicalTranslationalPB, MechanicalTranslational)
    end
    return (MechanicalTranslational, MechanicalTranslationalPB)
end

component_internals(::TranslationalInterfacePB) = 1

@inline function evaluate!(residual, jacobian, ::TranslationalInterfacePB, view, point, mode)
    return evaluate_across_source!(residual, jacobian, view, point, 0.0)
end

"""
    MechanicalTranslationalPropertiesPB(; gravity_m_s2=9.81, incline_rad=0)

포트 R의 힘은 f = 0 N이다. 상태 없이 R의 연결 묶음에 g [m/s²]와 β [rad]를 제공한다.
g ≥ 0이며 질량의 중력 항은 m g sin β [N]이다. 같은 위치 기반 병진 절점과 부품을
따라 ground까지 전파하며 묶음마다 출처는 하나까지 허용된다.
"""
struct MechanicalTranslationalPropertiesPB <: Component
    gravity_m_s2::Float64
    incline_rad::Float64

    function MechanicalTranslationalPropertiesPB(; gravity_m_s2=9.81, incline_rad=0)
        gravity_m_s2 = pb_parameter(gravity_m_s2, :gravity_m_s2)
        if gravity_m_s2 < 0
            throw(ArgumentError("gravity_m_s2 must be nonnegative"))
        end
        incline_rad = pb_parameter(incline_rad, :incline_rad)
        return new(gravity_m_s2, incline_rad)
    end
end

port_domains(::MechanicalTranslationalPropertiesPB) = (MechanicalTranslationalPB,)
evaluate!(residual, jacobian, ::MechanicalTranslationalPropertiesPB, view, point, mode) = nothing

function domain_parameter_source(component::MechanicalTranslationalPropertiesPB)
    return (gravity_m_s2=component.gravity_m_s2, incline_rad=component.incline_rad)
end
