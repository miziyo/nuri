# 각도 기반 회전 영역과 기존 회전 영역의 각속도와 토크를 연결한다.

"""
    RotationalInterfaceAB(; angle_based_port=:B)

:B이면 (Bab, F), :F이면 (B, Fab) 순서다. 각속도는 ω_B = ω_F [rad/s]이며 토크 τ [N·m]는
첫 포트에서 둘째 포트로 그대로 흐른다. 시작 상대각 θ_rel = θ_F − θ_B [rad]의 연결이나 상태는 없다.
"""
struct RotationalInterfaceAB <: Component
    angle_based_port::Symbol

    function RotationalInterfaceAB(; angle_based_port=:B)
        if angle_based_port !== :B && angle_based_port !== :F
            throw(ArgumentError("angle_based_port must be :B or :F"))
        end
        return new(angle_based_port)
    end
end

function port_domains(component::RotationalInterfaceAB)
    if component.angle_based_port === :B
        return (MechanicalRotationalAB, MechanicalRotational)
    end
    return (MechanicalRotational, MechanicalRotationalAB)
end

component_internals(::RotationalInterfaceAB) = 1

@inline function evaluate!(residual, jacobian, ::RotationalInterfaceAB, view, point, mode)
    return evaluate_across_source!(residual, jacobian, view, point, 0.0)
end
