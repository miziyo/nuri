# 자유단은 포트에 흐름량을 더하지 않는다.

"""
    RotationalFreeEnd()

회전 포트 W 하나를 가진 자유단이다. 유입 토크 τ_W = 0 [N·m]이며
회로망에 별도의 식이나 상태를 더하지 않는다.
"""
struct RotationalFreeEnd <: Component end

port_domains(::RotationalFreeEnd) = (MechanicalRotational,)
evaluate!(residual, jacobian, ::RotationalFreeEnd, view, point, mode) = nothing

"""
    TranslationalFreeEnd()

직선 포트 V 하나를 가진 자유단이다. 유입 힘 f_V = 0 [N]이며
회로망에 별도의 식이나 상태를 더하지 않는다.
"""
struct TranslationalFreeEnd <: Component end

port_domains(::TranslationalFreeEnd) = (MechanicalTranslational,)
evaluate!(residual, jacobian, ::TranslationalFreeEnd, view, point, mode) = nothing
