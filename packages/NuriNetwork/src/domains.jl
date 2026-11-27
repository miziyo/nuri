# 절점에서 공유하는 위치량과 보존하는 흐름량의 분야를 구분한다.

"""
    Domain

절점에 위치량 e를 하나 두고 흐름량의 보존식 Σq = 0을 적용하는 물리 분야다.
"""
abstract type Domain end

"""
    Electrical

위치량 e = 전위 [V], 흐름량 q = 전류 [A]인 분야다.
"""
struct Electrical <: Domain end

"""
    MechanicalTranslational

위치량 e = 속도 [m/s], 흐름량 q = 힘 [N]인 직선 운동 분야다.
"""
struct MechanicalTranslational <: Domain end

"""
    MechanicalRotational

위치량 e = 각속도 [rad/s], 흐름량 q = 토크 [N·m]인 회전 운동 분야다.
"""
struct MechanicalRotational <: Domain end
