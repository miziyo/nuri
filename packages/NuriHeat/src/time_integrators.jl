# 열전도 시간 적분의 θ 값을 정의한다.
# 입출력은 각 함수에 명시한 SI 단위를 사용한다.

"""
    TimeIntegrator

열전도의 θ 시간 적분법을 나타내는 추상 타입이다.

    ρc ∂T/∂t = ∂/∂x(k ∂T/∂x) + q

시간은 [s], 온도는 [K]를 사용한다.
"""
abstract type TimeIntegrator end

"""
    ExplicitEuler()

일차 정확도의 전진 Euler 시간 적분법을 선택한다.

    θ = 0
    T_new = T + dt F(T)

시간 간격 [s]는 풀이 함수에서 지정한다.
"""
struct ExplicitEuler <: TimeIntegrator end

"""
    ImplicitEuler()

일차 정확도의 후진 Euler 시간 적분법을 선택한다.

    θ = 1
    T_new = T + dt F(T_new)

시간 간격 [s]는 풀이 함수에서 지정한다.
"""
struct ImplicitEuler <: TimeIntegrator end

"""
    CrankNicolson()

이차 정확도의 Crank–Nicolson 시간 적분법을 선택한다.

    θ = 1/2
    T_new = T + dt (F(T) + F(T_new))/2

시간 간격 [s]는 풀이 함수에서 지정한다.
"""
struct CrankNicolson <: TimeIntegrator end

"""
    theta(integrator::TimeIntegrator)

새 시각의 식에 주는 무차원 가중치 θ를 반환한다.

    (capacity_rate I + θ A) T_new = (capacity_rate I - (1-θ) A) T + rhs

전진 Euler, 후진 Euler, Crank–Nicolson에 각각 0.0, 1.0, 0.5를 반환한다.
"""
function theta(::ExplicitEuler)
    # θ는 새 시각의 변화율에 주는 가중치이고 1-θ는 옛 시각의 가중치다.
    # 양끝 중 하나만 쓰는 Euler 두 기법은 시간 일차 정확도다.
    # θ=1/2는 시간 중심 평균이어서 매끄러운 해의 시간 오차가 이차다.
    return 0.0
end
theta(::ImplicitEuler) = 1.0
theta(::CrankNicolson) = 0.5
