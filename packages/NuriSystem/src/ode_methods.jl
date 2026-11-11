# 고정 시간 간격으로 상미분방정식의 다음 상태를 계산한다.
# 입출력은 각 함수에 명시한 SI 단위를 사용한다.

"""
고정 간격 상미분방정식 적분법의 공통 타입이다.

수식: `dX/dt = F(X,t).`

인자와 단위: 시간 t와 간격 dt는 [s]다.
반환값: 구체적인 시간 적분법의 상위 타입이며 직접 생성하지 않는다.
오류: 추상 타입에는 생성자가 없다.
"""
abstract type ODEMethod end

"""
일차 정확도 Euler 적분법을 선택한다.

수식: `X_next = X + dt*F(X,t).`

인자와 단위: 인자는 없으며 시간 간격은 simulate에서 [s]로 지정한다.
반환값: Euler 객체를 반환한다.
오류: 별도의 오류 조건은 없다.
"""
struct Euler <: ODEMethod end

advance(::Euler, rhs, x, t, dt) = x + dt*rhs(x, t)

"""
이차 정확도 Heun 적분법을 선택한다.

수식: `k1 = F(X,t), k2 = F(X+dt*k1,t+dt), X_next = X + dt*(k1+k2)/2.`

인자와 단위: 인자는 없으며 시간 간격은 simulate에서 [s]로 지정한다.
반환값: Heun 객체를 반환한다.
오류: 별도의 오류 조건은 없다.
"""
struct Heun <: ODEMethod end

function advance(::Heun, rhs, x, t, dt)
    # 첫 기울기는 현재 상태에서 구한다: k1 = F(x,t).
    k1 = rhs(x, t)
    # 끝점 예측의 기울기를 구하고 두 기울기의 평균으로 보정한다.
    k2 = rhs(x+dt*k1, t+dt)
    return x + (dt/2)*(k1+k2)
end

"""
고전적인 사차 Runge–Kutta 적분법을 선택한다.

수식: `X_next = X + dt*(k1+2k2+2k3+k4)/6.`

인자와 단위: 인자는 없으며 시간 간격은 simulate에서 [s]로 지정한다.
반환값: RK4 객체를 반환한다.
오류: 별도의 오류 조건은 없다.
"""
struct RK4 <: ODEMethod end

function advance(::RK4, rhs, x, t, dt)
    # 첫 기울기는 현재 상태에서 구한다: k1 = F(x,t).
    k1 = rhs(x, t)
    # 중점 예측 두 번으로 k2, k3를 구하고 끝점 예측으로 k4를 구한다.
    k2 = rhs(x+(dt/2)*k1, t+dt/2)
    # 두 번째 중점 기울기는 k2를 사용한 새 예측으로 평가한다.
    k3 = rhs(x+(dt/2)*k2, t+dt/2)
    # 끝점 기울기는 k3로 한 시간 간격 진행한 상태에서 평가한다.
    k4 = rhs(x+dt*k3, t+dt)
    # 가중 평균 (k1 + 2k2 + 2k3 + k4)/6으로 상태를 갱신한다.
    return x + (dt/6)*(k1+2k2+2k3+k4)
end
