# 고정 시간 간격으로 상미분방정식의 다음 상태를 계산한다.
# 입출력은 각 함수에 명시한 SI 단위를 사용한다.

"""
    ODEMethod

고정 시간 간격으로 상미분방정식을 적분하는 추상 타입이다.

    dX/dt = F(X,t)

시간 t와 간격 dt는 [s], 상태 X는 블록별 SI 단위를 사용한다.
"""
abstract type ODEMethod end

"""
    Euler()

일차 정확도의 Euler 적분법을 선택한다. 시간 간격 [s]는 `simulate`에서 지정한다.

    X_next = X + dt F(X,t)
"""
struct Euler <: ODEMethod end

# 현재 기울기만 일정하게 연장하므로 한 단계 오차는 O(dt²), 전역 오차는 일차다.
# 이 차수 설명은 해가 매끄럽고 고정된 구간을 적분하는 경우를 전제로 한다.
advance(::Euler, rhs, x, t, dt) = x + dt*rhs(x, t)

"""
    Heun()

이차 정확도의 Heun 적분법을 선택한다. 시간 간격 [s]는 `simulate`에서 지정한다.

    k1 = F(X,t)
    k2 = F(X+dt k1,t+dt)
    X_next = X + dt (k1+k2)/2
"""
struct Heun <: ODEMethod end

function advance(::Heun, rhs, x, t, dt)
    # 현재 기울기로 끝점을 예측하고 그 끝점에서 수정 기울기를 구한다.
    # 두 기울기의 평균으로 갱신하면 매끄러운 해에서 전역 이차 정확도를 얻는다.
    k1 = rhs(x, t)
    k2 = rhs(x+dt*k1, t+dt)
    return x + (dt/2)*(k1+k2)
end

"""
    RK4()

고전적인 사차 Runge–Kutta 적분법을 선택한다.
시간 간격 [s]는 `simulate`에서 지정한다.

    X_next = X + dt (k1+2k2+2k3+k4)/6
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
    # 가중치 1/6, 1/3, 1/3, 1/6에서 두 중점 항을 합치면 Simpson의 1:4:1과 같다.
    # 기울기는 각각 예측 상태에서 구하며, 이 네 단계의 조합은 매끄러운 해에서 사차다.
    return x + (dt/6)*(k1+2k2+2k3+k4)
end
