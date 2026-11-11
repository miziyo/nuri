# 열전도 시간 적분의 θ 값을 정의한다.
# 입출력은 각 함수에 명시한 SI 단위를 사용한다.

"""
열전도 θ 시간 적분법의 공통 타입이다.

수식: `ρc ∂t T = ∂x(k ∂x T) + q.`

인자와 단위: 시간은 [s], 온도는 [K]를 사용한다.
반환값: 구체적인 적분법의 상위 타입이며 직접 생성하지 않는다.
오류: 추상 타입에는 생성자가 없다.
"""
abstract type TimeIntegrator end

"""
전진 Euler 시간 적분법을 선택한다.

수식: `θ = 0; T_new = T + dt F(T).`

인자와 단위: 인자는 없으며 시간 간격은 풀이 함수에서 [s]로 지정한다.
반환값: 일차 정확도 적분법 객체를 반환한다.
오류: 생성자에는 별도의 오류 조건이 없다.
"""
struct ExplicitEuler <: TimeIntegrator end

"""
후진 Euler 시간 적분법을 선택한다.

수식: `θ = 1; T_new = T + dt F(T_new).`

인자와 단위: 인자는 없으며 시간 간격은 풀이 함수에서 [s]로 지정한다.
반환값: 일차 정확도 적분법 객체를 반환한다.
오류: 생성자에는 별도의 오류 조건이 없다.
"""
struct ImplicitEuler <: TimeIntegrator end

"""
Crank–Nicolson 시간 적분법을 선택한다.

수식: `θ = 1/2; T_new = T + dt (F(T) + F(T_new))/2.`

인자와 단위: 인자는 없으며 시간 간격은 풀이 함수에서 [s]로 지정한다.
반환값: 이차 정확도 적분법 객체를 반환한다.
오류: 생성자에는 별도의 오류 조건이 없다.
"""
struct CrankNicolson <: TimeIntegrator end

"""
시간 적분법의 무차원 θ 값을 반환한다.

수식: `(capacity_rate I + θ A) T_new = (capacity_rate I - (1-θ) A) T + rhs.`

인자와 단위: 인자는 ExplicitEuler, ImplicitEuler 또는 CrankNicolson 객체다.
반환값: 각각 0.0, 1.0, 0.5를 반환한다.
오류: 지원하지 않는 타입에는 대응하는 메서드가 없다.
"""
theta(::ExplicitEuler) = 0.0
theta(::ImplicitEuler) = 1.0
theta(::CrankNicolson) = 0.5
