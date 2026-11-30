# 부품이 회로망에 제공할 식과 상태의 인터페이스다.

"""
    Component

포트와 국소 방정식 F(z;x,u,t) = 0, 필요하면 dx/dt, 출력, 감시 함수를 정의하는 부품이다.
"""
abstract type Component end

"""
    port_domains(component)

각 포트의 위치량 e와 흐름량 q를 규정하는 분야 타입을 포트 순서로 반환한다.
"""
function port_domains end

"""
    component_states(component)

부품 미분식 dx/dt의 상태 x 개수를 반환한다.
"""
component_states(::Component) = 0

"""
    component_internals(component)

부품 식 F = 0에 필요한 내부 대수 미지수 개수를 반환한다.
"""
component_internals(::Component) = 0

"""
    component_inputs(component)

부품 식 F(z;x,u,t) = 0에 사용하는 입력 u의 개수를 반환한다.
"""
component_inputs(::Component) = 0

"""
    component_outputs(component)

부품 출력식 y = h(z,x,u,t)의 출력 y 개수를 반환한다.
"""
component_outputs(::Component) = 0

"""
    component_guards(component)

모드를 바꾸는 조건 g(z,x,u,t) = 0의 개수를 반환한다.
"""
component_guards(::Component) = 0

"""
    is_linear(component)

각 모드에서 부품의 대수식이 F = Jz + b(x,u,t) 형태이고 J가 일정하면 true다.
"""
is_linear(::Component) = true

"""
    has_state_dependent_coefficients(component)

상태 미분식 ẋ = D z + d에서 대수 미지수 z의 계수 D = ∂ẋ/∂z가
상태 x에 따라 바뀌면 true다. 기본값은 false다.
"""
has_state_dependent_coefficients(::Component) = false

"""
    initial_states(component)

부품의 초기 상태 x(0)를 상태 순서로 반환한다.
"""
initial_states(::Component) = Float64[]

"""
    evaluate!(F, J, component, view, p, mode)

점 p = (z,x,u,t)에서 부품의 잔차와 편미분 ∂F/∂z를 F와 J에 누적한다.
"""
function evaluate! end

"""
    time_derivative!(dF, component, view, p, mode)

점 p = (z,x,u,t)에서 부품 잔차의 시간 편미분 ∂F/∂t를 dF에 누적한다.
시각 t [s]에 명시적으로 의존하지 않는 부품의 기본값은 0이다.
"""
time_derivative!(dF, ::Component, view, p, mode) = nothing

"""
    state_derivatives!(dx, component, view, p, mode)

점 p = (z,x,u,t)에서 부품의 미분식 dx/dt를 해당 상태 위치에 쓴다.
"""
state_derivatives!(dx, ::Component, view, p, mode) = nothing

"""
    component_outputs!(y, component, view, p, mode)

점 p = (z,x,u,t)에서 y = h(z,x,u,t)를 부품의 출력 위치에 쓴다.
"""
component_outputs!(y, ::Component, view, p, mode) = nothing

"""
    guards!(g, component, view, p, mode)

점 p = (z,x,u,t)에서 모드 전환 조건 g(z,x,u,t)의 값을 쓴다.
"""
guards!(g, ::Component, view, p, mode) = nothing

"""
    guard_directions(component)

g = 0의 교차 방향을 감시 함수 순서로 반환한다. 상승은 +1, 양쪽은 0이다.
"""
guard_directions(::Component) = ()

"""
    initial_mode(component)

초기 모드 m(0)를 반환한다. 기본값은 0이다.
"""
initial_mode(::Component) = 0

"""
    next_mode(component, mode, guard)

부품의 감시 함수 gₖ가 0을 통과한 뒤의 모드 m⁺를 반환한다.
"""
next_mode(::Component, mode, guard) = mode

"""
    settled_mode(component, view, p, mode)

양쪽 방향 감시 함수 g의 현재 값에 맞는 모드 m을 점 p = (z,x,u,t)에서 계산한다.
"""
settled_mode(::Component, view, p, mode) = mode

"""
    newton_step_scale(component, view, p, step)

Newton 갱신 z ← z − s Δz의 부품별 걸음 비율 0 < s ≤ 1을 반환한다.
"""
newton_step_scale(::Component, view, p, step) = 1.0
