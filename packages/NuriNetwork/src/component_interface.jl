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
    port_node_suffixes(component)

포트 순서로 절점 이름 꼬리를 반환한다. 꼬리가 빈 포트만 사용자가 절점 이름을 준다.
꼬리가 있는 포트는 바로 앞의 사용자 절점 이름에 꼬리를 붙인 짝 절점을 쓴다 (ground는 ground).
기본값은 모든 포트의 빈 꼬리다. 열액체 포트는 (질량 쪽 "", 에너지 쪽 `THERMAL_LIQUID_ENERGY_SUFFIX`)다.
"""
port_node_suffixes(component::Component) = ntuple(_ -> "", length(port_domains(component)))

"""
    has_domain_parameters(domain::Type{<:Domain})

분야의 연결 묶음이 매개변수를 공유하면 true를 반환한다. 기본값은 false다.
위치 기반 병진 분야는 질량의 중력 항 m g sin β [N]에 쓰는 g와 β를 공유한다.
"""
has_domain_parameters(::Type{<:Domain}) = false
has_domain_parameters(::Type{MechanicalTranslationalPB}) = true

"""
    parameter_domain(domain::Type{<:Domain})

영역 매개변수를 함께 쓰는 분야 무리를 반환한다. 한 부품 안에서 무리가 같은 포트는 한 연결 묶음으로 본다.
기본값은 분야 자신이다. 습공기 원천 포트의 에너지 쪽 (`MoistAirSourceEnergy`)은 `MoistAir` 무리라서
체적실의 S 포트가 체적실 습공기 포트의 물성을 받는다.
"""
parameter_domain(domain::Type{<:Domain}) = domain

"""
    port_parameter_group(component, port)

한 부품 안에서 영역 매개변수를 함께 쓰는 포트 무리 번호다. 기본은 모든 포트가 1이다 (같은 무리 분야의 포트는
한 연결 묶음). 두 유체 열교환기처럼 같은 분야의 서로 다른 유체가 지나가는 부품은 유체마다 다른 번호를 준다.
"""
port_parameter_group(::Component, port) = 1

"""
    default_domain_parameters(domain::Type{<:Domain})

출처가 없는 연결 묶음의 매개변수를 반환한다. 위치 기반 병진 분야의 기본값은
g = 9.81 m/s², β = 0 rad이고 중력 항은 m g sin β = 0 N이다.
"""
default_domain_parameters(::Type{MechanicalTranslationalPB}) = (gravity_m_s2=9.81, incline_rad=0.0)

"""
    domain_parameter_source(component)

부품이 포트 1의 연결 묶음에 줄 매개변수를 반환한다. 출처가 아니면 nothing이다.
한 묶음에는 출처가 하나까지 허용되며 위치 기반 병진 분야의 출처는 (g, β)를 정한다.
"""
domain_parameter_source(::Component) = nothing

"""
    with_domain_parameters(component, port_parameters)

포트 순서대로 매개변수를 받아 계산에 쓸 부품을 반환한다. 매개변수가 없는 분야의 포트에는
nothing이 전달된다. 기본값은 부품 그대로이며, 위치 기반 병진 질량은 m g sin β [N]를 저장한다.
"""
with_domain_parameters(component::Component, port_parameters) = component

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
    initial_internals(component)

F = 0을 처음 풀 때 내부 대수 미지수의 시작값을 반환한다. 기본값은 모두 0이다.
열액체 부품은 풍상 온도 293.15 K처럼 물리적인 시작값을 준다.
"""
initial_internals(component::Component) = zeros(component_internals(component))

"""
    initial_across(component)

F = 0을 처음 풀 때 포트 위치량의 시작값을 포트 순서로 반환한다. `nothing`인 포트는 분야의 공칭값에서 시작한다.
한 절점에 시작값이 여럿이면 먼저 더한 부품의 값을 쓴다. 기본값은 빈 튜플 (모두 공칭값)이다.
"""
initial_across(::Component) = ()

"""
    refine_starts!(z, component, view, point, mode)

Newton의 처음 시작값 z를 포트의 시작값에 맞게 고친다. 신호를 내보내는 부품은 신호 절점의 값을 그 점의 출력으로 바꾸고,
국부 조임은 두 포트의 압력 차에 맞는 유량을 넣는다. 기본 동작은 없다.
"""
refine_starts!(z, ::Component, view, point, mode) = nothing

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
    initial_displacement_links(component)

시작 변위 연결 (a, b, d)의 모음을 반환한다. a와 b는 포트 번호이며 s_b − s_a = d다.
기본값은 빈 튜플이다. 연결 양쪽은 시작 변위를 가지는 분야여야 한다.
연결된 묶음마다 ground 또는 번호가 가장 작은 절점의 s = 0에서 너비 우선으로 값을 정한다.
이미 값이 있는 절점의 차이가 |s_b − s_a − d| > 1e-12 · max(1, |s_a|, |s_b|)이면 오류다.
"""
initial_displacement_links(::Component) = ()

"""
    derived_displacement_links(component, port_displacements)

상수 연결을 먼저 푼 포트 변위 s로 계산하는 시작 변위 연결 (a, b, d)의 모음을 반환한다. s_b − s_a = d(s)다.
예: 캠의 종동절 길이 x_F − x_B = L(θ_B). 기본값은 빈 튜플이다.
이 연결은 상수 연결과 함께 한 번 더 풀린다. 그래서 d가 다른 연결의 결과를 바꾸는 포트에 의존하면 안 된다.
"""
derived_displacement_links(::Component, port_displacements) = ()

"""
    initial_states(component, port_displacements)

포트 순서로 주어진 시작 변위 s로 부품의 초기 상태 x(0)를 계산한다.
기준 절점과 변위 연결이 없는 절점 및 변위가 없는 분야의 포트에서는 s = 0이다.
기본값은 initial_states(component)로 구한다.
"""
initial_states(component::Component, port_displacements) = initial_states(component)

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
    state_output_range(component) -> UnitRange

부품의 출력 가운데 대수 미지수와 입력 없이 상태만으로 정해지는 것의 번호다 (예: 체적의 압력과 온도).
이 출력만 거쳐 돌아오는 신호는 대수 고리로 풀지 않는다. 기본값은 빈 범위다.
"""
state_output_range(::Component) = 1:0

"""
    state_component_outputs!(y, component, view, p, mode)

`state_output_range(component)`의 출력만 쓴다. p에서는 상태만 읽는다.
"""
state_component_outputs!(y, ::Component, view, p, mode) = nothing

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
    crosses_from_rest(component)

방향이 있는 감시 함수가 정확히 0에 머물다가 커질 때 교차로 볼지 반환한다. 기본값은 false다.
위치 정지면 부품 (Hard Stop, 틈새 기어)은 true다. 행정 끝에서 쉬는 물체는 힘이 걸린 순간의 모드 정리에서
위치가 아직 정확히 0이라 이 교차가 필요하다.
제어 신호로 바뀌는 스위치도 true다. 다른 스위치가 먼저 바꾼 순간에 자기 신호가 정확히 문턱일 수 있다.
다이오드의 전류와 전압, 미끄럼 속도의 감시 함수에는 쓰지 않는다. 모드 정리가 이미 맞추며, 클러치에서는 사건이 끝없이 생긴다.
"""
crosses_from_rest(::Component) = false

"""
    threshold_guard(margin, on)

문턱 스위치의 상승 방향 감시 함수 g다. 여유 m = 신호 − 문턱이 m > 0이면 켜짐, m ≤ 0이면 꺼짐이다.
꺼짐 (`on`이 false)에서 g = m, 켜짐에서 g = −m이다. g > 0이면 지금 상태가 m의 부호와 맞지 않는다.
켜짐에서 m = 0이면 꺼야 하므로 0 대신 가장 작은 양수를 준다. 꺼짐의 m = 0은 그대로 꺼짐이다.
`guard_directions`는 1, `crosses_from_rest`는 true로 함께 쓴다.
"""
@inline function threshold_guard(margin, on)
    if !on
        return margin
    end
    return margin == 0 ? nextfloat(0.0) : -margin
end

"""
    initial_mode(component)

초기 모드 m(0)를 반환한다. 기본값은 0이다.
"""
initial_mode(::Component) = 0

# 시작 모드가 변위에 의존하는 부품은 망에서 결정된 포트 변위를 받는다.
initial_mode(component::Component, port_displacements) = initial_mode(component)

"""
    next_mode(component, mode, guard)

부품의 감시 함수 gₖ가 0을 통과한 뒤의 모드 m⁺를 반환한다.
"""
next_mode(::Component, mode, guard) = mode

"""
    next_mode(component, mode, guard, view, point)

감시 함수 gₖ가 0을 통과한 사건 점 point = (z,x,u,t)의 값을 보고 모드 m⁺를 반환한다.
전환 뒤 모드가 그 점의 값 (예: 접촉 힘 N = k (s − gap) + c v)에 달린 부품이 재정의한다.
기본값은 점을 보지 않는 3인자 `next_mode(component, mode, guard)`를 부른다.
"""
next_mode(component::Component, mode, guard, view, point) = next_mode(component, mode, guard)

# 확정된 모드 전환 직전의 해에서 다음 모드에 필요한 값을 저장한다. 탐침점에서는 부르지 않는다.
save_transition_state!(::Component, mode, view, point) = nothing

"""
    velocity_reset(component, mode, guard, view, point)

사건에서 (새 모드, 목표 상대 속도 v* [m/s 또는 rad/s], 맞춤 위치 [m 또는 rad] 또는 `nothing`)
세 값, 또는 여기에 되맞춤 경로 (channel, 정수)를 더한 네 값을 반환한다. 상대 속도는 v = e_R − e_C이고,
충돌에서 v* = −e v⁻이다. 넷째 값을 쓰지 않으면 경로는 1이다. 한 부품이 두 곳 (예: 회전 잠김과 링 멈춤)에서
속도를 되맞출 때 경로로 어느 곳인지 알린다 (`reset_channel_velocity`, `reset_channel_state`,
`reset_free_mode`, `reset_probe_mode`의 경로 판).
기본값 `nothing`은 상태 되맞춤 없이 `next_mode`를 적용한다.
"""
velocity_reset(::Component, mode, guard, view, point) = nothing

"""
    reset_channel_velocity(component, channel, view, point)

되맞춤 경로 channel의 상대 속도 v [m/s 또는 rad/s]를 점 point = (z,x,u,t)에서 반환한다.
기본값은 포트 1 − 2의 위치량 차 v = e₁ − e₂ (`across_difference`)다 (모든 경로).
"""
reset_channel_velocity(::Component, channel, view, point) = across_difference(point, view)

"""
    reset_channel_state(component, channel)

되맞춤 경로 channel에서 맞춤 위치 (`velocity_reset`의 셋째 값)를 넣을 부품 상태 번호를 반환한다.
기본값은 1이다.
"""
reset_channel_state(::Component, channel) = 1

"""
    reset_free_mode(component)

되맞춤 계산에서 포트 흐름 q = 0인 자유 모드를 반환한다. 기본값은 0이다.
"""
reset_free_mode(::Component) = 0

"""
    reset_free_mode(component, mode)

현재 모드 mode에서 되맞춤을 시작할 때의 자유 모드를 반환한다. 모드가 여러 부분으로 묶인 부품은
자유 모드에서도 모드의 다른 부분을 지키도록 재정의한다. 기본값은 1인자 `reset_free_mode(component)`를 부른다.
"""
reset_free_mode(component::Component, mode) = reset_free_mode(component)

"""
    reset_free_mode(component, mode, channel)

되맞춤 경로 channel에서 현재 모드 mode의 자유 모드를 반환한다. 한 부품이 경로마다 다른 포트를 자유롭게 둘 때
재정의한다. 기본값은 경로를 보지 않는 2인자 `reset_free_mode(component, mode)`를 부른다.
"""
reset_free_mode(component::Component, mode, channel) = reset_free_mode(component, mode)

"""
    reset_probe_mode(component)

R에서 C로 단위 흐름을 주는 q = 1 시험 모드를 반환한다. 기본값은 2이다.
"""
reset_probe_mode(::Component) = 2

"""
    reset_probe_mode(component, mode)

현재 모드 mode에서 되맞춤을 시작할 때의 q = 1 시험 모드를 반환한다. 기본값은 1인자
`reset_probe_mode(component)`를 부른다.
"""
reset_probe_mode(component::Component, mode) = reset_probe_mode(component)

"""
    reset_probe_mode(component, mode, channel)

되맞춤 경로 channel에서 현재 모드 mode의 q = 1 시험 모드를 반환한다. 기본값은 경로를 보지 않는 2인자
`reset_probe_mode(component, mode)`를 부른다.
"""
reset_probe_mode(component::Component, mode, channel) = reset_probe_mode(component, mode)

"""
    momentum_states(component)

관성의 속도, 열 질량의 온도처럼 충격량이 바로 바꾸는 상태의 번호를 튜플로 반환한다.
되맞춤은 x⁺ = x⁻ + P S다.
기본값은 빈 튜플이다.
"""
momentum_states(::Component) = ()

"""
    mode_after_reset(component, old_mode, new_mode, view, point)

충격량 상태 되맞춤이 끝난 뒤, 되맞춘 점 point (새 모드 new_mode에서 다시 푼 해)를 보고
부품에 실제로 적용할 모드를 반환한다. 기본값은 new_mode를 그대로 돌려준다.
"""
mode_after_reset(::Component, old_mode, new_mode, view, point) = new_mode

"""
    resolves_after_reset(component)

충격량 되맞춤 뒤 새 모드로 회로망을 다시 풀어 `mode_after_reset`에 넘길지 반환한다.
기본값은 false다 (되맞춤 뒤 모드를 바꾸지 않는 부품은 다시 풀 필요가 없다).
"""
resolves_after_reset(::Component) = false

"""
    resets_while_settling(component)

시작과 사건 뒤의 모드 정리에서도 `velocity_reset`을 불러 충격량 되맞춤 (x⁺ = x⁻ + P S)을 할지 반환한다.
true인 부품은 양수 감시 함수에서 `velocity_reset`이 요청을 돌려주면 모드 정리가 상태 x를 되맞춘다.
상태를 바꾸면 안 되는 도함수·출력 계산의 모드 정리에서는 요청이 있는 모드 바뀜을 건너뛴다.
기본값은 false다 (기존 부품의 모드 정리는 `next_mode`만 부른다).
"""
resets_while_settling(::Component) = false

"""
    yields_to_impulse(component)

다른 부품의 충격량 되맞춤이 이 부품을 놓게 할 수 있는지 반환한다. true인 부품은 충격의 힘에서 감시 함수가 양수가 되면
`next_mode`로 모드를 바꾼 뒤 충격량을 다시 구한다 (예: 정지 마찰은 순간의 큰 힘을 전하지 못한다). 기본값은 false다.
"""
yields_to_impulse(::Component) = false

"""
    rechecks_after_event(component)

사건으로 모드를 바꾼 직후의 모드 정리에서 이 부품을 다시 검사할지 반환한다. 기본값 false는 방금 바꾼 부품을
그 정리 동안 고정한다 (반올림 수준 감시 값으로 되돌아가지 않게). true인 부품은 새 모드의 감시 함수가 이미
양수이면 (예: 미끄럼이 멈춘 순간 정지 마찰이 모자람) 바로 `next_mode`를 부른다. 그런 부품은 방금 지난
감시 함수가 반올림 수준에서 다시 양수가 되지 않게 문턱을 둬야 한다.
"""
rechecks_after_event(::Component) = false

"""
    idle_released_mode(component, mode, view, point)

회로망의 식이 특이할 때, 버틸 힘이 0인데 고착한 부품을 놓은 모드를 반환한다. 기본값은 지금 모드다.
"""
idle_released_mode(::Component, mode, view, point) = mode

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

"""
    limit_newton_step!(component, view, p, step)

Newton 보정량 Δz (z ← z − s Δz)의 항목 가운데 부품의 포트 절점과 내부 미지수 항목을 제자리에서 줄인다.
기본값은 아무것도 바꾸지 않는다. 열액체 부품은 온도와 내부 에너지 항목의 크기를 제한한다.
"""
limit_newton_step!(::Component, view, p, step) = nothing
