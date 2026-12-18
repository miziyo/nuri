# 작업 310k: Simscape Electrical Circuit Breaker (with arc) (Switches & Breakers).
#
# 식 출처: MathWorks 문서 (www.mathworks.com/help/sps/ref/circuitbreakerwitharc.html), Mayr 아크 모델.

"""
    ArcCircuitBreaker(; time_constant_s=0.3e-6, cooling_power_W=30900, initial_conductance_S=1e4, threshold=0.5)

Simscape Electrical Circuit Breaker (with arc)다 (PS 제어 포트 선택지). 포트 (1, 2), 입력 vT.
상태 x = ln g (g: 아크 컨덕턴스 [S])로 Mayr 아크 식

    i = g v,   닫힘 (vT < 문턱): dx/dt = 0,   여는 중·열림 (vT ≥ 문턱): dx/dt = (g v²/P − 1)/τ

을 쓴다 (v = v₁ − v₂, τ 아크 시간 상수, P 냉각 일률). 처음 x는 ln g₀다.
모드 1은 여는 중·열림, 모드 0은 닫힘이고 감시 함수 vT − 문턱이 양쪽 교차를 검출한다.
문서는 다시 닫힐 때 g를 g₀로 되돌린다고 쓰지 않으므로 x를 되돌리지 않는다 (문서대로 dx/dt = 0만).
전기 제어 포트 선택지는 없다.
"""
struct ArcCircuitBreaker <: Component
    time_constant_s::Float64
    cooling_power_W::Float64
    initial_log_conductance::Float64
    threshold::Float64

    function ArcCircuitBreaker(; time_constant_s=0.3e-6, cooling_power_W=30900, initial_conductance_S=1e4,
                               threshold=0.5)
        time_constant_s = positive_electrical_parameter(time_constant_s, :time_constant_s)
        cooling_power_W = positive_electrical_parameter(cooling_power_W, :cooling_power_W)
        initial_conductance_S = positive_electrical_parameter(initial_conductance_S, :initial_conductance_S)
        threshold = finite_electrical_parameter(threshold, :threshold)
        return new(time_constant_s, cooling_power_W, log(initial_conductance_S), threshold)
    end
end

port_domains(::ArcCircuitBreaker) = (Electrical, Electrical)
component_inputs(::ArcCircuitBreaker) = 1
component_states(::ArcCircuitBreaker) = 1
component_guards(::ArcCircuitBreaker) = 1
guard_directions(::ArcCircuitBreaker) = (0,)
is_linear(::ArcCircuitBreaker) = false
has_state_dependent_coefficients(::ArcCircuitBreaker) = true
initial_states(component::ArcCircuitBreaker) = [component.initial_log_conductance]

function settled_mode(component::ArcCircuitBreaker, view, point, mode)
    return input(point, view, 1) >= component.threshold ? 1 : 0
end

@inline function guards!(values, component::ArcCircuitBreaker, view, point, mode)
    values[view.guards[1]] = input(point, view, 1) - component.threshold
    return nothing
end

@inline function evaluate!(residual, jacobian, component::ArcCircuitBreaker, view, point, mode)
    # i = g v, g = exp(x).
    ee_stamp_branch!(residual, jacobian, view, point, 1, 2, exp(state(point, view, 1)))
    return nothing
end

"""
    arc_log_conductance_rate(component, log_conductance, voltage_V, mode)

Mayr 식 dx/dt = (g v²/P − 1)/τ (모드 1), 닫힘 (모드 0)은 0을 돌려준다.
"""
function arc_log_conductance_rate(component::ArcCircuitBreaker, log_conductance, voltage_V, mode)
    if mode == 0
        return 0.0
    end
    conductance_S = exp(log_conductance)
    return (conductance_S * voltage_V^2 / component.cooling_power_W - 1) / component.time_constant_s
end

@inline function state_derivatives!(dx, component::ArcCircuitBreaker, view, point, mode)
    dx[view.states[1]] = arc_log_conductance_rate(component, state(point, view, 1), across_difference(point, view),
        mode)
    return nothing
end
