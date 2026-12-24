# 두 권선 전류와 전압을 상호 인덕턴스로 연결한다.

"""
    MutualInductor(; L1_H=10, L2_H=0.1, coupling=0.9, initial_current_1_A=0, initial_current_2_A=0,
                   perfect_coupling=false)

포트 순서는 (1+, 1−, 2+, 2−)다. 상태 i₁, i₂ [A]는 각 + 포트로 들어가는 전류다.
각 단자쌍 전압 v₁, v₂ [V]에 대해 v₁ = L₁ di₁/dt + M di₂/dt,
v₂ = M di₁/dt + L₂ di₂/dt이며 M = k√(L₁L₂) [H]다.
L₁, L₂는 [H], 결합 계수 k는 무차원이며 |k| < 1이다.

perfect_coupling이 참이면 coupling을 쓰지 않고 k = 1로 둔다. 두 전류의 합성 i_m = i₁ + n i₂ [A] (n = √(L₂/L₁))만
상태이고 v₁ = L₁ di_m/dt, v₂ = n v₁이다. 두 전류는 내부 미지수다.
"""
struct MutualInductor <: Component
    L1_H::Float64
    L2_H::Float64
    coupling::Float64
    initial_current_1_A::Float64
    initial_current_2_A::Float64
    perfect_coupling::Bool

    function MutualInductor(; L1_H=10, L2_H=0.1, coupling=0.9, initial_current_1_A=0, initial_current_2_A=0,
            perfect_coupling=false)
        L1_H = positive_electrical_parameter(L1_H, :L1_H)
        L2_H = positive_electrical_parameter(L2_H, :L2_H)
        coupling = finite_electrical_parameter(coupling, :coupling)
        if abs(coupling) >= 1
            throw(ArgumentError("coupling must have magnitude less than 1"))
        end
        initial_current_1_A = finite_electrical_parameter(initial_current_1_A, :initial_current_1_A)
        initial_current_2_A = finite_electrical_parameter(initial_current_2_A, :initial_current_2_A)
        return new(L1_H, L2_H, coupling, initial_current_1_A, initial_current_2_A, perfect_coupling)
    end
end

port_domains(::MutualInductor) = (Electrical, Electrical, Electrical, Electrical)
component_states(component::MutualInductor) = component.perfect_coupling ? 1 : 2
component_internals(component::MutualInductor) = component.perfect_coupling ? 2 : 0

function initial_states(component::MutualInductor)
    if component.perfect_coupling
        return [component.initial_current_1_A + turns_ratio(component) * component.initial_current_2_A]
    end
    return [component.initial_current_1_A, component.initial_current_2_A]
end

turns_ratio(component::MutualInductor) = sqrt(component.L2_H / component.L1_H)

@inline function evaluate!(residual, jacobian, component::MutualInductor, view, point, mode)
    if component.perfect_coupling
        return evaluate_perfect_coupling!(residual, jacobian, component, view, point)
    end
    # 전류는 상태이므로 위치량과 내부 미지수에 대한 편미분은 0이다.
    current_1_A = state(point, view, 1)
    current_2_A = state(point, view, 2)
    add_flow!(residual, view, 1, current_1_A)
    add_flow!(residual, view, 2, -current_1_A)
    add_flow!(residual, view, 3, current_2_A)
    add_flow!(residual, view, 4, -current_2_A)
    return nothing
end

@inline function evaluate_perfect_coupling!(residual, jacobian, component, view, point)
    ratio = turns_ratio(component)
    current_1_A = internal(point, view, 1)
    current_2_A = internal(point, view, 2)
    add_flow!(residual, view, 1, current_1_A)
    add_flow!(residual, view, 2, -current_1_A)
    add_flow!(residual, view, 3, current_2_A)
    add_flow!(residual, view, 4, -current_2_A)
    stamp_internal_flow!(jacobian, view, 1, 2, 1, 1.0)
    stamp_internal_flow!(jacobian, view, 3, 4, 2, 1.0)

    # 자화 전류 i₁ + n i₂ − i_m = 0
    add_equation!(residual, view, 1, current_1_A + ratio * current_2_A - state(point, view, 1))
    add_jacobian!(jacobian, view.internals[1], view.internals[1], 1.0)
    add_jacobian!(jacobian, view.internals[1], view.internals[2], ratio)
    # 전압 비 v₂ − n v₁ = 0
    voltage_1_V = across_difference(point, view)
    voltage_2_V = across(point, view, 3) - across(point, view, 4)
    add_equation!(residual, view, 2, voltage_2_V - ratio * voltage_1_V)
    stamp_scaled_across_difference!(jacobian, view, 2, 3, 4, 1.0)
    stamp_scaled_across_difference!(jacobian, view, 2, 1, 2, -ratio)
    return nothing
end

@inline function state_derivatives!(dx, component::MutualInductor, view, point, mode)
    voltage_1_V = across_difference(point, view)
    if component.perfect_coupling
        dx[view.states[1]] = voltage_1_V / component.L1_H
        return nothing
    end
    voltage_2_V = across(point, view, 3) - across(point, view, 4)

    # 인덕턴스 행렬의 행렬식으로 두 전류의 시간 미분을 구한다.
    inductance_product_H2 = component.L1_H * component.L2_H
    mutual_inductance_H = component.coupling * sqrt(inductance_product_H2)
    determinant_H2 = inductance_product_H2 - mutual_inductance_H^2
    dx[view.states[1]] = (component.L2_H * voltage_1_V - mutual_inductance_H * voltage_2_V) / determinant_H2
    dx[view.states[2]] = (component.L1_H * voltage_2_V - mutual_inductance_H * voltage_1_V) / determinant_H2
    return nothing
end
