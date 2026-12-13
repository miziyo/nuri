# 두 권선 전류와 전압을 상호 인덕턴스로 연결한다.

"""
    MutualInductor(; L1_H=10, L2_H=0.1, coupling=0.9, initial_current_1_A=0, initial_current_2_A=0)

포트 순서는 (1+, 1−, 2+, 2−)다. 상태 i₁, i₂ [A]는 각 + 포트로 들어가는 전류다.
각 단자쌍 전압 v₁, v₂ [V]에 대해 v₁ = L₁ di₁/dt + M di₂/dt,
v₂ = M di₁/dt + L₂ di₂/dt이며 M = k√(L₁L₂) [H]다.
L₁, L₂는 [H], 결합 계수 k는 무차원이며 |k| < 1이다.
"""
struct MutualInductor <: Component
    L1_H::Float64
    L2_H::Float64
    coupling::Float64
    initial_current_1_A::Float64
    initial_current_2_A::Float64

    function MutualInductor(; L1_H=10, L2_H=0.1, coupling=0.9, initial_current_1_A=0, initial_current_2_A=0)
        L1_H = positive_electrical_parameter(L1_H, :L1_H)
        L2_H = positive_electrical_parameter(L2_H, :L2_H)
        coupling = finite_electrical_parameter(coupling, :coupling)
        if abs(coupling) >= 1
            throw(ArgumentError("coupling must have magnitude less than 1"))
        end
        initial_current_1_A = finite_electrical_parameter(initial_current_1_A, :initial_current_1_A)
        initial_current_2_A = finite_electrical_parameter(initial_current_2_A, :initial_current_2_A)
        return new(L1_H, L2_H, coupling, initial_current_1_A, initial_current_2_A)
    end
end

port_domains(::MutualInductor) = (Electrical, Electrical, Electrical, Electrical)
component_states(::MutualInductor) = 2
initial_states(component::MutualInductor) = [component.initial_current_1_A, component.initial_current_2_A]

@inline function evaluate!(residual, jacobian, ::MutualInductor, view, point, mode)
    # 전류는 상태이므로 위치량과 내부 미지수에 대한 편미분은 0이다.
    current_1_A = state(point, view, 1)
    current_2_A = state(point, view, 2)
    add_flow!(residual, view, 1, current_1_A)
    add_flow!(residual, view, 2, -current_1_A)
    add_flow!(residual, view, 3, current_2_A)
    add_flow!(residual, view, 4, -current_2_A)
    return nothing
end

@inline function state_derivatives!(dx, component::MutualInductor, view, point, mode)
    voltage_1_V = across_difference(point, view)
    voltage_2_V = across(point, view, 3) - across(point, view, 4)

    # 인덕턴스 행렬의 행렬식으로 두 전류의 시간 미분을 구한다.
    inductance_product_H2 = component.L1_H * component.L2_H
    mutual_inductance_H = component.coupling * sqrt(inductance_product_H2)
    determinant_H2 = inductance_product_H2 - mutual_inductance_H^2
    dx[view.states[1]] = (component.L2_H * voltage_1_V - mutual_inductance_H * voltage_2_V) / determinant_H2
    dx[view.states[2]] = (component.L1_H * voltage_2_V - mutual_inductance_H * voltage_1_V) / determinant_H2
    return nothing
end
