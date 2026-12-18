# 작업 306a: Simscape Electrical Mutual Inductor (직렬 저항·병렬 컨덕턴스 포함)와 Three-Winding Mutual Inductor.
# 식 출처: MathWorks 문서. 공차, 동작 한계, 고장 선택지는 없다.

"""
    EEMutualInductor

Simscape Electrical Mutual Inductor 합성 부품이다. 바깥 포트 (1+, 1−, 2+, 2−). 하위 부품:

    r1 (1+, a1), r2 (2+, a2)                      직렬 저항, 0이면 없다
    inductor = Foundation `MutualInductor` (a1, 1−, a2, 2−)
    g1 (1+, 1−), g2 (2+, 2−)                      병렬 컨덕턴스 (저항 1/G), 0이면 없다

따라서 v₁ = L₁ di_L1/dt + M di_L2/dt + R₁ i_L1, i_L1 = i₁ − G₁ v₁ (2차 쪽도 같다), M = k √(L₁L₂)다.
`EEMutualInductor(; ...)`로 만든다.
"""
struct EEMutualInductor <: CompositeComponent
    inductor::MutualInductor
    primary_resistance_Ohm::Float64
    secondary_resistance_Ohm::Float64
    primary_conductance_S::Float64
    secondary_conductance_S::Float64
end

"""
    EEMutualInductor(; L1_H=10, L2_H=0.1, coupling=0.9, series_resistance_Ohm=(0.001, 0.001),
                     parallel_conductance_S=(1e-9, 1e-9), initial_current_1_A=0, initial_current_2_A=0)

직렬 저항 [R₁ R₂]와 병렬 컨덕턴스 [G₁ G₂]가 있는 결합 인덕터다. 처음 값은 권선 인덕터 전류 i_L1, i_L2다.
"""
function EEMutualInductor(; L1_H=10, L2_H=0.1, coupling=0.9, series_resistance_Ohm=(0.001, 0.001),
                          parallel_conductance_S=(1e-9, 1e-9), initial_current_1_A=0, initial_current_2_A=0)
    if length(series_resistance_Ohm) != 2 || length(parallel_conductance_S) != 2
        throw(ArgumentError("series_resistance_Ohm and parallel_conductance_S need two values"))
    end
    inductor = MutualInductor(; L1_H, L2_H, coupling, initial_current_1_A, initial_current_2_A)
    return EEMutualInductor(inductor, ee_nonnegative_parameter(series_resistance_Ohm[1], :series_resistance_Ohm),
        ee_nonnegative_parameter(series_resistance_Ohm[2], :series_resistance_Ohm),
        ee_nonnegative_parameter(parallel_conductance_S[1], :parallel_conductance_S),
        ee_nonnegative_parameter(parallel_conductance_S[2], :parallel_conductance_S))
end

composite_port_domains(::EEMutualInductor) = (Electrical, Electrical, Electrical, Electrical)

# 병렬 컨덕턴스 G > 0을 저항 1/G로 붙인다.
function ee_parallel_conductance!(parts, suffix, node_a, node_b, conductance_S)
    if conductance_S > 0
        push!(parts, (suffix, Resistor(; resistance_Ohm=1 / conductance_S), (node_a, node_b)))
    end
    return nothing
end

function composite_parts(composite::EEMutualInductor)
    parts = Tuple{String, Component, Tuple}[]
    primary = ee_terminal_node!(parts, "r1", 1, "a1", composite.primary_resistance_Ohm)
    secondary = ee_terminal_node!(parts, "r2", 3, "a2", composite.secondary_resistance_Ohm)
    push!(parts, ("inductor", composite.inductor, (primary, 2, secondary, 4)))
    ee_parallel_conductance!(parts, "g1", 1, 2, composite.primary_conductance_S)
    ee_parallel_conductance!(parts, "g2", 3, 4, composite.secondary_conductance_S)
    return parts
end

"""
    ThreeWindingMutualInductor(; inductances_H=(1e-3, 1e-3, 1e-3), couplings=(0.9, 0.9, 0.9),
                               initial_currents_A=(0, 0, 0))

Simscape Three-Winding Mutual Inductor다. 포트 (1+, 1−, 2+, 2−, 3+, 3−), 상태는 각 + 포트로 들어가는 권선 전류 I₁, I₂, I₃다.

    [V₁ V₂ V₃]ᵀ = 𝐋 d[I₁ I₂ I₃]ᵀ/dt,   𝐋 = [L₁ M₁₂ M₁₃; M₁₂ L₂ M₂₃; M₁₃ M₂₃ L₃],   M_ij = K_ij √(L_i L_j)

결합 계수는 (K₁₂, K₁₃, K₂₃) 순서이고 𝐋은 양의 정부호여야 한다 (수동 소자 조건, 아니면 오류).
"""
struct ThreeWindingMutualInductor <: Component
    inverse_inductance_1_H::NTuple{9, Float64}
    initial_currents_A::NTuple{3, Float64}
end

function ThreeWindingMutualInductor(; inductances_H=(1e-3, 1e-3, 1e-3), couplings=(0.9, 0.9, 0.9),
                                    initial_currents_A=(0, 0, 0))
    if length(inductances_H) != 3 || length(couplings) != 3 || length(initial_currents_A) != 3
        throw(ArgumentError("inductances_H, couplings and initial_currents_A need three values"))
    end
    L1 = positive_electrical_parameter(inductances_H[1], :inductances_H)
    L2 = positive_electrical_parameter(inductances_H[2], :inductances_H)
    L3 = positive_electrical_parameter(inductances_H[3], :inductances_H)
    for coupling in couplings
        if abs(finite_electrical_parameter(coupling, :couplings)) > 1
            throw(ArgumentError("couplings must lie in [-1, 1]"))
        end
    end
    M12 = couplings[1] * sqrt(L1 * L2)
    M13 = couplings[2] * sqrt(L1 * L3)
    M23 = couplings[3] * sqrt(L2 * L3)
    # 양의 정부호: 앞쪽 주 소행렬식이 모두 양수 (Sylvester 판정).
    minor_2 = L1 * L2 - M12^2
    determinant = L1 * (L2 * L3 - M23^2) - M12 * (M12 * L3 - M23 * M13) + M13 * (M12 * M23 - L2 * M13)
    if minor_2 <= 0 || determinant <= 0
        throw(ArgumentError("inductance matrix must be positive definite (passive device)"))
    end
    # 대칭 행렬의 역행렬 = 여인수 행렬 / 행렬식.
    inverse_11 = (L2 * L3 - M23^2) / determinant
    inverse_22 = (L1 * L3 - M13^2) / determinant
    inverse_33 = minor_2 / determinant
    inverse_12 = (M13 * M23 - M12 * L3) / determinant
    inverse_13 = (M12 * M23 - M13 * L2) / determinant
    inverse_23 = (M12 * M13 - L1 * M23) / determinant
    inverse = (inverse_11, inverse_12, inverse_13, inverse_12, inverse_22, inverse_23, inverse_13, inverse_23,
        inverse_33)
    currents = (finite_electrical_parameter(initial_currents_A[1], :initial_currents_A),
        finite_electrical_parameter(initial_currents_A[2], :initial_currents_A),
        finite_electrical_parameter(initial_currents_A[3], :initial_currents_A))
    return ThreeWindingMutualInductor(inverse, currents)
end

port_domains(::ThreeWindingMutualInductor) = ntuple(_ -> Electrical, 6)
component_states(::ThreeWindingMutualInductor) = 3
initial_states(component::ThreeWindingMutualInductor) = collect(component.initial_currents_A)

@inline function evaluate!(residual, jacobian, ::ThreeWindingMutualInductor, view, point, mode)
    # 전류는 상태라서 위치량 편미분이 없다.
    for winding in 1:3
        current_A = state(point, view, winding)
        add_flow!(residual, view, 2 * winding - 1, current_A)
        add_flow!(residual, view, 2 * winding, -current_A)
    end
    return nothing
end

@inline function state_derivatives!(dx, component::ThreeWindingMutualInductor, view, point, mode)
    voltage_1_V = across(point, view, 1) - across(point, view, 2)
    voltage_2_V = across(point, view, 3) - across(point, view, 4)
    voltage_3_V = across(point, view, 5) - across(point, view, 6)
    # dI/dt = 𝐋⁻¹ V (열 우선 저장).
    inverse = component.inverse_inductance_1_H
    for row in 1:3
        dx[view.states[row]] = inverse[row] * voltage_1_V + inverse[row + 3] * voltage_2_V +
            inverse[row + 6] * voltage_3_V
    end
    return nothing
end
