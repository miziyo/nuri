# 055b 시제품: Simscape Foundation 전기 블록 5개 (Switch, Variable Resistor, Memristor,
# Mutual Inductor, Thermal Resistor)의 Nuri 부품 정의.
# 식은 Simscape R2026a Foundation 블록의 지배식과 같다 (검수 에이전트가 원본에서 옮겨 적음, 표기는 Nuri식).
# 흐름량 q는 포트에서 부품 안으로 들어가는 쪽이 양이다 (NuriNetwork 규칙).

using NuriNetwork
import NuriNetwork: port_domains, component_states, component_internals, component_inputs, component_guards,
    guard_directions, initial_mode, next_mode, settled_mode, is_linear, initial_states, evaluate!,
    state_derivatives!, guards!, momentum_states
using NuriNetwork: across, internal, state, input, add_flow!, add_equation!, add_jacobian!, port_node,
    stamp_conductance!, stamp_internal_flow!, stamp_across_difference!, evaluate_through_source!,
    across_difference

# ---------------------------------------------------------------- 1. Switch
# 포트 (+, −), 입력 vT. vT > 문턱이면 닫힘: v = R_closed i. 아니면 열림: i = G_open v.
# 두 모드 모두 i = G v 꼴이다 (G = 1/R_closed 또는 G_open). 모드 1 = 닫힘.
struct ElectricalSwitch <: Component
    closed_resistance_Ohm::Float64
    open_conductance_S::Float64
    threshold::Float64
end
ElectricalSwitch(; closed_resistance_Ohm=0.01, open_conductance_S=1e-8, threshold=0.5) =
    ElectricalSwitch(closed_resistance_Ohm, open_conductance_S, threshold)
port_domains(::ElectricalSwitch) = (Electrical, Electrical)
component_inputs(::ElectricalSwitch) = 1
component_guards(::ElectricalSwitch) = 1
guard_directions(::ElectricalSwitch) = (0,)
next_mode(::ElectricalSwitch, mode, guard) = 1 - mode
function settled_mode(c::ElectricalSwitch, view, p, mode)
    return input(p, view, 1) > c.threshold ? 1 : 0
end
@inline function guards!(g, c::ElectricalSwitch, view, p, mode)
    g[view.guards[1]] = input(p, view, 1) - c.threshold
    return nothing
end
@inline function evaluate!(F, J, c::ElectricalSwitch, view, p, mode)
    G = mode == 1 ? 1 / c.closed_resistance_Ohm : c.open_conductance_S
    current = G * across_difference(p, view)
    evaluate_through_source!(F, view, current)
    stamp_conductance!(J, view, 1, 2, G)
    return nothing
end

# ---------------------------------------------------------------- 2. Variable Resistor
# 포트 (+, −), 입력 R. 내부 미지수 i. R > R_min이면 v − R i = 0, 아니면 v − R_min i = 0.
# R = 0도 받도록 전류를 미지수로 둔다. 모드 1 = R > R_min.
struct VariableResistor <: Component
    minimum_resistance_Ohm::Float64
end
VariableResistor(; minimum_resistance_Ohm=0) = VariableResistor(Float64(minimum_resistance_Ohm))
port_domains(::VariableResistor) = (Electrical, Electrical)
component_internals(::VariableResistor) = 1
component_inputs(::VariableResistor) = 1
component_guards(::VariableResistor) = 1
guard_directions(::VariableResistor) = (0,)
is_linear(::VariableResistor) = false
initial_mode(::VariableResistor) = 1
next_mode(::VariableResistor, mode, guard) = 1 - mode
function settled_mode(c::VariableResistor, view, p, mode)
    return input(p, view, 1) > c.minimum_resistance_Ohm ? 1 : 0
end
@inline function guards!(g, c::VariableResistor, view, p, mode)
    g[view.guards[1]] = input(p, view, 1) - c.minimum_resistance_Ohm
    return nothing
end
@inline function evaluate!(F, J, c::VariableResistor, view, p, mode)
    R = mode == 1 ? input(p, view, 1) : c.minimum_resistance_Ohm
    i = internal(p, view, 1)
    evaluate_through_source!(F, view, i)
    stamp_internal_flow!(J, view, 1, 2, 1, 1.0)
    add_equation!(F, view, 1, across_difference(p, view) - R * i)
    stamp_across_difference!(J, view, 1, 1, 2)
    add_jacobian!(J, view.internals[1], view.internals[1], -R)
    return nothing
end

# ---------------------------------------------------------------- 3. Memristor
# 포트 (+, −), 상태 ξ (A 상태 비율), 내부 미지수 i.
# v = i M(ξ), M = ξ R_a + (1 − ξ) R_b.
# dξ/dt = i/Q₀ F_clip, F_clip = (F_g + F_l)/2 + (F_g − F_l)/2 tanh(i/ε₂),
# F_g = 1 − (1 − ξ − √(ξ² + 4ε₁²))^(2p), F_l = 1 − (ξ − √((1 − ξ)² + 4ε₁²))^(2p).
# ε₁ = 1e-4, ε₂ = 1e-6 A (Simscape 내부 값).
struct Memristor <: Component
    resistance_a_Ohm::Float64
    resistance_b_Ohm::Float64
    transition_charge_C::Float64
    initial_fraction::Float64
    window_exponent::Int
end
Memristor(; resistance_a_Ohm=1, resistance_b_Ohm=100, transition_charge_C=1e-2, initial_fraction=0, window_exponent=2) =
    Memristor(resistance_a_Ohm, resistance_b_Ohm, transition_charge_C, initial_fraction, window_exponent)
const MEMRISTOR_EPS1 = 1e-4
const MEMRISTOR_EPS2_A = 1e-6
port_domains(::Memristor) = (Electrical, Electrical)
component_states(::Memristor) = 1
component_internals(::Memristor) = 1
is_linear(::Memristor) = false
initial_states(c::Memristor) = [c.initial_fraction]
memristance(c::Memristor, ξ) = ξ * c.resistance_a_Ohm + (1 - ξ) * c.resistance_b_Ohm
function memristor_window(c::Memristor, ξ, i)
    p2 = 2 * c.window_exponent
    Fg = 1 - (1 - ξ - sqrt(ξ^2 + 4 * MEMRISTOR_EPS1^2))^p2
    Fl = 1 - (ξ - sqrt((1 - ξ)^2 + 4 * MEMRISTOR_EPS1^2))^p2
    s = tanh(i / MEMRISTOR_EPS2_A)
    return (Fg + Fl) / 2 + (Fg - Fl) / 2 * s
end
@inline function evaluate!(F, J, c::Memristor, view, p, mode)
    ξ = state(p, view, 1)
    M = memristance(c, ξ)
    i = internal(p, view, 1)
    evaluate_through_source!(F, view, i)
    stamp_internal_flow!(J, view, 1, 2, 1, 1.0)
    add_equation!(F, view, 1, across_difference(p, view) - M * i)
    stamp_across_difference!(J, view, 1, 1, 2)
    add_jacobian!(J, view.internals[1], view.internals[1], -M)
    return nothing
end
@inline function state_derivatives!(dx, c::Memristor, view, p, mode)
    ξ = state(p, view, 1)
    i = internal(p, view, 1)
    dx[view.states[1]] = i / c.transition_charge_C * memristor_window(c, ξ, i)
    return nothing
end

# ---------------------------------------------------------------- 4. Mutual Inductor
# 포트 (1+, 1−, 2+, 2−), 상태 i₁, i₂ (각 쌍의 + 포트로 들어가는 전류).
# v₁ = L₁ di₁/dt + M di₂/dt, v₂ = M di₁/dt + L₂ di₂/dt, M = k √(L₁L₂), |k| < 1.
struct MutualInductor <: Component
    L1_H::Float64
    L2_H::Float64
    coupling::Float64
    initial_current_1_A::Float64
    initial_current_2_A::Float64
end
MutualInductor(; L1_H=10, L2_H=0.1, coupling=0.9, initial_current_1_A=0, initial_current_2_A=0) =
    MutualInductor(L1_H, L2_H, coupling, initial_current_1_A, initial_current_2_A)
port_domains(::MutualInductor) = (Electrical, Electrical, Electrical, Electrical)
component_states(::MutualInductor) = 2
initial_states(c::MutualInductor) = [c.initial_current_1_A, c.initial_current_2_A]
@inline function evaluate!(F, J, c::MutualInductor, view, p, mode)
    i1 = state(p, view, 1)
    i2 = state(p, view, 2)
    add_flow!(F, view, 1, i1)
    add_flow!(F, view, 2, -i1)
    add_flow!(F, view, 3, i2)
    add_flow!(F, view, 4, -i2)
    return nothing
end
@inline function state_derivatives!(dx, c::MutualInductor, view, p, mode)
    v1 = across(p, view, 1) - across(p, view, 2)
    v2 = across(p, view, 3) - across(p, view, 4)
    M = c.coupling * sqrt(c.L1_H * c.L2_H)
    det = c.L1_H * c.L2_H - M^2
    dx[view.states[1]] = (c.L2_H * v1 - M * v2) / det
    dx[view.states[2]] = (c.L1_H * v2 - M * v1) / det
    return nothing
end

# ---------------------------------------------------------------- 5. Thermal Resistor
# 포트 (+, −, H). 상태 T = T_H [K]. 내부 미지수 i (전류), Q (H에서 들어오는 열유량).
# R = max(R₀(1 + α(T − T₀)), 0), v − R i = 0, mc dT/dt = Q + R i².
# 모드 1 = R_dem > 0, 모드 0 = R = 0.
struct ThermalResistor <: Component
    nominal_resistance_Ohm::Float64
    reference_temperature_K::Float64
    temperature_coefficient_1_K::Float64
    heat_capacity_J_K::Float64
    initial_temperature_K::Float64
end
ThermalResistor(; nominal_resistance_Ohm=1, reference_temperature_K=298.15, temperature_coefficient_1_K=50e-6,
    heat_capacity_J_K=10 * 1e-3, initial_temperature_K=300) =
    ThermalResistor(nominal_resistance_Ohm, reference_temperature_K, temperature_coefficient_1_K,
        heat_capacity_J_K, initial_temperature_K)
port_domains(::ThermalResistor) = (Electrical, Electrical, Thermal)
component_states(::ThermalResistor) = 1
component_internals(::ThermalResistor) = 2
component_guards(::ThermalResistor) = 1
guard_directions(::ThermalResistor) = (0,)
is_linear(::ThermalResistor) = false
momentum_states(::ThermalResistor) = (1,)
initial_mode(::ThermalResistor) = 1
next_mode(::ThermalResistor, mode, guard) = 1 - mode
initial_states(c::ThermalResistor) = [c.initial_temperature_K]
demanded_resistance(c::ThermalResistor, T) =
    c.nominal_resistance_Ohm * (1 + c.temperature_coefficient_1_K * (T - c.reference_temperature_K))
function settled_mode(c::ThermalResistor, view, p, mode)
    return demanded_resistance(c, state(p, view, 1)) > 0 ? 1 : 0
end
@inline function guards!(g, c::ThermalResistor, view, p, mode)
    g[view.guards[1]] = demanded_resistance(c, state(p, view, 1))
    return nothing
end
@inline function evaluate!(F, J, c::ThermalResistor, view, p, mode)
    T = state(p, view, 1)
    R = mode == 1 ? demanded_resistance(c, T) : 0.0
    i = internal(p, view, 1)
    Q = internal(p, view, 2)
    # 전기: + 포트로 i가 들어가 − 포트로 나간다.
    evaluate_through_source!(F, view, i)
    stamp_internal_flow!(J, view, 1, 2, 1, 1.0)
    add_equation!(F, view, 1, across_difference(p, view) - R * i)
    stamp_across_difference!(J, view, 1, 1, 2)
    add_jacobian!(J, view.internals[1], view.internals[1], -R)
    # 열: H로 Q가 들어간다. 식 T_H − T = 0.
    add_flow!(F, view, 3, Q)
    add_jacobian!(J, port_node(view, 3), view.internals[2], 1.0)
    add_equation!(F, view, 2, across(p, view, 3) - T)
    add_jacobian!(J, view.internals[2], port_node(view, 3), 1.0)
    return nothing
end
@inline function state_derivatives!(dx, c::ThermalResistor, view, p, mode)
    T = state(p, view, 1)
    R = mode == 1 ? demanded_resistance(c, T) : 0.0
    i = internal(p, view, 1)
    Q = internal(p, view, 2)
    dx[view.states[1]] = (Q + R * i^2) / c.heat_capacity_J_K
    return nothing
end
