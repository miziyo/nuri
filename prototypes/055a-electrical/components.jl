# 055a 시제품: Simscape Foundation 전기 블록 12개 (선형·정적)의 Nuri 부품 정의.
# 식은 Simscape R2026a Foundation 블록의 지배식과 같다 (검수 에이전트가 원본에서 옮겨 적음, 표기는 Nuri식).
# 흐름량 q는 포트에서 부품 안으로 들어가는 쪽이 양이다 (NuriNetwork 규칙).

using NuriNetwork
import NuriNetwork: port_domains, component_states, component_internals, initial_states, evaluate!,
    state_derivatives!
using NuriNetwork: across, internal, state, add_flow!, add_equation!, add_jacobian!, port_node,
    evaluate_across_store!

# 포트 a의 절점 보존식 행과 포트 b의 위치량 열에 value를 더한다.
@inline function stamp_port!(J, view, row_port, column_port, value)
    add_jacobian!(J, port_node(view, row_port), port_node(view, column_port), value)
    return nothing
end

# 포트 a의 보존식 행과 내부 미지수 k의 열.
@inline function stamp_port_internal!(J, view, row_port, k, value)
    add_jacobian!(J, port_node(view, row_port), view.internals[k], value)
    return nothing
end

# 내부 식 k의 행과 포트 b의 위치량 열.
@inline function stamp_equation_port!(J, view, k, column_port, value)
    add_jacobian!(J, view.internals[k], port_node(view, column_port), value)
    return nothing
end

@inline function stamp_equation_internal!(J, view, k, column_k, value)
    add_jacobian!(J, view.internals[k], view.internals[column_k], value)
    return nothing
end

# ---------------------------------------------------------------- 1. Floating Reference
# 포트 하나 (n). 절대 기준으로 가는 전류 i = C dv/dt + G v, v = e_n. 상태 v.
struct FloatingReference <: Component
    capacitance_F::Float64
    parasitic_conductance_S::Float64
end
FloatingReference(; capacitance_F=1e-6, parasitic_conductance_S=0) =
    FloatingReference(capacitance_F, parasitic_conductance_S)
port_domains(::FloatingReference) = (Electrical,)
component_states(::FloatingReference) = 1
component_internals(::FloatingReference) = 1
initial_states(::FloatingReference) = [0.0]
@inline function evaluate!(F, J, ::FloatingReference, view, p, mode)
    return evaluate_across_store!(F, J, view, p, 0.0)
end
@inline function state_derivatives!(dx, c::FloatingReference, view, p, mode)
    current_A = internal(p, view, 1)
    voltage_V = state(p, view, 1)
    dx[view.states[1]] = (current_A - c.parasitic_conductance_S * voltage_V) / c.capacitance_F
    return nothing
end

# ---------------------------------------------------------------- 2. Gyrator
# 포트 (p1, n1, p2, n2). i1 = G v2, i2 = −G v1. iₖ는 pₖ에서 부품 안으로 들어가는 전류.
struct Gyrator <: Component
    conductance_S::Float64
end
Gyrator(; conductance_S=1) = Gyrator(conductance_S)
port_domains(::Gyrator) = (Electrical, Electrical, Electrical, Electrical)
@inline function evaluate!(F, J, c::Gyrator, view, p, mode)
    G = c.conductance_S
    v1 = across(p, view, 1) - across(p, view, 2)
    v2 = across(p, view, 3) - across(p, view, 4)
    i1 = G * v2
    i2 = -G * v1
    add_flow!(F, view, 1, i1)
    add_flow!(F, view, 2, -i1)
    add_flow!(F, view, 3, i2)
    add_flow!(F, view, 4, -i2)
    # ∂i1/∂(e3, e4) = (G, −G), ∂i2/∂(e1, e2) = (−G, G)
    stamp_port!(J, view, 1, 3, G)
    stamp_port!(J, view, 1, 4, -G)
    stamp_port!(J, view, 2, 3, -G)
    stamp_port!(J, view, 2, 4, G)
    stamp_port!(J, view, 3, 1, -G)
    stamp_port!(J, view, 3, 2, G)
    stamp_port!(J, view, 4, 1, G)
    stamp_port!(J, view, 4, 2, -G)
    return nothing
end

# ---------------------------------------------------------------- 3. 두 단자쌍 이상 결합 (변압기, 변환기)
# 포트 (a+, a−, b+, b−). 내부 미지수 i_a (a+에서 들어가는 흐름량).
# 식: e_a+ − e_a− − K (e_b+ − e_b−) = 0, 흐름량 q_b+ = −K i_a, q_b− = +K i_a.
@inline function evaluate_ideal_coupling!(F, J, view, p, K)
    ia = internal(p, view, 1)
    add_flow!(F, view, 1, ia)
    add_flow!(F, view, 2, -ia)
    add_flow!(F, view, 3, -K * ia)
    add_flow!(F, view, 4, K * ia)
    stamp_port_internal!(J, view, 1, 1, 1.0)
    stamp_port_internal!(J, view, 2, 1, -1.0)
    stamp_port_internal!(J, view, 3, 1, -K)
    stamp_port_internal!(J, view, 4, 1, K)
    va = across(p, view, 1) - across(p, view, 2)
    vb = across(p, view, 3) - across(p, view, 4)
    add_equation!(F, view, 1, va - K * vb)
    stamp_equation_port!(J, view, 1, 1, 1.0)
    stamp_equation_port!(J, view, 1, 2, -1.0)
    stamp_equation_port!(J, view, 1, 3, -K)
    stamp_equation_port!(J, view, 1, 4, K)
    return nothing
end

# Ideal Transformer: v1 = n v2, i2 = −n i1.
struct IdealTransformer <: Component
    winding_ratio::Float64
end
IdealTransformer(; winding_ratio=1) = IdealTransformer(winding_ratio)
port_domains(::IdealTransformer) = (Electrical, Electrical, Electrical, Electrical)
component_internals(::IdealTransformer) = 1
evaluate!(F, J, c::IdealTransformer, view, p, mode) = evaluate_ideal_coupling!(F, J, view, p, c.winding_ratio)

# Rotational Electromechanical Converter: 포트 (+, −, R, C). v = K (ω_R − ω_C), τ (R → C) = −K i.
struct RotationalElectromechanicalConverter <: Component
    constant_V_s_rad::Float64
end
RotationalElectromechanicalConverter(; constant_V_s_rad=0.1) = RotationalElectromechanicalConverter(constant_V_s_rad)
port_domains(::RotationalElectromechanicalConverter) = (Electrical, Electrical, MechanicalRotational, MechanicalRotational)
component_internals(::RotationalElectromechanicalConverter) = 1
evaluate!(F, J, c::RotationalElectromechanicalConverter, view, p, mode) =
    evaluate_ideal_coupling!(F, J, view, p, c.constant_V_s_rad)

# Translational Electromechanical Converter: v = K (v_R − v_C), f (R → C) = −K i.
struct TranslationalElectromechanicalConverter <: Component
    constant_V_s_m::Float64
end
TranslationalElectromechanicalConverter(; constant_V_s_m=0.1) = TranslationalElectromechanicalConverter(constant_V_s_m)
port_domains(::TranslationalElectromechanicalConverter) =
    (Electrical, Electrical, MechanicalTranslational, MechanicalTranslational)
component_internals(::TranslationalElectromechanicalConverter) = 1
evaluate!(F, J, c::TranslationalElectromechanicalConverter, view, p, mode) =
    evaluate_ideal_coupling!(F, J, view, p, c.constant_V_s_m)

# ---------------------------------------------------------------- 4. Infinite Resistance, Open Circuit
struct InfiniteResistance <: Component end
port_domains(::InfiniteResistance) = (Electrical, Electrical)
evaluate!(F, J, ::InfiniteResistance, view, p, mode) = nothing

struct OpenCircuit <: Component end
port_domains(::OpenCircuit) = (Electrical,)
evaluate!(F, J, ::OpenCircuit, view, p, mode) = nothing

# ---------------------------------------------------------------- 5. Op-Amp (이상 연산 증폭기)
# 포트 (+, −, out). 입력 전류 0, e₊ − e₋ = 0. 출력 전류 i_out은 out에서 절대 기준으로 흐르는 내부 미지수.
struct OpAmp <: Component end
port_domains(::OpAmp) = (Electrical, Electrical, Electrical)
component_internals(::OpAmp) = 1
@inline function evaluate!(F, J, ::OpAmp, view, p, mode)
    output_current_A = internal(p, view, 1)
    add_flow!(F, view, 3, output_current_A)
    stamp_port_internal!(J, view, 3, 1, 1.0)
    add_equation!(F, view, 1, across(p, view, 1) - across(p, view, 2))
    stamp_equation_port!(J, view, 1, 1, 1.0)
    stamp_equation_port!(J, view, 1, 2, -1.0)
    return nothing
end

# ---------------------------------------------------------------- 6. 제어 원천 네 개, 포트 (in+, in−, out+, out−)
# 전류 출력 (VCCS, CCCS): out+는 Simscape head (전류가 나오는 쪽), out−는 tail.
# 출력 전류 i₂는 tail에서 head로 부품 안을 흐른다: q_out+ = −i₂, q_out− = +i₂.

# VCVS: i1 = 0, v2 = K v1. 내부 미지수 i2 (out+에서 들어가는 전류).
struct VoltageControlledVoltageSource <: Component
    gain::Float64
end
VoltageControlledVoltageSource(; gain=1) = VoltageControlledVoltageSource(gain)
port_domains(::VoltageControlledVoltageSource) = (Electrical, Electrical, Electrical, Electrical)
component_internals(::VoltageControlledVoltageSource) = 1
@inline function evaluate!(F, J, c::VoltageControlledVoltageSource, view, p, mode)
    K = c.gain
    i2 = internal(p, view, 1)
    add_flow!(F, view, 3, i2)
    add_flow!(F, view, 4, -i2)
    stamp_port_internal!(J, view, 3, 1, 1.0)
    stamp_port_internal!(J, view, 4, 1, -1.0)
    v1 = across(p, view, 1) - across(p, view, 2)
    v2 = across(p, view, 3) - across(p, view, 4)
    add_equation!(F, view, 1, v2 - K * v1)
    stamp_equation_port!(J, view, 1, 3, 1.0)
    stamp_equation_port!(J, view, 1, 4, -1.0)
    stamp_equation_port!(J, view, 1, 1, -K)
    stamp_equation_port!(J, view, 1, 2, K)
    return nothing
end

# VCCS: i1 = 0, i2 = K v1.
struct VoltageControlledCurrentSource <: Component
    transconductance_S::Float64
end
VoltageControlledCurrentSource(; transconductance_S=1) = VoltageControlledCurrentSource(transconductance_S)
port_domains(::VoltageControlledCurrentSource) = (Electrical, Electrical, Electrical, Electrical)
@inline function evaluate!(F, J, c::VoltageControlledCurrentSource, view, p, mode)
    K = c.transconductance_S
    v1 = across(p, view, 1) - across(p, view, 2)
    i2 = K * v1
    add_flow!(F, view, 3, -i2)
    add_flow!(F, view, 4, i2)
    stamp_port!(J, view, 3, 1, -K)
    stamp_port!(J, view, 3, 2, K)
    stamp_port!(J, view, 4, 1, K)
    stamp_port!(J, view, 4, 2, -K)
    return nothing
end

# CCVS: v1 = 0, v2 = K i1. 내부 미지수 i1 (in+에서 들어감), i2 (out+에서 들어감).
struct CurrentControlledVoltageSource <: Component
    transresistance_Ohm::Float64
end
CurrentControlledVoltageSource(; transresistance_Ohm=1) = CurrentControlledVoltageSource(transresistance_Ohm)
port_domains(::CurrentControlledVoltageSource) = (Electrical, Electrical, Electrical, Electrical)
component_internals(::CurrentControlledVoltageSource) = 2
@inline function evaluate!(F, J, c::CurrentControlledVoltageSource, view, p, mode)
    K = c.transresistance_Ohm
    i1 = internal(p, view, 1)
    i2 = internal(p, view, 2)
    add_flow!(F, view, 1, i1)
    add_flow!(F, view, 2, -i1)
    add_flow!(F, view, 3, i2)
    add_flow!(F, view, 4, -i2)
    stamp_port_internal!(J, view, 1, 1, 1.0)
    stamp_port_internal!(J, view, 2, 1, -1.0)
    stamp_port_internal!(J, view, 3, 2, 1.0)
    stamp_port_internal!(J, view, 4, 2, -1.0)
    v1 = across(p, view, 1) - across(p, view, 2)
    v2 = across(p, view, 3) - across(p, view, 4)
    add_equation!(F, view, 1, v1)
    stamp_equation_port!(J, view, 1, 1, 1.0)
    stamp_equation_port!(J, view, 1, 2, -1.0)
    add_equation!(F, view, 2, v2 - K * i1)
    stamp_equation_port!(J, view, 2, 3, 1.0)
    stamp_equation_port!(J, view, 2, 4, -1.0)
    stamp_equation_internal!(J, view, 2, 1, -K)
    return nothing
end

# CCCS: v1 = 0, i2 = K i1. 내부 미지수 i1.
struct CurrentControlledCurrentSource <: Component
    gain::Float64
end
CurrentControlledCurrentSource(; gain=1) = CurrentControlledCurrentSource(gain)
port_domains(::CurrentControlledCurrentSource) = (Electrical, Electrical, Electrical, Electrical)
component_internals(::CurrentControlledCurrentSource) = 1
@inline function evaluate!(F, J, c::CurrentControlledCurrentSource, view, p, mode)
    K = c.gain
    i1 = internal(p, view, 1)
    add_flow!(F, view, 1, i1)
    add_flow!(F, view, 2, -i1)
    add_flow!(F, view, 3, -K * i1)
    add_flow!(F, view, 4, K * i1)
    stamp_port_internal!(J, view, 1, 1, 1.0)
    stamp_port_internal!(J, view, 2, 1, -1.0)
    stamp_port_internal!(J, view, 3, 1, -K)
    stamp_port_internal!(J, view, 4, 1, K)
    v1 = across(p, view, 1) - across(p, view, 2)
    add_equation!(F, view, 1, v1)
    stamp_equation_port!(J, view, 1, 1, 1.0)
    stamp_equation_port!(J, view, 1, 2, -1.0)
    return nothing
end
