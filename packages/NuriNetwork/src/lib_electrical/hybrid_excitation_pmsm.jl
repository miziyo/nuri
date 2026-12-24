# 작업 312z: Hybrid Excitation PMSM (ee_lib/Electromechanical/Permanent Magnet/Hybrid Excitation PMSM).
#
# 식 출처: PC Simscape (R2026a) 측정 docs/problems/312z-pc-probe.md 3절 (블록 원본은 열지 않음). abc ↔ dq0 변환과 회전자
# 포트 처리는 synchronous_machines_pm.jl의 PMSM과 같다.

"""
    HybridExcitationPMSM(; pole_pairs=6, flux_linkage_Wb=0.09, d_inductance_H=3.1e-3, q_inductance_H=4.5e-3,
        zero_inductance_H=0.6e-3, field_inductance_H=60e-3, mutual_inductance_H=6.7e-3, resistance_Ohm=0.7,
        field_resistance_Ohm=2.85, rotor_angle=:d_axis, inertia_kg_m2=0.01, damping_N_m_s_rad=0,
        initial_d_current_A=0, initial_q_current_A=0, initial_zero_current_A=0, initial_field_current_A=0,
        initial_speed_rad_s=0, initial_angle_rad=0, instrumented=false)

Simscape Hybrid Excitation PMSM (펼친 포트, 상수 인덕턴스)다. 포트 (a, b, c, n, f+, f−, R, C). 상 전류와 계자 전류는 기계로
들어가는 쪽이 양수다. 영구 자석 자속 ψ에 계자 권선 (i_f)을 더한 dq0 식이다. θ_e = N θ_r (+ `rotor_angle=:q_axis`이면 −π/2),
ω = ω_R − ω_C, τ는 R 포트로 들어가는 토크다.

    v_d = R_s i_d + L_d di_d/dt + L_mf di_f/dt − N ω L_q i_q
    v_q = R_s i_q + L_q di_q/dt + N ω (L_d i_d + L_mf i_f + ψ)
    v_0 = R_s i_0 + L_0 di_0/dt
    v_f = R_f i_f + L_f di_f/dt + (3/2) L_mf di_d/dt
    T_e = (3/2) N [i_q (L_d i_d + L_mf i_f + ψ) − i_d L_q i_q]
    J dω/dt = T_e − B ω + τ,   dθ_r/dt = ω

계자 식의 d축 결합에만 3/2가 곱해진다 (PC 측정). d축과 계자 식은 2×2 연립으로 푼다 (행렬식 L_d L_f − (3/2) L_mf² > 0).
상태는 (i_d, i_q, i_0, i_f, ω, θ_r)다. Simscape는 시작 풀이에서 전류 시작값을 정할 수 있다 (hm_free 기록의 i_f(0) = 3.507 A).
여기서는 시작 전류 키워드로 준다. `instrumented=true`이면 출력 (i_d, i_q, i_0, i_f [A], T_e [N·m], θ_r [rad], ω [rad/s])을 낸다.
표 방식, L_s·L_m·M_s 방식, 회전자 감쇠 권선, 철손, 열 포트는 없다.
"""
struct HybridExcitationPMSM <: Component
    pole_pairs::Int
    flux_linkage_Wb::Float64
    d_inductance_H::Float64
    q_inductance_H::Float64
    zero_inductance_H::Float64
    field_inductance_H::Float64
    mutual_inductance_H::Float64
    resistance_Ohm::Float64
    field_resistance_Ohm::Float64
    angle_offset_rad::Float64
    inertia_kg_m2::Float64
    damping_N_m_s_rad::Float64
    initial_states::Vector{Float64}
    instrumented::Bool
end

function HybridExcitationPMSM(; pole_pairs=6, flux_linkage_Wb=0.09, d_inductance_H=3.1e-3, q_inductance_H=4.5e-3,
        zero_inductance_H=0.6e-3, field_inductance_H=60e-3, mutual_inductance_H=6.7e-3, resistance_Ohm=0.7,
        field_resistance_Ohm=2.85, rotor_angle=:d_axis, inertia_kg_m2=0.01, damping_N_m_s_rad=0,
        initial_d_current_A=0, initial_q_current_A=0, initial_zero_current_A=0, initial_field_current_A=0,
        initial_speed_rad_s=0, initial_angle_rad=0, instrumented=false)
    if pole_pairs < 1
        throw(ArgumentError("pole_pairs must be at least 1"))
    end
    if rotor_angle == :d_axis
        offset_rad = 0.0
    elseif rotor_angle == :q_axis
        offset_rad = -pi / 2
    else
        throw(ArgumentError("rotor_angle must be :d_axis or :q_axis"))
    end
    d_H = ee_positive_parameter(d_inductance_H, :d_inductance_H)
    field_H = ee_positive_parameter(field_inductance_H, :field_inductance_H)
    mutual_H = ee_nonnegative_parameter(mutual_inductance_H, :mutual_inductance_H)
    if d_H * field_H - 1.5 * mutual_H^2 <= 0
        throw(ArgumentError("d_inductance_H * field_inductance_H must exceed 1.5 * mutual_inductance_H^2"))
    end
    states = [finite_electrical_parameter(initial_d_current_A, :initial_d_current_A),
        finite_electrical_parameter(initial_q_current_A, :initial_q_current_A),
        finite_electrical_parameter(initial_zero_current_A, :initial_zero_current_A),
        finite_electrical_parameter(initial_field_current_A, :initial_field_current_A),
        finite_electrical_parameter(initial_speed_rad_s, :initial_speed_rad_s),
        finite_electrical_parameter(initial_angle_rad, :initial_angle_rad)]
    return HybridExcitationPMSM(Int(pole_pairs), ee_nonnegative_parameter(flux_linkage_Wb, :flux_linkage_Wb), d_H,
        ee_positive_parameter(q_inductance_H, :q_inductance_H), ee_positive_parameter(zero_inductance_H,
            :zero_inductance_H), field_H, mutual_H, ee_positive_parameter(resistance_Ohm, :resistance_Ohm),
        ee_positive_parameter(field_resistance_Ohm, :field_resistance_Ohm), offset_rad,
        ee_positive_parameter(inertia_kg_m2, :inertia_kg_m2), ee_nonnegative_parameter(damping_N_m_s_rad,
            :damping_N_m_s_rad), states, Bool(instrumented))
end

port_domains(::HybridExcitationPMSM) = (Electrical, Electrical, Electrical, Electrical, Electrical, Electrical,
    MechanicalRotational, MechanicalRotational)
component_states(::HybridExcitationPMSM) = 6
# 내부 미지수: R 포트에서 부품으로 들어가는 토크 τ.
component_internals(::HybridExcitationPMSM) = 1
momentum_states(::HybridExcitationPMSM) = (5,)
initial_states(component::HybridExcitationPMSM) = copy(component.initial_states)
component_outputs(component::HybridExcitationPMSM) = component.instrumented ? 7 : 0
# 상태 미분식의 포트 전압 계수가 회전자각 θ_r (상태)에 따라 바뀐다 (Park 변환).
has_state_dependent_coefficients(::HybridExcitationPMSM) = true

@inline ee_hesm_electrical_angle(component::HybridExcitationPMSM, view, point) =
    component.pole_pairs * state(point, view, 6) + component.angle_offset_rad

# 역 Park 변환 i_k = cos(θ_e − (k − 1)2π/3) i_d − sin(θ_e − (k − 1)2π/3) i_q + i_0 (c상의 −4π/3는 +2π/3와 같다).
@inline function ee_hesm_phase_current(view, point, electrical_rad, k)
    shifted = electrical_rad - (k - 1) * 2pi / 3
    return cos(shifted) * state(point, view, 1) - sin(shifted) * state(point, view, 2) + state(point, view, 3)
end

"""
    hybrid_excitation_torque_N_m(component, d_A, q_A, field_A)

전기 토크 T_e = (3/2) N [i_q (L_d i_d + L_mf i_f + ψ) − i_d L_q i_q] [N·m]다.
"""
function hybrid_excitation_torque_N_m(component::HybridExcitationPMSM, d_A, q_A, field_A)
    d_flux_Wb = component.d_inductance_H * d_A + component.mutual_inductance_H * field_A + component.flux_linkage_Wb
    return 1.5 * component.pole_pairs * (q_A * d_flux_Wb - d_A * component.q_inductance_H * q_A)
end

@inline function evaluate!(residual, jacobian, component::HybridExcitationPMSM, view, point, mode)
    electrical_rad = ee_hesm_electrical_angle(component, view, point)
    for k in 1:3
        add_flow!(residual, view, k, ee_hesm_phase_current(view, point, electrical_rad, k))
    end
    add_flow!(residual, view, 4, -3 * state(point, view, 3))
    # 계자 전류는 f+로 들어가 f−로 나온다.
    add_flow!(residual, view, 5, state(point, view, 4))
    add_flow!(residual, view, 6, -state(point, view, 4))
    return ee_stamp_rotor!(residual, jacobian, view, point, 8, 7, 1, 5)
end

@inline function state_derivatives!(dx, component::HybridExcitationPMSM, view, point, mode)
    electrical_rad = ee_hesm_electrical_angle(component, view, point)
    neutral_V = across(point, view, 4)
    d_V = 0.0
    q_V = 0.0
    zero_V = 0.0
    for k in 1:3
        shifted = electrical_rad - (k - 1) * 2pi / 3
        phase_V = across(point, view, k) - neutral_V
        d_V += (2 / 3) * cos(shifted) * phase_V
        q_V -= (2 / 3) * sin(shifted) * phase_V
        zero_V += phase_V / 3
    end
    field_V = across(point, view, 5) - across(point, view, 6)
    d_A = state(point, view, 1)
    q_A = state(point, view, 2)
    zero_A = state(point, view, 3)
    field_A = state(point, view, 4)
    speed_rad_s = state(point, view, 5)
    electrical_speed = component.pole_pairs * speed_rad_s
    d_H = component.d_inductance_H
    q_H = component.q_inductance_H
    mutual_H = component.mutual_inductance_H
    field_H = component.field_inductance_H
    # d축과 계자 식: [L_d  L_mf; (3/2)L_mf  L_f] [di_d/dt; di_f/dt] = [a_d; a_f].
    d_drive = d_V - component.resistance_Ohm * d_A + electrical_speed * q_H * q_A
    field_drive = field_V - component.field_resistance_Ohm * field_A
    determinant = d_H * field_H - 1.5 * mutual_H^2
    dx[view.states[1]] = (field_H * d_drive - mutual_H * field_drive) / determinant
    dx[view.states[4]] = (d_H * field_drive - 1.5 * mutual_H * d_drive) / determinant
    d_flux_Wb = d_H * d_A + mutual_H * field_A + component.flux_linkage_Wb
    dx[view.states[2]] = (q_V - component.resistance_Ohm * q_A - electrical_speed * d_flux_Wb) / q_H
    dx[view.states[3]] = (zero_V - component.resistance_Ohm * zero_A) / component.zero_inductance_H
    torque_N_m = hybrid_excitation_torque_N_m(component, d_A, q_A, field_A)
    dx[view.states[5]] = ee_rotor_acceleration(torque_N_m, speed_rad_s, internal(point, view, 1),
        component.inertia_kg_m2, component.damping_N_m_s_rad)
    dx[view.states[6]] = speed_rad_s
    return nothing
end

@inline function component_outputs!(y, component::HybridExcitationPMSM, view, point, mode)
    if component.instrumented
        for k in 1:4
            y[view.outputs[k]] = state(point, view, k)
        end
        y[view.outputs[5]] = hybrid_excitation_torque_N_m(component, state(point, view, 1), state(point, view, 2),
            state(point, view, 4))
        y[view.outputs[6]] = state(point, view, 6)
        y[view.outputs[7]] = state(point, view, 5)
    end
    return nothing
end
