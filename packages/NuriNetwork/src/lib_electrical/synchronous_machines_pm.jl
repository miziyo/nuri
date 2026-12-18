# 작업 310b: 3상 동기 기계 (PMSM, Synchronous Reluctance Machine).
#
# 식 출처는 MathWorks 문서 (ee_lib 원본은 암호화 .sscp)다. 두 블록은 같은 dq0 식을 쓰고, Synchronous Reluctance
# Machine은 영구 자석 자속 ψm이 0인 경우다. 상태는 dq0 전류 (i_d, i_q, [i_0]), 회전자 각속도 ω = ω_R − ω_C,
# 회전자 기계각 θ_r다. 내부 미지수 τ는 R 포트에서 부품으로 들어가는 토크다 (C 포트에는 −τ).
#
# Park 변환 (원래의 비직교 형태)은 θ_e = N θ_r + 오프셋에서
#
#     v_d = (2/3) Σ_k cos(θ_e + θ_k) v_k,   v_q = −(2/3) Σ_k sin(θ_e + θ_k) v_k,   v_0 = (1/3) Σ_k v_k
#
# 이고 θ_a = 0, θ_b = −2π/3, θ_c = +2π/3다. 역변환은 i_k = cos(θ_e + θ_k) i_d − sin(θ_e + θ_k) i_q + i_0다.

"""
    EESynchronousMachine

3상 동기 기계 (PMSM, Synchronous Reluctance Machine)의 공통 부품. 생성자는 `PMSM`, `SynchronousReluctanceMachine`다.

dq0 식 (N: 극쌍 수, ω: 회전자 기계 각속도):

    L_d di_d/dt = v_d − R_s i_d + N ω L_q i_q
    L_q di_q/dt = v_q − R_s i_q − N ω (L_d i_d + ψm)
    L_0 di_0/dt = v_0 − R_s i_0
    T_e = (3/2) N [i_q (L_d i_d + ψm) − i_d i_q L_q]
    J dω/dt = T_e − B ω + τ,   dθ_r/dt = ω

권선 방식:
- `:wye` + `zero_sequence=:include`: 포트 (a, b, c, R, C, n). 상 전압 v_k = v_port − v_n이고 n으로 −3 i_0가 들어간다.
- `:wye` + `zero_sequence=:exclude`: 포트 (a, b, c, R, C). i_0 = 0이고 중성점은 떠 있다 (d, q 행은 공통 전압을
  보지 않는다).
- `:delta`: 포트 (a, b, c, R, C). 권선 a는 a→b, b는 b→c, c는 c→a 사이에 있다 (가정). 포트 a로 들어가는 전류는
  i_wa − i_wc다. i_0는 권선 고리를 도는 전류이고 v_0 = 0이다.
"""
struct EESynchronousMachine <: Component
    winding::Symbol
    zero_sequence::Bool
    pole_pairs::Int
    flux_linkage_Wb::Float64
    d_inductance_H::Float64
    q_inductance_H::Float64
    zero_inductance_H::Float64
    resistance_Ohm::Float64
    angle_offset_rad::Float64
    inertia_kg_m2::Float64
    damping_N_m_s_rad::Float64
    initial_states::Vector{Float64}
end

"""
    synchronous_machine_dq_inductances(stator_spec, Ld, Lq, L0, Ls, Lm, Ms; phases=3)

Stator parameterization을 (L_d, L_q, L_0)로 바꾼다. `:dq0`은 값을 그대로 쓰고, `:self_mutual`은
L_d = L_s + M_s + (3/2) L_m, L_q = L_s + M_s − (3/2) L_m, L_0 = L_s − 2 M_s를 쓴다. 셋 다 양수여야 한다.
"""
function synchronous_machine_dq_inductances(stator_spec, Ld, Lq, L0, Ls, Lm, Ms)
    if stator_spec == :dq0
        d_H = Ld
        q_H = Lq
        zero_H = L0
    elseif stator_spec == :self_mutual
        self_H = finite_electrical_parameter(Ls, :self_inductance_H)
        swing_H = finite_electrical_parameter(Lm, :inductance_fluctuation_H)
        mutual_H = finite_electrical_parameter(Ms, :mutual_inductance_H)
        d_H = self_H + mutual_H + 1.5 * swing_H
        q_H = self_H + mutual_H - 1.5 * swing_H
        zero_H = self_H - 2 * mutual_H
    else
        throw(ArgumentError("stator_spec must be :dq0 or :self_mutual"))
    end
    return ee_positive_parameter(d_H, :d_inductance_H), ee_positive_parameter(q_H, :q_inductance_H),
        ee_positive_parameter(zero_H, :zero_inductance_H)
end

function EESynchronousMachine(flux_linkage_Wb, winding, zero_sequence, pole_pairs, stator_spec, d_inductance_H,
        q_inductance_H, zero_inductance_H, self_inductance_H, inductance_fluctuation_H, mutual_inductance_H,
        resistance_Ohm, rotor_angle, inertia_kg_m2, damping_N_m_s_rad, initial_d_current_A, initial_q_current_A,
        initial_zero_current_A, initial_speed_rad_s, initial_angle_rad)
    if winding ∉ (:wye, :delta)
        throw(ArgumentError("winding must be :wye or :delta"))
    end
    if zero_sequence ∉ (:include, :exclude)
        throw(ArgumentError("zero_sequence must be :include or :exclude"))
    end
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
    # 델타 권선은 영상 전류가 고리를 돌므로 i_0 상태를 늘 둔다. Y 권선은 Include일 때만 둔다.
    has_zero = winding == :delta || zero_sequence == :include
    d_H, q_H, zero_H = synchronous_machine_dq_inductances(stator_spec, d_inductance_H, q_inductance_H,
        zero_inductance_H, self_inductance_H, inductance_fluctuation_H, mutual_inductance_H)
    states = [finite_electrical_parameter(initial_d_current_A, :initial_d_current_A),
        finite_electrical_parameter(initial_q_current_A, :initial_q_current_A)]
    if has_zero
        push!(states, finite_electrical_parameter(initial_zero_current_A, :initial_zero_current_A))
    end
    push!(states, finite_electrical_parameter(initial_speed_rad_s, :initial_speed_rad_s))
    push!(states, finite_electrical_parameter(initial_angle_rad, :initial_angle_rad))
    return EESynchronousMachine(winding, has_zero, Int(pole_pairs), ee_nonnegative_parameter(flux_linkage_Wb,
            :flux_linkage_Wb), d_H, q_H, zero_H, ee_positive_parameter(resistance_Ohm, :resistance_Ohm), offset_rad,
        ee_positive_parameter(inertia_kg_m2, :inertia_kg_m2), ee_nonnegative_parameter(damping_N_m_s_rad,
            :damping_N_m_s_rad), states)
end

"""
    PMSM(; winding=:wye, zero_sequence=:include, pole_pairs=6, flux_spec=:flux_linkage, flux_linkage_Wb=0.03,
         torque_constant_N_m_A=0.18, back_emf_constant_V_s_rad=0.18, stator_spec=:dq0, d_inductance_H=2.2e-4,
         q_inductance_H=2.2e-4, zero_inductance_H=1.6e-4, self_inductance_H=2e-4, inductance_fluctuation_H=-2e-5,
         mutual_inductance_H=2e-5, resistance_Ohm=0.013, rotor_angle=:d_axis, inertia_kg_m2=0.01,
         damping_N_m_s_rad=0, initial_d_current_A=0, initial_q_current_A=0, initial_zero_current_A=0,
         initial_speed_rad_s=0, initial_angle_rad=0)

Simscape Electrical PMSM (Constant Ld, Lq and PM)다. 식은 `EESynchronousMachine`을 본다.
자속은 `flux_spec`으로 고른다: `:flux_linkage`는 ψm, `:torque_constant`는 ψm = k_t/N, `:back_emf`는 ψm = k_e/N.
회전자 각 정의 `rotor_angle=:d_axis`는 오프셋 0, `:q_axis`는 −π/2다.
표 (Tabulated) 선택지, 철손, 열 포트, 개방 끝 권선은 없다.
"""
function PMSM(; winding=:wye, zero_sequence=:include, pole_pairs=6, flux_spec=:flux_linkage, flux_linkage_Wb=0.03,
        torque_constant_N_m_A=0.18, back_emf_constant_V_s_rad=0.18, stator_spec=:dq0, d_inductance_H=2.2e-4,
        q_inductance_H=2.2e-4, zero_inductance_H=1.6e-4, self_inductance_H=2e-4, inductance_fluctuation_H=-2e-5,
        mutual_inductance_H=2e-5, resistance_Ohm=0.013, rotor_angle=:d_axis, inertia_kg_m2=0.01,
        damping_N_m_s_rad=0, initial_d_current_A=0, initial_q_current_A=0, initial_zero_current_A=0,
        initial_speed_rad_s=0, initial_angle_rad=0)
    if pole_pairs < 1
        throw(ArgumentError("pole_pairs must be at least 1"))
    end
    if flux_spec == :flux_linkage
        flux_Wb = ee_positive_parameter(flux_linkage_Wb, :flux_linkage_Wb)
    elseif flux_spec == :torque_constant
        flux_Wb = ee_positive_parameter(torque_constant_N_m_A, :torque_constant_N_m_A) / pole_pairs
    elseif flux_spec == :back_emf
        flux_Wb = ee_positive_parameter(back_emf_constant_V_s_rad, :back_emf_constant_V_s_rad) / pole_pairs
    else
        throw(ArgumentError("flux_spec must be :flux_linkage, :torque_constant or :back_emf"))
    end
    return EESynchronousMachine(flux_Wb, winding, zero_sequence, pole_pairs, stator_spec, d_inductance_H,
        q_inductance_H, zero_inductance_H, self_inductance_H, inductance_fluctuation_H, mutual_inductance_H,
        resistance_Ohm, rotor_angle, inertia_kg_m2, damping_N_m_s_rad, initial_d_current_A, initial_q_current_A,
        initial_zero_current_A, initial_speed_rad_s, initial_angle_rad)
end

"""
    SynchronousReluctanceMachine(; winding=:wye, zero_sequence=:include, pole_pairs=6, stator_spec=:dq0,
         d_inductance_H=0.0031, q_inductance_H=0.004, zero_inductance_H=5e-4, self_inductance_H=0.0025,
         inductance_fluctuation_H=-3e-4, mutual_inductance_H=0.001, resistance_Ohm=0.7, rotor_angle=:d_axis,
         inertia_kg_m2=0.01, damping_N_m_s_rad=0, initial_d_current_A=0, initial_q_current_A=0,
         initial_zero_current_A=0, initial_speed_rad_s=0, initial_angle_rad=0)

Simscape Electrical Synchronous Reluctance Machine (Constant Ld and Lq)다. PMSM 식에서 ψm = 0이다:
T_e = (3/2) N i_d i_q (L_d − L_q). 철손 (자화 저항 기본값 ∞ = 손실 없음), 표 선택지, 열 포트는 없다.
"""
function SynchronousReluctanceMachine(; winding=:wye, zero_sequence=:include, pole_pairs=6, stator_spec=:dq0,
        d_inductance_H=0.0031, q_inductance_H=0.004, zero_inductance_H=5e-4, self_inductance_H=0.0025,
        inductance_fluctuation_H=-3e-4, mutual_inductance_H=0.001, resistance_Ohm=0.7, rotor_angle=:d_axis,
        inertia_kg_m2=0.01, damping_N_m_s_rad=0, initial_d_current_A=0, initial_q_current_A=0,
        initial_zero_current_A=0, initial_speed_rad_s=0, initial_angle_rad=0)
    return EESynchronousMachine(0.0, winding, zero_sequence, pole_pairs, stator_spec, d_inductance_H,
        q_inductance_H, zero_inductance_H, self_inductance_H, inductance_fluctuation_H, mutual_inductance_H,
        resistance_Ohm, rotor_angle, inertia_kg_m2, damping_N_m_s_rad, initial_d_current_A, initial_q_current_A,
        initial_zero_current_A, initial_speed_rad_s, initial_angle_rad)
end

function port_domains(component::EESynchronousMachine)
    if component.winding == :wye && component.zero_sequence
        return (Electrical, Electrical, Electrical, MechanicalRotational, MechanicalRotational, Electrical)
    end
    return (Electrical, Electrical, Electrical, MechanicalRotational, MechanicalRotational)
end
component_states(component::EESynchronousMachine) = component.zero_sequence ? 5 : 4
component_internals(::EESynchronousMachine) = 1
ee_machine_speed_state(component::EESynchronousMachine) = component.zero_sequence ? 4 : 3
momentum_states(component::EESynchronousMachine) = (ee_machine_speed_state(component),)
initial_states(component::EESynchronousMachine) = copy(component.initial_states)

@inline function ee_machine_electrical_angle(component::EESynchronousMachine, view, point)
    angle_rad = state(point, view, component_states(component))
    return component.pole_pairs * angle_rad + component.angle_offset_rad
end

@inline function ee_machine_zero_current(component::EESynchronousMachine, view, point)
    if component.zero_sequence
        return state(point, view, 3)
    end
    return 0.0
end

@inline function evaluate!(residual, jacobian, component::EESynchronousMachine, view, point, mode)
    electrical_rad = ee_machine_electrical_angle(component, view, point)
    d_A = state(point, view, 1)
    q_A = state(point, view, 2)
    zero_A = ee_machine_zero_current(component, view, point)
    # 역 Park 변환으로 권선 전류를 구한다.
    winding_a = cos(electrical_rad) * d_A - sin(electrical_rad) * q_A + zero_A
    winding_b = cos(electrical_rad - 2pi / 3) * d_A - sin(electrical_rad - 2pi / 3) * q_A + zero_A
    winding_c = cos(electrical_rad + 2pi / 3) * d_A - sin(electrical_rad + 2pi / 3) * q_A + zero_A
    if component.winding == :delta
        add_flow!(residual, view, 1, winding_a - winding_c)
        add_flow!(residual, view, 2, winding_b - winding_a)
        add_flow!(residual, view, 3, winding_c - winding_b)
    else
        add_flow!(residual, view, 1, winding_a)
        add_flow!(residual, view, 2, winding_b)
        add_flow!(residual, view, 3, winding_c)
        if component.zero_sequence
            add_flow!(residual, view, 6, -3 * zero_A)
        end
    end
    return ee_stamp_rotor!(residual, jacobian, view, point, 5, 4, 1, ee_machine_speed_state(component))
end

# 권선 전압 (v_a, v_b, v_c).
@inline function ee_machine_winding_voltages(component::EESynchronousMachine, view, point)
    port_a = across(point, view, 1)
    port_b = across(point, view, 2)
    port_c = across(point, view, 3)
    if component.winding == :delta
        return port_a - port_b, port_b - port_c, port_c - port_a
    end
    if component.zero_sequence
        neutral_V = across(point, view, 6)
        return port_a - neutral_V, port_b - neutral_V, port_c - neutral_V
    end
    return port_a, port_b, port_c
end

@inline function state_derivatives!(dx, component::EESynchronousMachine, view, point, mode)
    electrical_rad = ee_machine_electrical_angle(component, view, point)
    voltage_a, voltage_b, voltage_c = ee_machine_winding_voltages(component, view, point)
    d_V = (2 / 3) * (cos(electrical_rad) * voltage_a + cos(electrical_rad - 2pi / 3) * voltage_b +
        cos(electrical_rad + 2pi / 3) * voltage_c)
    q_V = -(2 / 3) * (sin(electrical_rad) * voltage_a + sin(electrical_rad - 2pi / 3) * voltage_b +
        sin(electrical_rad + 2pi / 3) * voltage_c)
    d_A = state(point, view, 1)
    q_A = state(point, view, 2)
    speed_index = ee_machine_speed_state(component)
    speed_rad_s = state(point, view, speed_index)
    electrical_speed = component.pole_pairs * speed_rad_s
    d_flux_Wb = component.d_inductance_H * d_A + component.flux_linkage_Wb
    dx[view.states[1]] = (d_V - component.resistance_Ohm * d_A + electrical_speed * component.q_inductance_H * q_A) /
        component.d_inductance_H
    dx[view.states[2]] = (q_V - component.resistance_Ohm * q_A - electrical_speed * d_flux_Wb) /
        component.q_inductance_H
    if component.zero_sequence
        zero_A = state(point, view, 3)
        if component.winding == :delta
            zero_V = 0.0
        else
            zero_V = (voltage_a + voltage_b + voltage_c) / 3
        end
        dx[view.states[3]] = (zero_V - component.resistance_Ohm * zero_A) / component.zero_inductance_H
    end
    torque_N_m = 1.5 * component.pole_pairs * (q_A * d_flux_Wb - d_A * q_A * component.q_inductance_H)
    dx[view.states[speed_index]] = ee_rotor_acceleration(torque_N_m, speed_rad_s, internal(point, view, 1),
        component.inertia_kg_m2, component.damping_N_m_s_rad)
    dx[view.states[speed_index + 1]] = speed_rad_s
    return nothing
end
