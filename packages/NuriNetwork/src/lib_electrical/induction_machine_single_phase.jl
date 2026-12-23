# 작업 312b: Simscape Electrical Induction Machine (Single-Phase).
#
# 식 출처는 MathWorks 문서 (ee_lib 원본은 암호화 .sscp)다. 고정자 좌표 (q축 = 주 권선, d축 = 보조 권선) SI 식이고
# 회전자 값은 주 권선으로 환산했다 (권수비 a = 보조/주).

"""
    InductionMachineSinglePhase(; winding_type=:split_phase, frequency_Hz=60, pole_pairs=2, main_resistance_Ohm=1.818,
        main_leakage_H=0.0067, rotor_resistance_Ohm=3.708, rotor_leakage_H=0.005, magnetizing_H=0.1595,
        auxiliary_resistance_Ohm=6.426, auxiliary_leakage_H=0.0077, turns_ratio=1.1, start_resistance_Ohm=3,
        start_capacitance_F=1.8e-4, run_resistance_Ohm=9, run_capacitance_F=1.5e-5, switching_speed_fraction=0.8,
        inertia_kg_m2=0.01, damping_N_m_s_rad=0, initial_speed_rad_s=0, zero_crossing_switch=true)

Simscape Electrical Induction Machine (Single-Phase)다. 상태는 자속 ψ_qs, ψ_ds, ψ'_qr, ψ'_dr, (보조 가지 용량 전압 v_C),
회전자 기계 각속도 ω_m. ω_r = p ω_m (p: 극쌍 수):

    v_qs = R_as i_qs + dψ_qs/dt,   v_ds = R_bs i_ds + dψ_ds/dt
    0 = R'_ar i'_qr + dψ'_qr/dt − ω_r ψ'_dr/a,   0 = a² R'_ar i'_dr + dψ'_dr/dt + a ω_r ψ'_qr
    ψ_qs = (L_las + L_ms) i_qs + L_ms i'_qr,   ψ'_qr = (L'_lar + L_ms) i'_qr + L_ms i_qs
    ψ_ds = (L_lbs + a² L_ms) i_ds + a² L_ms i'_dr,   ψ'_dr = a² (L'_lar + L_ms) i'_dr + a² L_ms i_ds
    T = p (a ψ'_qr i'_dr − ψ'_dr i'_qr/a),   J dω_m/dt = T − B ω_m + τ

`winding_type` (Simscape Type; 케이스 파일의 type 칸과 겹치지 않게 이름을 바꿨다):
- `:main_auxiliary`: 포트 (a1, a2, b1, b2, R, C). 두 권선 전압 v_qs = v_a1 − v_a2, v_ds = v_b1 − v_b2.
- `:split_phase`, `:capacitor_start`, `:capacitor_start_run`: 포트 (a1, a2, R, C). 보조 권선은 직렬 가지
  (분상: 없음, 기동 용량: R_s + C_s)를 거쳐 주 권선과 병렬이다. ω_m이 동기 속도 2π f/p의 `switching_speed_fraction`
  배를 넘으면 전환을 준비하고, 그 뒤 분상은 보조 권선 고정자 자속 ψ_ds가, 기동·운전 용량은 보조 전류 i_ds가
  0을 지날 때 기동 가지가 끊긴다 (다시 붙지 않음; Simscape, docs/problems/173 29번). `zero_crossing_switch=false`면
  예전처럼 속도가 문턱을 넘는 순간 끊긴다. 끊기면 분상·기동 용량은 i_ds = 0, 기동·운전 용량은 R_r + C_r 가지로
  바뀐다. 가지 식 v_ds = v_a1 − v_a2 − R_x i_ds − v_C, dv_C/dt = i_ds/C_x. 이 회로와 전환 규칙은 문서 그림에서 읽은
  가정이다 (PC 확인 대기).
Per-unit 매개변수, 열 포트, pu 출력은 없다.
"""
struct InductionMachineSinglePhase <: Component
    winding_type::Symbol
    pole_pairs::Int
    main_resistance_Ohm::Float64
    auxiliary_resistance_Ohm::Float64
    rotor_resistance_Ohm::Float64
    turns_ratio::Float64
    # q축 [ψ_qs; ψ'_qr] → [i_qs; i'_qr], d축 [ψ_ds; ψ'_dr] → [i_ds; i'_dr] 역행렬.
    inverse_q::Matrix{Float64}
    inverse_d::Matrix{Float64}
    # d축 i_ds = 0일 때 i'_dr = ψ'_dr/(a² (L'_lar + L_ms)).
    rotor_d_self_H::Float64
    start_resistance_Ohm::Float64
    start_capacitance_F::Float64
    run_resistance_Ohm::Float64
    run_capacitance_F::Float64
    switching_speed_rad_s::Float64
    zero_crossing_switch::Bool
    inertia_kg_m2::Float64
    damping_N_m_s_rad::Float64
    initial_states::Vector{Float64}
end

function InductionMachineSinglePhase(; winding_type=:split_phase, frequency_Hz=60, pole_pairs=2, main_resistance_Ohm=1.818,
        main_leakage_H=0.0067, rotor_resistance_Ohm=3.708, rotor_leakage_H=0.005, magnetizing_H=0.1595,
        auxiliary_resistance_Ohm=6.426, auxiliary_leakage_H=0.0077, turns_ratio=1.1, start_resistance_Ohm=3,
        start_capacitance_F=1.8e-4, run_resistance_Ohm=9, run_capacitance_F=1.5e-5, switching_speed_fraction=0.8,
        inertia_kg_m2=0.01, damping_N_m_s_rad=0, initial_speed_rad_s=0, zero_crossing_switch=true)
    if winding_type ∉ (:split_phase, :capacitor_start, :capacitor_start_run, :main_auxiliary)
        throw(ArgumentError("winding_type must be :split_phase, :capacitor_start, :capacitor_start_run or :main_auxiliary"))
    end
    if pole_pairs < 1
        throw(ArgumentError("pole_pairs must be at least 1"))
    end
    ratio = ee_positive_parameter(turns_ratio, :turns_ratio)
    mutual_H = ee_positive_parameter(magnetizing_H, :magnetizing_H)
    rotor_self_H = ee_positive_parameter(rotor_leakage_H, :rotor_leakage_H) + mutual_H
    q_matrix = [ee_positive_parameter(main_leakage_H, :main_leakage_H) + mutual_H mutual_H; mutual_H rotor_self_H]
    auxiliary_self_H = ee_positive_parameter(auxiliary_leakage_H, :auxiliary_leakage_H) + ratio^2 * mutual_H
    d_matrix = [auxiliary_self_H ratio^2 * mutual_H; ratio^2 * mutual_H ratio^2 * rotor_self_H]
    synchronous_rad_s = 2pi * ee_positive_parameter(frequency_Hz, :frequency_Hz) / pole_pairs
    states = zeros(4)
    if winding_type ∈ (:capacitor_start, :capacitor_start_run)
        push!(states, 0.0)
    end
    push!(states, finite_electrical_parameter(initial_speed_rad_s, :initial_speed_rad_s))
    return InductionMachineSinglePhase(winding_type, Int(pole_pairs), ee_positive_parameter(main_resistance_Ohm,
            :main_resistance_Ohm), ee_positive_parameter(auxiliary_resistance_Ohm, :auxiliary_resistance_Ohm),
        ee_positive_parameter(rotor_resistance_Ohm, :rotor_resistance_Ohm), ratio, inv(q_matrix), inv(d_matrix),
        ratio^2 * rotor_self_H, ee_nonnegative_parameter(start_resistance_Ohm, :start_resistance_Ohm),
        ee_positive_parameter(start_capacitance_F, :start_capacitance_F),
        ee_nonnegative_parameter(run_resistance_Ohm, :run_resistance_Ohm),
        ee_positive_parameter(run_capacitance_F, :run_capacitance_F),
        ee_positive_parameter(switching_speed_fraction, :switching_speed_fraction) * synchronous_rad_s,
        Bool(zero_crossing_switch), ee_positive_parameter(inertia_kg_m2, :inertia_kg_m2), ee_nonnegative_parameter(damping_N_m_s_rad,
            :damping_N_m_s_rad), states)
end

ee_single_phase_auxiliary_ports(component::InductionMachineSinglePhase) = component.winding_type == :main_auxiliary
ee_single_phase_rotor_port(component::InductionMachineSinglePhase) =
    ee_single_phase_auxiliary_ports(component) ? 5 : 3
ee_single_phase_has_capacitor(component::InductionMachineSinglePhase) =
    component.winding_type ∈ (:capacitor_start, :capacitor_start_run)

function port_domains(component::InductionMachineSinglePhase)
    rotor = (MechanicalRotational, MechanicalRotational)
    if ee_single_phase_auxiliary_ports(component)
        return (Electrical, Electrical, Electrical, Electrical, rotor...)
    end
    return (Electrical, Electrical, rotor...)
end
component_states(component::InductionMachineSinglePhase) = length(component.initial_states)
component_internals(::InductionMachineSinglePhase) = 1
initial_states(component::InductionMachineSinglePhase) = copy(component.initial_states)
ee_single_phase_speed_state(component::InductionMachineSinglePhase) = component_states(component)
momentum_states(component::InductionMachineSinglePhase) = (ee_single_phase_speed_state(component),)
has_state_dependent_coefficients(::InductionMachineSinglePhase) = true

# 기동 가지 전환: 모드 0 = 기동, 1 = 끊긴 뒤, 2·3 = 속도 문턱을 넘어 0 지남을 기다리는 기동 (전환 시각의 기다리는 값이
# 2는 0 이상, 3은 음수). 감시 함수 1은 속도 문턱, 2는 기다리는 값이 0을 지나는 것이다 (모두 상승 방향: 양수면 바뀐다).
# 보조 권선을 따로 쓰는 형식은 전환이 없다.
component_guards(component::InductionMachineSinglePhase) = ee_single_phase_auxiliary_ports(component) ? 0 : 2
guard_directions(component::InductionMachineSinglePhase) = ee_single_phase_auxiliary_ports(component) ? () : (1, 1)

function next_mode(component::InductionMachineSinglePhase, mode, guard, view, point)
    if mode == 0 && guard == 1 && component.zero_crossing_switch
        return ee_single_phase_waiting_value(component, view, point, mode) >= 0 ? 2 : 3
    end
    return 1
end

# 0 지남을 기다리는 값: 분상은 ψ_ds, 기동·운전 용량은 i_ds.
@inline function ee_single_phase_waiting_value(component::InductionMachineSinglePhase, view, point, mode)
    if component.winding_type == :split_phase
        return state(point, view, 2)
    end
    return ee_single_phase_currents(component, view, point, mode)[3]
end

@inline function guards!(values, component::InductionMachineSinglePhase, view, point, mode)
    if !ee_single_phase_auxiliary_ports(component)
        speed_rad_s = state(point, view, ee_single_phase_speed_state(component))
        values[view.guards[1]] = mode == 0 ? speed_rad_s - component.switching_speed_rad_s : -1.0
        waiting = mode == 2 || mode == 3 ? ee_single_phase_waiting_value(component, view, point, mode) : 0.0
        values[view.guards[2]] = mode == 2 ? -waiting : mode == 3 ? waiting : -1.0
    end
    return nothing
end

# 보조 권선이 끊겼는지 (분상·기동 용량, 모드 1).
@inline ee_single_phase_open_auxiliary(component::InductionMachineSinglePhase, mode) =
    mode == 1 && component.winding_type ∈ (:split_phase, :capacitor_start)

# (i_qs, i'_qr, i_ds, i'_dr).
@inline function ee_single_phase_currents(component::InductionMachineSinglePhase, view, point, mode)
    q_flux = (state(point, view, 1), state(point, view, 3))
    main_A = component.inverse_q[1, 1] * q_flux[1] + component.inverse_q[1, 2] * q_flux[2]
    rotor_q_A = component.inverse_q[2, 1] * q_flux[1] + component.inverse_q[2, 2] * q_flux[2]
    rotor_d_flux = state(point, view, 4)
    if ee_single_phase_open_auxiliary(component, mode)
        return main_A, rotor_q_A, 0.0, rotor_d_flux / component.rotor_d_self_H
    end
    auxiliary_flux = state(point, view, 2)
    auxiliary_A = component.inverse_d[1, 1] * auxiliary_flux + component.inverse_d[1, 2] * rotor_d_flux
    rotor_d_A = component.inverse_d[2, 1] * auxiliary_flux + component.inverse_d[2, 2] * rotor_d_flux
    return main_A, rotor_q_A, auxiliary_A, rotor_d_A
end

@inline function evaluate!(residual, jacobian, component::InductionMachineSinglePhase, view, point, mode)
    main_A, _, auxiliary_A, _ = ee_single_phase_currents(component, view, point, mode)
    add_flow!(residual, view, 1, main_A)
    add_flow!(residual, view, 2, -main_A)
    if ee_single_phase_auxiliary_ports(component)
        add_flow!(residual, view, 3, auxiliary_A)
        add_flow!(residual, view, 4, -auxiliary_A)
    else
        # 보조 가지는 주 권선과 같은 단자 (a1, a2)에 병렬이다.
        add_flow!(residual, view, 1, auxiliary_A)
        add_flow!(residual, view, 2, -auxiliary_A)
    end
    rotor_port = ee_single_phase_rotor_port(component)
    return ee_stamp_rotor!(residual, jacobian, view, point, rotor_port + 1, rotor_port, 1,
        ee_single_phase_speed_state(component))
end

@inline function state_derivatives!(dx, component::InductionMachineSinglePhase, view, point, mode)
    main_A, rotor_q_A, auxiliary_A, rotor_d_A = ee_single_phase_currents(component, view, point, mode)
    main_V = across(point, view, 1) - across(point, view, 2)
    speed_index = ee_single_phase_speed_state(component)
    speed_rad_s = state(point, view, speed_index)
    electrical_speed = component.pole_pairs * speed_rad_s
    ratio = component.turns_ratio
    rotor_q_flux = state(point, view, 3)
    rotor_d_flux = state(point, view, 4)
    dx[view.states[1]] = main_V - component.main_resistance_Ohm * main_A
    dx[view.states[3]] = -component.rotor_resistance_Ohm * rotor_q_A + electrical_speed * rotor_d_flux / ratio
    rotor_d_rate = -ratio^2 * component.rotor_resistance_Ohm * rotor_d_A - ratio * electrical_speed * rotor_q_flux
    dx[view.states[4]] = rotor_d_rate
    if ee_single_phase_auxiliary_ports(component)
        auxiliary_V = across(point, view, 3) - across(point, view, 4)
    else
        # 직렬 가지의 저항과 용량 전압을 뺀다.
        series_Ohm = 0.0
        capacitor_V = 0.0
        if ee_single_phase_has_capacitor(component)
            capacitor_V = state(point, view, 5)
            running = mode == 1
            series_Ohm = running ? component.run_resistance_Ohm : component.start_resistance_Ohm
            capacitance_F = running ? component.run_capacitance_F : component.start_capacitance_F
            dx[view.states[5]] = auxiliary_A / capacitance_F
        end
        auxiliary_V = main_V - series_Ohm * auxiliary_A - capacitor_V
    end
    if ee_single_phase_open_auxiliary(component, mode)
        # i_ds = 0: ψ_ds = a² L_ms i'_dr를 따라간다 (다시 붙을 때 자속이 맞는다).
        dx[view.states[2]] = rotor_d_rate * ee_single_phase_auxiliary_follow(component)
    else
        dx[view.states[2]] = auxiliary_V - component.auxiliary_resistance_Ohm * auxiliary_A
    end
    torque_N_m = component.pole_pairs * (ratio * rotor_q_flux * rotor_d_A - rotor_d_flux * rotor_q_A / ratio)
    dx[view.states[speed_index]] = ee_rotor_acceleration(torque_N_m, speed_rad_s, internal(point, view, 1),
        component.inertia_kg_m2, component.damping_N_m_s_rad)
    return nothing
end

# 끊긴 보조 권선 자속의 추종 비 ψ_ds/ψ'_dr = a² L_ms/(a² (L'_lar + L_ms)) = L_ms/(L'_lar + L_ms).
# 역행렬 d축 [1, 2] 원소 −a² L_ms/det와 [1, 1] 원소 a² (L'_lar + L_ms)/det의 비의 부호를 바꾼 값이다.
@inline ee_single_phase_auxiliary_follow(component::InductionMachineSinglePhase) =
    -component.inverse_d[1, 2] / component.inverse_d[1, 1]
