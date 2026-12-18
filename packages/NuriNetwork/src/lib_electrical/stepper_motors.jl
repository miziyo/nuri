# 작업 310d: 영구 자석 스테핑 전동기 (Stepper Motor, Unipolar Stepper Motor)의 Stepping 방식.
#
# 식 출처는 MathWorks 문서 (ee_lib 원본은 암호화 .sscp)다. 권선 전류, 회전자 각속도 ω = ω_R − ω_C, 회전자각 θ는
# 상태다. 내부 미지수 τ는 R 포트에서 부품으로 들어가는 토크다 (C 포트에는 −τ, `ee_stamp_rotor!`).

"""
    EEStepperMotor

영구 자석 스테핑 전동기의 공통 부품. 생성자는 `StepperMotor`, `UnipolarStepperMotor`다.
N_r = (π/2)/(전 걸음 각)은 회전자 극당 이 수다. 양극 (bipolar) 식:

    e_A = −K_m ω sin(N_r θ),   e_B = K_m ω cos(N_r θ)
    L di_A/dt = v_A − R i_A − e_A,   L di_B/dt = v_B − R i_B − e_B
    T_e = −K_m (i_A − e_A/R_m) sin(N_r θ) + K_m (i_B − e_B/R_m) cos(N_r θ) − T_d sin(4 N_r θ)
    J dω/dt = T_e − B ω + τ,   dθ/dt = ω

단극 (unipolar)은 반 권선 네 개 (A+, A−, B+, B−)가 각자 중간 탭 기준 전압 v_X = v_X − v_X0과 전류
(X에서 X0으로)를 갖는다. e_A− = −e_A+, e_B− = −e_B+이고 토크 식의 i_A는 i_A+ − i_A−, e_A는 e_A+ − e_A−다.
R_m (자화 저항)이 유한하면 철손 전류 e/R_m만큼 토크가 준다. R_m = ∞이면 그 항은 0이다.
"""
struct EEStepperMotor <: Component
    unipolar::Bool
    resistance_Ohm::Float64
    inductance_H::Float64
    torque_constant_N_m_A::Float64
    detent_torque_N_m::Float64
    magnetizing_conductance_S::Float64
    teeth::Float64
    inertia_kg_m2::Float64
    damping_N_m_s_rad::Float64
    initial_states::Vector{Float64}
end

function EEStepperMotor(unipolar, resistance_Ohm, inductance_H, torque_constant_N_m_A, detent_torque_N_m,
        magnetizing_resistance_Ohm, step_angle_deg, inertia_kg_m2, damping_N_m_s_rad, initial_speed_rad_s,
        initial_angle_rad)
    # R_m = ∞ (기본값)은 철손 없음, 컨덕턴스 0이다.
    if magnetizing_resistance_Ohm == Inf
        magnetizing_S = 0.0
    else
        magnetizing_S = 1 / ee_positive_parameter(magnetizing_resistance_Ohm, :magnetizing_resistance_Ohm)
    end
    step_rad = deg2rad(ee_positive_parameter(step_angle_deg, :step_angle_deg))
    winding_count = unipolar ? 4 : 2
    states = vcat(zeros(winding_count), finite_electrical_parameter(initial_speed_rad_s, :initial_speed_rad_s),
        finite_electrical_parameter(initial_angle_rad, :initial_angle_rad))
    return EEStepperMotor(unipolar, ee_positive_parameter(resistance_Ohm, :resistance_Ohm),
        ee_positive_parameter(inductance_H, :inductance_H),
        ee_positive_parameter(torque_constant_N_m_A, :torque_constant_N_m_A),
        ee_nonnegative_parameter(detent_torque_N_m, :detent_torque_N_m), magnetizing_S, (pi / 2) / step_rad,
        ee_positive_parameter(inertia_kg_m2, :inertia_kg_m2), ee_nonnegative_parameter(damping_N_m_s_rad,
            :damping_N_m_s_rad), states)
end

"""
    StepperMotor(; resistance_Ohm=0.55, inductance_H=1.5e-3, torque_constant_N_m_A=0.19, detent_torque_N_m=0,
                 magnetizing_resistance_Ohm=Inf, step_angle_deg=1.8, inertia_kg_m2=4.5e-5, damping_N_m_s_rad=8e-4,
                 initial_speed_rad_s=0, initial_angle_rad=0)

Simscape Electrical Stepper Motor (Stepping 방식)다. 포트 (A+, A−, B+, B−, C, R). 식은 `EEStepperMotor`를 본다.
Averaged 방식과 열 포트는 없다. 처음 각속도는 rad/s로 준다 (Simscape 대화 상자는 rpm).
"""
function StepperMotor(; resistance_Ohm=0.55, inductance_H=1.5e-3, torque_constant_N_m_A=0.19, detent_torque_N_m=0,
        magnetizing_resistance_Ohm=Inf, step_angle_deg=1.8, inertia_kg_m2=4.5e-5, damping_N_m_s_rad=8e-4,
        initial_speed_rad_s=0, initial_angle_rad=0)
    return EEStepperMotor(false, resistance_Ohm, inductance_H, torque_constant_N_m_A, detent_torque_N_m,
        magnetizing_resistance_Ohm, step_angle_deg, inertia_kg_m2, damping_N_m_s_rad, initial_speed_rad_s,
        initial_angle_rad)
end

"""
    UnipolarStepperMotor(; resistance_Ohm=0.55, inductance_H=1.5e-3, torque_constant_N_m_A=0.19,
                         detent_torque_N_m=0, magnetizing_resistance_Ohm=Inf, step_angle_deg=1.8, coupling=0,
                         inertia_kg_m2=4.5e-5, damping_N_m_s_rad=8e-4, initial_speed_rad_s=0, initial_angle_rad=0)

Simscape Electrical Unipolar Stepper Motor (Stepping 방식)다. 포트 (A+, A0, A−, B+, B0, B−, C, R).
저항·인덕턴스는 반 권선 값이다. 반 권선 사이 결합 계수 (Coefficient of coupling)는 0만 받는다 (문서에 결합 식이
없다). 식은 `EEStepperMotor`를 본다.
"""
function UnipolarStepperMotor(; resistance_Ohm=0.55, inductance_H=1.5e-3, torque_constant_N_m_A=0.19,
        detent_torque_N_m=0, magnetizing_resistance_Ohm=Inf, step_angle_deg=1.8, coupling=0, inertia_kg_m2=4.5e-5,
        damping_N_m_s_rad=8e-4, initial_speed_rad_s=0, initial_angle_rad=0)
    if coupling != 0
        throw(ArgumentError("coupling must be 0 (the coupled half-winding model is not available)"))
    end
    return EEStepperMotor(true, resistance_Ohm, inductance_H, torque_constant_N_m_A, detent_torque_N_m,
        magnetizing_resistance_Ohm, step_angle_deg, inertia_kg_m2, damping_N_m_s_rad, initial_speed_rad_s,
        initial_angle_rad)
end

function port_domains(component::EEStepperMotor)
    electrical_count = component.unipolar ? 6 : 4
    return (ntuple(_ -> Electrical, electrical_count)..., MechanicalRotational, MechanicalRotational)
end
component_states(component::EEStepperMotor) = length(component.initial_states)
component_internals(::EEStepperMotor) = 1
ee_stepper_speed_state(component::EEStepperMotor) = component.unipolar ? 5 : 3
momentum_states(component::EEStepperMotor) = (ee_stepper_speed_state(component),)
initial_states(component::EEStepperMotor) = copy(component.initial_states)

# (권선 상태 번호, 양 포트, 음 포트) 목록. 단극은 반 권선 X → X0.
function ee_stepper_windings(component::EEStepperMotor)
    if component.unipolar
        return ((1, 1, 2), (2, 3, 2), (3, 4, 5), (4, 6, 5))
    end
    return ((1, 1, 2), (2, 3, 4))
end

# 권선마다 역기전력 부호: 양극 (A, B), 단극 (A+, A−, B+, B−).
function ee_stepper_emf_signs(component::EEStepperMotor)
    if component.unipolar
        return (1.0, -1.0, 1.0, -1.0)
    end
    return (1.0, 1.0)
end

# 권선이 A 상인지 (단극은 앞 두 반 권선).
@inline ee_stepper_is_phase_a(component::EEStepperMotor, winding) = component.unipolar ? winding <= 2 : winding == 1

@inline function evaluate!(residual, jacobian, component::EEStepperMotor, view, point, mode)
    for (index, positive_port, negative_port) in ee_stepper_windings(component)
        current_A = state(point, view, index)
        add_flow!(residual, view, positive_port, current_A)
        add_flow!(residual, view, negative_port, -current_A)
    end
    rotor_port = length(port_domains(component))
    return ee_stamp_rotor!(residual, jacobian, view, point, rotor_port - 1, rotor_port, 1,
        ee_stepper_speed_state(component))
end

@inline function state_derivatives!(dx, component::EEStepperMotor, view, point, mode)
    speed_index = ee_stepper_speed_state(component)
    speed_rad_s = state(point, view, speed_index)
    electrical_rad = component.teeth * state(point, view, speed_index + 1)
    # 기본 역기전력: e_A = −K_m ω sin(N_r θ), e_B = K_m ω cos(N_r θ).
    phase_a_emf = -component.torque_constant_N_m_A * speed_rad_s * sin(electrical_rad)
    phase_b_emf = component.torque_constant_N_m_A * speed_rad_s * cos(electrical_rad)
    signs = ee_stepper_emf_signs(component)
    # 토크 식의 상 전류 (i_A+ − i_A−)와 상 역기전력 (e_A+ − e_A−).
    phase_a_current = 0.0
    phase_b_current = 0.0
    phase_a_total_emf = 0.0
    phase_b_total_emf = 0.0
    for (winding, (index, positive_port, negative_port)) in enumerate(ee_stepper_windings(component))
        current_A = state(point, view, index)
        voltage_V = across(point, view, positive_port) - across(point, view, negative_port)
        if ee_stepper_is_phase_a(component, winding)
            emf_V = signs[winding] * phase_a_emf
            phase_a_current += signs[winding] * current_A
            phase_a_total_emf += signs[winding] * emf_V
        else
            emf_V = signs[winding] * phase_b_emf
            phase_b_current += signs[winding] * current_A
            phase_b_total_emf += signs[winding] * emf_V
        end
        dx[view.states[index]] = (voltage_V - component.resistance_Ohm * current_A - emf_V) / component.inductance_H
    end
    conductance_S = component.magnetizing_conductance_S
    torque_N_m = -component.torque_constant_N_m_A * (phase_a_current - phase_a_total_emf * conductance_S) *
        sin(electrical_rad) + component.torque_constant_N_m_A * (phase_b_current - phase_b_total_emf * conductance_S) *
        cos(electrical_rad) - component.detent_torque_N_m * sin(4 * electrical_rad)
    dx[view.states[speed_index]] = ee_rotor_acceleration(torque_N_m, speed_rad_s, internal(point, view, 1),
        component.inertia_kg_m2, component.damping_N_m_s_rad)
    dx[view.states[speed_index + 1]] = speed_rad_s
    return nothing
end
