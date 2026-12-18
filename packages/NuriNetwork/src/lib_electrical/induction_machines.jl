# 작업 310c: 3상 유도 기계 (Induction Machine Squirrel Cage, Induction Machine Wound Rotor).
#
# 식 출처는 MathWorks 문서 (ee_lib 원본은 암호화 .sscp)다. 문서 식은 정격 주파수로 도는 동기 좌표계의 per-unit
# 식이다. 이 파일은 같은 식을 SI 단위의 정지 좌표계 (θ_e = 0)로 쓴다. 좌표계는 상 전압·전류를 바꾸지 않는다.
# 토크는 기준값이 P_base = (3/2) V_base I_base이면 SI로 T = (3/2) N (ψ_ds i_qs − ψ_qs i_ds)다.
#
# 상태는 자속 쇄교수다: 고정자 (ψ_ds, ψ_qs, [ψ_0s]), 회전자 장 마다 (ψ_dr, ψ_qr), 권선형은 [ψ_0r]와 회전자각 θ_r.
# 기계에는 관성이 없다 (Simscape 블록도 관성 매개변수가 없다). 토크 T_e는 R 포트에서 회전자를 돌리는 쪽으로 준다:
# R 포트로 부품에 들어가는 토크는 −T_e, C 포트로는 +T_e다. 회전자 각속도 ω = ω_R − ω_C는 포트 값이다.

const EE_PHASE_ANGLES_RAD = (0.0, -2pi / 3, 2pi / 3)

# Park 변환 (각 β): (v_d, v_q, v_0).
@inline function ee_park(angle_rad, value_a, value_b, value_c)
    d_value = (2 / 3) * (cos(angle_rad) * value_a + cos(angle_rad - 2pi / 3) * value_b +
        cos(angle_rad + 2pi / 3) * value_c)
    q_value = -(2 / 3) * (sin(angle_rad) * value_a + sin(angle_rad - 2pi / 3) * value_b +
        sin(angle_rad + 2pi / 3) * value_c)
    zero_value = (value_a + value_b + value_c) / 3
    return d_value, q_value, zero_value
end

# 역 Park 변환 (각 β): 상 k 값 = cos(β + θ_k) d − sin(β + θ_k) q + 0.
@inline function ee_inverse_park(angle_rad, phase, d_value, q_value, zero_value)
    phase_angle = angle_rad + EE_PHASE_ANGLES_RAD[phase]
    return cos(phase_angle) * d_value - sin(phase_angle) * q_value + zero_value
end

"""
    EEInductionMachine

3상 유도 기계의 공통 부품. 생성자는 `InductionMachineSquirrelCage`, `InductionMachineWoundRotor`다.
정지 좌표계 SI 식 (ω_r = N ω, N: 극쌍 수, ω: 회전자 기계 각속도):

    dψ_ds/dt = v_ds − R_s i_ds,   dψ_qs/dt = v_qs − R_s i_qs,   dψ_0s/dt = v_0s − R_s i_0s
    dψ_dr/dt = v_dr − R_r i_dr − ω_r ψ_qr,   dψ_qr/dt = v_qr − R_r i_qr + ω_r ψ_dr
    ψ_ds = L_ss i_ds + L_m Σ i_dr,   ψ_dr,k = L_rr,k i_dr,k + L_m (i_ds + Σ_{j≠k} i_dr,j)   (q축도 같다)
    ψ_0s = L_0 i_0s,   ψ_0r = L_rr i_0r,   T_e = (3/2) N (ψ_ds i_qs − ψ_qs i_ds)

L_ss = L_ls + L_m, L_rr = L_lr + L_m이고 리액턴스는 L = X/(2π f_rated)로 바꾼다. 농형 회전자는 v_dr = v_qr = 0이다.
권선 전류는 포트 x1에서 x2로 흐른다 (권선 전압 v = v_x1 − v_x2). 권선형 회전자 abc 값은 각 β = −N θ_r로 변환한다.
"""
struct EEInductionMachine <: Component
    wound::Bool
    zero_sequence::Bool
    cages::Int
    pole_pairs::Int
    stator_resistance_Ohm::Float64
    rotor_resistances_Ohm::Vector{Float64}
    zero_inductance_H::Float64
    rotor_zero_inductance_H::Float64
    # 한 축의 [ψ_s; ψ_r1; (ψ_r2)] → [i_s; i_r1; (i_r2)] 역행렬.
    inverse_inductance::Matrix{Float64}
    initial_states::Vector{Float64}
end

"""
    induction_machine_axis_inductance(stator_leakage_H, rotor_leakages_H, magnetizing_H)

한 축 (d 또는 q)의 자속 쇄교수 행렬 M ([ψ_s; ψ_r1; …] = M [i_s; i_r1; …])을 만든다. 대각은 L_l + L_m, 나머지는
모두 L_m이다 (모든 권선이 같은 공극 자속을 나눈다).
"""
function induction_machine_axis_inductance(stator_leakage_H, rotor_leakages_H, magnetizing_H)
    count = 1 + length(rotor_leakages_H)
    matrix = fill(Float64(magnetizing_H), count, count)
    matrix[1, 1] += stator_leakage_H
    for k in eachindex(rotor_leakages_H)
        matrix[k + 1, k + 1] += rotor_leakages_H[k]
    end
    return matrix
end

function EEInductionMachine(wound, cage, zero_sequence, frequency_Hz, pole_pairs, stator_resistance_Ohm,
        stator_leakage_reactance_Ohm, rotor_resistance_Ohm, rotor_leakage_reactance_Ohm, rotor_resistance_2_Ohm,
        rotor_leakage_reactance_2_Ohm, magnetizing_reactance_Ohm, zero_reactance_Ohm, initial_angle_rad)
    if cage ∉ (:single, :double)
        throw(ArgumentError("cage must be :single or :double"))
    end
    if zero_sequence ∉ (:include, :exclude)
        throw(ArgumentError("zero_sequence must be :include or :exclude"))
    end
    if pole_pairs < 1
        throw(ArgumentError("pole_pairs must be at least 1"))
    end
    base_speed_rad_s = 2pi * ee_positive_parameter(frequency_Hz, :frequency_Hz)
    stator_leakage_H = ee_positive_parameter(stator_leakage_reactance_Ohm, :stator_leakage_reactance_Ohm) /
        base_speed_rad_s
    magnetizing_H = ee_positive_parameter(magnetizing_reactance_Ohm, :magnetizing_reactance_Ohm) / base_speed_rad_s
    rotor_resistances = [ee_positive_parameter(rotor_resistance_Ohm, :rotor_resistance_Ohm)]
    rotor_leakages_H = [ee_positive_parameter(rotor_leakage_reactance_Ohm, :rotor_leakage_reactance_Ohm) /
        base_speed_rad_s]
    if cage == :double
        push!(rotor_resistances, ee_positive_parameter(rotor_resistance_2_Ohm, :rotor_resistance_2_Ohm))
        push!(rotor_leakages_H, ee_positive_parameter(rotor_leakage_reactance_2_Ohm, :rotor_leakage_reactance_2_Ohm) /
            base_speed_rad_s)
    end
    has_zero = zero_sequence == :include
    zero_H = ee_positive_parameter(zero_reactance_Ohm, :zero_reactance_Ohm) / base_speed_rad_s
    matrix = induction_machine_axis_inductance(stator_leakage_H, rotor_leakages_H, magnetizing_H)
    states = zeros(2 + (has_zero ? 1 : 0) + 2 * length(rotor_resistances))
    if wound
        if has_zero
            push!(states, 0.0)
        end
        push!(states, finite_electrical_parameter(initial_angle_rad, :initial_angle_rad))
    end
    return EEInductionMachine(wound, has_zero, length(rotor_resistances), Int(pole_pairs),
        ee_positive_parameter(stator_resistance_Ohm, :stator_resistance_Ohm), rotor_resistances, zero_H,
        rotor_leakages_H[1] + magnetizing_H, inv(matrix), states)
end

"""
    InductionMachineSquirrelCage(; cage=:single, zero_sequence=:include, frequency_Hz=60, pole_pairs=1,
        stator_resistance_Ohm=0.25, stator_leakage_reactance_Ohm=0.4, rotor_resistance_Ohm=0.14 (이중 0.28),
        rotor_leakage_reactance_Ohm=0.41 (이중 0.82), rotor_resistance_2_Ohm=0.28, rotor_leakage_reactance_2_Ohm=0.82,
        magnetizing_reactance_Ohm=17, zero_reactance_Ohm=0.4)

Simscape Electrical Induction Machine Squirrel Cage (SI 매개변수)다. 포트 (a1, b1, c1, a2, b2, c2, R, C).
`cage=:double`은 두 번째 회전자 장 (R_r2', X_lr2')을 더하고, 첫 장의 기본값은 R_r1' 0.28 Ω, X_lr1' 0.82 Ω다.
`zero_sequence=:exclude`이면 i_0s = 0이다.
식은 `EEInductionMachine`을 본다. Per-unit 매개변수, 포화, 열 포트, pu 출력, 부하 조류 시작은 없다.
처음 자속은 모두 0이다.
"""
function InductionMachineSquirrelCage(; cage=:single, zero_sequence=:include, frequency_Hz=60, pole_pairs=1,
        stator_resistance_Ohm=0.25, stator_leakage_reactance_Ohm=0.4,
        rotor_resistance_Ohm=(cage == :double ? 0.28 : 0.14),
        rotor_leakage_reactance_Ohm=(cage == :double ? 0.82 : 0.41),
        rotor_resistance_2_Ohm=0.28, rotor_leakage_reactance_2_Ohm=0.82,
        magnetizing_reactance_Ohm=17, zero_reactance_Ohm=0.4)
    return EEInductionMachine(false, cage, zero_sequence, frequency_Hz, pole_pairs, stator_resistance_Ohm,
        stator_leakage_reactance_Ohm, rotor_resistance_Ohm, rotor_leakage_reactance_Ohm, rotor_resistance_2_Ohm,
        rotor_leakage_reactance_2_Ohm, magnetizing_reactance_Ohm, zero_reactance_Ohm, 0.0)
end

"""
    InductionMachineWoundRotor(; zero_sequence=:include, frequency_Hz=60, pole_pairs=1, stator_resistance_Ohm=0.25,
        stator_leakage_reactance_Ohm=0.4, rotor_resistance_Ohm=0.14, rotor_leakage_reactance_Ohm=0.41,
        magnetizing_reactance_Ohm=17, zero_reactance_Ohm=0.4, initial_angle_rad=0)

Simscape Electrical Induction Machine Wound Rotor (SI 매개변수)다. 포트 (a1, b1, c1, a2, b2, c2, a1r, b1r, c1r,
a2r, b2r, c2r, R, C). 회전자 값은 고정자로 환산한 값이다. 회전자 영상 자속은 문서 식대로 ψ_0r = L_rr i_0r다.
식은 `EEInductionMachine`을 본다.
"""
function InductionMachineWoundRotor(; zero_sequence=:include, frequency_Hz=60, pole_pairs=1,
        stator_resistance_Ohm=0.25, stator_leakage_reactance_Ohm=0.4, rotor_resistance_Ohm=0.14,
        rotor_leakage_reactance_Ohm=0.41, magnetizing_reactance_Ohm=17, zero_reactance_Ohm=0.4, initial_angle_rad=0)
    return EEInductionMachine(true, :single, zero_sequence, frequency_Hz, pole_pairs, stator_resistance_Ohm,
        stator_leakage_reactance_Ohm, rotor_resistance_Ohm, rotor_leakage_reactance_Ohm, 1.0, 1.0,
        magnetizing_reactance_Ohm, zero_reactance_Ohm, initial_angle_rad)
end

function port_domains(component::EEInductionMachine)
    electrical_count = component.wound ? 12 : 6
    return (ntuple(_ -> Electrical, electrical_count)..., MechanicalRotational, MechanicalRotational)
end
component_states(component::EEInductionMachine) = length(component.initial_states)
initial_states(component::EEInductionMachine) = copy(component.initial_states)
# 회전자 식의 각속도 (포트 값) 계수가 회전자 자속 (상태)이고, 권선형은 Park 각이 상태다.
has_state_dependent_coefficients(::EEInductionMachine) = true

ee_induction_rotor_port(component::EEInductionMachine) = component.wound ? 13 : 7
# 회전자 장 k의 d축 자속 상태 번호.
ee_induction_rotor_state(component::EEInductionMachine, k) = 2 + (component.zero_sequence ? 1 : 0) + 2k - 1
ee_induction_rotor_zero_state(component::EEInductionMachine) = ee_induction_rotor_state(component, 1) + 2

# 한 축의 전류: [i_s, i_r1, (i_r2)] = M⁻¹ [ψ_s, ψ_r1, (ψ_r2)]. axis 0은 d, 1은 q.
@inline function ee_induction_axis_current(component::EEInductionMachine, view, point, axis, winding)
    current = component.inverse_inductance[winding, 1] * state(point, view, 1 + axis)
    for k in 1:component.cages
        flux = state(point, view, ee_induction_rotor_state(component, k) + axis)
        current += component.inverse_inductance[winding, k + 1] * flux
    end
    return current
end

@inline function ee_induction_stator_zero_current(component::EEInductionMachine, view, point)
    if component.zero_sequence
        return state(point, view, 3) / component.zero_inductance_H
    end
    return 0.0
end

@inline function ee_induction_rotor_zero_current(component::EEInductionMachine, view, point)
    if component.wound && component.zero_sequence
        return state(point, view, ee_induction_rotor_zero_state(component)) / component.rotor_zero_inductance_H
    end
    return 0.0
end

@inline function ee_induction_rotor_angle(component::EEInductionMachine, view, point)
    return -component.pole_pairs * state(point, view, component_states(component))
end

@inline function ee_induction_torque(component::EEInductionMachine, view, point)
    d_A = ee_induction_axis_current(component, view, point, 0, 1)
    q_A = ee_induction_axis_current(component, view, point, 1, 1)
    return 1.5 * component.pole_pairs * (state(point, view, 1) * q_A - state(point, view, 2) * d_A)
end

# 권선 세 개 (첫 포트 first, 둘째 포트 first + 3)에 상 전류를 흘린다.
@inline function ee_stamp_open_windings!(residual, view, first_port, current_a, current_b, current_c)
    add_flow!(residual, view, first_port, current_a)
    add_flow!(residual, view, first_port + 3, -current_a)
    add_flow!(residual, view, first_port + 1, current_b)
    add_flow!(residual, view, first_port + 4, -current_b)
    add_flow!(residual, view, first_port + 2, current_c)
    add_flow!(residual, view, first_port + 5, -current_c)
    return nothing
end

@inline function evaluate!(residual, jacobian, component::EEInductionMachine, view, point, mode)
    d_A = ee_induction_axis_current(component, view, point, 0, 1)
    q_A = ee_induction_axis_current(component, view, point, 1, 1)
    zero_A = ee_induction_stator_zero_current(component, view, point)
    ee_stamp_open_windings!(residual, view, 1, ee_inverse_park(0.0, 1, d_A, q_A, zero_A),
        ee_inverse_park(0.0, 2, d_A, q_A, zero_A), ee_inverse_park(0.0, 3, d_A, q_A, zero_A))
    if component.wound
        angle_rad = ee_induction_rotor_angle(component, view, point)
        rotor_d_A = ee_induction_axis_current(component, view, point, 0, 2)
        rotor_q_A = ee_induction_axis_current(component, view, point, 1, 2)
        rotor_zero_A = ee_induction_rotor_zero_current(component, view, point)
        ee_stamp_open_windings!(residual, view, 7, ee_inverse_park(angle_rad, 1, rotor_d_A, rotor_q_A, rotor_zero_A),
            ee_inverse_park(angle_rad, 2, rotor_d_A, rotor_q_A, rotor_zero_A),
            ee_inverse_park(angle_rad, 3, rotor_d_A, rotor_q_A, rotor_zero_A))
    end
    torque_N_m = ee_induction_torque(component, view, point)
    rotor_port = ee_induction_rotor_port(component)
    add_flow!(residual, view, rotor_port, -torque_N_m)
    add_flow!(residual, view, rotor_port + 1, torque_N_m)
    return nothing
end

# 권선 세 개의 전압 (v_x1 − v_x2).
@inline function ee_open_winding_voltages(view, point, first_port)
    voltage_a = across(point, view, first_port) - across(point, view, first_port + 3)
    voltage_b = across(point, view, first_port + 1) - across(point, view, first_port + 4)
    voltage_c = across(point, view, first_port + 2) - across(point, view, first_port + 5)
    return voltage_a, voltage_b, voltage_c
end

@inline function state_derivatives!(dx, component::EEInductionMachine, view, point, mode)
    d_V, q_V, zero_V = ee_park(0.0, ee_open_winding_voltages(view, point, 1)...)
    d_A = ee_induction_axis_current(component, view, point, 0, 1)
    q_A = ee_induction_axis_current(component, view, point, 1, 1)
    resistance_Ohm = component.stator_resistance_Ohm
    dx[view.states[1]] = d_V - resistance_Ohm * d_A
    dx[view.states[2]] = q_V - resistance_Ohm * q_A
    if component.zero_sequence
        dx[view.states[3]] = zero_V - resistance_Ohm * ee_induction_stator_zero_current(component, view, point)
    end
    rotor_port = ee_induction_rotor_port(component)
    speed_rad_s = across(point, view, rotor_port) - across(point, view, rotor_port + 1)
    electrical_speed = component.pole_pairs * speed_rad_s
    rotor_d_V = 0.0
    rotor_q_V = 0.0
    rotor_zero_V = 0.0
    if component.wound
        angle_rad = ee_induction_rotor_angle(component, view, point)
        rotor_d_V, rotor_q_V, rotor_zero_V = ee_park(angle_rad, ee_open_winding_voltages(view, point, 7)...)
    end
    for k in 1:component.cages
        index = ee_induction_rotor_state(component, k)
        rotor_d_A = ee_induction_axis_current(component, view, point, 0, k + 1)
        rotor_q_A = ee_induction_axis_current(component, view, point, 1, k + 1)
        rotor_d_flux = state(point, view, index)
        rotor_q_flux = state(point, view, index + 1)
        rotor_resistance_Ohm = component.rotor_resistances_Ohm[k]
        dx[view.states[index]] = rotor_d_V - rotor_resistance_Ohm * rotor_d_A - electrical_speed * rotor_q_flux
        dx[view.states[index + 1]] = rotor_q_V - rotor_resistance_Ohm * rotor_q_A + electrical_speed * rotor_d_flux
    end
    if component.wound
        if component.zero_sequence
            index = ee_induction_rotor_zero_state(component)
            dx[view.states[index]] = rotor_zero_V - component.rotor_resistances_Ohm[1] *
                ee_induction_rotor_zero_current(component, view, point)
        end
        dx[view.states[component_states(component)]] = speed_rad_s
    end
    return nothing
end
