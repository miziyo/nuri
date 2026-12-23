# 작업 311y: 계자 권선 동기 기계 (Synchronous Machine Round Rotor, Synchronous Machine Salient Pole).
#
# 식 출처는 MathWorks 문서 (ee_lib 원본은 암호화 .sscp)다. 문서 식은 회전자 좌표계 per-unit 식이고 발전기 규약
# (상 전류는 기계에서 나가는 쪽이 양)이다. 이 파일은 같은 pu 식을 상태로 두고 포트에서만 SI로 바꾼다.
#
# 기준값: 고정자 V_b = √(2/3) V_LL (상 최댓값), I_b = √2 S/(√3 V_LL), P_b = (3/2) V_b I_b = S, ω_b = 2π f,
# 토크 T_b = S N/ω_b. 계자는 상호 회로 (reciprocal, L_adu 기준) pu: i_fd,b = L_adu I_fd0, e_fd,b = S/i_fd,b.
# I_fd0는 무부하 정격 단자 전압을 내는 계자 전류다 (블록 매개변수 "Field circuit current"). 문서 기본값으로
# R_fd I_fd0 = 0.0006 · S/i_fd,b² · 1300 = 92.95 V가 블록의 "Field circuit voltage" 기본값과 같아 이 기준을 확인했다.

"""
    EEWoundSynchronousMachine

계자 권선 동기 기계의 공통 부품. 생성자는 `SynchronousMachineRoundRotor`, `SynchronousMachineSalientPole`이다.
상태 (pu 자속): ψ_d, ψ_q, ψ_fd, ψ_1d, ψ_1q, (ψ_2q), (ψ_0), 그리고 회전자 기계각 θ_r [rad].
pu 식 (ω_r = N ω/ω_b, e는 Park 변환 (θ_e = N θ_r)한 상 전압 (중성점 기준)):

    dψ_d/dt = ω_b (e_d + ω_r ψ_q + R_a i_d),   dψ_q/dt = ω_b (e_q − ω_r ψ_d + R_a i_q),   dψ_0/dt = ω_b (e_0 + R_a i_0)
    dψ_fd/dt = ω_b (e_fd − R_fd i_fd),   dψ_1d/dt = −ω_b R_1d i_1d,   dψ_kq/dt = −ω_b R_kq i_kq
    [ψ_d; ψ_fd; ψ_1d] = M_d [−i_d; i_fd; i_1d],   M_d = [L_ad+L_l  L_ad  L_ad; L_ad  L_ad+L_fd  L_ad; L_ad  L_ad  L_ad+L_1d]
    [ψ_q; ψ_1q; ψ_2q] = M_q [−i_q; i_1q; i_2q],   M_q 대각 L_aq + (L_l, L_1q, L_2q), 나머지 L_aq,   ψ_0 = −L_0 i_0
    T_e = ψ_d i_q − ψ_q i_d (발전기 쪽이 양: 회전자를 늦춘다)

포트 (a, b, c, (n), fd+, fd−, R, C). 상 전류 i_k = I_b (역 Park)는 포트 k에서 회로로 나간다. 계자 전류 i_fd는
fd+로 들어간다. R 포트로 들어가는 토크는 T_b T_e다.
"""
struct EEWoundSynchronousMachine <: Component
    zero_sequence::Bool
    q_dampers::Int
    pole_pairs::Int
    base_voltage_V::Float64
    base_current_A::Float64
    base_speed_rad_s::Float64
    base_torque_N_m::Float64
    field_base_current_A::Float64
    field_base_voltage_V::Float64
    armature_resistance::Float64
    field_resistance::Float64
    d_damper_resistance::Float64
    q_damper_resistances::Vector{Float64}
    zero_inductance::Float64
    inverse_d::Matrix{Float64}
    inverse_q::Matrix{Float64}
    initial_states::Vector{Float64}
end

function EEWoundSynchronousMachine(q_dampers; rated_power_VA, rated_voltage_V, frequency_Hz, pole_pairs, field_current_A,
        zero_sequence, Ladu, Laqu, L0, Ll, Ra, Lfd, Rfd, L1d, R1d, L1q, R1q, L2q, R2q, initial_rotor_angle_rad,
        initial_fluxes_pu)
    if zero_sequence ∉ (:include, :exclude)
        throw(ArgumentError("zero_sequence must be :include or :exclude"))
    end
    if pole_pairs < 1
        throw(ArgumentError("pole_pairs must be at least 1"))
    end
    power = ee_positive_parameter(rated_power_VA, :rated_power_VA)
    line_V = ee_positive_parameter(rated_voltage_V, :rated_voltage_V)
    base_speed = 2pi * ee_positive_parameter(frequency_Hz, :frequency_Hz)
    mutual_d = ee_positive_parameter(Ladu, :Ladu)
    mutual_q = ee_positive_parameter(Laqu, :Laqu)
    leakage = ee_positive_parameter(Ll, :Ll)
    field_base_A = mutual_d * ee_positive_parameter(field_current_A, :field_current_A)
    matrix_d = fill(mutual_d, 3, 3)
    matrix_d[1, 1] += leakage
    matrix_d[2, 2] += ee_positive_parameter(Lfd, :Lfd)
    matrix_d[3, 3] += ee_positive_parameter(L1d, :L1d)
    q_leakages = [leakage, ee_positive_parameter(L1q, :L1q)]
    q_resistances = [ee_positive_parameter(R1q, :R1q)]
    if q_dampers == 2
        push!(q_leakages, ee_positive_parameter(L2q, :L2q))
        push!(q_resistances, ee_positive_parameter(R2q, :R2q))
    end
    matrix_q = fill(mutual_q, q_dampers + 1, q_dampers + 1)
    for k in eachindex(q_leakages)
        matrix_q[k, k] += q_leakages[k]
    end
    has_zero = zero_sequence == :include
    flux_count = 4 + q_dampers + (has_zero ? 1 : 0)
    fluxes = Float64.(collect(initial_fluxes_pu))
    if isempty(fluxes)
        fluxes = zeros(flux_count)
    elseif length(fluxes) != flux_count
        throw(ArgumentError("initial_fluxes_pu must have $flux_count entries"))
    end
    states = vcat(fluxes, finite_electrical_parameter(initial_rotor_angle_rad, :initial_rotor_angle_rad))
    return EEWoundSynchronousMachine(has_zero, q_dampers, Int(pole_pairs), sqrt(2 / 3) * line_V,
        sqrt(2) * power / (sqrt(3) * line_V), base_speed, power * pole_pairs / base_speed, field_base_A,
        power / field_base_A, ee_nonnegative_parameter(Ra, :Ra), ee_positive_parameter(Rfd, :Rfd),
        ee_positive_parameter(R1d, :R1d), q_resistances, ee_positive_parameter(L0, :L0), inv(matrix_d),
        inv(matrix_q), states)
end

"""
    SynchronousMachineRoundRotor(; rated_power_VA=555e6, rated_voltage_V=24e3, frequency_Hz=60, pole_pairs=1,
        field_current_A=1300, zero_sequence=:include, Ladu=1.66, Laqu=1.61, L0=0.15, Ll=0.15, Ra=0.003, Lfd=0.165,
        Rfd=0.0006, L1d=0.1713, R1d=0.0284, L1q=0.7252, R1q=0.00619, L2q=0.125, R2q=0.02368,
        initial_rotor_angle_rad=0, initial_fluxes_pu=Float64[])

Simscape Electrical Synchronous Machine Round Rotor (기본 매개변수, pu)다. q축 제동 권선이 둘이다.
포트 (a, b, c, n, fd+, fd−, R, C); `zero_sequence=:exclude`이면 n이 없고 i_0 = 0이다.
`initial_fluxes_pu`는 [ψ_d, ψ_q, ψ_fd, ψ_1d, ψ_1q, ψ_2q, (ψ_0)] 시작값 (비우면 0)이다.
식은 `EEWoundSynchronousMachine`을 본다. 표준 매개변수 (X, T), 포화, 열 포트, pu 출력, 부하 조류 시작은 없다.
"""
function SynchronousMachineRoundRotor(; rated_power_VA=555e6, rated_voltage_V=24e3, frequency_Hz=60, pole_pairs=1,
        field_current_A=1300, zero_sequence=:include, Ladu=1.66, Laqu=1.61, L0=0.15, Ll=0.15, Ra=0.003, Lfd=0.165,
        Rfd=0.0006, L1d=0.1713, R1d=0.0284, L1q=0.7252, R1q=0.00619, L2q=0.125, R2q=0.02368,
        initial_rotor_angle_rad=0, initial_fluxes_pu=Float64[])
    return EEWoundSynchronousMachine(2; rated_power_VA, rated_voltage_V, frequency_Hz, pole_pairs, field_current_A,
        zero_sequence, Ladu, Laqu, L0, Ll, Ra, Lfd, Rfd, L1d, R1d, L1q, R1q, L2q, R2q, initial_rotor_angle_rad,
        initial_fluxes_pu)
end

"""
    SynchronousMachineSalientPole(; rated_power_VA=300e6, rated_voltage_V=24e3, frequency_Hz=60, pole_pairs=10,
        field_current_A=1000, zero_sequence=:include, Ladu=0.9, Laqu=0.55, L0=0.15, Ll=0.15, Ra=0.011, Lfd=0.2571,
        Rfd=0.0006, L1d=0.2, R1d=0.0354, L1q=0.2567, R1q=0.0428, initial_rotor_angle_rad=0,
        initial_fluxes_pu=Float64[])

Simscape Electrical Synchronous Machine Salient Pole (기본 매개변수, pu)다. q축 제동 권선이 하나다.
포트와 식은 `SynchronousMachineRoundRotor`와 같다. `initial_fluxes_pu`는 [ψ_d, ψ_q, ψ_fd, ψ_1d, ψ_1q, (ψ_0)]다.
"""
function SynchronousMachineSalientPole(; rated_power_VA=300e6, rated_voltage_V=24e3, frequency_Hz=60, pole_pairs=10,
        field_current_A=1000, zero_sequence=:include, Ladu=0.9, Laqu=0.55, L0=0.15, Ll=0.15, Ra=0.011, Lfd=0.2571,
        Rfd=0.0006, L1d=0.2, R1d=0.0354, L1q=0.2567, R1q=0.0428, initial_rotor_angle_rad=0,
        initial_fluxes_pu=Float64[])
    return EEWoundSynchronousMachine(1; rated_power_VA, rated_voltage_V, frequency_Hz, pole_pairs, field_current_A,
        zero_sequence, Ladu, Laqu, L0, Ll, Ra, Lfd, Rfd, L1d, R1d, L1q, R1q, L2q=1.0, R2q=1.0,
        initial_rotor_angle_rad, initial_fluxes_pu)
end

ee_sm_phase_ports(component::EEWoundSynchronousMachine) = component.zero_sequence ? 4 : 3
ee_sm_field_port(component::EEWoundSynchronousMachine) = ee_sm_phase_ports(component) + 1
ee_sm_rotor_port(component::EEWoundSynchronousMachine) = ee_sm_phase_ports(component) + 3

function port_domains(component::EEWoundSynchronousMachine)
    return (ntuple(_ -> Electrical, ee_sm_phase_ports(component) + 2)..., MechanicalRotational, MechanicalRotational)
end
component_states(component::EEWoundSynchronousMachine) = length(component.initial_states)
initial_states(component::EEWoundSynchronousMachine) = copy(component.initial_states)
has_state_dependent_coefficients(::EEWoundSynchronousMachine) = true

# 상태 번호: 1 ψ_d, 2 ψ_q, 3 ψ_fd, 4 ψ_1d, 5.. ψ_kq, 다음 ψ_0, 마지막 θ_r.
ee_sm_zero_state(component::EEWoundSynchronousMachine) = 5 + component.q_dampers

# d축 [−i_d, i_fd, i_1d]와 q축 [−i_q, i_1q, (i_2q)] (pu).
@inline function ee_sm_d_currents(component::EEWoundSynchronousMachine, view, point)
    fluxes = (state(point, view, 1), state(point, view, 3), state(point, view, 4))
    inverse = component.inverse_d
    return ntuple(row -> inverse[row, 1] * fluxes[1] + inverse[row, 2] * fluxes[2] + inverse[row, 3] * fluxes[3], 3)
end

@inline function ee_sm_q_current(component::EEWoundSynchronousMachine, view, point, row)
    current = component.inverse_q[row, 1] * state(point, view, 2)
    for k in 1:component.q_dampers
        current += component.inverse_q[row, k + 1] * state(point, view, 4 + k)
    end
    return current
end

@inline function ee_sm_zero_current(component::EEWoundSynchronousMachine, view, point)
    component.zero_sequence || return 0.0
    return -state(point, view, ee_sm_zero_state(component)) / component.zero_inductance
end

@inline ee_sm_electrical_angle(component::EEWoundSynchronousMachine, view, point) =
    component.pole_pairs * state(point, view, component_states(component))

@inline function evaluate!(residual, jacobian, component::EEWoundSynchronousMachine, view, point, mode)
    d_currents = ee_sm_d_currents(component, view, point)
    d_A = -d_currents[1]
    q_A = -ee_sm_q_current(component, view, point, 1)
    zero_A = ee_sm_zero_current(component, view, point)
    angle_rad = ee_sm_electrical_angle(component, view, point)
    total_A = 0.0
    for phase in 1:3
        current_A = component.base_current_A * ee_inverse_park(angle_rad, phase, d_A, q_A, zero_A)
        add_flow!(residual, view, phase, -current_A)
        total_A += current_A
    end
    if component.zero_sequence
        add_flow!(residual, view, 4, total_A)
    end
    field_port = ee_sm_field_port(component)
    field_A = component.field_base_current_A * d_currents[2]
    add_flow!(residual, view, field_port, field_A)
    add_flow!(residual, view, field_port + 1, -field_A)
    torque_N_m = component.base_torque_N_m * (state(point, view, 1) * q_A - state(point, view, 2) * d_A)
    rotor_port = ee_sm_rotor_port(component)
    add_flow!(residual, view, rotor_port, torque_N_m)
    add_flow!(residual, view, rotor_port + 1, -torque_N_m)
    return nothing
end

@inline function state_derivatives!(dx, component::EEWoundSynchronousMachine, view, point, mode)
    neutral_V = component.zero_sequence ? across(point, view, 4) : 0.0
    angle_rad = ee_sm_electrical_angle(component, view, point)
    scale = 1 / component.base_voltage_V
    d_V, q_V, zero_V = ee_park(angle_rad, scale * (across(point, view, 1) - neutral_V),
        scale * (across(point, view, 2) - neutral_V), scale * (across(point, view, 3) - neutral_V))
    rotor_port = ee_sm_rotor_port(component)
    speed_rad_s = across(point, view, rotor_port) - across(point, view, rotor_port + 1)
    rotor_speed = component.pole_pairs * speed_rad_s / component.base_speed_rad_s
    base_speed = component.base_speed_rad_s
    d_currents = ee_sm_d_currents(component, view, point)
    d_A = -d_currents[1]
    q_A = -ee_sm_q_current(component, view, point, 1)
    resistance = component.armature_resistance
    dx[view.states[1]] = base_speed * (d_V + rotor_speed * state(point, view, 2) + resistance * d_A)
    dx[view.states[2]] = base_speed * (q_V - rotor_speed * state(point, view, 1) + resistance * q_A)
    field_port = ee_sm_field_port(component)
    field_V = (across(point, view, field_port) - across(point, view, field_port + 1)) / component.field_base_voltage_V
    dx[view.states[3]] = base_speed * (field_V - component.field_resistance * d_currents[2])
    dx[view.states[4]] = -base_speed * component.d_damper_resistance * d_currents[3]
    for k in 1:component.q_dampers
        dx[view.states[4 + k]] = -base_speed * component.q_damper_resistances[k] *
            ee_sm_q_current(component, view, point, k + 1)
    end
    if component.zero_sequence
        dx[view.states[ee_sm_zero_state(component)]] = base_speed *
            (zero_V + resistance * ee_sm_zero_current(component, view, point))
    end
    dx[view.states[component_states(component)]] = speed_rad_s
    return nothing
end

"""
    SynchronousMachineModel1(; zero_sequence=:include, pole_pairs=4, stator_spec=:dq0, d_inductance_H=1.5e-4,
        q_inductance_H=2.1e-4, zero_inductance_H=1.2e-5, self_inductance_H=1.6e-4, inductance_fluctuation_H=-2e-5,
        mutual_inductance_H=2e-5, field_inductance_H=0.5, field_mutual_inductance_H=0.007, resistance_Ohm=0.08,
        field_resistance_Ohm=3, rotor_angle=:d_axis, inertia_kg_m2=0.01, damping_N_m_s_rad=0,
        initial_d_current_A=0, initial_q_current_A=0, initial_zero_current_A=0, initial_field_current_A=0,
        initial_speed_rad_s=0, initial_angle_rad=0)

Simscape Electrical Synchronous Machine Model 1.0 (계자 권선, 제동 권선 없음, 상수 인덕턴스, Y 권선)다.
SI dq0 식 (전동기 규약, 전류는 기계로 들어가는 쪽이 양, θ_e = N θ_r + 오프셋):

    L_d di_d/dt + L_mf di_f/dt = v_d − R_s i_d + N ω L_q i_q
    (3/2) L_mf di_d/dt + L_f di_f/dt = v_f − R_f i_f
    L_q di_q/dt = v_q − R_s i_q − N ω (L_d i_d + L_mf i_f),   L_0 di_0/dt = v_0 − R_s i_0
    T_e = (3/2) N [i_q (L_d i_d + L_mf i_f) − i_d i_q L_q],   J dω/dt = T_e − B ω + τ

포트 (a, b, c, R, C, [n], fd+, fd−). n은 `zero_sequence=:include`일 때만 있다. 계자 전류 i_f는 fd+로 들어간다.
`stator_spec=:self_mutual`은 (L_s, L_m, M_s)에서 L_d, L_q, L_0를 만든다 (PMSM과 같은 식).
표 (Tabulated) 선택지, 델타·개방 끝 권선, 열 포트는 없다.
"""
struct SynchronousMachineModel1 <: Component
    zero_sequence::Bool
    pole_pairs::Int
    d_inductance_H::Float64
    q_inductance_H::Float64
    zero_inductance_H::Float64
    field_inductance_H::Float64
    field_mutual_inductance_H::Float64
    resistance_Ohm::Float64
    field_resistance_Ohm::Float64
    angle_offset_rad::Float64
    inertia_kg_m2::Float64
    damping_N_m_s_rad::Float64
    initial_states::Vector{Float64}
end

function SynchronousMachineModel1(; zero_sequence=:include, pole_pairs=4, stator_spec=:dq0, d_inductance_H=1.5e-4,
        q_inductance_H=2.1e-4, zero_inductance_H=1.2e-5, self_inductance_H=1.6e-4, inductance_fluctuation_H=-2e-5,
        mutual_inductance_H=2e-5, field_inductance_H=0.5, field_mutual_inductance_H=0.007, resistance_Ohm=0.08,
        field_resistance_Ohm=3, rotor_angle=:d_axis, inertia_kg_m2=0.01, damping_N_m_s_rad=0,
        initial_d_current_A=0, initial_q_current_A=0, initial_zero_current_A=0, initial_field_current_A=0,
        initial_speed_rad_s=0, initial_angle_rad=0)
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
    d_H, q_H, zero_H = synchronous_machine_dq_inductances(stator_spec, d_inductance_H, q_inductance_H,
        zero_inductance_H, self_inductance_H, inductance_fluctuation_H, mutual_inductance_H)
    field_H = ee_positive_parameter(field_inductance_H, :field_inductance_H)
    mutual_H = finite_electrical_parameter(field_mutual_inductance_H, :field_mutual_inductance_H)
    # d축과 계자의 결합 행렬 [L_d L_mf; 1.5 L_mf L_f]이 정칙이어야 한다.
    if d_H * field_H - 1.5 * mutual_H^2 <= 0
        throw(ArgumentError("L_d L_f must exceed (3/2) L_mf²"))
    end
    has_zero = zero_sequence == :include
    states = [finite_electrical_parameter(initial_d_current_A, :initial_d_current_A),
        finite_electrical_parameter(initial_q_current_A, :initial_q_current_A)]
    if has_zero
        push!(states, finite_electrical_parameter(initial_zero_current_A, :initial_zero_current_A))
    end
    push!(states, finite_electrical_parameter(initial_field_current_A, :initial_field_current_A))
    push!(states, finite_electrical_parameter(initial_speed_rad_s, :initial_speed_rad_s))
    push!(states, finite_electrical_parameter(initial_angle_rad, :initial_angle_rad))
    return SynchronousMachineModel1(has_zero, Int(pole_pairs), d_H, q_H, zero_H, field_H, mutual_H,
        ee_positive_parameter(resistance_Ohm, :resistance_Ohm),
        ee_positive_parameter(field_resistance_Ohm, :field_resistance_Ohm), offset_rad,
        ee_positive_parameter(inertia_kg_m2, :inertia_kg_m2),
        ee_nonnegative_parameter(damping_N_m_s_rad, :damping_N_m_s_rad), states)
end

function port_domains(component::SynchronousMachineModel1)
    phases = (Electrical, Electrical, Electrical)
    rotor = (MechanicalRotational, MechanicalRotational)
    if component.zero_sequence
        return (phases..., rotor..., Electrical, Electrical, Electrical)
    end
    return (phases..., rotor..., Electrical, Electrical)
end
component_states(component::SynchronousMachineModel1) = length(component.initial_states)
component_internals(::SynchronousMachineModel1) = 1
initial_states(component::SynchronousMachineModel1) = copy(component.initial_states)
has_state_dependent_coefficients(::SynchronousMachineModel1) = true
ee_model1_field_state(component::SynchronousMachineModel1) = component.zero_sequence ? 4 : 3
ee_model1_speed_state(component::SynchronousMachineModel1) = ee_model1_field_state(component) + 1
momentum_states(component::SynchronousMachineModel1) = (ee_model1_speed_state(component),)
ee_model1_field_port(component::SynchronousMachineModel1) = component.zero_sequence ? 7 : 6

@inline function ee_model1_electrical_angle(component::SynchronousMachineModel1, view, point)
    return component.pole_pairs * state(point, view, component_states(component)) + component.angle_offset_rad
end

@inline ee_model1_zero_current(component::SynchronousMachineModel1, view, point) =
    component.zero_sequence ? state(point, view, 3) : 0.0

@inline function evaluate!(residual, jacobian, component::SynchronousMachineModel1, view, point, mode)
    angle_rad = ee_model1_electrical_angle(component, view, point)
    d_A = state(point, view, 1)
    q_A = state(point, view, 2)
    zero_A = ee_model1_zero_current(component, view, point)
    for phase in 1:3
        add_flow!(residual, view, phase, ee_inverse_park(angle_rad, phase, d_A, q_A, zero_A))
    end
    if component.zero_sequence
        add_flow!(residual, view, 6, -3 * zero_A)
    end
    field_port = ee_model1_field_port(component)
    field_A = state(point, view, ee_model1_field_state(component))
    add_flow!(residual, view, field_port, field_A)
    add_flow!(residual, view, field_port + 1, -field_A)
    return ee_stamp_rotor!(residual, jacobian, view, point, 5, 4, 1, ee_model1_speed_state(component))
end

@inline function state_derivatives!(dx, component::SynchronousMachineModel1, view, point, mode)
    angle_rad = ee_model1_electrical_angle(component, view, point)
    neutral_V = component.zero_sequence ? across(point, view, 6) : 0.0
    d_V, q_V, zero_V = ee_park(angle_rad, across(point, view, 1) - neutral_V, across(point, view, 2) - neutral_V,
        across(point, view, 3) - neutral_V)
    field_port = ee_model1_field_port(component)
    field_V = across(point, view, field_port) - across(point, view, field_port + 1)
    d_A = state(point, view, 1)
    q_A = state(point, view, 2)
    field_index = ee_model1_field_state(component)
    field_A = state(point, view, field_index)
    speed_index = ee_model1_speed_state(component)
    speed_rad_s = state(point, view, speed_index)
    electrical_speed = component.pole_pairs * speed_rad_s
    resistance_Ohm = component.resistance_Ohm
    d_H = component.d_inductance_H
    q_H = component.q_inductance_H
    field_H = component.field_inductance_H
    mutual_H = component.field_mutual_inductance_H
    d_flux_Wb = d_H * d_A + mutual_H * field_A
    # d축·계자 결합 식 [L_d L_mf; 1.5 L_mf L_f] [di_d; di_f] = [right_d; right_f]를 Cramer 공식으로 푼다.
    right_d = d_V - resistance_Ohm * d_A + electrical_speed * q_H * q_A
    right_f = field_V - component.field_resistance_Ohm * field_A
    determinant = d_H * field_H - 1.5 * mutual_H^2
    dx[view.states[1]] = (field_H * right_d - mutual_H * right_f) / determinant
    dx[view.states[field_index]] = (d_H * right_f - 1.5 * mutual_H * right_d) / determinant
    dx[view.states[2]] = (q_V - resistance_Ohm * q_A - electrical_speed * d_flux_Wb) / q_H
    if component.zero_sequence
        dx[view.states[3]] = (zero_V - resistance_Ohm * state(point, view, 3)) / component.zero_inductance_H
    end
    torque_N_m = 1.5 * component.pole_pairs * (q_A * d_flux_Wb - d_A * q_A * q_H)
    dx[view.states[speed_index]] = ee_rotor_acceleration(torque_N_m, speed_rad_s, internal(point, view, 1),
        component.inertia_kg_m2, component.damping_N_m_s_rad)
    dx[view.states[speed_index + 1]] = speed_rad_s
    return nothing
end

"""
    SimplifiedSynchronousMachine(; rated_power_VA=555e6, rated_voltage_V=24e3, frequency_Hz=60, pole_pairs=2,
        parameterization=:si, resistance_Ohm=0.0519, inductance_H=8.2589e-4, resistance_pu=0.05, inductance_pu=0.3,
        initial_currents_A=[0, 0, 0], initial_angle_rad=0)

Simscape Electrical Simplified Synchronous Machine (전압원 뒤 R, L)다. 포트 (a, b, c, n, R, C), 입력 1은 내부 전압
최댓값 E (상, SI [V]; `parameterization=:pu`이면 pu로 V_b = √(2/3) V_LL을 곱한다). θ_e = N θ_r:

    e_k = E sin(θ_e − 2π(k − 1)/3),   L di_k/dt = e_k − (v_k − v_n) − R i_k   (상 전류는 기계에서 나감)
    R 포트로 들어가는 토크 = Σ e_k i_k/ω (발전할 때 양, ω = ω_R − ω_C)

PC Simscape 측정 (docs/problems/311y-pc-probe.md 2절)으로 E가 최댓값, θ_e = 0에서 v_a가 0에서 오르는 sin, 토크 식을
확인했다. ω = 0이면 토크를 0으로 둔다 (Simscape는 0으로 나눔). pu 매개변수는 Z_b = V_LL²/S, L = X Z_b/ω_b다.
열 포트, pu 출력, 부하 조류 시작은 없다.
"""
struct SimplifiedSynchronousMachine <: Component
    pole_pairs::Int
    emf_scale::Float64
    resistance_Ohm::Float64
    inductance_H::Float64
    initial_states::Vector{Float64}
end

function SimplifiedSynchronousMachine(; rated_power_VA=555e6, rated_voltage_V=24e3, frequency_Hz=60, pole_pairs=2,
        parameterization=:si, resistance_Ohm=0.0519, inductance_H=8.2589e-4, resistance_pu=0.05, inductance_pu=0.3,
        initial_currents_A=[0, 0, 0], initial_angle_rad=0)
    if pole_pairs < 1
        throw(ArgumentError("pole_pairs must be at least 1"))
    end
    line_V = ee_positive_parameter(rated_voltage_V, :rated_voltage_V)
    impedance_Ohm = line_V^2 / ee_positive_parameter(rated_power_VA, :rated_power_VA)
    base_speed = 2pi * ee_positive_parameter(frequency_Hz, :frequency_Hz)
    if parameterization == :si
        resistance = ee_positive_parameter(resistance_Ohm, :resistance_Ohm)
        inductance = ee_positive_parameter(inductance_H, :inductance_H)
        scale = 1.0
    elseif parameterization == :pu
        resistance = ee_positive_parameter(resistance_pu, :resistance_pu) * impedance_Ohm
        inductance = ee_positive_parameter(inductance_pu, :inductance_pu) * impedance_Ohm / base_speed
        scale = sqrt(2 / 3) * line_V
    else
        throw(ArgumentError("parameterization must be :si or :pu"))
    end
    if length(initial_currents_A) != 3
        throw(ArgumentError("initial_currents_A must have 3 entries"))
    end
    states = vcat(Float64.(collect(initial_currents_A)), finite_electrical_parameter(initial_angle_rad,
        :initial_angle_rad))
    return SimplifiedSynchronousMachine(Int(pole_pairs), scale, resistance, inductance, states)
end

port_domains(::SimplifiedSynchronousMachine) = (Electrical, Electrical, Electrical, Electrical, MechanicalRotational,
    MechanicalRotational)
component_inputs(::SimplifiedSynchronousMachine) = 1
component_states(::SimplifiedSynchronousMachine) = 4
initial_states(component::SimplifiedSynchronousMachine) = copy(component.initial_states)
has_state_dependent_coefficients(::SimplifiedSynchronousMachine) = true

# 상 k 내부 전압 e_k = E sin(θ_e − 2π(k − 1)/3).
@inline function ee_simplified_emf(component::SimplifiedSynchronousMachine, view, point, phase)
    angle_rad = component.pole_pairs * state(point, view, 4)
    amplitude_V = component.emf_scale * input(point, view, 1)
    return amplitude_V * sin(angle_rad - 2pi * (phase - 1) / 3)
end

@inline function evaluate!(residual, jacobian, component::SimplifiedSynchronousMachine, view, point, mode)
    power_W = 0.0
    total_A = 0.0
    for phase in 1:3
        current_A = state(point, view, phase)
        add_flow!(residual, view, phase, -current_A)
        total_A += current_A
        power_W += ee_simplified_emf(component, view, point, phase) * current_A
    end
    add_flow!(residual, view, 4, total_A)
    speed_rad_s = across(point, view, 5) - across(point, view, 6)
    # 토크 = P/ω와 그 ω 편미분 −P/ω².
    if speed_rad_s != 0
        torque_N_m = power_W / speed_rad_s
        slope = -torque_N_m / speed_rad_s
        add_flow!(residual, view, 5, torque_N_m)
        add_flow!(residual, view, 6, -torque_N_m)
        stamp_conductance!(jacobian, view, 5, 6, slope)
    end
    return nothing
end

@inline function state_derivatives!(dx, component::SimplifiedSynchronousMachine, view, point, mode)
    neutral_V = across(point, view, 4)
    for phase in 1:3
        current_A = state(point, view, phase)
        terminal_V = across(point, view, phase) - neutral_V
        dx[view.states[phase]] = (ee_simplified_emf(component, view, point, phase) - terminal_V -
            component.resistance_Ohm * current_A) / component.inductance_H
    end
    dx[view.states[4]] = across(point, view, 5) - across(point, view, 6)
    return nothing
end
