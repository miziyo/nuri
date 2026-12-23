# 작업 312a: 과도·차과도 리액턴스 동기 기계 (Synchronous Machine Model 2.1, Synchronous Machine GENTPJ).
#
# 식 출처는 MathWorks 문서 (ee_lib 원본은 암호화 .sscp)다. 두 블록은 고정자에 자속 상태가 없다: 상 전류는 단자 전압과
# 차과도 내부 전압 (e''_d, e''_q)에서 대수식으로 정해진다. 기준값은 계자 권선 동기 기계 (311y)와 같다:
# V_b = √(2/3) V_LL, I_b = √2 S/(√3 V_LL), ω_b = 2π f, T_b = S N/ω_b. 영상 성분은 없다 (전류의 영상분 0).

"""
    EESubtransientMachine

Model 2.1과 GENTPJ의 공통 부품. 회전자 좌표 pu 고정자 식 (발전기 규약, 전류는 기계에서 나감):

    e_d = s e''_d − R_a i_d + X''_q i_q,   e_q = s e''_q − X''_d i_d − R_a i_q

이다. s는 Model 2.1에서 1, GENTPJ에서 ω_r (pu 회전자 속도)다. 토크는 T_e = e''_d i_d + e''_q i_q − (X''_d − X''_q) i_d i_q다.
상태 식과 포트는 생성자 `SynchronousMachineModel21`, `SynchronousMachineGENTPJ`를 본다.
상 전류가 단자 전압에 바로 달려 있어 야코비안은 `LocalDual`로 구한다.
"""
struct EESubtransientMachine <: Component
    gentpj::Bool
    pole_pairs::Int
    base_voltage_V::Float64
    base_current_A::Float64
    base_speed_rad_s::Float64
    base_torque_N_m::Float64
    armature_resistance::Float64
    d_reactance::Float64
    q_reactance::Float64
    d_transient_reactance::Float64
    q_transient_reactance::Float64
    d_subtransient_reactance::Float64
    q_subtransient_reactance::Float64
    d_transient_time_s::Float64
    q_transient_time_s::Float64
    d_subtransient_time_s::Float64
    q_subtransient_time_s::Float64
    # Model 2.1 계자: 저항 [Ω]과 무부하 정격 계자 전류 I_fd0 [A] (E_fd = i_fd/I_fd0).
    field_resistance_Ohm::Float64
    field_rated_current_A::Float64
    initial_states::Vector{Float64}
end

"""
    synchronous_standard_parameters(; frequency_Hz, Ladu, Laqu, Ll, Lfd, L1d, L1q, Rfd, R1d, R1q,
                                    exact_time_constants=true)

기본 (fundamental) pu 매개변수에서 표준 매개변수를 구한다. `exact_time_constants=false`면 고전 근사식 (Kundur)이다:

    X_d = L_l + L_adu,   X_q = L_l + L_aqu,   X'_d = L_l + L_adu L_fd/(L_adu + L_fd)
    X''_d = L_l + 1/(1/L_adu + 1/L_fd + 1/L_1d),   X''_q = L_l + L_aqu L_1q/(L_aqu + L_1q)
    T'_d0 = (L_adu + L_fd)/(ω_b R_fd),   T''_d0 = (L_1d + L_adu L_fd/(L_adu + L_fd))/(ω_b R_1d)
    T''_q0 = (L_aqu + L_1q)/(ω_b R_1q)

Round Rotor 문서 기본값 (L_adu 1.66, L_fd 0.165 …)에서 문서 표준 기본값 (X'_d 0.3, X''_d 0.23, T'_d0 8 s, T''_d0 0.03 s)이
나온다.

`exact_time_constants=true` (기본, Simscape, docs/problems/173 28번)면 d축 두 회전자 회로 식의 정확한 근을 쓴다.
개방 회로 시간 상수 T₁ > T₂는 s² − (a + b) s + a c = 0의 근이다 (a = (L_adu + L_fd)/(ω_b R_fd), b = (L_adu + L_1d)/(ω_b R_1d),
c = (L_1d + L_adu ∥ L_fd)/(ω_b R_1d)). 단락 시간 상수 T₃ > T₄는 L_adu 자리에 L_adu ∥ L_l을 넣은 같은 식의 근이다.
T'_d0 = T₁, T''_d0 = T₂, 1/X'_d = (1/X_d) [1 − (1 − T₁/T₃)(1 − T₂/T₃)/(1 − T₄/T₃)]이다. X''_d, q축은 고전 식과 같다.
"""
function synchronous_standard_parameters(; frequency_Hz, Ladu, Laqu, Ll, Lfd, L1d, L1q, Rfd, R1d, R1q,
                                         exact_time_constants=true)
    base_speed = 2pi * frequency_Hz
    field_parallel = Ladu * Lfd / (Ladu + Lfd)
    Xd = Ll + Ladu
    Xd1 = Ll + field_parallel
    Td01 = (Ladu + Lfd) / (base_speed * Rfd)
    Td02 = (L1d + field_parallel) / (base_speed * R1d)
    if exact_time_constants
        open_long, open_short = ee_d_axis_time_constants(base_speed, Ladu, Lfd, L1d, Rfd, R1d)
        leakage = 1 / (1 / Ladu + 1 / Ll)
        short_long, short_short = ee_d_axis_time_constants(base_speed, leakage, Lfd, L1d, Rfd, R1d)
        ratio = (1 - open_long / short_long) * (1 - open_short / short_long) / (1 - short_short / short_long)
        Xd1 = Xd / (1 - ratio)
        Td01 = open_long
        Td02 = open_short
    end
    return (Xd=Xd, Xq=Ll + Laqu, Xd1=Xd1,
        Xd2=Ll + 1 / (1 / Ladu + 1 / Lfd + 1 / L1d), Xq2=Ll + Laqu * L1q / (Laqu + L1q),
        Td01=Td01, Td02=Td02, Tq02=(Laqu + L1q) / (base_speed * R1q))
end

# d축 두 회전자 회로 (계자, 제동)의 시간 상수 두 개 (큰 것 먼저). mutual은 L_adu (개방) 또는 L_adu ∥ L_l (단락)이다.
function ee_d_axis_time_constants(base_speed, mutual, Lfd, L1d, Rfd, R1d)
    field_s = (mutual + Lfd) / (base_speed * Rfd)
    damper_s = (mutual + L1d) / (base_speed * R1d)
    coupled_s = (L1d + mutual * Lfd / (mutual + Lfd)) / (base_speed * R1d)
    total = field_s + damper_s
    root = sqrt(total^2 - 4 * field_s * coupled_s)
    return (total + root) / 2, (total - root) / 2
end

function EESubtransientMachine(gentpj; rated_power_VA, rated_voltage_V, frequency_Hz, pole_pairs, Ra, Xd, Xq, Xd1,
        Xq1, Xd2, Xq2, Td01, Tq01, Td02, Tq02, field_resistance_Ohm, field_rated_current_A, initial_angle_rad,
        initial_voltages_pu)
    if pole_pairs < 1
        throw(ArgumentError("pole_pairs must be at least 1"))
    end
    power = ee_positive_parameter(rated_power_VA, :rated_power_VA)
    line_V = ee_positive_parameter(rated_voltage_V, :rated_voltage_V)
    base_speed = 2pi * ee_positive_parameter(frequency_Hz, :frequency_Hz)
    if Xd2 <= 0 || Xd2 >= Xd1 || Xd1 >= Xd
        throw(ArgumentError("reactances must satisfy 0 < X''_d < X'_d < X_d"))
    end
    if Xq2 <= 0 || Xq2 >= Xq
        throw(ArgumentError("reactances must satisfy 0 < X''_q < X_q"))
    end
    if gentpj && (Xq1 <= Xq2 || Xq1 >= Xq)
        throw(ArgumentError("reactances must satisfy X''_q < X'_q < X_q"))
    end
    if Td02 <= 0 || Td01 <= Td02 || Tq02 <= 0
        throw(ArgumentError("time constants must satisfy 0 < T''_d0 < T'_d0 and T''_q0 > 0"))
    end
    if gentpj && Tq01 <= Tq02
        throw(ArgumentError("time constants must satisfy T''_q0 < T'_q0"))
    end
    state_count = gentpj ? 4 : 3
    voltages = Float64.(collect(initial_voltages_pu))
    if isempty(voltages)
        voltages = zeros(state_count)
    elseif length(voltages) != state_count
        throw(ArgumentError("initial_voltages_pu must have $state_count entries"))
    end
    states = vcat(voltages, finite_electrical_parameter(initial_angle_rad, :initial_angle_rad))
    return EESubtransientMachine(gentpj, Int(pole_pairs), sqrt(2 / 3) * line_V, sqrt(2) * power / (sqrt(3) * line_V),
        base_speed, power * pole_pairs / base_speed, ee_nonnegative_parameter(Ra, :Ra), Float64(Xd), Float64(Xq),
        Float64(Xd1), Float64(Xq1), Float64(Xd2), Float64(Xq2), Float64(Td01), Float64(Tq01), Float64(Td02),
        Float64(Tq02), Float64(field_resistance_Ohm), Float64(field_rated_current_A), states)
end

"""
    SynchronousMachineModel21(; rated_power_VA=555e6, rated_voltage_V=24e3, frequency_Hz=60, pole_pairs=1,
        parameterization=:fundamental, field_current_A=1300, Ladu=1.66, Laqu=1.61, Ll=0.15, Ra=0.003, Lfd=0.165,
        Rfd=0.0006, L1d=0.1713, R1d=0.0284, L1q=0.1066, R1q=0.065, Xd=1.81, Xq=1.76, Xd1=0.3, Xd2=0.23, Xq2=0.25,
        Td01=8, Td02=0.03, Tq02=0.07, initial_angle_rad=0, initial_voltages_pu=Float64[], exact_time_constants=true)

Simscape Electrical Synchronous Machine Model 2.1 (d축 계자 + 제동 권선 하나, q축 제동 권선 하나)다.
포트 (a, b, c, fd+, fd−, R, C). 문서의 n 포트는 쓰이지 않아 없다. 상태 [e''_d, e'_q, e''_q] (pu)와 회전자각 θ_r:

    de''_d/dt = ((X_q − X''_q) i_q − e''_d)/T''_q0
    de'_q/dt = (E_fd − (X_d − X'_d) i_d − e'_q)/T'_d0
    de''_q/dt = (e'_q − (X'_d − X''_d) i_d − e''_q)/T''_d0

계자 권선은 저항이다 (상호 pu e_fd = R_fd i_fd). R_fd,SI = R_fd S/(L_adu I_fd0)²이고 E_fd = i_fd/I_fd0
(비상호 pu, 무부하 정격 전압에서 1)다. `parameterization=:fundamental`은 `synchronous_standard_parameters`로 표준
매개변수를 구하고, `:standard`는 X, T를 그대로 쓴다 (L_adu = X_d − X_l, R_fd는 X'_d와 T'_d0에서 되돌린다).
고정자 식은 `EESubtransientMachine`을 본다. 단락 시간 상수 입력, 열 포트, 부하 조류 시작은 없다.
"""
function SynchronousMachineModel21(; rated_power_VA=555e6, rated_voltage_V=24e3, frequency_Hz=60, pole_pairs=1,
        parameterization=:fundamental, field_current_A=1300, Ladu=1.66, Laqu=1.61, Ll=0.15, Ra=0.003, Lfd=0.165,
        Rfd=0.0006, L1d=0.1713, R1d=0.0284, L1q=0.1066, R1q=0.065, Xd=1.81, Xq=1.76, Xd1=0.3, Xd2=0.23, Xq2=0.25,
        Td01=8, Td02=0.03, Tq02=0.07, initial_angle_rad=0, initial_voltages_pu=Float64[], exact_time_constants=true)
    frequency = ee_positive_parameter(frequency_Hz, :frequency_Hz)
    if parameterization == :fundamental
        standard = synchronous_standard_parameters(; frequency_Hz=frequency, Ladu, Laqu, Ll, Lfd, L1d, L1q, Rfd, R1d,
            R1q, exact_time_constants=Bool(exact_time_constants))
        mutual_d = ee_positive_parameter(Ladu, :Ladu)
        field_resistance = ee_positive_parameter(Rfd, :Rfd)
    elseif parameterization == :standard
        standard = (; Xd, Xq, Xd1, Xd2, Xq2, Td01, Td02, Tq02)
        mutual_d = ee_positive_parameter(Xd - Ll, :Ladu)
        # X'_d − X_l = L_adu L_fd/(L_adu + L_fd)에서 L_fd를 되돌리고 T'_d0에서 R_fd를 구한다.
        transient = Xd1 - Ll
        field_leakage = mutual_d * transient / (mutual_d - transient)
        field_resistance = (mutual_d + field_leakage) / (2pi * frequency * Td01)
    else
        throw(ArgumentError("parameterization must be :fundamental or :standard"))
    end
    rated_field_A = ee_positive_parameter(field_current_A, :field_current_A)
    field_base_A = mutual_d * rated_field_A
    field_ohm = field_resistance * ee_positive_parameter(rated_power_VA, :rated_power_VA) / field_base_A^2
    return EESubtransientMachine(false; rated_power_VA, rated_voltage_V, frequency_Hz=frequency, pole_pairs, Ra,
        Xd=standard.Xd, Xq=standard.Xq, Xd1=standard.Xd1, Xq1=standard.Xq, Xd2=standard.Xd2, Xq2=standard.Xq2,
        Td01=standard.Td01, Tq01=standard.Td01, Td02=standard.Td02, Tq02=standard.Tq02,
        field_resistance_Ohm=field_ohm, field_rated_current_A=rated_field_A, initial_angle_rad, initial_voltages_pu)
end

"""
    SynchronousMachineGENTPJ(; rated_power_VA=555e6, rated_voltage_V=24e3, frequency_Hz=60, pole_pairs=1, Ra=0.003,
        Xl=0.15, Xd=1.81, Xq=1.76, Xd1=0.3, Xq1=0.65, Xd2=0.23, Xq2=0.25, Td01=8, Td02=0.03, Tq01=1, Tq02=0.07,
        initial_angle_rad=0, initial_voltages_pu=Float64[])

Simscape Electrical Synchronous Machine GENTPJ (포화 None)다. 포트 (a, b, c, R, C), 입력 1은 계자 전압 E_fd (pu).
상태 [e''_d, e''_q, e'_d, e'_q] (pu)와 회전자각 θ_r:

    de''_d/dt = ((e'_d − e''_d) + i_q (X'_q − X''_q))/T''_q0,   de''_q/dt = ((e'_q − e''_q) − i_d (X'_d − X''_d))/T''_d0
    de'_d/dt = (e''_d (X_q − X'_q) − e'_d (X_q − X''_q))/((X'_q − X''_q) T'_q0)
    de'_q/dt = E_fd/T'_d0 + (e''_q (X_d − X'_d) − e'_q (X_d − X''_d))/((X'_d − X''_d) T'_d0)

고정자 식은 `EESubtransientMachine` (s = ω_r)을 본다. 포화 (S_d, S_q, K_is), 열 포트, pu 출력, 부하 조류 시작은 없다.
X_l은 포화가 없으면 식에서 빠진다.
"""
function SynchronousMachineGENTPJ(; rated_power_VA=555e6, rated_voltage_V=24e3, frequency_Hz=60, pole_pairs=1,
        Ra=0.003, Xl=0.15, Xd=1.81, Xq=1.76, Xd1=0.3, Xq1=0.65, Xd2=0.23, Xq2=0.25, Td01=8, Td02=0.03, Tq01=1,
        Tq02=0.07, initial_angle_rad=0, initial_voltages_pu=Float64[])
    if Xl <= 0 || Xl >= Xd2 || Xl >= Xq2
        throw(ArgumentError("Xl must be positive and below the subtransient reactances"))
    end
    return EESubtransientMachine(true; rated_power_VA, rated_voltage_V, frequency_Hz, pole_pairs, Ra, Xd, Xq, Xd1,
        Xq1, Xd2, Xq2, Td01, Tq01, Td02, Tq02, field_resistance_Ohm=1.0, field_rated_current_A=1.0, initial_angle_rad,
        initial_voltages_pu)
end

function port_domains(component::EESubtransientMachine)
    rotor = (MechanicalRotational, MechanicalRotational)
    if component.gentpj
        return (Electrical, Electrical, Electrical, rotor...)
    end
    return (Electrical, Electrical, Electrical, Electrical, Electrical, rotor...)
end
component_inputs(component::EESubtransientMachine) = component.gentpj ? 1 : 0
component_states(component::EESubtransientMachine) = length(component.initial_states)
initial_states(component::EESubtransientMachine) = copy(component.initial_states)
has_state_dependent_coefficients(::EESubtransientMachine) = true
is_linear(::EESubtransientMachine) = false
ee_subtransient_rotor_port(component::EESubtransientMachine) = component.gentpj ? 4 : 6

# 차과도 내부 전압 (e''_d, e''_q)의 상태 번호.
ee_subtransient_d_state(component::EESubtransientMachine) = 1
ee_subtransient_q_state(component::EESubtransientMachine) = component.gentpj ? 2 : 3

"""
    subtransient_currents(component, angle_rad, voltage_a, voltage_b, voltage_c, speed_pu, d_emf, q_emf)

고정자 대수식을 풀어 (i_d, i_q) (pu)를 돌려준다. [−R_a X''_q; −X''_d −R_a] [i_d; i_q] = [e_d − s e''_d; e_q − s e''_q]
(det = R_a² + X''_d X''_q). 전압 인자는 이중수일 수 있다.
"""
@inline function subtransient_currents(component::EESubtransientMachine, angle_rad, voltage_a, voltage_b, voltage_c,
        speed_pu, d_emf, q_emf)
    scale = 1 / component.base_voltage_V
    d_V, q_V, _ = ee_park(angle_rad, scale * voltage_a, scale * voltage_b, scale * voltage_c)
    emf_scale = component.gentpj ? speed_pu : 1.0
    first_row = d_V - emf_scale * d_emf
    second_row = q_V - emf_scale * q_emf
    resistance = component.armature_resistance
    d_reactance = component.d_subtransient_reactance
    q_reactance = component.q_subtransient_reactance
    determinant = resistance^2 + d_reactance * q_reactance
    d_A = (-resistance * first_row - q_reactance * second_row) / determinant
    q_A = (d_reactance * first_row - resistance * second_row) / determinant
    return d_A, q_A
end

@inline ee_subtransient_torque(component::EESubtransientMachine, d_emf, q_emf, d_A, q_A) =
    d_emf * d_A + q_emf * q_A -
    (component.d_subtransient_reactance - component.q_subtransient_reactance) * d_A * q_A

@inline function ee_subtransient_angle(component::EESubtransientMachine, view, point)
    return component.pole_pairs * state(point, view, component_states(component))
end

@inline function evaluate!(residual, jacobian, component::EESubtransientMachine, view, point, mode)
    angle_rad = ee_subtransient_angle(component, view, point)
    d_emf = state(point, view, ee_subtransient_d_state(component))
    q_emf = state(point, view, ee_subtransient_q_state(component))
    rotor_port = ee_subtransient_rotor_port(component)
    # 국소 미지수: 상 전압 3개, 회전자 R·C 각속도.
    ports = (1, 2, 3, rotor_port, rotor_port + 1)
    voltage_a, voltage_b, voltage_c, speed_R, speed_C = seed_duals(ntuple(k -> across(point, view, ports[k]), 5))
    speed_pu = component.pole_pairs * (speed_R - speed_C) / component.base_speed_rad_s
    d_A, q_A = subtransient_currents(component, angle_rad, voltage_a, voltage_b, voltage_c, speed_pu, d_emf, q_emf)
    flows = (-component.base_current_A * ee_inverse_park(angle_rad, 1, d_A, q_A, 0.0),
        -component.base_current_A * ee_inverse_park(angle_rad, 2, d_A, q_A, 0.0),
        -component.base_current_A * ee_inverse_park(angle_rad, 3, d_A, q_A, 0.0),
        component.base_torque_N_m * ee_subtransient_torque(component, d_emf, q_emf, d_A, q_A))
    flow_ports = (1, 2, 3, rotor_port)
    for k in 1:4
        add_flow!(residual, view, flow_ports[k], dual_value(flows[k]))
        row = port_node(view, flow_ports[k])
        for j in 1:5
            add_jacobian!(jacobian, row, port_node(view, ports[j]), flows[k].partials[j])
        end
    end
    # C 포트 토크는 R 포트의 반대다.
    add_flow!(residual, view, rotor_port + 1, -dual_value(flows[4]))
    row = port_node(view, rotor_port + 1)
    for j in 1:5
        add_jacobian!(jacobian, row, port_node(view, ports[j]), -flows[4].partials[j])
    end
    if !component.gentpj
        stamp_conductance!(jacobian, view, 4, 5, 1 / component.field_resistance_Ohm)
        add_flow!(residual, view, 4, (across(point, view, 4) - across(point, view, 5)) / component.field_resistance_Ohm)
        add_flow!(residual, view, 5, -(across(point, view, 4) - across(point, view, 5)) /
            component.field_resistance_Ohm)
    end
    return nothing
end

@inline function state_derivatives!(dx, component::EESubtransientMachine, view, point, mode)
    angle_rad = ee_subtransient_angle(component, view, point)
    rotor_port = ee_subtransient_rotor_port(component)
    speed_rad_s = across(point, view, rotor_port) - across(point, view, rotor_port + 1)
    speed_pu = component.pole_pairs * speed_rad_s / component.base_speed_rad_s
    d_emf = state(point, view, ee_subtransient_d_state(component))
    q_emf = state(point, view, ee_subtransient_q_state(component))
    d_A, q_A = subtransient_currents(component, angle_rad, across(point, view, 1), across(point, view, 2),
        across(point, view, 3), speed_pu, d_emf, q_emf)
    Xd = component.d_reactance
    Xq = component.q_reactance
    Xd1 = component.d_transient_reactance
    Xq1 = component.q_transient_reactance
    Xd2 = component.d_subtransient_reactance
    Xq2 = component.q_subtransient_reactance
    if component.gentpj
        field_pu = input(point, view, 1)
        d_transient = state(point, view, 3)
        q_transient = state(point, view, 4)
        dx[view.states[1]] = ((d_transient - d_emf) + q_A * (Xq1 - Xq2)) / component.q_subtransient_time_s
        dx[view.states[2]] = ((q_transient - q_emf) - d_A * (Xd1 - Xd2)) / component.d_subtransient_time_s
        dx[view.states[3]] = (d_emf * (Xq - Xq1) - d_transient * (Xq - Xq2)) / ((Xq1 - Xq2) *
            component.q_transient_time_s)
        dx[view.states[4]] = field_pu / component.d_transient_time_s + (q_emf * (Xd - Xd1) - q_transient * (Xd - Xd2)) /
            ((Xd1 - Xd2) * component.d_transient_time_s)
    else
        field_A = (across(point, view, 4) - across(point, view, 5)) / component.field_resistance_Ohm
        field_pu = field_A / component.field_rated_current_A
        q_transient = state(point, view, 2)
        dx[view.states[1]] = ((Xq - Xq2) * q_A - d_emf) / component.q_subtransient_time_s
        dx[view.states[2]] = (field_pu - (Xd - Xd1) * d_A - q_transient) / component.d_transient_time_s
        dx[view.states[3]] = (q_transient - (Xd1 - Xd2) * d_A - q_emf) / component.d_subtransient_time_s
    end
    dx[view.states[component_states(component)]] = speed_rad_s
    return nothing
end
