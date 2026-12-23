# 작업 312i: Simscape Electrical Synchronous Machine (Six-Phase).
#
# 식 출처는 MathWorks 문서 (ee_lib 원본은 암호화 .sscp)다. 회전자 좌표계 pu 식이고 전동기 규약 (상 전류는 기계로
# 들어가는 쪽이 양)이다. 두 고정자 묶음 ABC, XYZ는 30° 어긋나 있고 L_md, L_mq를 회전자와 함께 나눈다 (묶음 사이
# 누설 상호 인덕턴스는 없다). 기준값은 PC Simscape 측정으로 확인했다 (docs/problems/312i-pc-latch-probe.md).

"""
    SynchronousMachineSixPhase(; rated_power_VA=100e3, rated_voltage_V=240, frequency_Hz=60, pole_pairs=2,
        zero_sequence=:include, rotor_angle=:d_axis, Rs=0.0288, Ll=0.0969, Lmd=1.9583, Lmq=0.9045, Rfd=0.0028,
        Llfd=0.0813, Rkd=0.0041, Llkd=0.0918, Rkq=0.0043, Llkq=0.1174, initial_rotor_angle_rad=0,
        initial_fluxes_pu=Float64[])

Simscape Electrical Synchronous Machine (Six-Phase) (기본 매개변수, pu)다. 상태 (pu 자속): ψ_d1, ψ_q1, ψ_d2, ψ_q2,
ψ'_fd, ψ'_kd, ψ'_kq, (ψ_01, ψ_02), 그리고 회전자 기계각 θ_r. ω_r = N ω/ω_b, 전기각 θ_e = N θ_r + θ_off
(`rotor_angle=:d_axis`면 θ_off = 0, `:q_axis`면 −π/2). 묶음 j의 dq0 값은 Park 변환 (ABC는 θ_e, XYZ는 θ_e − π/6)이다.

    dψ_dj/dt = ω_b (v_dj − R_s i_dj + ω_r ψ_qj),   dψ_qj/dt = ω_b (v_qj − R_s i_qj − ω_r ψ_dj),   dψ_0j/dt = ω_b (v_0j − R_s i_0j)
    dψ'_fd/dt = ω_b (v'_fd − R'_fd i'_fd),   dψ'_kd/dt = −ω_b R'_kd i'_kd,   dψ'_kq/dt = −ω_b R'_kq i'_kq
    [ψ_d1; ψ_d2; ψ'_fd; ψ'_kd] = (L_md 1 + diag(L_l, L_l, L'_lfd, L'_lkd)) [i_d1; i_d2; i'_fd; i'_kd]
    [ψ_q1; ψ_q2; ψ'_kq] = (L_mq 1 + diag(L_l, L_l, L'_lkq)) [i_q1; i_q2; i'_kq],   ψ_0j = L_l i_0j
    T_e = Σ_j (ψ_dj i_qj − ψ_qj i_dj)   (회전자를 돌리는 쪽이 양)

기준 전력은 묶음마다 S/2다: V_b = √(2/3) V_LL, I_b = √2 (S/2)/(√3 V_LL), 토크 T_b = (S/2) N/ω_b.
계자 포트 값은 고정자로 환산한 값 그대로라 기준도 같다: v'_fd = v_fd/V_b, i_fd = I_b i'_fd.
포트 (a, b, c, x, y, z, (n1, n2), fd+, fd−, R, C). 열 포트, 포화, 부하 조류 시작은 없다.
"""
struct SynchronousMachineSixPhase <: Component
    zero_sequence::Bool
    pole_pairs::Int
    angle_offset_rad::Float64
    base_voltage_V::Float64
    base_current_A::Float64
    base_speed_rad_s::Float64
    base_torque_N_m::Float64
    stator_resistance::Float64
    field_resistance::Float64
    d_damper_resistance::Float64
    q_damper_resistance::Float64
    leakage::Float64
    inverse_d::Matrix{Float64}
    inverse_q::Matrix{Float64}
    initial_states::Vector{Float64}
end

function SynchronousMachineSixPhase(; rated_power_VA=100e3, rated_voltage_V=240, frequency_Hz=60, pole_pairs=2,
        zero_sequence=:include, rotor_angle=:d_axis, Rs=0.0288, Ll=0.0969, Lmd=1.9583, Lmq=0.9045, Rfd=0.0028,
        Llfd=0.0813, Rkd=0.0041, Llkd=0.0918, Rkq=0.0043, Llkq=0.1174, initial_rotor_angle_rad=0,
        initial_fluxes_pu=Float64[])
    if zero_sequence ∉ (:include, :exclude)
        throw(ArgumentError("zero_sequence must be :include or :exclude"))
    end
    if rotor_angle ∉ (:d_axis, :q_axis)
        throw(ArgumentError("rotor_angle must be :d_axis or :q_axis"))
    end
    if pole_pairs < 1
        throw(ArgumentError("pole_pairs must be at least 1"))
    end
    power = ee_positive_parameter(rated_power_VA, :rated_power_VA)
    line_V = ee_positive_parameter(rated_voltage_V, :rated_voltage_V)
    base_speed = 2pi * ee_positive_parameter(frequency_Hz, :frequency_Hz)
    base_V = sqrt(2 / 3) * line_V
    # 묶음마다 기준 전력 S/2.
    group_power = power / 2
    base_A = sqrt(2) * group_power / (sqrt(3) * line_V)
    leakage = ee_positive_parameter(Ll, :Ll)
    mutual_d = ee_positive_parameter(Lmd, :Lmd)
    mutual_q = ee_positive_parameter(Lmq, :Lmq)
    matrix_d = fill(mutual_d, 4, 4)
    matrix_d[1, 1] += leakage
    matrix_d[2, 2] += leakage
    matrix_d[3, 3] += ee_positive_parameter(Llfd, :Llfd)
    matrix_d[4, 4] += ee_positive_parameter(Llkd, :Llkd)
    matrix_q = fill(mutual_q, 3, 3)
    matrix_q[1, 1] += leakage
    matrix_q[2, 2] += leakage
    matrix_q[3, 3] += ee_positive_parameter(Llkq, :Llkq)
    has_zero = zero_sequence == :include
    flux_count = has_zero ? 9 : 7
    fluxes = Float64.(collect(initial_fluxes_pu))
    if isempty(fluxes)
        fluxes = zeros(flux_count)
    elseif length(fluxes) != flux_count
        throw(ArgumentError("initial_fluxes_pu must have $flux_count entries"))
    end
    states = vcat(fluxes, finite_electrical_parameter(initial_rotor_angle_rad, :initial_rotor_angle_rad))
    return SynchronousMachineSixPhase(has_zero, Int(pole_pairs), rotor_angle == :q_axis ? -pi / 2 : 0.0, base_V,
        base_A, base_speed, group_power * pole_pairs / base_speed, ee_nonnegative_parameter(Rs, :Rs),
        ee_positive_parameter(Rfd, :Rfd), ee_positive_parameter(Rkd, :Rkd), ee_positive_parameter(Rkq, :Rkq), leakage,
        inv(matrix_d), inv(matrix_q), states)
end

ee_six_phase_stator_ports(component::SynchronousMachineSixPhase) = component.zero_sequence ? 8 : 6
ee_six_phase_field_port(component::SynchronousMachineSixPhase) = ee_six_phase_stator_ports(component) + 1
ee_six_phase_rotor_port(component::SynchronousMachineSixPhase) = ee_six_phase_stator_ports(component) + 3

port_domains(component::SynchronousMachineSixPhase) =
    (ntuple(_ -> Electrical, ee_six_phase_stator_ports(component) + 2)..., MechanicalRotational, MechanicalRotational)
component_states(component::SynchronousMachineSixPhase) = length(component.initial_states)
initial_states(component::SynchronousMachineSixPhase) = copy(component.initial_states)
has_state_dependent_coefficients(::SynchronousMachineSixPhase) = true

# 상태 번호: 1 ψ_d1, 2 ψ_q1, 3 ψ_d2, 4 ψ_q2, 5 ψ'_fd, 6 ψ'_kd, 7 ψ'_kq, (8 ψ_01, 9 ψ_02), 마지막 θ_r.
# d축 전류 [i_d1, i_d2, i'_fd, i'_kd], q축 전류 [i_q1, i_q2, i'_kq] (pu).
@inline function ee_six_phase_d_currents(component::SynchronousMachineSixPhase, view, point)
    fluxes = (state(point, view, 1), state(point, view, 3), state(point, view, 5), state(point, view, 6))
    inverse = component.inverse_d
    return ntuple(row -> inverse[row, 1] * fluxes[1] + inverse[row, 2] * fluxes[2] + inverse[row, 3] * fluxes[3] +
        inverse[row, 4] * fluxes[4], 4)
end

@inline function ee_six_phase_q_currents(component::SynchronousMachineSixPhase, view, point)
    fluxes = (state(point, view, 2), state(point, view, 4), state(point, view, 7))
    inverse = component.inverse_q
    return ntuple(row -> inverse[row, 1] * fluxes[1] + inverse[row, 2] * fluxes[2] + inverse[row, 3] * fluxes[3], 3)
end

@inline ee_six_phase_zero_current(component::SynchronousMachineSixPhase, view, point, group) =
    component.zero_sequence ? state(point, view, 7 + group) / component.leakage : 0.0

# 묶음 j (1 = ABC, 2 = XYZ)의 Park 각.
@inline ee_six_phase_angle(component::SynchronousMachineSixPhase, view, point, group) =
    component.pole_pairs * state(point, view, component_states(component)) + component.angle_offset_rad -
    (group - 1) * pi / 6

@inline function evaluate!(residual, jacobian, component::SynchronousMachineSixPhase, view, point, mode)
    d_currents = ee_six_phase_d_currents(component, view, point)
    q_currents = ee_six_phase_q_currents(component, view, point)
    for group in 1:2
        angle_rad = ee_six_phase_angle(component, view, point, group)
        zero_A = ee_six_phase_zero_current(component, view, point, group)
        total_A = 0.0
        for phase in 1:3
            current_A = component.base_current_A *
                ee_inverse_park(angle_rad, phase, d_currents[group], q_currents[group], zero_A)
            add_flow!(residual, view, 3 * (group - 1) + phase, current_A)
            total_A += current_A
        end
        if component.zero_sequence
            add_flow!(residual, view, 6 + group, -total_A)
        end
    end
    field_port = ee_six_phase_field_port(component)
    field_A = component.base_current_A * d_currents[3]
    add_flow!(residual, view, field_port, field_A)
    add_flow!(residual, view, field_port + 1, -field_A)
    torque = 0.0
    for group in 1:2
        torque += state(point, view, 2 * group - 1) * q_currents[group] - state(point, view, 2 * group) * d_currents[group]
    end
    torque_N_m = component.base_torque_N_m * torque
    rotor_port = ee_six_phase_rotor_port(component)
    add_flow!(residual, view, rotor_port, -torque_N_m)
    add_flow!(residual, view, rotor_port + 1, torque_N_m)
    return nothing
end

@inline function state_derivatives!(dx, component::SynchronousMachineSixPhase, view, point, mode)
    rotor_port = ee_six_phase_rotor_port(component)
    speed_rad_s = across(point, view, rotor_port) - across(point, view, rotor_port + 1)
    rotor_speed = component.pole_pairs * speed_rad_s / component.base_speed_rad_s
    base_speed = component.base_speed_rad_s
    d_currents = ee_six_phase_d_currents(component, view, point)
    q_currents = ee_six_phase_q_currents(component, view, point)
    resistance = component.stator_resistance
    scale = 1 / component.base_voltage_V
    for group in 1:2
        first_port = 3 * (group - 1)
        neutral_V = component.zero_sequence ? across(point, view, 6 + group) : 0.0
        d_V, q_V, zero_V = ee_park(ee_six_phase_angle(component, view, point, group),
            scale * (across(point, view, first_port + 1) - neutral_V),
            scale * (across(point, view, first_port + 2) - neutral_V),
            scale * (across(point, view, first_port + 3) - neutral_V))
        d_flux = state(point, view, 2 * group - 1)
        q_flux = state(point, view, 2 * group)
        dx[view.states[2 * group - 1]] = base_speed * (d_V - resistance * d_currents[group] + rotor_speed * q_flux)
        dx[view.states[2 * group]] = base_speed * (q_V - resistance * q_currents[group] - rotor_speed * d_flux)
        if component.zero_sequence
            dx[view.states[7 + group]] = base_speed *
                (zero_V - resistance * ee_six_phase_zero_current(component, view, point, group))
        end
    end
    field_port = ee_six_phase_field_port(component)
    field_V = (across(point, view, field_port) - across(point, view, field_port + 1)) / component.base_voltage_V
    dx[view.states[5]] = base_speed * (field_V - component.field_resistance * d_currents[3])
    dx[view.states[6]] = -base_speed * component.d_damper_resistance * d_currents[4]
    dx[view.states[7]] = -base_speed * component.q_damper_resistance * q_currents[3]
    dx[view.states[component_states(component)]] = speed_rad_s
    return nothing
end
