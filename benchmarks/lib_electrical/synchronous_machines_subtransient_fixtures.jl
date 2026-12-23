# 작업 312a: Synchronous Machine Model 2.1, GENTPJ의 시험 모델과 기준해를 만든다.
#
# 시험 모델: 정격 1e4 VA, 400 V, 50 Hz, 극쌍 2, 나머지 블록 기본 pu 값. 회전자는 이상 각속도 원천으로 정격 기계
# 속도에 고정, 처음 내부 전압 0, 각 0. 상마다 부하 저항 (상 → 접지).
# - T1: Model 2.1, Y 10 Ω. T2: Model 2.1, 무부하 (1e6 Ω). 계자는 직류 전압 원천 V_fd = R_fd,SI I_fd0 (E_fd = 1).
# - J1: GENTPJ, Y 10 Ω. J2: GENTPJ, 무부하. 계자 입력 E_fd = 1 (Constant).
# 기록 (출력 순서): 상 a 전압, 상 a 전류 (기계 → 부하), 회전자 토크 (센서). 1 s, 1000점.
#
# 기준해는 블록 코드와 따로 쓴 회전자 좌표 pu 식이다. Y 저항 부하에서 e_dq = R_pu i_dq이므로 고정자 식
#     R_pu i_d = s e''_d − R_a i_d + X''_q i_q,   R_pu i_q = s e''_q − X''_d i_d − R_a i_q
# 을 (i_d, i_q)에 대해 풀고 내부 전압 상태 식을 NuriODE DOPRI5 (rtol 1e-12)로 푼다 (s = ω_r = 1).
module ElectricalSynchronousSubtransientFixtures

using LinearAlgebra
using NuriNetwork
using NuriODE: DormandPrince, ODEProblem, solve_ode
using NuriSystem

export SUBTRANSIENT_CASE_NAMES, SUBTRANSIENT_CASES, subtransient_case_system, subtransient_reference,
    subtransient_relative_error

const SUBTRANSIENT_CASE_NAMES = ("T1", "T2", "J1", "J2")
const SUBTRANSIENT_CASES = Dict(name => (stop_s=1.0, steps=1000) for name in SUBTRANSIENT_CASE_NAMES)
const POWER_VA, LINE_V, FREQ_HZ, POLE_PAIRS = 1e4, 400.0, 50.0, 2
const OPEN_OHM, LOAD_OHM = 1e6, 10.0

gentpj_case(name) = name[1] == 'J'
load_resistance(name) = name[2] == '1' ? LOAD_OHM : OPEN_OHM

# Model 2.1 기본 기본 매개변수 (문서).
const LADU, LAQU, LL, RA, LFD, RFD, L1D, R1D, L1Q, R1Q = 1.66, 1.61, 0.15, 0.003, 0.165, 0.0006, 0.1713, 0.0284,
    0.1066, 0.065
const FIELD_A = 1300.0

# 표준 매개변수 (기준해는 고전 식을 따로 다시 쓴다).
function standard_parameters(name)
    if gentpj_case(name)
        return (Xd=1.81, Xq=1.76, Xd1=0.3, Xq1=0.65, Xd2=0.23, Xq2=0.25, Td01=8.0, Td02=0.03, Tq01=1.0, Tq02=0.07,
            Ra=0.003)
    end
    w = 2pi * FREQ_HZ
    # 바꿈 28: d축 과도 정수는 두 회전자 회로 식의 정확한 근이다.
    parallel(values...) = 1 / sum(1 ./ values)
    roots(total, product) = (total + sqrt(total^2 - 4 * product)) / 2, (total - sqrt(total^2 - 4 * product)) / 2
    leakage = parallel(LADU, LL)
    open_long, open_short = roots((LADU + LFD) / (w * RFD) + (LADU + L1D) / (w * R1D),
        (LADU + LFD) / (w * RFD) * (L1D + parallel(LADU, LFD)) / (w * R1D))
    short_long, short_short = roots((leakage + LFD) / (w * RFD) + (leakage + L1D) / (w * R1D),
        (leakage + LFD) / (w * RFD) * (L1D + parallel(leakage, LFD)) / (w * R1D))
    ratio = (1 - open_long / short_long) * (1 - open_short / short_long) / (1 - short_short / short_long)
    Lfp = 1 / (1 / LADU + 1 / LFD)
    return (Xd=LL + LADU, Xq=LL + LAQU, Xd1=(LL + LADU) / (1 - ratio), Xq1=NaN, Xd2=LL + 1 / (1 / LADU + 1 / LFD + 1 / L1D),
        Xq2=LL + 1 / (1 / LAQU + 1 / L1Q), Td01=open_long, Td02=open_short, Tq01=NaN,
        Tq02=(LAQU + L1Q) / (w * R1Q), Ra=RA)
end

# 계자 저항 [Ω]: R_fd S/(L_adu I_fd0)².
field_resistance_Ohm() = RFD * POWER_VA / (LADU * FIELD_A)^2

function base_values()
    voltage = sqrt(2 / 3) * LINE_V
    current = sqrt(2) * POWER_VA / (sqrt(3) * LINE_V)
    return (V=voltage, I=current, Z=voltage / current, w=2pi * FREQ_HZ, T=POWER_VA * POLE_PAIRS / (2pi * FREQ_HZ))
end

"""
    subtransient_case_system(name)

시험 모델의 BlockSystem이다. 회로망 블록 "net"의 입력 1은 회전자 각속도 [rad/s], GENTPJ는 입력 2가 E_fd다.
"""
function subtransient_case_system(name)
    common = (rated_power_VA=POWER_VA, rated_voltage_V=LINE_V, frequency_Hz=FREQ_HZ, pole_pairs=POLE_PAIRS)
    network = PhysicalNetwork()
    add_component!(network, "speed", ControlledAngularVelocitySource(), "w", "ground")
    if gentpj_case(name)
        add_component!(network, "machine", SynchronousMachineGENTPJ(; common...), "a", "b", "c", "r", "ground")
    else
        field_V = field_resistance_Ohm() * FIELD_A
        add_component!(network, "field", DCVoltageSource(; voltage_V=field_V), "fp", "ground")
        add_component!(network, "machine", SynchronousMachineModel21(; common...), "a", "b", "c", "fp", "ground",
            "r", "ground")
    end
    add_component!(network, "voltage_a", VoltageSensor(), "a", "ground")
    add_component!(network, "current_a", CurrentSensor(), "a", "la")
    add_component!(network, "torque", TorqueSensor(), "w", "r")
    add_component!(network, "load_a", Resistor(; resistance_Ohm=load_resistance(name)), "la", "ground")
    add_component!(network, "load_b", Resistor(; resistance_Ohm=load_resistance(name)), "b", "ground")
    add_component!(network, "load_c", Resistor(; resistance_Ohm=load_resistance(name)), "c", "ground")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    add_block!(system, "speed_value", Constant(2pi * FREQ_HZ / POLE_PAIRS))
    connect!(system, ("speed_value", 1), ("net", 1))
    if gentpj_case(name)
        add_block!(system, "field_value", Constant(1.0))
        connect!(system, ("field_value", 1), ("net", 2))
    end
    return system
end

"""
    subtransient_reference(name, times_s)

기준해 기록 (3 × 시각 수): 상 a 전압 [V], 상 a 전류 [A], 회전자 토크 [N·m].
"""
function subtransient_reference(name, times_s)
    p = standard_parameters(name)
    b = base_values()
    load = load_resistance(name) / b.Z
    # 부하를 넣은 고정자 식 [R_pu + R_a, −X''_q; X''_d, R_pu + R_a] [i_d; i_q] = [e''_d; e''_q].
    matrix = [load + p.Ra -p.Xq2; p.Xd2 load + p.Ra]
    currents(d_emf, q_emf) = matrix \ [d_emf, q_emf]
    function rhs!(dx, x, t)
        if gentpj_case(name)
            d2, q2, d1, q1 = x
            id, iq = currents(d2, q2)
            dx[1] = ((d1 - d2) + iq * (p.Xq1 - p.Xq2)) / p.Tq02
            dx[2] = ((q1 - q2) - id * (p.Xd1 - p.Xd2)) / p.Td02
            dx[3] = (d2 * (p.Xq - p.Xq1) - d1 * (p.Xq - p.Xq2)) / ((p.Xq1 - p.Xq2) * p.Tq01)
            dx[4] = 1.0 / p.Td01 + (q2 * (p.Xd - p.Xd1) - q1 * (p.Xd - p.Xd2)) / ((p.Xd1 - p.Xd2) * p.Td01)
        else
            d2, q1, q2 = x
            id, iq = currents(d2, q2)
            dx[1] = ((p.Xq - p.Xq2) * iq - d2) / p.Tq02
            dx[2] = (1.0 - (p.Xd - p.Xd1) * id - q1) / p.Td01
            dx[3] = (q1 - (p.Xd1 - p.Xd2) * id - q2) / p.Td02
        end
        return nothing
    end
    method = DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-14)
    x = zeros(gentpj_case(name) ? 4 : 3)
    record = zeros(3, length(times_s))
    for (column, t) in enumerate(times_s)
        if column > 1
            x = solve_ode(ODEProblem(rhs!, x, (times_s[column - 1], t)), method).x[:, end]
        end
        d2 = x[1]
        q2 = gentpj_case(name) ? x[2] : x[3]
        id, iq = currents(d2, q2)
        angle = b.w * t
        current_a = cos(angle) * id - sin(angle) * iq
        record[1, column] = b.V * load * current_a
        record[2, column] = b.I * current_a
        record[3, column] = b.T * (d2 * id + q2 * iq - (p.Xd2 - p.Xq2) * id * iq)
    end
    return record
end

function subtransient_relative_error(result, reference)
    error = 0.0
    for row in axes(reference, 1)
        scale = max(1e-12, maximum(abs, reference[row, :]))
        error = max(error, maximum(abs, result[row, :] .- reference[row, :]) / scale)
    end
    return error
end

end
