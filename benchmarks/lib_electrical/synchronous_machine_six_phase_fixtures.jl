# 작업 312i: Synchronous Machine (Six-Phase)의 시험 모델과 기준해를 만든다.
#
# 시험 모델 (PC Simscape 측정 lib_electrical_312i_probe.m과 같은 설정, S2의 1 mH에 Simscape는 병렬 1e-6 S를 둠: 영향 4e-7): 블록 기본값 (100 kVA, 240 V, 60 Hz, 극쌍 2,
# 기본 pu 값). 회전자는 이상 각속도 원천으로 2π 60/2 rad/s에 고정, 처음 자속·전류 0, 각 0. 계자는 직류 전압 원천.
# - S1: 영상분 포함, d축 각 정의, 계자 1 V. ABC → Y 저항 1 Ω, XYZ → Y 저항 2 Ω (부하 중성점과 n1, n2 접지).
# - S2: 영상분 제외, q축 각 정의, 계자 2 V. ABC → Y 저항 1 Ω + 1 mH, XYZ → Y 저항 3 Ω (부하 중성점 접지).
# 기록 (출력 순서): i_a, i_b, i_c, i_x, i_y, i_z (기계로 들어가는 전류), 계자 전류 (fd+로 들어감), 토크 센서 값.
#
# 기준해는 블록 코드와 따로 쓴 회전자 좌표 pu 식이다. Y 부하 R + L은 dq에서 v_dq = −(r + l/ω_b d/dt) i_dq + ω l J i_dq라
# 기계 식에 합치면 고정자 저항 R_s + r, 누설 L_l + l인 단락 기계가 된다 (영상분은 대칭 원천이 없어 0).
# NuriODE DOPRI5 (rtol 1e-12)로 기록 점 사이마다 푼다.
module ElectricalSynchronousSixPhaseFixtures

using LinearAlgebra
using NuriNetwork
using NuriODE: DormandPrince, ODEProblem, solve_ode
using NuriSystem

export SIX_PHASE_CASE_NAMES, SIX_PHASE_CASES, six_phase_case_system, six_phase_reference, six_phase_relative_error

const SIX_PHASE_CASE_NAMES = ("S1", "S2")
const SIX_PHASE_CASES = Dict(name => (stop_s=0.5, steps=5000) for name in SIX_PHASE_CASE_NAMES)
const POWER_VA, LINE_V, FREQ_HZ, POLE_PAIRS = 100e3, 240.0, 60.0, 2
const P = (Rs=0.0288, Ll=0.0969, Lmd=1.9583, Lmq=0.9045, Rfd=0.0028, Llfd=0.0813, Rkd=0.0041, Llkd=0.0918,
    Rkq=0.0043, Llkq=0.1174)

# 사례 설정: 영상분, 각 정의, 계자 전압 [V], 묶음마다 부하 (R [Ω], L [H]).
function case_settings(name)
    if name == "S1"
        return (zero=:include, angle=:d_axis, field_V=1.0, loads=((1.0, 0.0), (2.0, 0.0)))
    end
    return (zero=:exclude, angle=:q_axis, field_V=2.0, loads=((1.0, 1e-3), (3.0, 0.0)))
end

# 기준값: 묶음마다 기준 전력 S/2, 고정자 상 최댓값. 계자 포트도 같은 기준 (PC 측정, docs/problems/312i).
function base_values()
    group_power = POWER_VA / 2
    voltage = sqrt(2 / 3) * LINE_V
    current = sqrt(2) * group_power / (sqrt(3) * LINE_V)
    return (V=voltage, I=current, Z=voltage / current, w=2pi * FREQ_HZ, T=group_power * POLE_PAIRS / (2pi * FREQ_HZ))
end

"""
    six_phase_case_system(name)

시험 모델의 BlockSystem이다. 회로망 블록 "net"의 입력 1은 회전자 각속도 [rad/s]다.
"""
function six_phase_case_system(name)
    settings = case_settings(name)
    network = PhysicalNetwork()
    add_component!(network, "speed", ControlledAngularVelocitySource(), "w", "ground")
    add_component!(network, "field", DCVoltageSource(; voltage_V=settings.field_V), "fp", "ground")
    machine = SynchronousMachineSixPhase(; zero_sequence=settings.zero, rotor_angle=settings.angle)
    neutrals = settings.zero == :include ? ("ground", "ground") : ()
    add_component!(network, "machine", machine, "a", "b", "c", "x", "y", "z", neutrals..., "fs", "ground", "r", "ground")
    phases = ("a", "b", "c", "x", "y", "z")
    for (k, phase) in enumerate(phases)
        resistance_Ohm, inductance_H = settings.loads[k <= 3 ? 1 : 2]
        add_component!(network, "current_$phase", CurrentSensor(), "l$phase", phase)
        if inductance_H > 0
            add_component!(network, "load_R_$phase", Resistor(; resistance_Ohm), "l$phase", "m$phase")
            add_component!(network, "load_L_$phase", Inductor(; inductance_H), "m$phase", "ground")
        else
            add_component!(network, "load_R_$phase", Resistor(; resistance_Ohm), "l$phase", "ground")
        end
    end
    add_component!(network, "field_current", CurrentSensor(), "fp", "fs")
    add_component!(network, "torque", TorqueSensor(), "w", "r")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    add_block!(system, "speed_value", Constant(2pi * FREQ_HZ / POLE_PAIRS))
    connect!(system, ("speed_value", 1), ("net", 1))
    return system
end

# ---------------------------------------------------------------------------------------------------------------
# 기준해: 회전자 좌표 pu 식 (ω_r = 1 고정).

"""
    six_phase_reference(name, times_s)

기준해 기록 (8 × 시각 수): 상 전류 6개 [A] (기계로 들어감), 계자 전류 [A], 토크 센서 값 [N·m].
"""
function six_phase_reference(name, times_s)
    settings = case_settings(name)
    b = base_values()
    r = [settings.loads[group][1] / b.Z for group in 1:2]
    l = [settings.loads[group][2] * b.w / b.Z for group in 1:2]
    vfd = settings.field_V / b.V
    # 자속 행렬 (부하 누설 포함): d [1, 2, fd, kd], q [1, 2, kq].
    md = P.Lmd .* ones(4, 4) .+ Diagonal([P.Ll + l[1], P.Ll + l[2], P.Llfd, P.Llkd])
    mq = P.Lmq .* ones(3, 3) .+ Diagonal([P.Ll + l[1], P.Ll + l[2], P.Llkq])
    # 상태: Ψ_d (4), Ψ_q (3). 전동기 규약 (전류는 기계로).
    function rhs!(dx, x, t)
        d = md \ x[1:4]
        q = mq \ x[5:7]
        for group in 1:2
            resistance = P.Rs + r[group]
            dx[group] = b.w * (-resistance * d[group] + x[4 + group])
            dx[4 + group] = b.w * (-resistance * q[group] - x[group])
        end
        dx[3] = b.w * (vfd - P.Rfd * d[3])
        dx[4] = -b.w * P.Rkd * d[4]
        dx[7] = -b.w * P.Rkq * q[3]
        return nothing
    end
    method = DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-14)
    offset = settings.angle == :q_axis ? -pi / 2 : 0.0
    record = zeros(8, length(times_s))
    x = zeros(7)
    for (column, t) in enumerate(times_s)
        if column > 1
            problem = ODEProblem(rhs!, x, (times_s[column - 1], t))
            x = solve_ode(problem, method).x[:, end]
        end
        d = md \ x[1:4]
        q = mq \ x[5:7]
        for group in 1:2
            angle = b.w * t + offset - (group - 1) * pi / 6
            for phase in 1:3
                phase_angle = angle - (phase - 1) * 2pi / 3
                record[3 * (group - 1) + phase, column] = b.I * (cos(phase_angle) * d[group] - sin(phase_angle) * q[group])
            end
        end
        record[7, column] = b.I * d[3]
        # 기계 자속 ψ = Ψ − l i (부하 누설 뺌). 토크 T_e = Σ ψ_d i_q − ψ_q i_d (전동기 쪽 양).
        torque = 0.0
        for group in 1:2
            machine_d = x[group] - l[group] * d[group]
            machine_q = x[4 + group] - l[group] * q[group]
            torque += machine_d * q[group] - machine_q * d[group]
        end
        # 센서는 원천 → 회전자로 전하는 토크 = −T_e (전동기 토크가 회전자를 돌리면 원천이 받는다).
        record[8, column] = -b.T * torque
    end
    return record
end

function six_phase_relative_error(result, reference)
    error = 0.0
    for row in axes(reference, 1)
        scale = max(1e-12, maximum(abs, reference[row, :]))
        error = max(error, maximum(abs, result[row, :] .- reference[row, :]) / scale)
    end
    return error
end

end
