# 작업 311y: Synchronous Machine Round Rotor, Salient Pole의 시험 모델과 기준해를 만든다.
#
# 시험 모델 (PC Simscape 측정 lib_electrical_311y_probe.m과 같은 설정): 정격 1e4 VA, 400 V, 50 Hz, 극쌍 2,
# 나머지는 블록 기본 pu 값. 회전자는 이상 각속도 원천으로 정격 기계 속도 ω_b/N에 고정, 처음 자속·전류 0, 각 0.
# 계자는 직류 전압 원천 V_fd = R_fd,SI I_fd0 (정상 상태에서 무부하 정격 전압). 중성점 접지.
# - G1: Round Rotor 무부하 (상마다 1e6 Ω), G2: Round Rotor Y 저항 부하 10 Ω.
# - P1: Salient Pole 무부하, P2: Salient Pole Y 저항 부하 10 Ω.
# 기록 (출력 순서): 상 a 전압, 상 a 전류 (기계 → 부하), 계자 전류 (fd+로 들어감), 회전자 토크 (센서 값).
#
# Simscape 비교 사례 (PC 측정, 같은 설정, 기록 1 ms, 출력 순서 같음): A1 (Round Rotor 무부하 3 s), A1s (무부하, 정상
# 자속 시작), A2 (부하 10 Ω, 2 s), A2s (부하, 정상 자속 시작), B1, B1s, B2, B2s (Salient Pole). 정상 자속은
# ψ_d = ψ_1d = 1, ψ_fd = (L_ad + L_fd)/L_ad다. 이 사례는 기준해만 Simscape 기록과 비교한다 (`SIMSCAPE_WOUND_CSV_NAMES`).
#
# 기준해는 블록 코드와 따로 쓴 회전자 좌표 pu 식이다. Y 저항 부하는 dq에서 e_dq = R_pu i_dq (R_pu = R/Z_b)라
# 상태 식이 양함수가 된다. NuriODE DOPRI5 (rtol 1e-12)로 푼다 (긴 무부하 기록은 강성이라 BDF rtol 1e-11).
module ElectricalSynchronousWoundFixtures

using LinearAlgebra
using NuriNetwork
using NuriODE: BDF, DormandPrince, ODEProblem, solve_ode
using NuriSystem

export SYNCHRONOUS_WOUND_CASE_NAMES, SYNCHRONOUS_WOUND_CASES, SIMSCAPE_WOUND_CSV_NAMES, synchronous_wound_case_system,
    synchronous_wound_reference, synchronous_wound_relative_error

const SYNCHRONOUS_WOUND_CASE_NAMES = ("G1", "G2", "P1", "P2")
const SYNCHRONOUS_WOUND_CASES = Dict(name => (stop_s=0.5, steps=500) for name in SYNCHRONOUS_WOUND_CASE_NAMES)
const POWER_VA, LINE_V, FREQ_HZ, POLE_PAIRS = 1e4, 400.0, 50.0, 2
const OPEN_OHM, LOAD_OHM = 1e6, 10.0

const SIMSCAPE_WOUND_CSV_NAMES = Dict("A1" => "A1_sm_round_open", "A1s" => "A1s_sm_round_open_steady_start",
    "A2" => "A2_sm_round_load10", "A2s" => "A2s_sm_round_load10_steady_start", "B1" => "B1_sm_salient_open",
    "B1s" => "B1s_sm_salient_open_steady_start", "B2" => "B2_sm_salient_load10",
    "B2s" => "B2s_sm_salient_load10_steady_start")

round_rotor(name) = name[1] == 'G' || name[1] == 'A'
load_resistance(name) = name[2] == '1' ? OPEN_OHM : LOAD_OHM
steady_start(name) = endswith(name, "s")

# 블록 기본 pu 값 (문서).
function machine_parameters(name)
    if round_rotor(name)
        return (Ladu=1.66, Laqu=1.61, L0=0.15, Ll=0.15, Ra=0.003, Lfd=0.165, Rfd=0.0006, L1d=0.1713, R1d=0.0284,
            Lq=[0.7252, 0.125], Rq=[0.00619, 0.02368], field_A=1300.0)
    end
    return (Ladu=0.9, Laqu=0.55, L0=0.15, Ll=0.15, Ra=0.011, Lfd=0.2571, Rfd=0.0006, L1d=0.2, R1d=0.0354,
        Lq=[0.2567], Rq=[0.0428], field_A=1000.0)
end

# 기준값: 고정자 (상 최댓값), 계자 (L_adu I_fd0 기준).
function base_values(p)
    voltage = sqrt(2 / 3) * LINE_V
    current = sqrt(2) * POWER_VA / (sqrt(3) * LINE_V)
    field_current = p.Ladu * p.field_A
    return (V=voltage, I=current, Z=voltage / current, w=2pi * FREQ_HZ, ifd=field_current,
        efd=POWER_VA / field_current, T=POWER_VA * POLE_PAIRS / (2pi * FREQ_HZ))
end

# 계자 전압 [V]: 정상 상태 i_fd = 1/L_adu (pu), 곧 I_fd0.
field_voltage(p) = p.Rfd * base_values(p).efd * (1 / p.Ladu)

function machine_component(name)
    common = (rated_power_VA=POWER_VA, rated_voltage_V=LINE_V, frequency_Hz=FREQ_HZ, pole_pairs=POLE_PAIRS)
    if round_rotor(name)
        return SynchronousMachineRoundRotor(; common...)
    end
    return SynchronousMachineSalientPole(; common...)
end

"""
    synchronous_wound_case_system(name)

시험 모델의 BlockSystem이다. 회로망 블록 "net"의 입력 1은 회전자 각속도 [rad/s]다.
"""
function synchronous_wound_case_system(name)
    p = machine_parameters(name)
    network = PhysicalNetwork()
    add_component!(network, "speed", ControlledAngularVelocitySource(), "w", "ground")
    add_component!(network, "field", DCVoltageSource(; voltage_V=field_voltage(p)), "fp", "ground")
    add_component!(network, "machine", machine_component(name), "a", "b", "c", "ground", "fs", "ground", "r",
        "ground")
    add_component!(network, "voltage_a", VoltageSensor(), "a", "ground")
    add_component!(network, "current_a", CurrentSensor(), "a", "la")
    add_component!(network, "field_current", CurrentSensor(), "fp", "fs")
    add_component!(network, "torque", TorqueSensor(), "w", "r")
    add_component!(network, "load_a", Resistor(; resistance_Ohm=load_resistance(name)), "la", "ground")
    add_component!(network, "load_b", Resistor(; resistance_Ohm=load_resistance(name)), "b", "ground")
    add_component!(network, "load_c", Resistor(; resistance_Ohm=load_resistance(name)), "c", "ground")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    add_block!(system, "speed_value", Constant(2pi * FREQ_HZ / POLE_PAIRS))
    connect!(system, ("speed_value", 1), ("net", 1))
    return system
end

# ---------------------------------------------------------------------------------------------------------------
# 기준해: 회전자 좌표 pu 식.

# 축 자속 행렬: 대각 L_mutual + leakages[k], 나머지 L_mutual.
axis_matrix(mutual, leakages) = mutual .* ones(length(leakages), length(leakages)) .+ Diagonal(leakages)

"""
    synchronous_wound_reference(name, times_s)

기준해 기록 (4 × 시각 수): 상 a 전압 [V], 상 a 전류 [A], 계자 전류 [A], 회전자 토크 [N·m].
"""
function synchronous_wound_reference(name, times_s)
    p = machine_parameters(name)
    b = base_values(p)
    load = load_resistance(name) / b.Z
    efd = field_voltage(p) / b.efd
    md = axis_matrix(p.Ladu, [p.Ll, p.Lfd, p.L1d])
    mq = axis_matrix(p.Laqu, vcat(p.Ll, p.Lq))
    dampers = length(p.Rq)
    # 상태: ψ_d, ψ_fd, ψ_1d, ψ_q, ψ_kq... (ω_r = 1 고정, θ_e = ω_b t).
    function currents(x)
        d = md \ x[1:3]
        q = mq \ x[4:(4 + dampers)]
        return d, q
    end
    function rhs!(dx, x, t)
        d, q = currents(x)
        id = -d[1]
        iq = -q[1]
        # 단자 전압 e = R_load i (발전기 규약, 전류는 부하로).
        ed = load * id
        eq = load * iq
        dx[1] = b.w * (ed + x[4] + p.Ra * id)
        dx[2] = b.w * (efd - p.Rfd * d[2])
        dx[3] = -b.w * p.R1d * d[3]
        dx[4] = b.w * (eq - x[1] + p.Ra * iq)
        for k in 1:dampers
            dx[4 + k] = -b.w * p.Rq[k] * q[k + 1]
        end
        return nothing
    end
    method = DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-14)
    if load_resistance(name) == OPEN_OHM && times_s[end] > 1
        # 무부하 (R_pu ≈ 6e4)는 고정자 시간 상수가 μs라 강성이다. 긴 기록은 BDF로 푼다.
        method = BDF(; relative_tolerance=1e-11, absolute_tolerance=1e-14)
    end
    record = zeros(4, length(times_s))
    x = zeros(4 + dampers)
    if steady_start(name)
        x[1] = 1.0
        x[2] = (p.Ladu + p.Lfd) / p.Ladu
        x[3] = 1.0
    end
    for (column, t) in enumerate(times_s)
        if column > 1
            problem = ODEProblem(rhs!, x, (times_s[column - 1], t))
            x = solve_ode(problem, method).x[:, end]
        end
        d, q = currents(x)
        id = -d[1]
        iq = -q[1]
        angle = b.w * t
        # 역 Park: 상 a 값 = cos θ_e d − sin θ_e q.
        current_a = cos(angle) * id - sin(angle) * iq
        record[1, column] = b.V * load * current_a
        record[2, column] = b.I * current_a
        record[3, column] = b.ifd * d[2]
        record[4, column] = b.T * (x[1] * iq - x[4] * id)
    end
    return record
end

function synchronous_wound_relative_error(result, reference)
    error = 0.0
    for row in axes(reference, 1)
        scale = max(1e-12, maximum(abs, reference[row, :]))
        error = max(error, maximum(abs, result[row, :] .- reference[row, :]) / scale)
    end
    return error
end

end
