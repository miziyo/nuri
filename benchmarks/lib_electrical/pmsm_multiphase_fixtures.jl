# 작업 310o: 다상·선형·dq0·단상 PMSM의 시험 모델과 기준해를 만든다.
#
# 기준해는 블록 코드와 따로 쓴 식이다. 다상 기계 (F1~F6)는 문서의 변환 행렬 P(θ_e)를 문서 행 그대로 (5상은 sin 행,
# d축 오프셋 π/2) 행렬로 만들고, 역행렬은 수치로 구한다 (P⁻¹ = (M/2)Pᵀ 같은 성질을 쓰지 않는다). 6상의 z 행은
# 직교 여공간을 수치로 구한다 (블록과 다른 기저, 상 전류는 같다). 권선 결선은 결선 행렬 (포트 × 상)로 쓴다.
# 상태는 남긴 행의 전류, ω, θ_r이고 문서 식
#     L_d dj_d/dt = v_d − R_s j_d + N ω L_q j_q,   L_q dj_q/dt = v_q − R_s j_q − N ω (L_d j_d + ψm),
#     L_r dj_r/dt = v_r − R_s j_r,   T_e = (M/2) N [j_q (L_d j_d + ψm) − j_d j_q L_q]
# 를 NuriODE DOPRI5 (rtol 1e-12)로 기록 점 사이마다 푼다. 그래서 이 기준해는 변환·결선·회로망 연결을 따로 검증하고,
# 문서 식 자체 (xy 짝 속도 항 없음 등)는 검증하지 않는다 (Simscape 기록 비교 대기).
#
# 원천은 상마다 사인 전압 원천 (상 k 위상 −α_k, 50 Hz)이고 상 a에만 1 Ω 직렬 저항이 있어 불평형이다 (xy·z 행이
# 들뜬다). 회전자는 동기 속도에서 출발하고 부하 감쇠 1e-3에 묶인다. 출력은 [i_a, i_b, ω] (포트 a, b로 들어가는
# 선 전류)다.
# - F1: 5상 별 결선 + 영상 포함 (n 접지), L_d 2 mH, L_q 3 mH, L_0 1 mH, ψm 0.1, N 2, R_s 0.5, J 0.01, B 1e-3,
#       처음 회전자각 0.3 rad, 상 전압 진폭 40 V. 0.2 s.
# - F2: 5상 별꼴 (pentacle) 결선, L_s 2.5 mH, L_m −0.2 mH, M_s 0.3 mH, q축 정의, 진폭 60 V. 0.2 s.
# - F3: 4상 십자 결선 + 영상 제외 (중성점 떠 있음), 토크 상수 0.2 (ψm 0.1). 0.2 s.
# - F4: 4상 사각 결선, 진폭 50 V. 0.2 s.
# - F5: 6상 두 별 결선 + 영상 포함 (n1, n2 접지). 0.2 s.
# - F6: PMLSM Y 결선 + 영상 포함, τ 0.05 m (N_p = 20π), 질량 2 kg, 선형 감쇠 1 N·s/m, 처음 위치 0.01 m. 0.2 s.
# - D1: PMSM (DQ0), v_d = −5 V, v_q = 30 V (직류), v_0 = 2 sin(2π 50 t) V, 처음 속도 100 rad/s. 출력 [i_d, i_q, ω].
# - S1: 단상 PMSM 기본값 (L 1.15 H, R 150 Ω, ψm 0.2, p 2, θ_s 45°)에 관성 1e-3, 230 V rms 50 Hz, 처음 속도 2π 50/2,
#       부하 감쇠 1e-5.
#       출력 [i, ω]. 0.2 s.
module ElectricalPMSMMultiphaseFixtures

using LinearAlgebra
using NuriNetwork
using NuriODE: DormandPrince, ODEProblem, solve_ode
using NuriSystem

export PMSM_MULTIPHASE_CASE_NAMES, PMSM_MULTIPHASE_CASES, pmsm_multiphase_case_system,
    pmsm_multiphase_reference_outputs, pmsm_multiphase_relative_error

const PMSM_MULTIPHASE_CASE_NAMES = ("F1", "F2", "F3", "F4", "F5", "F6", "D1", "S1")
const PMSM_MULTIPHASE_CASES = Dict(name => (stop_s=0.2, steps=400) for name in PMSM_MULTIPHASE_CASE_NAMES)

const SUPPLY_HZ = 50.0
const LINE_RESISTANCE_OHM = 1.0
const LOAD_DAMPING = 1e-3

# 경우별 매개변수. winding은 :star_zero, :star, :polygon. partners는 다각 결선의 상대 포트.
function case_parameters(name)
    common = (N=2.0, Rs=0.5, J=0.01, B=1e-3, Ld=2e-3, Lq=3e-3, L0=1e-3, flux=0.1, offset=0.0, angle0=0.3,
        amplitude=40.0, load=LOAD_DAMPING, partners=Int[])
    if name == "F1"
        return merge(common, (phases=5, winding=:star_zero))
    elseif name == "F2"
        Ls = 2.5e-3
        Lm = -0.2e-3
        Ms = 0.3e-3
        return merge(common, (phases=5, winding=:polygon, partners=[4, 5, 1, 2, 3], Ld=Ls + Ms + 2.5Lm,
            Lq=Ls + Ms - 2.5Lm, L0=Ls - 4Ms, offset=-pi / 2, amplitude=60.0))
    elseif name == "F3"
        return merge(common, (phases=4, winding=:star))
    elseif name == "F4"
        return merge(common, (phases=4, winding=:polygon, partners=[2, 3, 4, 1], amplitude=50.0))
    elseif name == "F5"
        return merge(common, (phases=6, winding=:star_zero))
    end
    # F6: PMLSM. N는 N_p = π/τ, J는 질량, 부하는 선형 감쇠다.
    return merge(common, (phases=3, winding=:star_zero, N=pi / 0.05, J=2.0, B=0.0, load=1.0, angle0=0.01,
        amplitude=40.0))
end

# 상 자축 α_k (ψ_k = ψm cos(θ_e − α_k)).
function phase_angles(phases)
    if phases == 5
        return [0, 2pi / 5, 4pi / 5, -4pi / 5, -2pi / 5]
    elseif phases == 4
        return [0, pi / 2, pi, -pi / 2]
    elseif phases == 6
        return [0, 2pi / 3, -2pi / 3, pi / 6, 5pi / 6, -pi / 2]
    end
    return [0, 2pi / 3, -2pi / 3]
end

function machine_component(name)
    p = case_parameters(name)
    speed = 2pi * SUPPLY_HZ / p.N
    if name == "F1"
        return PMSMFivePhase(; pole_pairs=2, flux_linkage_Wb=p.flux, d_inductance_H=p.Ld, q_inductance_H=p.Lq,
            zero_inductance_H=p.L0, resistance_Ohm=p.Rs, inertia_kg_m2=p.J, damping_N_m_s_rad=p.B,
            initial_speed_rad_s=speed, initial_angle_rad=p.angle0)
    elseif name == "F2"
        return PMSMFivePhase(; winding=:pentacle, pole_pairs=2, flux_linkage_Wb=p.flux, stator_spec=:self_mutual,
            self_inductance_H=2.5e-3, inductance_fluctuation_H=-0.2e-3, mutual_inductance_H=0.3e-3,
            resistance_Ohm=p.Rs, rotor_angle=:q_axis, inertia_kg_m2=p.J, damping_N_m_s_rad=p.B,
            initial_speed_rad_s=speed, initial_angle_rad=p.angle0)
    elseif name == "F3"
        return PMSMFourPhase(; zero_sequence=:exclude, pole_pairs=2, flux_spec=:torque_constant,
            torque_constant_N_m_A=0.2, d_inductance_H=p.Ld, q_inductance_H=p.Lq, zero_inductance_H=p.L0,
            resistance_Ohm=p.Rs, inertia_kg_m2=p.J, damping_N_m_s_rad=p.B, initial_speed_rad_s=speed,
            initial_angle_rad=p.angle0)
    elseif name == "F4"
        return PMSMFourPhase(; winding=:square, pole_pairs=2, flux_linkage_Wb=p.flux, d_inductance_H=p.Ld,
            q_inductance_H=p.Lq, zero_inductance_H=p.L0, resistance_Ohm=p.Rs, inertia_kg_m2=p.J,
            damping_N_m_s_rad=p.B, initial_speed_rad_s=speed, initial_angle_rad=p.angle0)
    elseif name == "F5"
        return PMSMSixPhase(; pole_pairs=2, flux_linkage_Wb=p.flux, d_inductance_H=p.Ld, q_inductance_H=p.Lq,
            zero_inductance_H=p.L0, resistance_Ohm=p.Rs, inertia_kg_m2=p.J, damping_N_m_s_rad=p.B,
            initial_speed_rad_s=speed, initial_angle_rad=p.angle0)
    end
    return PMLSM(; pole_pitch_m=0.05, flux_linkage_Wb=p.flux, d_inductance_H=p.Ld, q_inductance_H=p.Lq,
        zero_inductance_H=p.L0, resistance_Ohm=p.Rs, mass_kg=p.J, damping_N_s_m=p.B, initial_velocity_m_s=speed,
        initial_position_m=p.angle0)
end

const PHASE_NAMES = ("a", "b", "c", "d", "e", "f")

function multiphase_system(name)
    p = case_parameters(name)
    network = PhysicalNetwork()
    angles = phase_angles(p.phases)
    # 원천을 먼저 넣는다 (회로망 입력 순서 = 부품 추가 순서).
    for k in 1:p.phases
        add_component!(network, "supply_$k", ACVoltageSource(; amplitude_V=p.amplitude,
            shift_deg=-rad2deg(angles[k]), frequency_Hz=SUPPLY_HZ), k <= 2 ? "s$k" : PHASE_NAMES[k], "ground")
    end
    add_component!(network, "current_a", CurrentSensor(), "s1", "x1")
    add_component!(network, "line_a", Resistor(; resistance_Ohm=LINE_RESISTANCE_OHM), "x1", PHASE_NAMES[1])
    add_component!(network, "current_b", CurrentSensor(), "s2", PHASE_NAMES[2])
    ports = [PHASE_NAMES[k] for k in 1:p.phases]
    neutrals = String[]
    if p.winding == :star_zero
        neutrals = p.phases == 6 ? ["ground", "ground"] : ["ground"]
    end
    if name == "F6"
        add_component!(network, "machine", machine_component(name), ports..., "r", "ground", neutrals...)
        add_component!(network, "load", TranslationalDamper(; damping_N_s_m=p.load), "r", "ground")
        add_component!(network, "speed", TranslationalMotionSensor(), "r", "ground")
    else
        add_component!(network, "machine", machine_component(name), ports..., "r", "ground", neutrals...)
        add_component!(network, "load", RotationalDamper(; damping_N_m_s_rad=p.load), "r", "ground")
        add_component!(network, "speed", RotationalMotionSensor(), "r", "ground")
    end
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    return system
end

function dq0_system()
    network = PhysicalNetwork()
    add_component!(network, "vd", DCVoltageSource(; voltage_V=-5), "vd", "ground")
    add_component!(network, "vq", DCVoltageSource(; voltage_V=30), "vq", "ground")
    add_component!(network, "v0", ACVoltageSource(; amplitude_V=2, frequency_Hz=SUPPLY_HZ), "v0", "ground")
    add_component!(network, "current_d", CurrentSensor(), "vd", "d")
    add_component!(network, "current_q", CurrentSensor(), "vq", "q")
    machine = PMSMDQ0(; pole_pairs=2, flux_linkage_Wb=0.1, d_inductance_H=2e-3, q_inductance_H=3e-3,
        zero_inductance_H=1e-3, resistance_Ohm=0.5, inertia_kg_m2=0.01, damping_N_m_s_rad=1e-3,
        initial_speed_rad_s=100)
    add_component!(network, "machine", machine, "d", "q", "v0", "r", "ground")
    add_component!(network, "load", RotationalDamper(; damping_N_m_s_rad=LOAD_DAMPING), "r", "ground")
    add_component!(network, "speed", RotationalMotionSensor(), "r", "ground")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    return system
end

function single_phase_system()
    network = PhysicalNetwork()
    add_component!(network, "supply", ACVoltageSource(; amplitude_V=230sqrt(2), frequency_Hz=SUPPLY_HZ), "s",
        "ground")
    add_component!(network, "current", CurrentSensor(), "s", "p")
    add_component!(network, "machine", PMSMSinglePhase(; inertia_kg_m2=1e-3, initial_speed_rad_s=2pi * SUPPLY_HZ / 2), "p", "ground",
        "r", "ground")
    add_component!(network, "load", RotationalDamper(; damping_N_m_s_rad=1e-5), "r", "ground")
    add_component!(network, "speed", RotationalMotionSensor(), "r", "ground")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    return system
end

function pmsm_multiphase_case_system(name)
    if name == "D1"
        return dq0_system()
    elseif name == "S1"
        return single_phase_system()
    end
    return multiphase_system(name)
end

# ---------------------------------------------------------------------------------------------------------------
# 기준해.

# 문서의 변환 행렬 P(θ_e) (M × M). 행 순서는 블록 상태 순서와 같다 (d, q, [x, y], 고정 행 …).
function document_transform(phases, mechanical_angle, p)
    angles = phase_angles(phases)
    if phases == 5
        # 문서: θ_e = N θ_r + π/2 (d축 정의), 행 sin(θ_e − α_k), cos(θ_e − α_k), sin(θ_e − 3α_k),
        # cos(θ_e − 3α_k), 1/√2. q축 정의 오프셋은 0이다.
        electrical = p.N * mechanical_angle + p.offset + pi / 2
        P = zeros(5, 5)
        for k in 1:5
            P[1, k] = sin(electrical - angles[k])
            P[2, k] = cos(electrical - angles[k])
            P[3, k] = sin(electrical - 3 * angles[k])
            P[4, k] = cos(electrical - 3 * angles[k])
            P[5, k] = 1 / sqrt(2)
        end
        return (2 / 5) .* P
    end
    electrical = p.N * mechanical_angle + p.offset
    P = zeros(phases, phases)
    for k in 1:phases
        P[1, k] = cos(electrical - angles[k])
        P[2, k] = -sin(electrical - angles[k])
    end
    if phases == 4
        P[3, :] .= [1, -1, 1, -1] ./ sqrt(2)
        P[4, :] .= 1 / sqrt(2)
        return 0.5 .* P
    elseif phases == 3
        P[3, :] .= 0.5
        return (2 / 3) .* P
    end
    # 6상: z 행은 dq 행과 두 영상 벡터에 직교하는 여공간 (수치), 영상 행은 묶음 합의 1/3.
    known = hcat(cos.(angles), sin.(angles), [1, 1, 1, 0, 0, 0], [0, 0, 0, 1, 1, 1])
    complement = nullspace(Matrix(known'))
    P[1:2, :] ./= 3
    P[3, :] .= complement[:, 1]
    P[4, :] .= complement[:, 2]
    P[5, :] .= [1, 1, 1, 0, 0, 0] ./ 3
    P[6, :] .= [0, 0, 0, 1, 1, 1] ./ 3
    return P
end

# 행별 인덕턴스와 남길 행 (영상 제외면 영상 행을 뺀다).
function row_inductances(p)
    if p.phases == 5
        return [p.Ld, p.Lq, p.Ld, p.Lq, p.L0], [1, 2, 3, 4, 5]
    elseif p.phases == 4
        kept = p.winding == :star ? [1, 2, 3] : [1, 2, 3, 4]
        return [p.Ld, p.Lq, (p.Ld + p.Lq) / 2, p.L0], kept
    elseif p.phases == 6
        return [p.Ld, p.Lq, p.L0, p.L0, p.L0, p.L0], [1, 2, 3, 4, 5, 6]
    end
    return [p.Ld, p.Lq, p.L0], [1, 2, 3]
end

# 결선 행렬 C (포트 × 상): 포트 전류 = C i, 권선 전압 = Cᵀ v_port (중성점은 접지 또는 떠 있음, 0 V로 둠).
function connection_matrix(p)
    C = zeros(p.phases, p.phases)
    for k in 1:p.phases
        C[k, k] += 1
        if p.winding == :polygon
            C[p.partners[k], k] -= 1
        end
    end
    return C
end

function multiphase_reference_model(name)
    p = case_parameters(name)
    inductances, kept = row_inductances(p)
    C = connection_matrix(p)
    angles = phase_angles(p.phases)
    count = length(kept)
    function rhs!(dx, x, t)
        currents = x[1:count]
        speed = x[count + 1]
        mechanical_angle = x[count + 2]
        P = document_transform(p.phases, mechanical_angle, p)
        Q = inv(P)
        phase_currents = Q[:, kept] * currents
        port_currents = C * phase_currents
        source = [p.amplitude * sin(2pi * SUPPLY_HZ * t - angles[k]) for k in 1:p.phases]
        port_voltages = copy(source)
        port_voltages[1] -= LINE_RESISTANCE_OHM * port_currents[1]
        winding_voltages = C' * port_voltages
        row_voltages = (P * winding_voltages)[kept]
        electrical_speed = p.N * speed
        for (n, row) in enumerate(kept)
            dx[n] = (row_voltages[n] - p.Rs * currents[n]) / inductances[row]
        end
        d_flux = p.Ld * currents[1] + p.flux
        dx[1] += electrical_speed * p.Lq * currents[2] / p.Ld
        dx[2] -= electrical_speed * d_flux / p.Lq
        torque = p.phases / 2 * p.N * (currents[2] * d_flux - currents[1] * currents[2] * p.Lq)
        dx[count + 1] = (torque - (p.B + p.load) * speed) / p.J
        dx[count + 2] = speed
        return nothing
    end
    state = [zeros(count); 2pi * SUPPLY_HZ / p.N; p.angle0]
    function output(x)
        P = document_transform(p.phases, x[count + 2], p)
        port_currents = C * (inv(P)[:, kept] * x[1:count])
        return [port_currents[1], port_currents[2], x[count + 1]]
    end
    return rhs!, state, output
end

function dq0_reference_model()
    function rhs!(dx, x, t)
        d_flux = 2e-3 * x[1] + 0.1
        electrical_speed = 2 * x[4]
        dx[1] = (-5 - 0.5 * x[1] + electrical_speed * 3e-3 * x[2]) / 2e-3
        dx[2] = (30 - 0.5 * x[2] - electrical_speed * d_flux) / 3e-3
        dx[3] = (2 * sin(2pi * SUPPLY_HZ * t) - 0.5 * x[3]) / 1e-3
        torque = 1.5 * 2 * (x[2] * d_flux - x[1] * x[2] * 3e-3)
        dx[4] = (torque - 2e-3 * x[4]) / 0.01
        return nothing
    end
    return rhs!, [0.0, 0.0, 0.0, 100.0], x -> [x[1], x[2], x[4]]
end

function single_phase_reference_model()
    function rhs!(dx, x, t)
        electrical = 2 * (x[3] + pi / 4)    # 바꿈 27: 정지 위치 45°는 기계 각이다.
        emf = 0.4 * x[2] * sin(electrical)
        dx[1] = (230sqrt(2) * sin(2pi * SUPPLY_HZ * t) - 150 * x[1] - emf) / 1.15
        dx[2] = (0.4 * x[1] * sin(electrical) - 1e-5 * x[2]) / 1e-3
        dx[3] = x[2]
        return nothing
    end
    return rhs!, [0.0, 2pi * SUPPLY_HZ / 2, 0.0], x -> [x[1], x[2]]
end

function pmsm_multiphase_reference_outputs(name, times_s)
    if name == "D1"
        rhs!, state, output = dq0_reference_model()
    elseif name == "S1"
        rhs!, state, output = single_phase_reference_model()
    else
        rhs!, state, output = multiphase_reference_model(name)
    end
    method = DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-12)
    values = reduce(hcat, [output(state)])
    for k in 2:length(times_s)
        problem = ODEProblem(rhs!, state, (times_s[k - 1], times_s[k]))
        state = solve_ode(problem, method).x[:, end]
        values = hcat(values, output(state))
    end
    return values
end

# 출력마다 따로 최대 크기로 나눈 상대 오차의 최댓값.
function pmsm_multiphase_relative_error(result, reference)
    error = 0.0
    for row in axes(reference, 1)
        scale = max(1e-12, maximum(abs, reference[row, :]))
        error = max(error, maximum(abs, result[row, :] .- reference[row, :]) / scale)
    end
    return error
end

end
