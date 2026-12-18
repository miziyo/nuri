# 작업 310b: PMSM, Synchronous Reluctance Machine의 시험 모델 M1~M4와 기준해를 만든다.
#
# 기준해는 블록 코드 (dq0 식)와 따로 쓴 abc 좌표 식이다: 문서의 인덕턴스 행렬 L(θ_e)와 영구 자석 자속 ψ(θ_e)로
#     d/dt [L(θ_e) i + ψ(θ_e)] = v − R_s i,   T_e = N (½ iᵀ dL/dθ_e i + iᵀ dψ/dθ_e)
# 를 NuriODE DOPRI5 (rtol 1e-12)로 푼다. L_s, L_m, M_s는 L_d, L_q, L_0에서 거꾸로 구한다.
# 원천은 3상 전압 원천 (임피던스 없음, 선간 100 V rms, 50 Hz)이고 상 a에만 1 Ω 직렬 저항이 있어 불평형이다.
# 회전자는 동기 속도 (2π 50/N)에서 출발하고 부하 감쇠 1e-3 N·m·s/rad에 묶인다. 출력은 [i_a, i_b, ω]다.
# - M1: PMSM, Y 권선 + 영상 포함 (n 접지), L_d 2 mH, L_q 3 mH, L_0 1 mH, ψm 0.1 Wb, N 2, R_s 0.5 Ω, J 0.01,
#       B 1e-3, 처음 회전자각 0.3 rad. 0.2 s.
# - M2: PMSM, Y 권선 + 영상 제외 (중성점 떠 있음), 토크 상수 0.2 (ψm 0.1), q축 회전자각 정의. 0.2 s.
# - M3: PMSM, 델타 권선, L_s 2.5 mH, L_m −0.3 mH, M_s 0.5 mH, ψm 0.08 Wb. 0.2 s.
# - M4: Synchronous Reluctance Machine 기본 인덕턴스 (L_d 3.1 mH, L_q 4 mH, L_0 0.5 mH), N 2, R_s 0.7 Ω,
#       Y 권선 + 영상 포함, 처음 회전자각 0.5 rad. 0.2 s.
# - B1 (310e): BLDC 최대 자속 0.1 Wb, θ_F π/6, N 2, L_d = L_q 2 mH, Y 권선 + 영상 포함. 0.2 s.
# - B2 (310e): BLDC ∂ψ/∂θ 표 (비대칭), q축 정의, 델타 권선, L_d 2 mH, L_q 3 mH. 0.2 s.
# - B3 (310e): BLDC 최대 역기전력 20 V (측정 속도 100 rad/s), θ_F π/4, Y 권선 + 영상 제외. 0.2 s.
# BLDC 기준해의 사다리꼴은 블록의 표와 따로 조각 함수로 쓴다.
module ElectricalSynchronousMachinesFixtures

using LinearAlgebra
using NuriNetwork
using NuriODE: DormandPrince, ODEProblem, solve_ode
using NuriSystem

export MACHINE_CASE_NAMES, MACHINE_CASES, machine_case_system, machine_reference_outputs, machine_relative_error

const MACHINE_CASE_NAMES = ("M1", "M2", "M3", "M4", "B1", "B2", "B3")
const MACHINE_CASES = Dict(name => (stop_s=0.2, steps=400) for name in MACHINE_CASE_NAMES)

const SUPPLY_PEAK_V = sqrt(2) * 100 / sqrt(3)
const SUPPLY_HZ = 50.0
const LINE_RESISTANCE_OHM = 1.0
const LOAD_DAMPING = 1e-3

# 경우별 기계 매개변수. winding은 :wye_zero, :wye, :delta.
const B2_ANGLES_DEG = [0.0, 30.0, 60.0, 100.0, 150.0, 180.0]
const B2_SLOPES = [0.0, -0.2, -0.25, 0.1, 0.3, 0.0]

function machine_parameters(name)
    common = (N=2, Rs=0.5, J=0.01, B=1e-3, offset=0.0, angle0=0.3, profile=:sine)
    if name == "B1"
        # h = 2 ψ_max/(θ_F + θ_W), θ_W = (π/N − θ_F)/2.
        flat = pi / 6
        return merge(common, (winding=:wye_zero, Ld=2e-3, Lq=2e-3, L0=1e-3, flux=0.0, profile=:trapezoid,
            flat=flat, height=0.2 / (flat + (pi / 2 - flat) / 2)))
    elseif name == "B2"
        return merge(common, (winding=:delta, Ld=2e-3, Lq=3e-3, L0=1e-3, flux=0.0, profile=:table,
            offset=-pi / 2))
    elseif name == "B3"
        return merge(common, (winding=:wye, Ld=2e-3, Lq=2e-3, L0=1e-3, flux=0.0, profile=:trapezoid,
            flat=pi / 4, height=0.2))
    end
    if name == "M1"
        return merge(common, (winding=:wye_zero, Ld=2e-3, Lq=3e-3, L0=1e-3, flux=0.1))
    elseif name == "M2"
        return merge(common, (winding=:wye, Ld=2e-3, Lq=3e-3, L0=1e-3, flux=0.1, offset=-pi / 2))
    elseif name == "M3"
        Ls = 2.5e-3
        Lm = -0.3e-3
        Ms = 0.5e-3
        return merge(common, (winding=:delta, Ld=Ls + Ms + 1.5Lm, Lq=Ls + Ms - 1.5Lm, L0=Ls - 2Ms, flux=0.08))
    end
    return merge(common, (winding=:wye_zero, Ld=3.1e-3, Lq=4e-3, L0=5e-4, flux=0.0, Rs=0.7, angle0=0.5))
end

function machine_component(name)
    p = machine_parameters(name)
    speed = 2pi * SUPPLY_HZ / p.N
    if name == "B1"
        return BLDC(; flux_linkage_Wb=0.1, flat_angle_rad=pi / 6, pole_pairs=p.N, d_inductance_H=p.Ld,
            q_inductance_H=p.Lq, zero_inductance_H=p.L0, resistance_Ohm=p.Rs, inertia_kg_m2=p.J,
            damping_N_m_s_rad=p.B, initial_speed_rad_s=speed, initial_angle_rad=p.angle0)
    elseif name == "B2"
        return BLDC(; emf_profile=:slope_table, slope_table_Wb_rad=B2_SLOPES, table_angles_deg=B2_ANGLES_DEG,
            pole_pairs=p.N, rotor_angle=:q_axis, winding=:delta, d_inductance_H=p.Ld, q_inductance_H=p.Lq,
            zero_inductance_H=p.L0, resistance_Ohm=p.Rs, inertia_kg_m2=p.J, damping_N_m_s_rad=p.B,
            initial_speed_rad_s=speed, initial_angle_rad=p.angle0)
    elseif name == "B3"
        return BLDC(; emf_profile=:max_emf, max_emf_V=20, measurement_speed_rad_s=100, flat_angle_rad=pi / 4,
            pole_pairs=p.N, zero_sequence=:exclude, d_inductance_H=p.Ld, q_inductance_H=p.Lq,
            zero_inductance_H=p.L0, resistance_Ohm=p.Rs, inertia_kg_m2=p.J, damping_N_m_s_rad=p.B,
            initial_speed_rad_s=speed, initial_angle_rad=p.angle0)
    elseif name == "M1"
        return PMSM(; pole_pairs=p.N, flux_linkage_Wb=p.flux, d_inductance_H=p.Ld, q_inductance_H=p.Lq,
            zero_inductance_H=p.L0, resistance_Ohm=p.Rs, inertia_kg_m2=p.J, damping_N_m_s_rad=p.B,
            initial_speed_rad_s=speed, initial_angle_rad=p.angle0)
    elseif name == "M2"
        return PMSM(; zero_sequence=:exclude, pole_pairs=p.N, flux_spec=:torque_constant, torque_constant_N_m_A=0.2,
            d_inductance_H=p.Ld, q_inductance_H=p.Lq, zero_inductance_H=p.L0, resistance_Ohm=p.Rs,
            rotor_angle=:q_axis, inertia_kg_m2=p.J, damping_N_m_s_rad=p.B, initial_speed_rad_s=speed,
            initial_angle_rad=p.angle0)
    elseif name == "M3"
        return PMSM(; winding=:delta, pole_pairs=p.N, flux_linkage_Wb=p.flux, stator_spec=:self_mutual,
            self_inductance_H=2.5e-3, inductance_fluctuation_H=-0.3e-3, mutual_inductance_H=0.5e-3,
            resistance_Ohm=p.Rs, inertia_kg_m2=p.J, damping_N_m_s_rad=p.B, initial_speed_rad_s=speed,
            initial_angle_rad=p.angle0)
    end
    return SynchronousReluctanceMachine(; pole_pairs=p.N, resistance_Ohm=p.Rs, inertia_kg_m2=p.J,
        damping_N_m_s_rad=p.B, initial_speed_rad_s=speed, initial_angle_rad=p.angle0)
end

function machine_case_system(name)
    p = machine_parameters(name)
    network = PhysicalNetwork()
    add_component!(network, "supply", ThreePhaseVoltageSource(; line_voltage_rms_V=100, frequency_Hz=SUPPLY_HZ,
        impedance=:none), "sa", "sb", "c", "ground")
    add_component!(network, "current_a", CurrentSensor(), "sa", "xa")
    add_component!(network, "line_a", Resistor(; resistance_Ohm=LINE_RESISTANCE_OHM), "xa", "a")
    add_component!(network, "current_b", CurrentSensor(), "sb", "b")
    if p.winding == :wye_zero
        add_component!(network, "machine", machine_component(name), "a", "b", "c", "r", "ground", "ground")
    else
        add_component!(network, "machine", machine_component(name), "a", "b", "c", "r", "ground")
    end
    add_component!(network, "load", RotationalDamper(; damping_N_m_s_rad=LOAD_DAMPING), "r", "ground")
    add_component!(network, "speed", RotationalMotionSensor(), "r", "ground")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    return system
end

# ---------------------------------------------------------------------------------------------------------------
# 기준해: abc 좌표 식.

# 원천 상 전압 (중성점 기준) [V].
function supply_voltages(t)
    angle = 2pi * SUPPLY_HZ * t
    return [SUPPLY_PEAK_V * sin(angle), SUPPLY_PEAK_V * sin(angle - 2pi / 3), SUPPLY_PEAK_V * sin(angle + 2pi / 3)]
end

# (L_d, L_q, L_0)에서 (L_s, L_m, M_s): L_d − L_q = 3 L_m, L_s + M_s = (L_d + L_q)/2, L_s − 2 M_s = L_0.
function self_mutual(p)
    swing = (p.Ld - p.Lq) / 3
    mutual = ((p.Ld + p.Lq) / 2 - p.L0) / 3
    return p.L0 + 2mutual, swing, mutual
end

# 문서의 인덕턴스 행렬 L(θ_e)와 그 θ_e 미분.
function inductance_matrices(p, electrical)
    self, swing, mutual = self_mutual(p)
    self_angles = (electrical, electrical - 2pi / 3, electrical + 2pi / 3)
    mutual_angles = (electrical + pi / 6, electrical + pi / 6 - 2pi / 3, electrical + pi / 6 + 2pi / 3)
    L = zeros(3, 3)
    dL = zeros(3, 3)
    for k in 1:3
        L[k, k] = self + swing * cos(2 * self_angles[k])
        dL[k, k] = -2 * swing * sin(2 * self_angles[k])
    end
    # 상호 인덕턴스 쌍: (a, b), (b, c), (c, a).
    pairs = ((1, 2), (2, 3), (3, 1))
    for k in 1:3
        row, column = pairs[k]
        value = -mutual - swing * cos(2 * mutual_angles[k])
        slope = 2 * swing * sin(2 * mutual_angles[k])
        L[row, column] = value
        L[column, row] = value
        dL[row, column] = slope
        dL[column, row] = slope
    end
    return L, dL
end

# BLDC 한 상의 ∂ψ/∂θ_r (기계각 x, 주기 2π/N). 사다리꼴: 0 → −h → +h → 0.
function bldc_slope(p, x)
    period = 2pi / p.N
    x = mod(x, period)
    if p.profile == :table
        angles = deg2rad.(B2_ANGLES_DEG)
        for k in 1:(length(angles) - 1)
            if x <= angles[k + 1]
                return B2_SLOPES[k] + (B2_SLOPES[k + 1] - B2_SLOPES[k]) * (x - angles[k]) / (angles[k + 1] - angles[k])
            end
        end
        return B2_SLOPES[end]
    end
    ramp = (period / 2 - p.flat) / 2
    if x < ramp
        return -p.height * x / ramp
    elseif x < ramp + p.flat
        return -p.height
    elseif x < 3ramp + p.flat
        return -p.height + 2p.height * (x - ramp - p.flat) / (2ramp)
    elseif x < period - ramp
        return p.height
    end
    return p.height * (period - x) / ramp
end

# 영구 자석 자속의 θ_e 미분 (사인: ψ_k = ψm cos(θ_e + θ_k)). BLDC는 θ_r 미분을 N으로 나눈다.
function magnet_flux_slope(p, electrical)
    if p.profile == :sine
        return -p.flux .* [sin(electrical), sin(electrical - 2pi / 3), sin(electrical + 2pi / 3)]
    end
    return [bldc_slope(p, electrical / p.N), bldc_slope(p, (electrical - 2pi / 3) / p.N),
        bldc_slope(p, (electrical + 2pi / 3) / p.N)] ./ p.N
end

function machine_reference_model(name)
    p = machine_parameters(name)
    # 상태: 권선 전류 3개, ω, θ_r.
    function rhs!(dx, x, t)
        currents = x[1:3]
        speed = x[4]
        electrical = p.N * x[5] + p.offset
        L, dL = inductance_matrices(p, electrical)
        slope = magnet_flux_slope(p, electrical)
        source = supply_voltages(t)
        if p.winding == :delta
            # 선 a 전류 = i_wa − i_wc. 포트 전압과 권선 전압 (a→b, b→c, c→a).
            port = [source[1] - LINE_RESISTANCE_OHM * (currents[1] - currents[3]), source[2], source[3]]
            winding = [port[1] - port[2], port[2] - port[3], port[3] - port[1]]
        else
            winding = [source[1] - LINE_RESISTANCE_OHM * currents[1], source[2], source[3]]
        end
        # L di/dt = v − R i − ω_e (dL i + dψ).
        b = winding .- p.Rs .* currents .- p.N * speed .* (dL * currents .+ slope)
        if p.winding == :wye
            # 떠 있는 중성점: 미지수 v_n과 Σ di/dt = 0을 함께 푼다.
            A = [L ones(3); ones(1, 3) 0.0]
            solution = A \ [b; 0.0]
            derivative = solution[1:3]
        else
            derivative = L \ b
        end
        torque = p.N * (0.5 * dot(currents, dL * currents) + dot(currents, slope))
        dx[1:3] .= derivative
        dx[4] = (torque - (p.B + LOAD_DAMPING) * speed) / p.J
        dx[5] = speed
        return nothing
    end
    state = [0.0, 0.0, 0.0, 2pi * SUPPLY_HZ / p.N, p.angle0]
    if p.winding == :delta
        output = x -> [x[1] - x[3], x[2] - x[1], x[4]]
    else
        output = x -> [x[1], x[2], x[4]]
    end
    return rhs!, state, output
end

function machine_reference_outputs(name, times_s)
    rhs!, state, output = machine_reference_model(name)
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
function machine_relative_error(result, reference)
    error = 0.0
    for row in axes(reference, 1)
        scale = max(1e-12, maximum(abs, reference[row, :]))
        error = max(error, maximum(abs, result[row, :] .- reference[row, :]) / scale)
    end
    return error
end

end
