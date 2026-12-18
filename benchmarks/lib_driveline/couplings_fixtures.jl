# 작업 202: Driveline 연결 블록 (가변비 변속, 유니버설 조인트, 토크 컨버터, 유연 축) 시험 모델 C1~C4와 기준해.
#
# 기준해는 블록 코드와 따로 손으로 세운 상태식을 DOPRI5 (rtol 1e-12, atol 1e-14)로 기록 시각 사이마다 푼다.
# 출력은 모델마다 정한 운동 센서 값이다 (아래 CASES의 설명).
module DrivelineCouplingsFixtures

using NuriNetwork
using NuriODE: DormandPrince, ODEProblem, solve_ode
using NuriSystem

export CASE_NAMES, CASES, case_system, reference_outputs, relative_error

const CASE_NAMES = ("C1", "C2", "C3", "C4")

const CASES = Dict(
    # C1 토크 1 N·m → J_B 0.01 — 가변비 변속 (r = 2 + 0.5 sin t, k 1e3, c 1) — J_F 0.05 + 감쇠 0.02.
    #    출력: (ω_B, θ_B, ω_F, θ_F).
    "C1" => (stop_s=2.0, outputs=4),
    # C2 각속도 원천 10 rad/s → 유니버설 조인트 (입력 A 0.4 rad, k 1e3, c 1) — J_F 0.01 + 감쇠 0.001.
    #    출력: (ω_F, θ_F).
    "C2" => (stop_s=2.0, outputs=2),
    # C3 각속도 원천 ω_I = 100 rad/s → 토크 센서 → 토크 컨버터 — 터빈 J_T 0.5 + 부하 감쇠 0.05.
    #    출력: (ω_T, θ_T, 임펠러 토크).
    "C3" => (stop_s=3.0, outputs=3),
    # C4 토크 1 N·m → 유연 축 (J 0.02, k 200, c 0.05, N 3) — F 끝 J_F 0.01. 출력: (ω_F, θ_F).
    "C4" => (stop_s=1.0, outputs=2),
)

const C1_STIFFNESS = 1e3
const C1_DAMPING = 1.0
const C2_BEND_RAD = 0.4
const C2_SPEED_RAD_S = 10.0
const C3_IMPELLER_RAD_S = 100.0
const C3_SPEED_RATIO = [0.0, 0.5, 0.8, 0.9, 1.0, 1.1]
const C3_TORQUE_RATIO = [2.2, 1.6, 1.1, 1.0, 1.0, 1.0]
const C3_CAPACITY = [12.0, 12.5, 14.0, 17.0, 30.0, 30.0]
const C4_SEGMENTS = 3

c1_ratio(t) = 2.0 + 0.5 * sin(t)

"""
    case_system(name)

모델 이름으로 시스템을 만든다. 블록 "net"의 출력은 CASES 설명의 순서다.
"""
function case_system(name)
    network = PhysicalNetwork()
    system = BlockSystem()
    if name == "C1"
        add_component!(network, "sensor_b", RotationalMotionSensor(), "b", "ground")
        add_component!(network, "sensor_f", RotationalMotionSensor(), "f", "ground")
        add_component!(network, "transmission", VariableRatioTransmission(; stiffness_N_m_rad=C1_STIFFNESS,
            damping_N_m_s_rad=C1_DAMPING), "b", "f")
        add_component!(network, "torque", ControlledTorqueSource(), "b", "ground")
        add_component!(network, "inertia_b", Inertia(; inertia_kg_m2=0.01), "b")
        add_component!(network, "inertia_f", Inertia(; inertia_kg_m2=0.05), "f")
        add_component!(network, "damper_f", RotationalDamper(; damping_N_m_s_rad=0.02), "f", "ground")
        add_block!(system, "ratio", SineWave(; amplitude=0.5, bias=2.0, angular_frequency_rad_s=1.0))
        add_block!(system, "torque", Constant(1.0))
        add_block!(system, "net", NetworkBlock(network))
        # 입력 순서는 부품을 더한 순서다: 변속기의 비, 토크 원천.
        connect!(system, ("ratio", 1), ("net", 1))
        connect!(system, ("torque", 1), ("net", 2))
    elseif name == "C2"
        add_component!(network, "sensor_f", RotationalMotionSensor(), "f", "ground")
        add_component!(network, "joint", UniversalJoint(; stiffness_N_m_rad=1e3, damping_N_m_s_rad=1.0), "b", "f")
        add_component!(network, "source", SinusoidalRotationalVelocitySource(; amplitude_rad_s=0.0,
            bias_rad_s=C2_SPEED_RAD_S), "b", "ground")
        add_component!(network, "inertia_f", Inertia(; inertia_kg_m2=0.01), "f")
        add_component!(network, "damper_f", RotationalDamper(; damping_N_m_s_rad=0.001), "f", "ground")
        add_block!(system, "bend", Constant(C2_BEND_RAD))
        add_block!(system, "net", NetworkBlock(network))
        connect!(system, ("bend", 1), ("net", 1))
    elseif name == "C3"
        add_component!(network, "sensor_t", RotationalMotionSensor(), "t", "ground")
        add_component!(network, "torque_sensor", TorqueSensor(), "s", "i")
        add_component!(network, "source", SinusoidalRotationalVelocitySource(; amplitude_rad_s=0.0,
            bias_rad_s=C3_IMPELLER_RAD_S), "s", "ground")
        add_component!(network, "converter", TorqueConverter(; speed_ratio=C3_SPEED_RATIO,
            torque_ratio=C3_TORQUE_RATIO, capacity_factor=C3_CAPACITY), "i", "t")
        add_component!(network, "inertia_t", Inertia(; inertia_kg_m2=0.5), "t")
        add_component!(network, "load", RotationalDamper(; damping_N_m_s_rad=0.05), "t", "ground")
        add_block!(system, "net", NetworkBlock(network))
    elseif name == "C4"
        add_component!(network, "sensor_f", RotationalMotionSensor(), "f", "ground")
        add_component!(network, "torque", ControlledTorqueSource(), "b", "ground")
        add_component!(network, "shaft", FlexibleShaft(; inertia_kg_m2=0.02, stiffness_N_m_rad=200.0,
            damping_N_m_s_rad=0.05, segments=C4_SEGMENTS), "b", "f")
        add_component!(network, "inertia_f", Inertia(; inertia_kg_m2=0.01), "f")
        add_block!(system, "torque", Constant(1.0))
        add_block!(system, "net", NetworkBlock(network))
        connect!(system, ("torque", 1), ("net", 1))
    else
        throw(ArgumentError("unknown case $name"))
    end
    return system
end

# 기준해 표의 구간 선형 보간 (끝 값 외삽). 블록 코드의 표 함수를 쓰지 않는다.
function table_value(breakpoints, values, x)
    if x <= breakpoints[1]
        return values[1]
    end
    if x >= breakpoints[end]
        return values[end]
    end
    i = 1
    while x >= breakpoints[i + 1]
        i += 1
    end
    weight = (x - breakpoints[i]) / (breakpoints[i + 1] - breakpoints[i])
    return values[i] + weight * (values[i + 1] - values[i])
end

# 모델마다 (처음 상태, 우변, 출력) 세 가지를 만든다.
function case_equations(name)
    if name == "C1"
        # 상태 (ω_B, ω_F, δ, θ_B, θ_F). τ = k δ + c (ω_B − r ω_F).
        function rhs_c1!(dx, x, t)
            ratio = c1_ratio(t)
            torque = C1_STIFFNESS * x[3] + C1_DAMPING * (x[1] - ratio * x[2])
            dx[1] = (1.0 - torque) / 0.01
            dx[2] = (ratio * torque - 0.02 * x[2]) / 0.05
            dx[3] = x[1] - ratio * x[2]
            dx[4] = x[1]
            dx[5] = x[2]
            return nothing
        end
        return zeros(5), rhs_c1!, (x, t) -> [x[1], x[4], x[2], x[5]]
    elseif name == "C2"
        # 상태 (θ_B, δ, ω_F, θ_F). r = ω_F / ω_B = cos A / (1 − sin²A cos²θ_B).
        function rhs_c2!(dx, x, t)
            ratio = cos(C2_BEND_RAD) / (1 - sin(C2_BEND_RAD)^2 * cos(x[1])^2)
            slip = x[3] - ratio * C2_SPEED_RAD_S
            torque = 1e3 * x[2] + 1.0 * slip
            dx[1] = C2_SPEED_RAD_S
            dx[2] = slip
            dx[3] = (-torque - 0.001 * x[3]) / 0.01
            dx[4] = x[3]
            return nothing
        end
        return [0.0, 0.0, 0.0, 0.0], rhs_c2!, (x, t) -> [x[3], x[4]]
    elseif name == "C3"
        # 상태 (ω_T, θ_T). τ_I = ω_I² / K(SR)², 터빈을 미는 토크 TR τ_I.
        function impeller_torque(turbine)
            speed_ratio = turbine / C3_IMPELLER_RAD_S
            capacity = table_value(C3_SPEED_RATIO, C3_CAPACITY, speed_ratio)
            return C3_IMPELLER_RAD_S^2 / capacity^2, speed_ratio
        end
        function rhs_c3!(dx, x, t)
            torque_i, speed_ratio = impeller_torque(x[1])
            torque_ratio = table_value(C3_SPEED_RATIO, C3_TORQUE_RATIO, speed_ratio)
            dx[1] = (torque_ratio * torque_i - 0.05 * x[1]) / 0.5
            dx[2] = x[1]
            return nothing
        end
        return [0.0, 0.0], rhs_c3!, (x, t) -> [x[1], x[2], impeller_torque(x[1])[1]]
    end
    # C4: 마디 0~3의 (각, 각속도). 관성 J/(2N), J/N, J/N, J/(2N) + J_F. 요소 강성 N k, 감쇠 N c.
    segments = C4_SEGMENTS
    inertias = fill(0.02 / segments, segments + 1)
    inertias[1] = 0.02 / segments / 2
    inertias[end] = 0.02 / segments / 2 + 0.01
    stiffness = segments * 200.0
    damping = segments * 0.05
    function rhs_c4!(dx, x, t)
        angles = x[1:(segments + 1)]
        speeds = x[(segments + 2):end]
        torques = zeros(segments + 1)
        torques[1] = 1.0
        for i in 1:segments
            # 요소 i가 마디 i−1에서 i로 전하는 토크.
            element = stiffness * (angles[i] - angles[i + 1]) + damping * (speeds[i] - speeds[i + 1])
            torques[i] -= element
            torques[i + 1] += element
        end
        dx[1:(segments + 1)] = speeds
        dx[(segments + 2):end] = torques ./ inertias
        return nothing
    end
    return zeros(2 * (segments + 1)), rhs_c4!, (x, t) -> [x[end], x[segments + 1]]
end

"""
    reference_outputs(name, times_s)

기록 시각마다 기준해 출력을 행렬로 반환한다.
"""
function reference_outputs(name, times_s)
    state, rhs!, output = case_equations(name)
    method = DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-14)
    outputs = zeros(CASES[name].outputs, length(times_s))
    outputs[:, 1] = output(state, times_s[1])
    for k in 2:length(times_s)
        problem = ODEProblem(rhs!, state, (times_s[k - 1], times_s[k]))
        state = solve_ode(problem, method).x[:, end]
        outputs[:, k] = output(state, times_s[k])
    end
    return outputs
end

"""
    relative_error(result, reference)

행마다 max|result − reference| / max(1, max|reference|)의 최댓값이다.
"""
function relative_error(result, reference)
    worst = 0.0
    for row in 1:size(reference, 1)
        scale = max(1.0, maximum(abs, reference[row, :]))
        worst = max(worst, maximum(abs, result[row, :] .- reference[row, :]) / scale)
    end
    return worst
end

end
