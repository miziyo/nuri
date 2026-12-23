# 작업 202, 207: Driveline 연결 블록 (가변비 변속, 유니버설 조인트, 토크 컨버터, 유연 축, 미끄럼 제한 차동) 시험 모델 C1~C5와 기준해.
#
# 기준해는 블록 코드와 따로 손으로 세운 상태식을 DOPRI5 (rtol 1e-12, atol 1e-14)로 기록 시각 사이마다 푼다.
# 출력은 모델마다 정한 운동 센서 값이다 (아래 CASES의 설명).
module DrivelineCouplingsFixtures

using NuriNetwork
using NuriODE: DormandPrince, ODEProblem, solve_ode
using NuriSystem

export CASE_NAMES, CASES, case_system, reference_outputs, relative_error

const CASE_NAMES = ("C1", "C2", "C3", "C4", "C5", "C6", "C7", "C8")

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
    # C5 토크 50 N·m → J_D 0.01 — 미끄럼 제한 차동 (cd 4, 클러치 156 N·m 용량) — S1: J 0.5 + 감쇠 0.1,
    #    S2: J 0.5 + 감쇠 5. 처음 잠겼다가 t ≈ 0.19 s에 풀려 미끄러진다. 출력: (ω_S1, θ_S1, ω_S2, θ_S2).
    "C5" => (stop_s=1.0, outputs=4),
    # C6 각속도 원천 ω_I = 100 rad/s → 토크 센서 → 두 모드 토크 컨버터 (Simscape 기본 표, 띠 50 rpm) — 터빈
    #    J_T 0.5 (ω₀ 130) + 부하 감쇠 0.5. 시작하자마자 역구동, ω_T < ω_I − Δω에서 구동으로 돌아간다.
    #    출력: (ω_T, θ_T, 임펠러 토크).
    "C6" => (stop_s=2.0, outputs=3),
    # C7 각속도 원천 1000 rpm → 토크 센서 → 기어 변속기 (기본값) — J_F 1 + 감쇠 0.1. G = 1 → 2 (1.005 s)
    #    → 0 (2.005 s) → −1 (2.505 s). 전환 시각은 기록 점과 겹치지 않게 둔다. 기어마다 미끄럼 토크 1000 N·m로 맞춘 뒤 고착한다 (MATLAB 탐침과 같은 시험).
    #    출력: (ω_F, θ_F, B 토크).
    "C7" => (stop_s=3.0, outputs=3),
    # C8 (작업 216) 토크 20 sin(2π t) N·m → J_B 0.1 — 기어 변속기 (1단 2.3, 효율 0.95, 점성 [0.01, 0.02]) —
    #    J_F 1 + 감쇠 1. 고착인 채 일률 방향이 여러 번 바뀐다 (B 구동 ↔ F 구동). 출력: (ω_B, θ_B, ω_F, θ_F).
    "C8" => (stop_s=2.0, outputs=4),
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

const C5_DRIVE_TORQUE_N_M = 50.0
const C5_DRIVE_INERTIA = 0.01
const C5_WHEEL_INERTIA = 0.5
const C5_DAMPING_S1 = 0.1
const C5_DAMPING_S2 = 5.0
# 클러치 용량 N r = 300 N × 4 × 0.13 m.
const C5_CLUTCH_SCALE_N_M = 156.0
const C5_STATIC_COEFFICIENT = 0.35

const C8_TORQUE_N_M = 20.0
const C8_INPUT_INERTIA = 0.1
const C8_OUTPUT_INERTIA = 1.0
const C8_LOAD_DAMPING = 1.0
const C8_EFFICIENCY = 0.95
const C8_VISCOUS = (0.01, 0.02)
const C8_RATIO = 2.3
const C8_POWER_THRESHOLD_W = 1e-3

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
    elseif name == "C6"
        add_component!(network, "sensor_t", RotationalMotionSensor(), "t", "ground")
        add_component!(network, "torque_sensor", TorqueSensor(), "s", "i")
        add_component!(network, "source", SinusoidalRotationalVelocitySource(; amplitude_rad_s=0.0,
            bias_rad_s=C3_IMPELLER_RAD_S), "s", "ground")
        add_component!(network, "converter", TwoModeTorqueConverter(; speed_band_rpm=50), "i", "t")
        add_component!(network, "inertia_t", Inertia(; inertia_kg_m2=0.5, initial_velocity_rad_s=130.0), "t")
        add_component!(network, "load", RotationalDamper(; damping_N_m_s_rad=0.5), "t", "ground")
        add_block!(system, "net", NetworkBlock(network))
    elseif name == "C7"
        add_component!(network, "sensor_f", RotationalMotionSensor(), "f", "ground")
        add_component!(network, "torque_sensor", TorqueSensor(), "s", "b")
        add_component!(network, "source", SinusoidalRotationalVelocitySource(; amplitude_rad_s=0.0,
            bias_rad_s=C7_INPUT_RAD_S), "s", "ground")
        add_component!(network, "transmission", GearTransmission(), "b", "f")
        add_component!(network, "inertia_f", Inertia(; inertia_kg_m2=1.0), "f")
        add_component!(network, "load", RotationalDamper(; damping_N_m_s_rad=0.1), "f", "ground")
        add_block!(system, "gear1", NuriSystem.Step(1.005, 1.0, 2.0; zero_crossing=true))
        add_block!(system, "gear2", NuriSystem.Step(2.005, 0.0, -2.0; zero_crossing=true))
        add_block!(system, "gear3", NuriSystem.Step(2.505, 0.0, -1.0; zero_crossing=true))
        add_block!(system, "gear12", Sum([1, 1]))
        add_block!(system, "gear", Sum([1, 1]))
        connect!(system, ("gear1", 1), ("gear12", 1))
        connect!(system, ("gear2", 1), ("gear12", 2))
        connect!(system, ("gear12", 1), ("gear", 1))
        connect!(system, ("gear3", 1), ("gear", 2))
        add_block!(system, "net", NetworkBlock(network))
        connect!(system, ("gear", 1), ("net", 1))
    elseif name == "C8"
        add_component!(network, "sensor_b", RotationalMotionSensor(), "b", "ground")
        add_component!(network, "sensor_f", RotationalMotionSensor(), "f", "ground")
        add_component!(network, "torque", ControlledTorqueSource(), "b", "ground")
        add_component!(network, "inertia_b", Inertia(; inertia_kg_m2=C8_INPUT_INERTIA), "b")
        add_component!(network, "transmission", GearTransmission(; friction_model=:constant,
            efficiency=C8_EFFICIENCY, viscous_N_m_s_rad=C8_VISCOUS), "b", "f")
        add_component!(network, "inertia_f", Inertia(; inertia_kg_m2=C8_OUTPUT_INERTIA), "f")
        add_component!(network, "load", RotationalDamper(; damping_N_m_s_rad=C8_LOAD_DAMPING), "f", "ground")
        add_block!(system, "gear", Constant(1.0))
        add_block!(system, "torque", SineWave(; amplitude=C8_TORQUE_N_M, frequency_Hz=1.0))
        add_block!(system, "net", NetworkBlock(network))
        connect!(system, ("torque", 1), ("net", 1))
        connect!(system, ("gear", 1), ("net", 2))
    elseif name == "C4"
        add_component!(network, "sensor_f", RotationalMotionSensor(), "f", "ground")
        add_component!(network, "torque", ControlledTorqueSource(), "b", "ground")
        add_component!(network, "shaft", FlexibleShaft(; inertia_kg_m2=0.02, stiffness_N_m_rad=200.0,
            damping_N_m_s_rad=0.05, segments=C4_SEGMENTS), "b", "f")
        add_component!(network, "inertia_f", Inertia(; inertia_kg_m2=0.01), "f")
        add_block!(system, "torque", Constant(1.0))
        add_block!(system, "net", NetworkBlock(network))
        connect!(system, ("torque", 1), ("net", 1))
    elseif name == "C5"
        add_component!(network, "sensor_1", RotationalMotionSensor(), "s1", "ground")
        add_component!(network, "sensor_2", RotationalMotionSensor(), "s2", "ground")
        add_component!(network, "torque", ControlledTorqueSource(), "d", "ground")
        add_component!(network, "differential", LimitedSlipDifferential(), "d", "s1", "s2")
        add_component!(network, "inertia_d", Inertia(; inertia_kg_m2=C5_DRIVE_INERTIA), "d")
        add_component!(network, "inertia_1", Inertia(; inertia_kg_m2=C5_WHEEL_INERTIA), "s1")
        add_component!(network, "inertia_2", Inertia(; inertia_kg_m2=C5_WHEEL_INERTIA), "s2")
        add_component!(network, "damper_1", RotationalDamper(; damping_N_m_s_rad=C5_DAMPING_S1), "s1", "ground")
        add_component!(network, "damper_2", RotationalDamper(; damping_N_m_s_rad=C5_DAMPING_S2), "s2", "ground")
        add_block!(system, "torque", Constant(C5_DRIVE_TORQUE_N_M))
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
            # 바꿈 4: 속도비가 1에 가까우면 토크가 tanh((1 − SR) / 0.0025)로 0에 다가간다.
            return C3_IMPELLER_RAD_S^2 / capacity^2 * tanh((1 - speed_ratio) / 0.0025), speed_ratio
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

# C5 기준해. 일반 좌표 (ω₁, ω₂)이고 ω_D = 2 (ω₁ + ω₂)다. 질량 행렬 M = [J₁+4J_D 4J_D; 4J_D J₂+4J_D],
# 일반 힘은 T_D가 각각 2 T_D, 클러치 토크 f가 S1에 +f, S2에 −f다.
# 잠김 구간: ω₁ = ω₂ = ω, J_eq ω' = 4 T_D − (b₁ + b₂) ω (닫힌 해). 필요한 f = (J₁ + 8 J_D) ω' − 2 T_D + b₁ ω가
# −μ_s N r 아래로 내려가는 시각 t_b에 풀린다. 그 뒤 f = −μ_k(ω₁ − ω₂) N r (S1이 빠르다).
function c5_reference(times_s)
    drive = C5_DRIVE_TORQUE_N_M
    j_d = C5_DRIVE_INERTIA
    j_w = C5_WHEEL_INERTIA
    b1 = C5_DAMPING_S1
    b2 = C5_DAMPING_S2
    total_inertia = 2 * j_w + 16 * j_d
    final_speed = 4 * drive / (b1 + b2)
    time_constant = total_inertia / (b1 + b2)
    locked_speed(t) = final_speed * (1 - exp(-t / time_constant))
    locked_angle(t) = final_speed * (t - time_constant * (1 - exp(-t / time_constant)))
    function required_torque(speed)
        acceleration = (4 * drive - (b1 + b2) * speed) / total_inertia
        return (j_w + 8 * j_d) * acceleration - 2 * drive + b1 * speed
    end
    limit = -C5_STATIC_COEFFICIENT * C5_CLUTCH_SCALE_N_M
    # required_torque는 ω에 선형이고 감소한다. 풀리는 속도와 시각은 닫힌 꼴이다.
    torque_at_zero = required_torque(0.0)
    breakaway_speed = (limit - torque_at_zero) / (required_torque(1.0) - torque_at_zero)
    breakaway_s = -time_constant * log(1 - breakaway_speed / final_speed)
    mass = [j_w + 4 * j_d 4 * j_d; 4 * j_d j_w + 4 * j_d]
    function rhs_c5!(dx, x, t)
        slip_speed = x[1] - x[2]
        coefficient = table_value([0.0, 100.0, 1000.0], [0.3, 0.22, 0.19], slip_speed)
        clutch = -coefficient * C5_CLUTCH_SCALE_N_M
        forces = [2 * drive - b1 * x[1] + clutch, 2 * drive - b2 * x[2] - clutch]
        dx[1:2] = mass \ forces
        dx[3] = x[1]
        dx[4] = x[2]
        return nothing
    end
    method = DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-14)
    outputs = zeros(4, length(times_s))
    state = [locked_speed(breakaway_s), locked_speed(breakaway_s), locked_angle(breakaway_s),
        locked_angle(breakaway_s)]
    current_s = breakaway_s
    for (k, t) in enumerate(times_s)
        if t <= breakaway_s
            outputs[:, k] = [locked_speed(t), locked_angle(t), locked_speed(t), locked_angle(t)]
            continue
        end
        problem = ODEProblem(rhs_c5!, state, (current_s, t))
        state = solve_ode(problem, method).x[:, end]
        current_s = t
        outputs[:, k] = [state[1], state[3], state[2], state[4]]
    end
    return outputs
end

# C6 두 모드 토크 컨버터. 표는 rpm 단위 CF [N·m/rpm²]이고 ω_rpm = ω 30/π. 모드 1 구동, 2 역구동.
const C6_RATIO = [0.0, 0.5, 0.6, 0.7, 0.8, 0.87, 0.92, 0.94, 0.96, 0.97, 1.0]
const C6_TORQUE_RATIO = [2.232, 1.5462, 1.4058, 1.2746, 1.1528, 1.0732, 1.0192, 1.0, 1.0, 1.0, 1.0]
const C6_DRIVE = 1e-4 .* [0.72558, 0.66322, 0.63463, 0.59042, 0.51331, 0.4144, 0.29287, 0.22444, 0.12186, 0.04386, 0.0]
const C6_COAST = 1e-4 .* [0.5079, 0.4643, 0.4442, 0.4133, 0.3593, 0.2901, 0.205, 0.1571, 0.0853, 0.0307, 0.0]
const C6_BAND_RAD_S = 50 * pi / 30

# 선형 보간과 끝 구간 선형 외삽.
function c6_table(values, x)
    k = clamp(searchsortedlast(C6_RATIO, x), 1, length(C6_RATIO) - 1)
    weight = (x - C6_RATIO[k]) / (C6_RATIO[k + 1] - C6_RATIO[k])
    return values[k] + weight * (values[k + 1] - values[k])
end

# 모드별 (임펠러로 들어가는 토크, 터빈으로 들어가는 토크).
function c6_torques(mode, turbine_rad_s)
    impeller_rpm = C3_IMPELLER_RAD_S * 30 / pi
    turbine_rpm = turbine_rad_s * 30 / pi
    if mode == 1
        speed_ratio = turbine_rad_s / C3_IMPELLER_RAD_S
        impeller_torque = c6_table(C6_DRIVE, speed_ratio) * impeller_rpm^2
        return impeller_torque, -c6_table(C6_TORQUE_RATIO, speed_ratio) * impeller_torque
    end
    turbine_torque = c6_table(C6_COAST, C3_IMPELLER_RAD_S / turbine_rad_s) * turbine_rpm * abs(turbine_rpm)
    return -turbine_torque, turbine_torque
end

# 모드 mode로 (ω_T, θ_T)를 [start_s, stop_s]만큼 푼다.
function c6_advance(mode, state, start_s, stop_s)
    if stop_s <= start_s
        return state
    end
    function rhs_c6!(dx, x, t)
        dx[1] = (-c6_torques(mode, x[1])[2] - 0.5 * x[1]) / 0.5
        dx[2] = x[1]
        return nothing
    end
    method = DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-14)
    return solve_ode(ODEProblem(rhs_c6!, state, (start_s, stop_s)), method).x[:, end]
end

# 역구동에서 시작해 ω_T = ω_I − Δω가 되는 시각을 이분법으로 찾고, 그 뒤는 구동으로 푼다.
function c6_reference(times_s)
    start = [130.0, 0.0]
    switch_speed = C3_IMPELLER_RAD_S - C6_BAND_RAD_S
    lower_s = 0.0
    upper_s = times_s[end]
    for iteration in 1:60
        middle_s = (lower_s + upper_s) / 2
        if c6_advance(2, start, 0.0, middle_s)[1] > switch_speed
            lower_s = middle_s
        else
            upper_s = middle_s
        end
    end
    switch_s = (lower_s + upper_s) / 2
    switch_state = c6_advance(2, start, 0.0, switch_s)
    outputs = zeros(3, length(times_s))
    for (column, time_s) in enumerate(times_s)
        if time_s <= switch_s
            state = c6_advance(2, start, 0.0, time_s)
            mode = 2
        else
            state = c6_advance(1, switch_state, switch_s, time_s)
            mode = 1
        end
        outputs[:, column] = [state[1], state[2], c6_torques(mode, state[1])[1]]
    end
    return outputs
end

# C7 기어 변속기: 구간마다 (기어비 r, 시작 시각). 중립 (r = nothing)은 토크 0.
const C7_INPUT_RAD_S = 1000 * pi / 30
const C7_SEGMENTS = ((2.3, 0.0), (1.6, 1.005), (nothing, 2.005), (-3.0, 2.505))

# 출력 관성: J ω' = τ_c − b ω, θ' = ω. 미끄럼 τ_c = ±1000 (ω가 목표 ω_B / r에 닿을 때까지), 고착은 ω = ω_B / r.
function c7_reference(times_s)
    outputs = zeros(3, length(times_s))
    for (column, time_s) in enumerate(times_s)
        state = [0.0, 0.0]
        torque_c = 0.0
        ratio_now = 1.0
        for (index, (ratio, start_s)) in enumerate(C7_SEGMENTS)
            if start_s > time_s
                break
            end
            stop_s = index < length(C7_SEGMENTS) ? min(C7_SEGMENTS[index + 1][2], time_s) : time_s
            state, torque_c = c7_segment(ratio, state, start_s, stop_s)
            ratio_now = ratio === nothing ? 1.0 : ratio
        end
        outputs[:, column] = [state[1], state[2], torque_c / ratio_now]
    end
    return outputs
end

# 한 구간 [start, stop]을 풀고 (상태, 끝의 클러치 토크)를 반환한다.
function c7_segment(ratio, state, start_s, stop_s)
    method = DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-14)
    if ratio === nothing && stop_s <= start_s
        return state, 0.0
    end
    if stop_s <= start_s
        # 구간 시작점: 목표 속도와 다르면 미끄럼 토크다.
        target = C7_INPUT_RAD_S / ratio
        return state, target > state[1] ? 1000.0 : -1000.0
    end
    if ratio === nothing
        rhs_free!(dx, x, t) = (dx[1] = -0.1 * x[1]; dx[2] = x[1]; nothing)
        return solve_ode(ODEProblem(rhs_free!, state, (start_s, stop_s)), method).x[:, end], 0.0
    end
    target = C7_INPUT_RAD_S / ratio
    direction = target > state[1] ? 1.0 : -1.0
    # 미끄럼: ω(t) = ω_ss + (ω₀ − ω_ss) e^(−0.1 t), ω_ss = 1000 s / 0.1. 고착 시각은 닫힌 해다.
    steady = 1000 * direction / 0.1
    lock_s = start_s + 10 * log((state[1] - steady) / (target - steady))
    rhs_slip!(dx, x, t) = (dx[1] = 1000 * direction - 0.1 * x[1]; dx[2] = x[1]; nothing)
    if lock_s >= stop_s
        return solve_ode(ODEProblem(rhs_slip!, state, (start_s, stop_s)), method).x[:, end], 1000 * direction
    end
    locked = solve_ode(ODEProblem(rhs_slip!, state, (start_s, lock_s)), method).x[:, end]
    angle = locked[2] + target * (stop_s - lock_s)
    return [target, angle], 0.1 * target
end

"""
    reference_outputs(name, times_s)

기록 시각마다 기준해 출력을 행렬로 반환한다.
"""
# C8 기준해. 고착이라 ω_F = ω_B / r. 클러치 토크 τ_c = J_F ω_F' + (c + b_F) ω_F, 일률 P = τ_c ω_B / r,
# B 마디: J_B ω_B' + f(P) τ_c / r + b_B ω_B = τ (f = 1/η_s 또는 η_s, η_s = 1 − (1 − η) tanh(4 |P| / P_th)).
# f가 ω_B'에 달려 있어 ω_B'를 이분법으로 푼다 (블록 코드의 손실 함수를 쓰지 않는다).
function c8_loss_factor(power_W)
    effective = 1 - (1 - C8_EFFICIENCY) * tanh(4 * abs(power_W) / C8_POWER_THRESHOLD_W)
    return power_W > 0 ? 1 / effective : effective
end

function c8_acceleration(speed_b, time_s)
    torque = C8_TORQUE_N_M * sin(2pi * time_s)
    function residual(acceleration)
        clutch = (C8_OUTPUT_INERTIA * acceleration + (C8_LOAD_DAMPING + C8_VISCOUS[2]) * speed_b) / C8_RATIO
        power = clutch * speed_b / C8_RATIO
        return C8_INPUT_INERTIA * acceleration + c8_loss_factor(power) * clutch / C8_RATIO +
               C8_VISCOUS[1] * speed_b - torque
    end
    # 잔차는 가속도에 대해 늘어난다 (f > 0, 관성 양). 넓은 구간에서 이분법.
    lower = -1e4
    upper = 1e4
    for iteration in 1:200
        middle = (lower + upper) / 2
        if residual(middle) > 0
            upper = middle
        else
            lower = middle
        end
        if upper - lower <= 1e-13 * max(1.0, abs(middle))
            break
        end
    end
    return (lower + upper) / 2
end

function c8_reference(times_s)
    function rhs_c8!(dx, x, t)
        dx[1] = c8_acceleration(x[1], t)
        dx[2] = x[1]
        return nothing
    end
    method = DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-14)
    state = [0.0, 0.0]
    outputs = zeros(4, length(times_s))
    for (column, time_s) in enumerate(times_s)
        if column > 1
            state = solve_ode(ODEProblem(rhs_c8!, state, (times_s[column - 1], time_s)), method).x[:, end]
        end
        outputs[:, column] = [state[1], state[2], state[1] / C8_RATIO, state[2] / C8_RATIO]
    end
    return outputs
end

function reference_outputs(name, times_s)
    if name == "C8"
        return c8_reference(times_s)
    elseif name == "C5"
        return c5_reference(times_s)
    elseif name == "C6"
        return c6_reference(times_s)
    elseif name == "C7"
        return c7_reference(times_s)
    end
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
