# 작업 207b: Driveline 하중·차량 블록 (가변 관성·질량, 불균형 하중, 구름 저항, 도로 형상, 종방향 차량)
# 시험 모델 L1~L9과 기준해.
#
# 기준해는 블록 코드와 따로 손으로 세운 상태식을 DOPRI5 (rtol 1e-12, atol 1e-14)로 기록 시각 사이마다 푼다.
# L6 (도로 형상)은 위치가 닫힌 꼴이라 높이 표의 makima 보간을 따로 계산한다.
module DrivelineLoadsFixtures

using NuriNetwork
using NuriODE: DormandPrince, ODEProblem, solve_ode
using NuriSystem

export CASE_NAMES, CASES, case_system, reference_outputs, relative_error

const CASE_NAMES = ("L1", "L2", "L3", "L4", "L5", "L6", "L7", "L8", "L9")

const CASES = Dict(
    # L1 토크 1 N·m → 가변 관성 I = 1 + 0.5 sin 2t. 출력 (ω, θ).
    "L1" => (stop_s=3.0, outputs=2),
    # L2 힘 2 N → 가변 질량 M = 2 + sin t, 감쇠 0.5. 출력 (v, x).
    "L2" => (stop_s=3.0, outputs=2),
    # L3 토크 2 N·m → 불균형 하중 (타원, J₀ 0.5, m 10, r_in 0.3, r_perp 0.1, r_axis 0.05), 감쇠 0.2. 출력 (ω, θ).
    "L3" => (stop_s=3.0, outputs=2),
    # L4 질량 100 kg (v₀ 2) + 구름 저항 (고정 0.015, N 1000). 출력 (v, x).
    "L4" => (stop_s=1.0, outputs=2),
    # L5 질량 100 kg (v₀ 20) + 구름 저항 (압력·속도 모델, N 4000). 출력 (v, x).
    "L5" => (stop_s=2.0, outputs=2),
    # L6 속도 원천 5 m/s → 도로 형상 (처음 x = −5 m). 출력 β.
    "L6" => (stop_s=3.0, outputs=1),
    # L7 토크 200 N·m → 종방향 차량 (ω₀ 10, 제동 100 N, 경사 5 %, 바람 2 m/s). 출력 (V, ω, θ).
    "L7" => (stop_s=3.0, outputs=3),
    # L8 토크 400 N·m → 마찰 타이어 (r 0.3, 관성 1, N 1000) → 질량 100 kg. 처음부터 미끄러진다.
    #    출력 (ω_A, θ_A, v, x, 상대 미끄럼).
    "L8" => (stop_s=1.0, outputs=5),
    # L9 힘 5000 N → 세 축 차체 (기본값, 경사 0.05 rad, 바람 3 m/s). 출력 (V, N_F, N_M, N_R).
    "L9" => (stop_s=3.0, outputs=4),
)

const L3_LOAD = (inertia_kg_m2=0.5, mass_kg=10.0, axis_offset_m=0.05, inline_radius_m=0.3,
    perpendicular_radius_m=0.1)
const L5_COEFFICIENTS = (84e-4, 6.2e-4, 1.6e-4)

"""
    case_system(name)

모델 이름으로 시스템을 만든다. 블록 "net"의 출력은 CASES 설명의 순서다.
"""
function case_system(name)
    network = PhysicalNetwork()
    system = BlockSystem()
    if name == "L1"
        add_component!(network, "sensor", RotationalMotionSensor(), "a", "ground")
        add_component!(network, "load", VariableInertia(), "a")
        add_component!(network, "torque", ControlledTorqueSource(), "a", "ground")
        add_block!(system, "inertia", SineWave(; amplitude=0.5, bias=1.0, angular_frequency_rad_s=2.0))
        add_block!(system, "torque", Constant(1.0))
        add_block!(system, "net", NetworkBlock(network))
        connect!(system, ("inertia", 1), ("net", 1))
        connect!(system, ("torque", 1), ("net", 2))
    elseif name == "L2"
        add_component!(network, "sensor", TranslationalMotionSensor(), "a", "ground")
        add_component!(network, "load", VariableMass(), "a")
        add_component!(network, "force", ControlledForceSource(), "a", "ground")
        add_component!(network, "damper", TranslationalDamper(; damping_N_s_m=0.5), "a", "ground")
        add_block!(system, "mass", SineWave(; amplitude=1.0, bias=2.0, angular_frequency_rad_s=1.0))
        add_block!(system, "force", Constant(2.0))
        add_block!(system, "net", NetworkBlock(network))
        connect!(system, ("mass", 1), ("net", 1))
        connect!(system, ("force", 1), ("net", 2))
    elseif name == "L3"
        add_component!(network, "sensor", RotationalMotionSensor(), "a", "ground")
        add_component!(network, "load", UnbalancedLoad(; parameterization=:elliptical, L3_LOAD...), "a")
        add_component!(network, "torque", ControlledTorqueSource(), "a", "ground")
        add_component!(network, "damper", RotationalDamper(; damping_N_m_s_rad=0.2), "a", "ground")
        add_block!(system, "torque", Constant(2.0))
        add_block!(system, "net", NetworkBlock(network))
        connect!(system, ("torque", 1), ("net", 1))
    elseif name == "L4" || name == "L5"
        if name == "L4"
            resistance = RollingResistance()
            normal_force_N = 1000.0
            initial_velocity_m_s = 2.0
        else
            resistance = RollingResistance(; model=:pressure_velocity)
            normal_force_N = 4000.0
            initial_velocity_m_s = 20.0
        end
        add_component!(network, "sensor", TranslationalMotionSensor(), "a", "ground")
        add_component!(network, "mass", Mass(; mass_kg=100.0, initial_velocity_m_s), "a")
        add_component!(network, "resistance", resistance, "a")
        add_block!(system, "normal", Constant(normal_force_N))
        add_block!(system, "net", NetworkBlock(network))
        connect!(system, ("normal", 1), ("net", 1))
    elseif name == "L6"
        add_component!(network, "road", RoadProfile(; initial_position_m=-5.0), "a")
        add_component!(network, "source", SinusoidalTranslationalVelocitySource(; amplitude_m_s=0.0,
            bias_m_s=5.0), "a", "ground")
        add_block!(system, "net", NetworkBlock(network))
    elseif name == "L7"
        add_component!(network, "vehicle", LongitudinalVehicle(; initial_speed_rad_s=10.0), "a")
        add_component!(network, "sensor", RotationalMotionSensor(), "a", "ground")
        add_component!(network, "torque", ControlledTorqueSource(), "a", "ground")
        add_block!(system, "brake", Constant(100.0))
        add_block!(system, "grade", Constant(5.0))
        add_block!(system, "wind", Constant(2.0))
        add_block!(system, "torque", Constant(200.0))
        add_block!(system, "net", NetworkBlock(network))
        connect!(system, ("brake", 1), ("net", 1))
        connect!(system, ("grade", 1), ("net", 2))
        connect!(system, ("wind", 1), ("net", 3))
        connect!(system, ("torque", 1), ("net", 4))
    elseif name == "L8"
        add_component!(network, "sensor_a", RotationalMotionSensor(), "a", "ground")
        add_component!(network, "sensor_h", TranslationalMotionSensor(), "h", "ground")
        add_component!(network, "tire", TireFrictionParameterized(; inertia=true), "a", "h")
        add_component!(network, "torque", ControlledTorqueSource(), "a", "ground")
        add_component!(network, "mass", Mass(; mass_kg=100.0), "h")
        add_block!(system, "normal", Constant(1000.0))
        add_block!(system, "torque", Constant(400.0))
        add_block!(system, "net", NetworkBlock(network))
        connect!(system, ("normal", 1), ("net", 1))
        connect!(system, ("torque", 1), ("net", 2))
    elseif name == "L9"
        add_component!(network, "body", ThreeAxleVehicleBody(; initial_incline_rad=0.05, initial_traction_N=5000.0), "h")
        add_component!(network, "force", ControlledForceSource(), "h", "ground")
        add_block!(system, "wind", Constant(3.0))
        add_block!(system, "incline", Constant(0.05))
        add_block!(system, "force", Constant(5000.0))
        add_block!(system, "net", NetworkBlock(network))
        connect!(system, ("wind", 1), ("net", 1))
        connect!(system, ("incline", 1), ("net", 2))
        connect!(system, ("force", 1), ("net", 3))
    else
        throw(ArgumentError("unknown case $name"))
    end
    return system
end

# MATLAB makima 기울기 (블록 코드와 따로 쓴다).
function reference_makima(x, y)
    delta = diff(y) ./ diff(x)
    padded = [3delta[1] - 2delta[2]; 2delta[1] - delta[2]; delta; 2delta[end] - delta[end - 1];
        3delta[end] - 2delta[end - 1]]
    slopes = similar(y)
    for i in eachindex(y)
        w1 = abs(padded[i + 3] - padded[i + 2]) + abs(padded[i + 3] + padded[i + 2]) / 2
        w2 = abs(padded[i + 1] - padded[i]) + abs(padded[i + 1] + padded[i]) / 2
        slopes[i] = w1 + w2 == 0 ? 0.0 : (w1 * padded[i + 1] + w2 * padded[i + 2]) / (w1 + w2)
    end
    return slopes
end

# 높이 표 h(x): 표 안은 makima 에르미트, 표 밖은 끝 값.
function reference_height(position_m)
    x = [-10.0, 0.0, 10.0]
    y = [0.0, 0.0, 0.25]
    if position_m <= x[1]
        return y[1]
    elseif position_m >= x[end]
        return y[end]
    end
    d = reference_makima(x, y)
    i = position_m < x[2] ? 1 : 2
    h = x[i + 1] - x[i]
    t = (position_m - x[i]) / h
    return (2t^3 - 3t^2 + 1) * y[i] + (t^3 - 2t^2 + t) * h * d[i] + (-2t^3 + 3t^2) * y[i + 1] +
        (t^3 - t^2) * h * d[i + 1]
end

function l3_inertia(angle)
    load = L3_LOAD
    return load.inertia_kg_m2 + load.mass_kg * ((load.inline_radius_m * cos(angle) + load.axis_offset_m)^2 +
        (load.perpendicular_radius_m * sin(angle))^2)
end

# 모델마다 (처음 상태, 우변, 출력) 세 가지를 만든다.
function case_equations(name)
    if name == "L1"
        # 상태 (L, θ).
        inertia(t) = 1.0 + 0.5 * sin(2t)
        rhs_l1!(dx, x, t) = (dx[1] = 1.0; dx[2] = x[1] / inertia(t); nothing)
        return [0.0, 0.0], rhs_l1!, (x, t) -> [x[1] / inertia(t), x[2]]
    elseif name == "L2"
        mass(t) = 2.0 + sin(t)
        rhs_l2!(dx, x, t) = (dx[1] = 2.0 - 0.5 * x[1] / mass(t); dx[2] = x[1] / mass(t); nothing)
        return [0.0, 0.0], rhs_l2!, (x, t) -> [x[1] / mass(t), x[2]]
    elseif name == "L3"
        # 상태 (θ, L).
        function rhs_l3!(dx, x, t)
            speed = x[2] / l3_inertia(x[1])
            dx[1] = speed
            dx[2] = 2.0 - 0.2 * speed
            return nothing
        end
        return [0.0, 0.0], rhs_l3!, (x, t) -> [x[2] / l3_inertia(x[1]), x[1]]
    elseif name == "L4"
        rhs_l4!(dx, x, t) = (dx[1] = -0.015 * 1000 * tanh(4 * x[1] / 1e-3) / 100; dx[2] = x[1]; nothing)
        return [2.0, 0.0], rhs_l4!, (x, t) -> [x[1], x[2]]
    elseif name == "L5"
        a, b, c = L5_COEFFICIENTS
        scale = 250e3^(-0.003) * 4000.0^0.97
        function rhs_l5!(dx, x, t)
            v = x[1]
            dx[1] = -scale * (a + b * abs(v) + c * v^2) * tanh(4v / 1e-3) / 100
            dx[2] = v
            return nothing
        end
        return [20.0, 0.0], rhs_l5!, (x, t) -> [x[1], x[2]]
    elseif name == "L7"
        # 상태 (ω, θ). M R ω' = τ / R − 저항.
        mass = 1200.0
        radius = 0.3
        incline = atan(0.05)
        function rhs_l7!(dx, x, t)
            v = radius * x[1]
            air = v + 2.0
            road = (0.0136 * mass * 9.81 * cos(incline) + 0.5 * 0.31 * 2.3 * 1.184 * air * abs(air)) * tanh(v / 0.3)
            resistance = 100.0 * tanh(x[1] / 0.01) + road + mass * 9.81 * sin(incline)
            dx[1] = (200.0 / radius - resistance) / (mass * radius)
            dx[2] = x[1]
            return nothing
        end
        return [10.0, 0.0], rhs_l7!, (x, t) -> [radius * x[1], x[1], x[2]]
    elseif name == "L9"
        # 상태 (V, z, ż, θ, θ'). 팔 길이 (3, −1, −2) m, 현가 k 1e5, c 1e4. 처음 평형은 β = 0에서 z = −m g / 3k, θ = 0
        # (팔 길이 합이 0이라 피치가 없다).
        mass = 5000.0
        arms = (3.0, -1.0, -2.0)
        wheels = (2, 4, 4)
        k = 1e5
        c = 1e4
        weight = mass * 9.81
        drag = 0.5 * 0.6 * 8.0 * 1.18
        forces(x) = [-k * (x[2] + a * x[4]) - c * (x[3] + a * x[5]) for a in arms]
        function rhs_l9!(dx, x, t)
            f = forces(x)
            air = x[1] + 3.0
            dx[1] = (5000.0 - drag * air * abs(air) - weight * sin(0.05)) / mass
            dx[2] = x[3]
            dx[3] = (sum(f) - weight * cos(0.05)) / mass
            dx[4] = x[5]
            dx[5] = ((1.5 + x[2]) * 5000.0 + sum(arms .* f)) / 15000.0    # 바꿈 3: 견인력의 팔은 지금의 무게중심 높이다
            return nothing
        end
        # 바꿈 3: 처음 평형은 경사와 처음 견인력을 넣어 푼다 (팔 길이 합이 0이라 상하와 피치가 따로 풀린다).
        heave = -weight * cos(0.05) / (3k)
        initial = [0.0, heave, 0.0, (1.5 + heave) * 5000.0 / (k * sum(abs2, arms)), 0.0]
        return initial, rhs_l9!, (x, t) -> vcat(x[1], forces(x) ./ collect(wheels))
    end
    throw(ArgumentError("unknown case $name"))
end

"""
    reference_outputs(name, times_s)

기록 시각마다 기준해 출력을 행렬로 반환한다.
"""
function reference_outputs(name, times_s)
    if name == "L8"
        # 운동 마찰 토크 μ_k (N − N_min) r가 일정하다: 두 쪽 모두 등가속도.
        friction = 0.7 * (1000.0 - 10.0) * 0.3
        axle_acceleration = (400.0 - friction) / (1.0 + 0.3)    # 바꿈 2: 휠 관성 1과 벨트 관성 0.3의 합
        hub_acceleration = friction / 0.3 / 100.0
        outputs = zeros(5, length(times_s))
        for (k, t) in enumerate(times_s)
            speed = axle_acceleration * t
            velocity = hub_acceleration * t
            slip = 0.3 * (speed - velocity / 0.3) / sqrt(velocity^2 + 1e-6)
            outputs[:, k] = [speed, axle_acceleration * t^2 / 2, velocity, hub_acceleration * t^2 / 2, slip]
        end
        return outputs
    end
    if name == "L6"
        outputs = zeros(1, length(times_s))
        for (k, t) in enumerate(times_s)
            x = -5.0 + 5.0 * t
            outputs[1, k] = asin((reference_height(x + 1.4) - reference_height(x - 1.6)) / 3.0)
        end
        return outputs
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
