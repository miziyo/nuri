# 작업 209: Driveline 엔진 부품 (Air Intake, Exhaust Manifold Thermal, Ignition Trigger, Bearing, Piston,
# Piston Engine) 시험 모델 G1~G7과 기준해.
#
# 기준해는 블록 코드와 따로 손으로 세운 상태식을 DOPRI5 (rtol 1e-12, atol 1e-14)로 기록 시각 사이마다 푼다.
# 점화 신호 (G2)는 크랭크 각의 닫힌 해에서 점화 순서를 따라 센다.
module DrivelineEnginePartsFixtures

using NuriNetwork
using NuriODE: DormandPrince, ODEProblem, solve_ode
using NuriSystem

export CASE_NAMES, CASES, case_system, reference_outputs, relative_error

const CASE_NAMES = ("G1", "G2", "G3", "G4", "G5", "G6", "G7")

const CASES = Dict(
    # G1 배기 열 20 kW, 10 kW → 배기 다기관 (기본값). 출력 T.
    "G1" => (stop_s=40.0, outputs=1, block="exhaust"),
    # G2 속도 원천 100 rad/s → 4기통 크랭크 → 점화기 (SA 30°, Sw 1 → 0 @ 0.755 s). 출력 fire₁…fire₄.
    "G2" => (stop_s=1.0, outputs=4, block="ignition"),
    # G3 관성 0.001 kg·m² (ω₀ 200) + 구름 베어링 (표 μ, 하중 500 N). 출력 (ω, θ).
    "G3" => (stop_s=3.0, outputs=2, block="net"),
    # G4 관성 1 kg·m² (ω₀ 100) + 저널 베어링 (하중 입력 2000 N). 출력 (ω, θ).
    "G4" => (stop_s=2.0, outputs=2, block="net"),
    # G5 피스톤 하나 (스로틀 1) → 관성 0.5 (ω₀ 100) + 감쇠 0.5. 출력 (ω, θ).
    "G5" => (stop_s=1.0, outputs=2, block="net"),
    # G6 4기통 피스톤 엔진 (스로틀 0.5, 점성 0.01) → 관성 1 (ω₀ 100) + 감쇠 0.2. 출력 (ω, θ).
    #    점화 압력 표의 꺾인 점 때문에 rtol 1e-10의 DOPRI5 걸음 오차가 5.6e-7이라 풀이기 허용 오차를 1e-12로 둔다.
    "G6" => (stop_s=1.0, outputs=2, block="net", tolerance=1e-12),
    # G7 흡기 (스로틀 0.1 → 0.6 @ 0.5 s, 엔진 속도 300 rad/s). 출력 P_im.
    "G7" => (stop_s=1.5, outputs=1, block="intake"),
)

const G2_SPEED = 100.0
const G2_DISABLE_S = 0.755

"""
    case_system(name)

모델 이름으로 시스템을 만든다. CASES의 block 출력이 설명의 순서다.
"""
function case_system(name)
    network = PhysicalNetwork()
    system = BlockSystem()
    if name == "G1"
        add_component!(network, "exhaust", ExhaustManifoldThermal(; inputs=2))
        add_block!(system, "q1", Constant(20000.0))
        add_block!(system, "q2", Constant(10000.0))
        add_block!(system, "exhaust", NetworkBlock(network))
        connect!(system, ("q1", 1), ("exhaust", 1))
        connect!(system, ("q2", 1), ("exhaust", 2))
    elseif name == "G2"
        add_component!(network, "speed", ControlledAngularVelocitySource(), "f", "ground")
        add_component!(network, "crank", Crankshaft(; cylinders=4), "f")
        ignition_network = PhysicalNetwork()
        add_component!(ignition_network, "ignition", IgnitionTrigger(; cylinders=4))
        add_block!(system, "speed", Constant(G2_SPEED))
        for k in 1:4
            add_block!(system, "power$k", Constant(0.0))
        end
        add_block!(system, "switch", NuriSystem.Step(G2_DISABLE_S, 1.0, 0.0; zero_crossing=true))
        add_block!(system, "advance", Constant(30.0))
        add_block!(system, "net", NetworkBlock(network))
        add_block!(system, "ignition", NetworkBlock(ignition_network))
        # 크랭크 망 입력: 속도 원천, 실린더 일률 넷.
        connect!(system, ("speed", 1), ("net", 1))
        for k in 1:4
            connect!(system, ("power$k", 1), ("net", k + 1))
        end
        # 점화기 입력: Sw, 크랭크 위치 넷, SA.
        connect!(system, ("switch", 1), ("ignition", 1))
        for k in 1:4
            connect!(system, ("net", k), ("ignition", k + 1))
        end
        connect!(system, ("advance", 1), ("ignition", 6))
    elseif name == "G3" || name == "G4"
        add_component!(network, "sensor", RotationalMotionSensor(), "a", "ground")
        if name == "G3"
            add_component!(network, "inertia", Inertia(; inertia_kg_m2=0.001, initial_velocity_rad_s=200.0), "a")
            add_component!(network, "bearing", Bearing(; friction=:table, load_N=500.0), "a", "ground")
            add_block!(system, "net", NetworkBlock(network))
        else
            add_component!(network, "inertia", Inertia(; inertia_kg_m2=1.0, initial_velocity_rad_s=100.0), "a")
            add_component!(network, "bearing", Bearing(; bearing_type=:journal, load=:variable), "a", "ground")
            add_block!(system, "load", Constant(2000.0))
            add_block!(system, "net", NetworkBlock(network))
            connect!(system, ("load", 1), ("net", 1))
        end
    elseif name == "G5" || name == "G6"
        add_component!(network, "sensor", RotationalMotionSensor(), "f", "ground")
        if name == "G5"
            add_component!(network, "piston", Piston(), "ground", "f")
            add_component!(network, "inertia", Inertia(; inertia_kg_m2=0.5, initial_velocity_rad_s=100.0), "f")
            add_component!(network, "load", RotationalDamper(; damping_N_m_s_rad=0.5), "f", "ground")
            add_block!(system, "throttle", Constant(1.0))
        else
            add_component!(network, "engine", PistonEngine(; viscous_friction_N_m_s_rad=0.01), "ground", "f")
            add_component!(network, "inertia", Inertia(; inertia_kg_m2=1.0, initial_velocity_rad_s=100.0), "f")
            add_component!(network, "load", RotationalDamper(; damping_N_m_s_rad=0.2), "f", "ground")
            add_block!(system, "throttle", Constant(0.5))
        end
        add_block!(system, "net", NetworkBlock(network))
        connect!(system, ("throttle", 1), ("net", 1))
    elseif name == "G7"
        add_component!(network, "intake", AirIntake())
        add_block!(system, "throttle", NuriSystem.Step(0.5, 0.1, 0.6; zero_crossing=true))
        add_block!(system, "speed", Constant(300.0))
        add_block!(system, "intake", NetworkBlock(network))
        connect!(system, ("throttle", 1), ("intake", 1))
        connect!(system, ("speed", 1), ("intake", 2))
    else
        throw(ArgumentError("unknown case $name"))
    end
    return system
end

# 선형 보간 (양 끝 밖은 끝 구간으로 선형 외삽).
function linear_table(breakpoints, values, x)
    k = clamp(searchsortedlast(breakpoints, x), 1, length(breakpoints) - 1)
    weight = (x - breakpoints[k]) / (breakpoints[k + 1] - breakpoints[k])
    return values[k] + weight * (values[k + 1] - values[k])
end

# 피스톤 하나의 압력 토크: p = T p(θ), 팔 c [sin θ + sin 2θ / (2 √((r/c)² − sin² θ))].
function reference_piston_torque(angle_rad, throttle)
    angles_deg = [-360.0, -90.0, -30.0, 10.0, 30.0, 90.0, 160.0, 360.0]
    pressures_Pa = 1e5 .* [0.0, 3.0, 20.0, 50.0, 20.0, 10.0, 8.0, 0.0]
    crank_m = 0.03
    rod_ratio = 0.1 / crank_m
    area_m2 = pi * 0.1^2 / 4
    cycle_deg = mod(rad2deg(angle_rad) + 360.0, 720.0) - 360.0
    cycle_rad = deg2rad(cycle_deg)
    # 바꿈 6: 압력이 아니라 표의 각마다 구한 토크를 크랭크 각으로 선형 보간한다.
    arm(angle) = crank_m * (sin(angle) + sin(2 * angle) / (2 * sqrt(rod_ratio^2 - sin(angle)^2)))
    torques_N_m = pressures_Pa .* area_m2 .* arm.(deg2rad.(angles_deg))
    return throttle * linear_table(angles_deg, torques_N_m, cycle_deg)
end

# 다기관 유량: 아음속·층류·초크 (Air Intake 문서 식을 따로 적음).
function reference_intake_flow(area_m2, pressure_Pa)
    kappa = 1.4
    gas_constant = 287.058
    upstream_Pa = 101325.0
    root_temperature = sqrt(298.15)
    factor = 2 * kappa / (gas_constant * (kappa - 1))
    critical = (2 / (kappa + 1))^(kappa / (kappa - 1))
    flow(ratio) = sqrt(factor * (ratio^(2 / kappa) - ratio^((kappa + 1) / kappa)))
    ratio = pressure_Pa / upstream_Pa
    if ratio > 0.999
        return flow(0.999) / 0.001 * area_m2 * (upstream_Pa - pressure_Pa) / root_temperature
    elseif ratio > critical
        return area_m2 * upstream_Pa * flow(ratio) / root_temperature
    end
    return area_m2 * upstream_Pa * flow(critical) / root_temperature
end

# 모델마다 (처음 상태, 우변, 출력) 세 가지를 만든다.
function case_equations(name)
    if name == "G1"
        # 상태 (Q, T). M C = 500 J/K, S = π 0.75² m².
        area_m2 = pi * 0.75^2
        ambient_K = 298.15
        function rhs_g1!(dx, x, t)
            loss_W = area_m2 * (100.0 * (x[2] - ambient_K) + 0.3 * 5.7e-8 * (x[2]^4 - ambient_K^4))
            dx[1] = (30000.0 - x[1]) / 10.0
            dx[2] = (x[1] - loss_W) / 500.0
            return nothing
        end
        return [0.0, ambient_K], rhs_g1!, (x, t) -> [x[2]]
    elseif name == "G3"
        # 상태 (ω, θ). J ω' = −μ(|ω| rpm) F r tanh(4 ω / ω_th).
        speed_threshold = 2pi * 1e-3
        function rhs_g3!(dx, x, t)
            friction = linear_table([10.0, 2500.0, 5000.0, 10000.0, 25000.0],
                [0.004, 0.001, 0.0005, 0.00025, 0.000125], abs(x[1]) * 30 / pi)
            dx[1] = -friction * 500.0 * 0.03 * tanh(4 * x[1] / speed_threshold) / 0.001
            dx[2] = x[1]
            return nothing
        end
        return [200.0, 0.0], rhs_g3!, (x, t) -> [x[1], x[2]]
    elseif name == "G4"
        # 저널: P = F / (2 r l), H = μ_oil |ω|/(2π) / P, μ = μ_min g(H / K).
        load_N = sqrt(2000.0^2 + 1e-6)
        pressure_Pa = load_N / (2 * 0.03 * 0.1)
        speed_threshold = 2pi * 1e-3
        ratios = [0.4306, 0.6124, 0.6651, 0.7512, 0.866, 1.0, 1.1962, 1.4354, 3.8517]
        factors = [3.6621, 1.672, 1.3397, 1.1811, 1.0743, 1.0, 1.0358, 1.1173, 2.2792]
        function rhs_g4!(dx, x, t)
            hersey_rev = 0.29 * abs(x[1]) / (2pi) / pressure_Pa
            friction = 0.002 * linear_table(ratios, factors, hersey_rev / 7.2519e-8)
            dx[1] = -friction * load_N * 0.03 * tanh(4 * x[1] / speed_threshold)
            dx[2] = x[1]
            return nothing
        end
        return [100.0, 0.0], rhs_g4!, (x, t) -> [x[1], x[2]]
    elseif name == "G5"
        # 상태 (ω, θ_sensor, θ_crank). θ_crank는 90°에서 시작한다.
        function rhs_g5!(dx, x, t)
            dx[1] = (reference_piston_torque(x[3], 1.0) - 0.5 * x[1]) / 0.5
            dx[2] = x[1]
            dx[3] = x[1]
            return nothing
        end
        return [100.0, 0.0, pi / 2], rhs_g5!, (x, t) -> [x[1], x[2]]
    elseif name == "G6"
        offsets_rad = deg2rad.([0.0, 180.0, 360.0, -180.0])
        function rhs_g6!(dx, x, t)
            torque_N_m = sum(reference_piston_torque(x[3] + offset, 0.5) for offset in offsets_rad)
            dx[1] = torque_N_m - (0.01 + 0.2) * x[1]
            dx[2] = x[1]
            dx[3] = x[1]
            return nothing
        end
        return [100.0, 0.0, pi / 2], rhs_g6!, (x, t) -> [x[1], x[2]]
    elseif name == "G7"
        # 상태 (P_im, a_d). 계수는 원본 맞춤식의 기본값 숫자 [cm²].
        coefficients_m2 = 1e-4 .* (1.0228724077040001, -1.9380354534929267, 29.34602237319282, -12.893949415381757)
        rest_rad = deg2rad(3.0)
        function rhs_g7!(dx, x, t)
            throttle = t < 0.5 ? 0.1 : 0.6
            dx[2] = (max(rest_rad, throttle * pi / 2) - x[2]) / 0.1
            area_m2 = sum(coefficients_m2[k] * x[2]^(k - 1) for k in 1:4)
            cylinder_flow = max(0.0, 300.0 * 1.5e-3 * x[1] / (2 * 287.058 * 298.15))
            dx[1] = 287.058 * 298.15 / 1e-3 * (reference_intake_flow(area_m2, x[1]) - cylinder_flow)
            return nothing
        end
        return [101325.0, 0.0], rhs_g7!, (x, t) -> [x[1]]
    end
    throw(ArgumentError("unknown case $name"))
end

# G2 점화 신호: 크랭크 각 ca = ω t (°). 실린더 k는 ca + offsetₖ ≡ 330° (mod 720)에서 점화하고 짝 실린더를 끈다.
function ignition_reference(times_s)
    offsets_deg = [0.0, 180.0, 540.0, 360.0]
    clears = [3, 4, 1, 2]
    spark_deg = 330.0
    degrees_per_s = G2_SPEED * 180 / pi
    stop_deg = degrees_per_s * maximum(times_s)
    events = Tuple{Float64, Int}[]
    for k in 1:4
        first_deg = mod(spark_deg - offsets_deg[k], 720.0)
        crossing_deg = first_deg
        while crossing_deg <= stop_deg
            push!(events, (crossing_deg / degrees_per_s, k))
            crossing_deg += 720.0
        end
    end
    sort!(events)
    outputs = zeros(4, length(times_s))
    for (column, time_s) in enumerate(times_s)
        fire = zeros(4)
        for (event_s, k) in events
            if event_s > time_s || event_s > G2_DISABLE_S
                break
            end
            fire[k] = 1.0
            fire[clears[k]] = 0.0
        end
        if time_s >= G2_DISABLE_S
            fire .= 0.0
        end
        outputs[:, column] = fire
    end
    return outputs
end

"""
    reference_outputs(name, times_s)

기록 시각마다 기준해 출력을 행렬로 반환한다.
"""
function reference_outputs(name, times_s)
    if name == "G2"
        return ignition_reference(times_s)
    end
    state, rhs!, output = case_equations(name)
    method = DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-14)
    outputs = zeros(CASES[name].outputs, length(times_s))
    outputs[:, 1] = output(state, times_s[1])
    breaks = name == "G7" ? [0.5] : Float64[]
    for k in 2:length(times_s)
        start_s = times_s[k - 1]
        # 스로틀 계단 (G7)은 구간을 나눠 푼다.
        for break_s in breaks
            if start_s < break_s < times_s[k]
                problem = ODEProblem(rhs!, state, (start_s, break_s))
                state = solve_ode(problem, method).x[:, end]
                start_s = break_s
            end
        end
        problem = ODEProblem(rhs!, state, (start_s, times_s[k]))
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
