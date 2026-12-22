# 작업 208: Driveline 체인·벨트·막대·전지·전동기·크랭크 (Chain Drive, Belt Drive, Rod) 시험 모델 K1~K7와 기준해.
#
# 기준해는 블록 코드와 따로 손으로 세운 상태식을 DOPRI5 (rtol 1e-12, atol 1e-14)로 기록 시각 사이마다 푼다.
module DrivelineDrivesFixtures

using NuriNetwork
using NuriODE: DormandPrince, ODEProblem, solve_ode
using NuriSystem

export CASE_NAMES, CASES, case_system, reference_outputs, relative_error

const CASE_NAMES = ("K1", "K2", "K3", "K4", "K5", "K6", "K7", "K8", "K9")

const CASES = Dict(
    # K1 토크 2 N·m → J_A 0.01 — 이상 체인 (r_A 0.08, r_B 0.04, 축 점성 0.001) — J_B 0.02 + 감쇠 0.05.
    #    출력 (ω_A, θ_A, ω_B, θ_B).
    "K1" => (stop_s=2.0, outputs=4),
    # K2 K1과 같고 유연 체인 (처짐 0.05 m, k 1e5, c 5). 감쇠가 작은 253 rad/s 진동이라 BDF (rtol 1e-10)
    #    오차가 1.7e-6이다 (rtol 1e-12에서 4e-8). 이 모델만 한계를 3e-6으로 둔다.
    "K2" => (stop_s=1.0, outputs=4, limit=3e-6),
    # K3 토크 1 N·m → 엇갈린 이상 벨트 (r_A 0.15, r_B 0.3, 관성 켬 J_A 0.01, J_B 0.03). 출력 (ω_A, θ_A, ω_B, θ_B).
    "K3" => (stop_s=2.0, outputs=4),
    # K4 힘 100 N → 막대 (k 1e4, m 2, ζ 0.05, 3마디) B 끝. F 끝은 자유. 출력 (v_F, x_F).
    "K4" => (stop_s=0.5, outputs=2),
    # K5 유한 용량 전지 (V₀ 12, R₁ 2, 0.01 A·h, V₁ 11.5 @ 0.005 A·h, 처음 가득) → 부하 1 Ω.
    #    출력 (부하 전압, 부하 전류).
    "K5" => (stop_s=20.0, outputs=2),
    # K6 300 V 원천 → 전동기·구동기 (효율 0.9, 토크 요구 100 N·m) → J 0.05 + 감쇠 0.01. 0.25 s 뒤 일률 한계.
    #    출력 (ω, 전원 전류).
    "K6" => (stop_s=0.6, outputs=2),
    # K7 4기통 크랭크축 (일률 250, 250, 250, 250 W) → J 0.1 (ω₀ 10) + 감쇠 0.01. 출력 (crkpos₁~₄ [°], ω).
    "K7" => (stop_s=2.05, outputs=5),
    # K8 토크 1 N·m → 축 J 0.01 — 이상 벨트 풀리 (R 0.15, 반대 방향, b 0.001) — 끝 A: 질량 1 kg + 스프링 100 N/m,
    #    끝 B: 질량 2 kg + 스프링 100 N/m. 출력 (ω, θ, v_A, x_A, v_B, x_B).
    "K8" => (stop_s=2.0, outputs=6),
    # K9 축 속도 원천 10 rad/s — 마찰 벨트 풀리 (연속 모델, μ 0.5, v_th 0.1 m/s) — 끝 A: 질량 1 kg + 감쇠 50 + 당김 100 N,
    #    끝 B: 질량 1 kg + 감쇠 10 + 당김 100 N. 미끄러지며 끝이 끌려간다. 출력 (v_A, x_A, v_B, x_B).
    "K9" => (stop_s=1.0, outputs=4),
)

const K4_STIFFNESS = 1e4
const K4_MASS = 2.0
const K4_RATIO = 0.05
const K4_SEGMENTS = 3

"""
    case_system(name)

모델 이름으로 시스템을 만든다. 블록 "net"의 출력은 CASES 설명의 순서다.
"""
function case_system(name)
    network = PhysicalNetwork()
    system = BlockSystem()
    if name == "K1" || name == "K2" || name == "K3"
        add_component!(network, "sensor_a", RotationalMotionSensor(), "a", "ground")
        add_component!(network, "sensor_b", RotationalMotionSensor(), "b", "ground")
        add_component!(network, "torque", ControlledTorqueSource(), "a", "ground")
        if name == "K3"
            add_component!(network, "belt", BeltDrive(; drive_type=:crossed, inertia=true), "a", "b")
            add_block!(system, "torque", Constant(1.0))
        else
            model = name == "K1" ? :ideal : :flexible
            add_component!(network, "chain", ChainDrive(; model), "a", "b")
            add_component!(network, "inertia_a", Inertia(; inertia_kg_m2=0.01), "a")
            add_component!(network, "inertia_b", Inertia(; inertia_kg_m2=0.02), "b")
            add_component!(network, "load", RotationalDamper(; damping_N_m_s_rad=0.05), "b", "ground")
            add_block!(system, "torque", Constant(2.0))
        end
        add_block!(system, "net", NetworkBlock(network))
        connect!(system, ("torque", 1), ("net", 1))
    elseif name == "K4"
        add_component!(network, "sensor_f", TranslationalMotionSensor(), "f", "ground")
        add_component!(network, "force", ControlledForceSource(), "b", "ground")
        add_component!(network, "rod", Rod(; stiffness_N_m=K4_STIFFNESS, mass_kg=K4_MASS, damping_ratio=K4_RATIO,
            segments=K4_SEGMENTS), "b", "f")
        add_block!(system, "force", Constant(100.0))
        add_block!(system, "net", NetworkBlock(network))
        connect!(system, ("force", 1), ("net", 1))
    elseif name == "K5"
        add_component!(network, "voltage", VoltageSensor(), "p", "ground")
        add_component!(network, "battery", SystemLevelBattery(; capacity=:finite, rated_capacity_Ah=0.01,
            measured_charge_Ah=0.005, initial_charge_Ah=0.01), "p", "ground")
        add_component!(network, "current", CurrentSensor(), "p", "q")
        add_component!(network, "load", Resistor(; resistance_Ohm=1.0), "q", "ground")
        add_block!(system, "net", NetworkBlock(network))
    elseif name == "K6"
        add_component!(network, "motor", MotorDrive(; efficiency=0.9), "p", "ground", "ground", "r")
        add_component!(network, "current", CurrentSensor(), "s", "p")
        add_component!(network, "source", DCVoltageSource(; voltage_V=300.0), "s", "ground")
        add_component!(network, "inertia", Inertia(; inertia_kg_m2=0.05), "r")
        add_component!(network, "load", RotationalDamper(; damping_N_m_s_rad=0.01), "r", "ground")
        add_block!(system, "request", Constant(100.0))
        add_block!(system, "net", NetworkBlock(network))
        connect!(system, ("request", 1), ("net", 1))
    elseif name == "K7"
        add_component!(network, "crank", Crankshaft(; cylinders=4), "f")
        add_component!(network, "inertia", Inertia(; inertia_kg_m2=0.1, initial_velocity_rad_s=10.0), "f")
        add_component!(network, "load", RotationalDamper(; damping_N_m_s_rad=0.01), "f", "ground")
        for k in 1:4
            add_block!(system, "power$k", Constant(250.0))
        end
        add_block!(system, "net", NetworkBlock(network))
        for k in 1:4
            connect!(system, ("power$k", 1), ("net", k))
        end
    elseif name == "K8" || name == "K9"
        if name == "K8"
            add_component!(network, "sensor_s", RotationalMotionSensor(), "s", "ground")
            add_component!(network, "torque", ControlledTorqueSource(), "s", "ground")
            add_component!(network, "inertia", Inertia(; inertia_kg_m2=0.01), "s")
            add_component!(network, "pulley", BeltPulley(), "s", "a", "b", "ground")
        else
            add_component!(network, "speed", ControlledAngularVelocitySource(), "s", "ground")
            add_component!(network, "pulley", BeltPulley(; friction=:continuous, velocity_threshold_m_s=0.1),
                "s", "a", "b", "ground")
        end
        add_component!(network, "sensor_a", TranslationalMotionSensor(), "a", "ground")
        add_component!(network, "sensor_b", TranslationalMotionSensor(), "b", "ground")
        if name == "K8"
            add_component!(network, "mass_a", Mass(; mass_kg=1.0), "a")
            add_component!(network, "mass_b", Mass(; mass_kg=2.0), "b")
            add_component!(network, "spring_a", TranslationalSpring(; stiffness_N_m=100.0), "a", "ground")
            add_component!(network, "spring_b", TranslationalSpring(; stiffness_N_m=100.0), "b", "ground")
            add_block!(system, "torque", Constant(1.0))
            add_block!(system, "net", NetworkBlock(network))
            connect!(system, ("torque", 1), ("net", 1))
        else
            add_component!(network, "mass_a", Mass(; mass_kg=1.0), "a")
            add_component!(network, "mass_b", Mass(; mass_kg=1.0), "b")
            add_component!(network, "damper_a", TranslationalDamper(; damping_N_s_m=50.0), "a", "ground")
            add_component!(network, "damper_b", TranslationalDamper(; damping_N_s_m=10.0), "b", "ground")
            add_component!(network, "pull_a", ControlledForceSource(), "a", "ground")
            add_component!(network, "pull_b", ControlledForceSource(), "b", "ground")
            add_block!(system, "speed", Constant(10.0))
            add_block!(system, "pull", Constant(100.0))
            add_block!(system, "net", NetworkBlock(network))
            connect!(system, ("speed", 1), ("net", 1))
            connect!(system, ("pull", 1), ("net", 2))
            connect!(system, ("pull", 1), ("net", 3))
        end
    else
        throw(ArgumentError("unknown case $name"))
    end
    return system
end

# 모델마다 (처음 상태, 우변, 출력) 세 가지를 만든다.
function case_equations(name)
    if name == "K1"
        # 상태 (ω_A, θ_A). ω_B = 2 ω_A. 축 A로 줄인 관성과 감쇠.
        ratio = 0.08 / 0.04
        inertia = 0.01 + 0.02 * ratio^2
        damping = 0.001 + (0.001 + 0.05) * ratio^2
        rhs_k1!(dx, x, t) = (dx[1] = (2.0 - damping * x[1]) / inertia; dx[2] = x[1]; nothing)
        return [0.0, 0.0], rhs_k1!, (x, t) -> [x[1], x[2], ratio * x[1], ratio * x[2]]
    elseif name == "K2"
        # 상태 (ω_A, θ_A, ω_B, θ_B, x).
        function rhs_k2!(dx, x, t)
            stretch_rate = 0.08 * x[1] - 0.04 * x[3]
            if x[5] > 0.025
                spring = -1e5 * (x[5] - 0.025)
            elseif x[5] < -0.025
                spring = -1e5 * (x[5] + 0.025)
            else
                spring = 0.0
            end
            force = spring - 5.0 * stretch_rate
            dx[1] = (2.0 - (-force * 0.08 + 0.001 * x[1])) / 0.01
            dx[2] = x[1]
            dx[3] = (-(force * 0.04 + 0.001 * x[3]) - 0.05 * x[3]) / 0.02
            dx[4] = x[3]
            dx[5] = stretch_rate
            return nothing
        end
        return zeros(5), rhs_k2!, (x, t) -> x[1:4]
    elseif name == "K3"
        # ω_B = −(r_A / r_B) ω_A = −0.5 ω_A.
        ratio = -0.15 / 0.3
        inertia = 0.01 + 0.03 * ratio^2
        damping = 0.001 * ratio^2
        rhs_k3!(dx, x, t) = (dx[1] = (1.0 - damping * x[1]) / inertia; dx[2] = x[1]; nothing)
        return [0.0, 0.0], rhs_k3!, (x, t) -> [x[1], x[2], ratio * x[1], ratio * x[2]]
    elseif name == "K4"
        # 질량 4개 (각 m/4), 스프링 3k, 감쇠 c = 2ζ√(k m / 2). 상태 (x₀..x₃, v₀..v₃).
        n = K4_SEGMENTS
        node_mass = K4_MASS / (n + 1)
        spring = n * K4_STIFFNESS
        damper = 2 * K4_RATIO * sqrt(K4_STIFFNESS * K4_MASS / 2)
        function rhs_k4!(dx, x, t)
            positions = x[1:(n + 1)]
            speeds = x[(n + 2):end]
            forces = zeros(n + 1)
            forces[1] = 100.0
            for i in 1:n
                element = spring * (positions[i] - positions[i + 1]) + damper * (speeds[i] - speeds[i + 1])
                forces[i] -= element
                forces[i + 1] += element
            end
            dx[1:(n + 1)] = speeds
            dx[(n + 2):end] = forces ./ node_mass
            return nothing
        end
        return zeros(2 * (n + 1)), rhs_k4!, (x, t) -> [x[end], x[n + 1]]
    elseif name == "K5"
        # 상태 q [A·s]. 방전 전류 I = V(q) / (R₁ + R_L), dq/dt = −I.
        capacity = 36.0
        soc1 = 0.5
        beta = (1 - 12 * soc1 / 11.5) / (1 - soc1)
        voltage(q) = 12 * (q / capacity) / (1 - beta * (1 - q / capacity))
        discharge_current(q) = voltage(q) / 3.0
        rhs_k5!(dx, x, t) = (dx[1] = -discharge_current(x[1]); nothing)
        return [36.0], rhs_k5!, (x, t) -> [discharge_current(x[1]) * 1.0, discharge_current(x[1])]
    elseif name == "K6"
        # 상태 (τ_d, ω). 지연 뒤 포화: τ = clamp(τ_d, ±min(400, 2e5 / |ω|)), k = ω_η (1 − η) / (τ_η η).
        loss = 3750 * pi / 30 * 0.1 / (100 * 0.9)
        electric(x) = clamp(x[1], -min(400.0, 2e5 / max(abs(x[2]), 1e-3)), min(400.0, 2e5 / max(abs(x[2]), 1e-3)))
        function rhs_k6!(dx, x, t)
            dx[1] = (100.0 - x[1]) / 0.02
            dx[2] = (electric(x) - 0.01 * x[2]) / 0.05
            return nothing
        end
        supply_current(x) = (x[2] * electric(x) + loss * electric(x)^2) / 300
        return [0.0, 0.0], rhs_k6!, (x, t) -> [x[2], supply_current(x)]
    elseif name == "K7"
        # 상태 (ω, ca [°]). J ω' = P / ω − b ω.
        rhs_k7!(dx, x, t) = (dx[1] = (1000.0 / x[1] - 0.01 * x[1]) / 0.1; dx[2] = x[1] * 180 / pi; nothing)
        crank_outputs(x) = vcat([mod(x[2] + offset, 720.0) for offset in (0.0, 180.0, 540.0, 360.0)], x[1])
        return [10.0, 0.0], rhs_k7!, (x, t) -> crank_outputs(x)
    elseif name == "K8"
        # 상태 (ω, θ). 반대 방향 벨트: x_A = −R θ, x_B = R θ. (J + (m_A + m_B) R²) ω' = τ − b ω − (k_A + k_B) R² θ.
        radius = 0.15
        effective_inertia = 0.01 + 3.0 * radius^2
        rhs_k8!(dx, x, t) = (dx[1] = (1.0 - 0.001 * x[1] - 200.0 * radius^2 * x[2]) / effective_inertia;
                             dx[2] = x[1]; nothing)
        belt_outputs(x) = [x[1], x[2], -radius * x[1], -radius * x[2], radius * x[1], radius * x[2]]
        return [0.0, 0.0], rhs_k8!, (x, t) -> belt_outputs(x)
    elseif name == "K9"
        # 상태 (y = v_A, x_A). v_B = −y. 끝 장력 F_A = P − m y' − c_A y, F_B = P + m y' + c_B y,
        # 캡스턴 F_A = F_B E, E = exp(sgn(F_B) μ tanh(4 V_rel / v_th) θ), V_rel = y + R ω.
        function capstan(y)
            return exp(0.5 * pi * tanh(4 * (y + 0.15 * 10.0) / 0.1))
        end
        function rhs_k9!(dx, x, t)
            ratio = capstan(x[1])
            dx[1] = (100.0 - 50.0 * x[1] - (100.0 + 10.0 * x[1]) * ratio) / (1.0 + ratio)
            dx[2] = x[1]
            return nothing
        end
        return [0.0, 0.0], rhs_k9!, (x, t) -> [x[1], x[2], -x[1], -x[2]]
    end
    throw(ArgumentError("unknown case $name"))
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
