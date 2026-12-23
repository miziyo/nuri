# 작업 204: Driveline 엔진, 프로펠러, 풍력 터빈 시험 모델 E1~E4와 기준해.
#
# 기준해는 블록 코드와 따로 손으로 세운 상태식을 DOPRI5 (rtol 1e-12, atol 1e-14)로 기록 시각 사이마다 푼다.
module DrivelineEnginesFixtures

using NuriNetwork
using NuriODE: DormandPrince, ODEProblem, solve_ode
using NuriSystem

export CASE_NAMES, CASES, case_system, reference_outputs, relative_error

const CASE_NAMES = ("E1", "E2", "E3", "E4")

const CASES = Dict(
    # E1 불꽃 점화 엔진 (150 kW @ 4500 rpm), 스로틀 0.5 → 관성 0.2 + 부하 감쇠 0.5, ω₀ = 1000 rpm.
    #    출력 (ω, θ, 연료 소비율).
    "E1" => (stop_s=3.0, outputs=3),
    # E2 축 각속도 2π·40 rad/s 고정 → 공기 프로펠러 (D 1.5) → 기체 질량 500 kg + 감쇠 20 N·s/m. 출력 (V, x).
    "E2" => (stop_s=5.0, outputs=2),
    # E3 토크 2000 N·m → 축 관성 5 → 선박 프로펠러 (D 0.5) → 선체 2000 kg + 감쇠 300 N·s/m, ω₀ = 20 rad/s.
    #    출력 (Ω, 축 각, V, x).
    "E3" => (stop_s=5.0, outputs=4),
    # E4 풍속 10 m/s → 풍력 터빈 (R 40) → 회전자 관성 1e6 + 발전기 감쇠 2e5 N·m·s/rad, Ω₀ = 1 rad/s. 출력 (Ω, θ).
    "E4" => (stop_s=20.0, outputs=2),
)

const RPM = 2pi / 60
const E2_SHAFT_RAD_S = 2pi * 40

"""
    case_system(name)

모델 이름으로 시스템을 만든다. 블록 "net"의 출력은 CASES 설명의 순서다.
"""
function case_system(name)
    network = PhysicalNetwork()
    system = BlockSystem()
    if name == "E1"
        add_component!(network, "sensor", RotationalMotionSensor(), "b", "ground")
        add_component!(network, "engine", GenericEngine(), "b", "ground")
        add_component!(network, "crank", Inertia(; inertia_kg_m2=0.2, initial_velocity_rad_s=1000 * RPM), "b")
        add_component!(network, "load", RotationalDamper(; damping_N_m_s_rad=0.5), "b", "ground")
        add_block!(system, "net", NetworkBlock(network))
        add_block!(system, "throttle", Constant(0.5))
        connect!(system, ("throttle", 1), ("net", 1))
    elseif name == "E2"
        add_component!(network, "sensor", TranslationalMotionSensor(), "a", "ground")
        add_component!(network, "shaft", SinusoidalRotationalVelocitySource(; amplitude_rad_s=0.0,
            bias_rad_s=E2_SHAFT_RAD_S), "r", "ground")
        add_component!(network, "propeller", AerodynamicPropeller(), "r", "a")
        add_component!(network, "body", Mass(; mass_kg=500.0), "a")
        add_component!(network, "drag", TranslationalDamper(; damping_N_s_m=20.0), "a", "ground")
        add_block!(system, "net", NetworkBlock(network))
    elseif name == "E3"
        add_component!(network, "sensor_r", RotationalMotionSensor(), "r", "ground")
        add_component!(network, "sensor_a", TranslationalMotionSensor(), "a", "ground")
        add_component!(network, "torque", ControlledTorqueSource(), "r", "ground")
        add_component!(network, "shaft", Inertia(; inertia_kg_m2=5.0, initial_velocity_rad_s=20.0), "r")
        add_component!(network, "propeller", MarinePropeller(), "r", "a")
        add_component!(network, "hull", Mass(; mass_kg=2000.0), "a")
        add_component!(network, "drag", TranslationalDamper(; damping_N_s_m=300.0), "a", "ground")
        add_block!(system, "net", NetworkBlock(network))
        add_block!(system, "torque", Constant(2000.0))
        connect!(system, ("torque", 1), ("net", 1))
    elseif name == "E4"
        add_component!(network, "sensor", RotationalMotionSensor(), "r", "ground")
        add_component!(network, "turbine", WindTurbine(), "r")
        add_component!(network, "rotor", Inertia(; inertia_kg_m2=1e6, initial_velocity_rad_s=1.0), "r")
        add_component!(network, "generator", RotationalDamper(; damping_N_m_s_rad=2e5), "r", "ground")
        add_block!(system, "net", NetworkBlock(network))
        add_block!(system, "wind", Constant(10.0))
        connect!(system, ("wind", 1), ("net", 1))
    else
        throw(ArgumentError("unknown case $name"))
    end
    return system
end

# 구간 선형 표 (끝 값 외삽). 블록 코드의 표 함수를 쓰지 않는다.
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

# 불꽃 점화 엔진의 전 스로틀 토크 (P/Ω), 운전 범위 500~6000 rpm.
function engine_torque(speed)
    if speed < 500 * RPM || speed > 6000 * RPM
        return 0.0
    end
    base = 4500 * RPM
    power = 150e3 * (speed / base + (speed / base)^2 - (speed / base)^3)
    return power / speed
end

# 프로펠러 (F, Q). J = V/(n D), F = ρ D⁴ K_T n², Q = ρ D⁵ K_Q n² (n > 0인 모델만 쓴다).
function propeller_force_torque(revolutions, axial, diameter, density, advance, thrust_table, torque_table)
    ratio = axial / (revolutions * diameter)
    thrust = density * diameter^4 * table_value(advance, thrust_table, ratio) * revolutions^2
    torque = density * diameter^5 * table_value(advance, torque_table, ratio) * revolutions^2
    return thrust, torque
end

function case_equations(name)
    if name == "E1"
        function rhs_e1!(dx, x, t)
            dx[1] = (0.5 * engine_torque(x[1]) - 0.5 * x[1]) / 0.2
            dx[2] = x[1]
            return nothing
        end
        output_e1(x) = [x[1], x[2], 7.5e-8 * max(0.5 * engine_torque(x[1]) * x[1], 0.0)]
        return [1000 * RPM, 0.0], rhs_e1!, output_e1
    elseif name == "E2"
        advance = [0.0, 0.4, 0.8, 1.2]
        thrust_table = [0.12, 0.10, 0.06, 0.0]
        torque_table = [0.05, 0.048, 0.04, 0.015] ./ (2pi)
        function rhs_e2!(dx, x, t)
            thrust, _ = propeller_force_torque(40.0, x[1], 1.5, 1.225, advance, thrust_table, torque_table)
            dx[1] = (thrust - 20.0 * x[1]) / 500.0
            dx[2] = x[1]
            return nothing
        end
        return [0.0, 0.0], rhs_e2!, x -> [x[1], x[2]]
    elseif name == "E3"
        advance = [0.0, 0.3, 0.6, 0.9]
        thrust_table = [0.45, 0.35, 0.22, 0.07]
        torque_table = [0.06, 0.05, 0.036, 0.016]
        # 상태 (Ω, θ, V, x).
        function rhs_e3!(dx, x, t)
            thrust, torque = propeller_force_torque(x[1] / (2pi), x[3], 0.5, 1025.0, advance, thrust_table,
                torque_table)
            dx[1] = (2000.0 - torque) / 5.0
            dx[2] = x[1]
            dx[3] = (thrust - 300.0 * x[3]) / 2000.0
            dx[4] = x[3]
            return nothing
        end
        return [20.0, 0.0, 0.0, 0.0], rhs_e3!, x -> copy(x)
    end
    # E4: J Ω' = ½ ρ π R³ V² C_Q(λ) − c Ω, C_Q = C_P/λ (표의 점마다).
    ratios = [2.0, 4.0, 6.0, 8.0, 10.0, 12.0]
    torque_table = [0.05, 0.25, 0.42, 0.45, 0.38, 0.25] ./ ratios
    function rhs_e4!(dx, x, t)
        tip_ratio = x[1] * 40.0 / 10.0
        # 바꿈 1: 동력 계수를 보간하고 T = P/√(Ω² + 0.01²), 풍속은 V² + 0.01²로 매끄럽게 한다.
        smooth = 10.0^2 + 0.01^2
        power = 0.5 * 1.225 * pi * 40.0^2 * smooth^1.5 * table_value(ratios, torque_table .* ratios, x[1] * 40.0 * 10.0 / smooth)
        torque = power / sqrt(x[1]^2 + 0.01^2)
        dx[1] = (torque - 2e5 * x[1]) / 1e6
        dx[2] = x[1]
        return nothing
    end
    return [1.0, 0.0], rhs_e4!, x -> [x[1], x[2]]
end

"""
    reference_outputs(name, times_s)

기록 시각마다 기준해 출력을 행렬로 반환한다.
"""
function reference_outputs(name, times_s)
    state, rhs!, output = case_equations(name)
    method = DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-14)
    outputs = zeros(CASES[name].outputs, length(times_s))
    outputs[:, 1] = output(state)
    for k in 2:length(times_s)
        problem = ODEProblem(rhs!, state, (times_s[k - 1], times_s[k]))
        state = solve_ode(problem, method).x[:, end]
        outputs[:, k] = output(state)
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
