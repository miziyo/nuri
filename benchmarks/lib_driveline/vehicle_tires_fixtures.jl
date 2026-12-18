# 작업 203: Driveline 차체와 타이어 시험 모델 V1~V3과 기준해.
#
# 기준해는 블록 코드와 따로 손으로 세운 상태식을 DOPRI5 (rtol 1e-12, atol 1e-14)로 기록 시각 사이마다 푼다.
module DrivelineVehicleTiresFixtures

using NuriNetwork
using NuriODE: DormandPrince, ODEProblem, solve_ode
using NuriSystem

export CASE_NAMES, CASES, case_system, reference_outputs, relative_error

const CASE_NAMES = ("V1", "V2", "V3", "V4", "V5")

const MASS_KG = 1200.0
const GRAVITY_M_S2 = 9.81
const DRAG_FACTOR = 0.5 * 0.4 * 1.18 * 3.0
const FRONT_M = 1.4
const REAR_M = 1.6
const HEIGHT_M = 0.5
const RADIUS_M = 0.3
const TIRE_INERTIA_KG_M2 = 1.0
const DRIVE_TORQUE_N_M = 300.0
const COMPLIANCE_K = 1e5
const COMPLIANCE_C = 1000.0
const ROLLING_COEFFICIENT = 0.015

const CASES = Dict(
    # V1 차체만 (V₀ = 30 m/s), 바람 −5 m/s, 경사 0.05 rad. 출력 (V, x, 차체 출력 V, N_R, N_F).
    "V1" => (stop_s=10.0, outputs=5, wind=-5.0, incline=0.05),
    # V2 축 토크 300 N·m → Magic Formula 타이어 (peak 기본값, r 0.3, J 1, N = m g) → 차체 (V₀ = 10 m/s, Ω₀ = V₀/r).
    #    출력 (Ω, 축 각, V, x, 차체 출력 V, N_R, N_F, 미끄럼 S).
    "V2" => (stop_s=5.0, outputs=8, wind=0.0, incline=0.0),
    # V3 축 토크 300 N·m → 관성 1 + 단순 타이어 (r 0.3) → 차체 (V₀ = 10 m/s, Ω₀ = V₀/r). 출력 (Ω, 축 각, V, x, 차체 출력 V, N_R, N_F).
    "V3" => (stop_s=5.0, outputs=7, wind=0.0, incline=0.0),
    # V4 V2와 같고 타이어는 일정 계수 (B 10, C 1.9, D 1, E 0.97), 세로 유연부 (k 1e5, c 1000),
    #    구름 저항 0.015 (v_th 1e-3). 출력 (Ω, 축 각, V, x, 차체 출력 V, N_R, N_F, 미끄럼 S).
    "V4" => (stop_s=5.0, outputs=8, wind=0.0, incline=0.0),
    # V5 V3과 같고 차체 피치 모델 (J 4000, 앞·뒤 k 1e4, c 1e4). 출력은 V3과 같다.
    "V5" => (stop_s=5.0, outputs=7, wind=0.0, incline=0.0),
)

function body_component(initial_velocity_m_s; pitch=false)
    return VehicleBody(; mass_kg=MASS_KG, front_distance_m=FRONT_M, rear_distance_m=REAR_M, cg_height_m=HEIGHT_M,
        initial_velocity_m_s=initial_velocity_m_s, pitch=pitch)
end

"""
    case_system(name)

모델 이름으로 시스템을 만든다. 블록 "net"의 출력은 CASES 설명의 순서다.
"""
function case_system(name)
    case = CASES[name]
    network = PhysicalNetwork()
    system = BlockSystem()
    if name == "V1"
        add_component!(network, "sensor", TranslationalMotionSensor(), "h", "ground")
        add_component!(network, "body", body_component(30.0), "h")
    else
        initial_axle_rad_s = 10.0 / RADIUS_M
        add_component!(network, "sensor_a", RotationalMotionSensor(), "a", "ground")
        add_component!(network, "sensor_h", TranslationalMotionSensor(), "h", "ground")
        add_component!(network, "body", body_component(10.0; pitch=name == "V5"), "h")
        add_component!(network, "torque", ControlledTorqueSource(), "a", "ground")
        if name == "V2"
            add_component!(network, "tire", TireMagicFormula(; radius_m=RADIUS_M, inertia=true, inertia_kg_m2=TIRE_INERTIA_KG_M2,
                initial_velocity_rad_s=initial_axle_rad_s), "a", "h")
        elseif name == "V4"
            add_component!(network, "tire", TireMagicFormula(; radius_m=RADIUS_M, inertia=true, inertia_kg_m2=TIRE_INERTIA_KG_M2,
                initial_velocity_rad_s=initial_axle_rad_s, coefficients=MagicFormulaCoefficients(),
                compliance=true, stiffness_N_m=COMPLIANCE_K, damping_N_s_m=COMPLIANCE_C,
                rolling_resistance=ROLLING_COEFFICIENT), "a", "h")
        else
            add_component!(network, "wheel", Inertia(; inertia_kg_m2=TIRE_INERTIA_KG_M2,
                initial_velocity_rad_s=initial_axle_rad_s), "a")
            add_component!(network, "tire", TireSimple(; radius_m=RADIUS_M), "a", "h")
        end
    end
    add_block!(system, "net", NetworkBlock(network))
    # 입력 순서: 차체 (바람, 경사), 토크 원천, Magic Formula 타이어의 수직 하중.
    add_block!(system, "wind", Constant(case.wind))
    add_block!(system, "incline", Constant(case.incline))
    connect!(system, ("wind", 1), ("net", 1))
    connect!(system, ("incline", 1), ("net", 2))
    if name != "V1"
        add_block!(system, "drive", Constant(DRIVE_TORQUE_N_M))
        connect!(system, ("drive", 1), ("net", 3))
    end
    if name == "V2" || name == "V4"
        add_block!(system, "normal", Constant(MASS_KG * GRAVITY_M_S2))
        connect!(system, ("normal", 1), ("net", 4))
    end
    return system
end

drag_force(velocity, wind) = DRAG_FACTOR * (velocity + wind) * abs(velocity + wind)

# `.ssc`의 smoothSat을 블록 코드 없이 다시 쓴다.
function reference_saturation(x, lower, upper, width)
    half = width / 2
    if x <= lower - half
        return lower
    elseif x < lower + half
        return (x * (width - 2 * lower) + x^2) / (2 * width) + (width + 2 * lower)^2 / (8 * width)
    elseif x <= upper - half
        return x
    elseif x < upper + half
        return (x * (width + 2 * upper) - x^2) / (2 * width) - (width - 2 * upper)^2 / (8 * width)
    end
    return upper
end

# 미끄럼 S = smoothSat((V_T − V_H) / smoothSat(|V_H|, 1, 1e8, 0.1), −1.5, 1.5, 0.1).
function reference_slip(tread_m_s, hub_m_s)
    speed = reference_saturation(abs(hub_m_s), 1.0, 1e8, 0.1)
    return reference_saturation((tread_m_s - hub_m_s) / speed, -1.5, 1.5, 0.1)
end

# peak 매개변수화 (F_z1 3000, F_x1 3500, κ₁ 10 %)의 견인력.
function peak_force(normal_N, slip)
    load = normal_N / (3000 / 3139.2)
    peak = -21.3 * load / 1e6 + 1.144
    shape = 1.65
    stiffness = (49.6 * load / 1e6 + 0.226) / (shape * peak * exp(0.069 * load / 1000))
    curvature = -0.006 * (load / 1000)^2 + 0.056 * load / 1000 + 0.486
    kappa = 100 * slip / (10 / 10.93)
    phase = stiffness * kappa - curvature * (stiffness * kappa - atan(stiffness * kappa))
    return (3500 / 3381.3) * peak * load * sin(shape * atan(phase))
end

# 일정 계수 (B 10, C 1.9, D 1, E 0.97)의 견인력.
function constant_force(normal_N, slip)
    phase = 10 * slip - 0.97 * (10 * slip - atan(10 * slip))
    return normal_N * sin(1.9 * atan(phase))
end

traction_force(axle_rad_s, hub_m_s) = peak_force(MASS_KG * GRAVITY_M_S2, reference_slip(RADIUS_M * axle_rad_s, hub_m_s))

# 축당 바퀴 하나의 수직 하중 (차체 출력 V, N_R, N_F). 견인력의 합 q가 앞에서 뒤로 h q / (a + b)를 옮긴다.
function normal_loads(case, traction_N)
    weight_N = MASS_KG * GRAVITY_M_S2 * cos(case.incline)
    wheelbase_m = FRONT_M + REAR_M
    front_N = (REAR_M * weight_N - HEIGHT_M * traction_N) / (2 * wheelbase_m)
    rear_N = (FRONT_M * weight_N + HEIGHT_M * traction_N) / (2 * wheelbase_m)
    return front_N, rear_N
end

# 차체 출력 (V, N_R, N_F) (`.ssc` 포트 순서와 같다).
function body_outputs(case, velocity_m_s, traction_N)
    front_N, rear_N = normal_loads(case, traction_N)
    return [velocity_m_s, rear_N, front_N]
end

function case_equations(name)
    case = CASES[name]
    if name == "V1"
        # 상태 (V, x). m V' = −F_d − m g sin β.
        function rhs_v1!(dx, x, t)
            dx[1] = (-drag_force(x[1], case.wind) - MASS_KG * GRAVITY_M_S2 * sin(case.incline)) / MASS_KG
            dx[2] = x[1]
            return nothing
        end
        output_v1(x) = vcat(x[1], x[2], body_outputs(case, x[1], 0.0))
        return [30.0, 0.0], rhs_v1!, output_v1
    elseif name == "V2"
        # 상태 (Ω, θ, V, x). J Ω' = τ − r F_x, m V' = F_x − F_d.
        function rhs_v2!(dx, x, t)
            traction = traction_force(x[1], x[3])
            dx[1] = (DRIVE_TORQUE_N_M - RADIUS_M * traction) / TIRE_INERTIA_KG_M2
            dx[2] = x[1]
            dx[3] = (traction - drag_force(x[3], 0.0)) / MASS_KG
            dx[4] = x[3]
            return nothing
        end
        output_v2(x) = vcat(x[1:4], body_outputs(case, x[3], traction_force(x[1], x[3])),
            reference_slip(RADIUS_M * x[1], x[3]))
        return [10.0 / RADIUS_M, 0.0, 10.0, 0.0], rhs_v2!, output_v2
    elseif name == "V4"
        # 상태 (Ω, θ, V, x, δ). δ = 접점 변위 − 트레드 변위 (스프링 변형). 트레드 속도 V_T는
        # 트레드 마디의 힘 균형 k δ + c (R Ω − V_T) = F_x(S(V_T, V)) 를 뉴턴으로 푼다.
        normal_N = MASS_KG * GRAVITY_M_S2
        function tread_speed(x)
            contact = RADIUS_M * x[1]
            speed = contact
            for _ in 1:100
                residual(v) = COMPLIANCE_K * x[5] + COMPLIANCE_C * (contact - v) - constant_force(normal_N, reference_slip(v, x[3]))
                step = 1e-6 * max(1.0, abs(speed))
                slope = (residual(speed + step) - residual(speed - step)) / (2 * step)
                change = residual(speed) / slope
                speed -= change
                if abs(change) < 1e-14 * max(1.0, abs(speed))
                    break
                end
            end
            return speed
        end
        function rhs_v4!(dx, x, t)
            tread = tread_speed(x)
            traction = constant_force(normal_N, reference_slip(tread, x[3]))
            resistance = ROLLING_COEFFICIENT * normal_N * tanh(4 * x[3] / 1e-3)
            dx[1] = (DRIVE_TORQUE_N_M - RADIUS_M * traction) / TIRE_INERTIA_KG_M2
            dx[2] = x[1]
            dx[3] = (traction - resistance - drag_force(x[3], 0.0)) / MASS_KG
            dx[4] = x[3]
            dx[5] = RADIUS_M * x[1] - tread
            return nothing
        end
        function output_v4(x)
            tread = tread_speed(x)
            traction = constant_force(normal_N, reference_slip(tread, x[3]))
            resistance = ROLLING_COEFFICIENT * normal_N * tanh(4 * x[3] / 1e-3)
            return vcat(x[1:4], body_outputs(case, x[3], traction - resistance), reference_slip(tread, x[3]))
        end
        return [10.0 / RADIUS_M, 0.0, 10.0, 0.0, 0.0], rhs_v4!, output_v4
    end
    if name == "V5"
        return pitch_equations(case)
    end
    # V3: (m + J/r²) V' = τ/r − F_d, Ω = V/r. 견인력 F = m V' + F_d.
    effective_mass = MASS_KG + TIRE_INERTIA_KG_M2 / RADIUS_M^2
    acceleration(velocity) = (DRIVE_TORQUE_N_M / RADIUS_M - drag_force(velocity, 0.0)) / effective_mass
    function rhs_v3!(dx, x, t)
        dx[1] = x[2]
        dx[2] = acceleration(x[2])
        return nothing
    end
    function output_v3(x)
        velocity = x[2]
        traction = MASS_KG * acceleration(velocity) + drag_force(velocity, 0.0)
        return vcat(velocity / RADIUS_M, x[1] / RADIUS_M, velocity, x[1], body_outputs(case, velocity, traction))
    end
    # 상태 (x, V).
    return [0.0, 10.0], rhs_v3!, output_v3
end

# V5: V3 운동에 피치 θ를 더한다. J_p θ'' = h F + a F_sF − b F_sR,
# F_sF = −k a θ − c a θ', F_sR = k b θ + c b θ'. 하중은 V3 값에 F_sF/n, F_sR/n를 더한다.
function pitch_equations(case)
    effective_mass = MASS_KG + TIRE_INERTIA_KG_M2 / RADIUS_M^2
    acceleration(velocity) = (DRIVE_TORQUE_N_M / RADIUS_M - drag_force(velocity, 0.0)) / effective_mass
    traction(velocity) = MASS_KG * acceleration(velocity) + drag_force(velocity, 0.0)
    suspension(angle, rate) = (-1e4 * FRONT_M * angle - 1e4 * FRONT_M * rate, 1e4 * REAR_M * angle + 1e4 * REAR_M * rate)
    function rhs_v5!(dx, x, t)
        front, rear = suspension(x[3], x[4])
        dx[1] = x[2]
        dx[2] = acceleration(x[2])
        dx[3] = x[4]
        dx[4] = (HEIGHT_M * traction(x[2]) + FRONT_M * front - REAR_M * rear) / 4000.0
        return nothing
    end
    function output_v5(x)
        velocity = x[2]
        front, rear = suspension(x[3], x[4])
        front_N, rear_N = normal_loads(case, traction(velocity))
        return [velocity / RADIUS_M, x[1] / RADIUS_M, velocity, x[1], velocity, rear_N + rear / 2, front_N + front / 2]
    end
    # 상태 (x, V, θ, θ').
    return [0.0, 10.0, 0.0, 0.0], rhs_v5!, output_v5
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
