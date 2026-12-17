# 작업 203: Driveline 차체와 타이어 시험 모델 V1~V3과 기준해.
#
# 기준해는 블록 코드와 따로 손으로 세운 상태식을 DOPRI5 (rtol 1e-12, atol 1e-14)로 기록 시각 사이마다 푼다.
module DrivelineVehicleTiresFixtures

using NuriNetwork
using NuriODE: DormandPrince, ODEProblem, solve_ode
using NuriSystem

export CASE_NAMES, CASES, case_system, reference_outputs, relative_error

const CASE_NAMES = ("V1", "V2", "V3")

const MASS_KG = 1200.0
const GRAVITY_M_S2 = 9.81
const DRAG_FACTOR = 0.5 * 0.4 * 1.18 * 3.0
const FRONT_M = 1.4
const REAR_M = 1.6
const HEIGHT_M = 0.5
const RADIUS_M = 0.3
const TIRE_INERTIA_KG_M2 = 1.0
const DRIVE_TORQUE_N_M = 300.0

const CASES = Dict(
    # V1 차체만 (V₀ = 30 m/s), 바람 −5 m/s, 경사 0.05 rad. 출력 (V, x, N_F, N_R).
    "V1" => (stop_s=10.0, outputs=4, wind=-5.0, incline=0.05),
    # V2 축 토크 300 N·m → Magic Formula 타이어 (r 0.3, J 1, N = m g) → 차체 (V₀ = 10 m/s, Ω₀ = V₀/r).
    #    출력 (Ω, 축 각, V, x, N_F, N_R).
    "V2" => (stop_s=5.0, outputs=6, wind=0.0, incline=0.0),
    # V3 축 토크 300 N·m → 관성 1 + 단순 타이어 (r 0.3) → 차체 (V₀ = 10 m/s, Ω₀ = V₀/r). 출력은 V2와 같다.
    "V3" => (stop_s=5.0, outputs=6, wind=0.0, incline=0.0),
)

function body_component(initial_velocity_m_s)
    return VehicleBody(; mass_kg=MASS_KG, front_distance_m=FRONT_M, rear_distance_m=REAR_M, cg_height_m=HEIGHT_M,
        initial_velocity_m_s=initial_velocity_m_s)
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
        add_component!(network, "body", body_component(10.0), "h")
        add_component!(network, "torque", ControlledTorqueSource(), "a", "ground")
        if name == "V2"
            add_component!(network, "tire", TireMagicFormula(; radius_m=RADIUS_M, inertia_kg_m2=TIRE_INERTIA_KG_M2,
                initial_velocity_rad_s=initial_axle_rad_s), "a", "h")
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
    if name == "V2"
        add_block!(system, "normal", Constant(MASS_KG * GRAVITY_M_S2))
        connect!(system, ("normal", 1), ("net", 4))
    end
    return system
end

drag_force(velocity, wind) = DRAG_FACTOR * (velocity + wind) * abs(velocity + wind)

# Magic Formula를 블록 코드 없이 다시 쓴다 (B 10, C 1.9, D 1, E 0.97, V_th 0.1).
function traction_force(axle_rad_s, hub_m_s)
    slip = (RADIUS_M * axle_rad_s - hub_m_s) / max(abs(hub_m_s), 0.1)
    phase = 10 * slip - 0.97 * (10 * slip - atan(10 * slip))
    return MASS_KG * GRAVITY_M_S2 * sin(1.9 * atan(phase))
end

# 축당 바퀴 하나의 수직 하중 (N_F, N_R). 견인력의 합 q가 앞에서 뒤로 h q / (a + b)를 옮긴다.
function normal_loads(case, traction_N)
    weight_N = MASS_KG * GRAVITY_M_S2 * cos(case.incline)
    wheelbase_m = FRONT_M + REAR_M
    front_N = (REAR_M * weight_N - HEIGHT_M * traction_N) / (2 * wheelbase_m)
    rear_N = (FRONT_M * weight_N + HEIGHT_M * traction_N) / (2 * wheelbase_m)
    return front_N, rear_N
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
        output_v1(x) = vcat(x[1], x[2], collect(normal_loads(case, 0.0)))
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
        output_v2(x) = vcat(x[1:4], collect(normal_loads(case, traction_force(x[1], x[3]))))
        return [10.0 / RADIUS_M, 0.0, 10.0, 0.0], rhs_v2!, output_v2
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
        return vcat(velocity / RADIUS_M, x[1] / RADIUS_M, velocity, x[1], collect(normal_loads(case, traction)))
    end
    # 상태 (x, V).
    return [0.0, 10.0], rhs_v3!, output_v3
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
