# 작업 202b: Driveline 케이블, 로프 드럼, 공기 스프링, 충격 흡수기 시험 모델 R1~R4와 기준해.
#
# 기준해는 블록 코드와 따로 손으로 세운 상태식을 DOPRI5 (rtol 1e-12, atol 1e-14)로 기록 시각 사이마다 푼다.
# R1, R2는 감쇠 c = 0이라 장력 T = k max(x, 0)이 연속이다. R4는 멈춤 진입에서 힘이 c_s v만큼 뛰므로
# 기준해 자체의 오차가 더 크다 (한계를 따로 둔다).
module DrivelineRopesSpringsFixtures

using NuriNetwork
using NuriODE: DormandPrince, ODEProblem, solve_ode
using NuriSystem

export CASE_NAMES, CASES, case_system, reference_outputs, relative_error

const CASE_NAMES = ("R1", "R2", "R3", "R4")

const CASES = Dict(
    # R1 질량 1 kg (v₀ = 1 m/s) — 케이블 (k 1e4, c 0, 처음 늘어남 −0.05 m) — 기준. 출력 (v, x).
    "R1" => (stop_s=0.5, outputs=2),
    # R2 강체 로프 드럼 (반지름 0.1 m, 반대 감김, 드럼 감쇠 0.01, 드럼 관성 0.02, ω₀ = 5 rad/s).
    #    A 끝 질량 2 kg (v₀ = 0.5) + 스프링 100 N/m, B 끝 질량 1 kg (v₀ = −0.5).
    #    출력 (ω, θ, v_A, x_A, v_B, x_B).
    "R2" => (stop_s=0.5, outputs=6),
    # R3 질량 100 kg (v₀ = 0.5 m/s) — 공기 스프링 (기본 표, h₀ 0.1 m) + 스프링 1e4 N/m — 기준. 출력 (v, x).
    "R3" => (stop_s=1.0, outputs=2),
    # R4 질량 1 kg (v₀ = 3 m/s) — 충격 흡수기 (k 1e3, c 10, 행정 ±0.05, 멈춤 1e6, 1e3) — 기준. 출력 (v, x).
    "R4" => (stop_s=0.5, outputs=2),
)

"""
    case_system(name)

모델 이름으로 시스템을 만든다. 블록 "net"의 출력은 CASES 설명의 순서다.
"""
function case_system(name)
    network = PhysicalNetwork()
    if name == "R1"
        add_component!(network, "sensor", TranslationalMotionSensor(), "a", "ground")
        add_component!(network, "mass", Mass(; mass_kg=1.0, initial_velocity_m_s=1.0), "a")
        add_component!(network, "cable", Cable(; stiffness_N_m=1e4, damping_N_s_m=0.0,
            initial_elongation_m=-0.05), "a", "ground")
    elseif name == "R2"
        add_component!(network, "sensor_s", RotationalMotionSensor(), "s", "ground")
        add_component!(network, "sensor_a", TranslationalMotionSensor(), "a", "ground")
        add_component!(network, "sensor_b", TranslationalMotionSensor(), "b", "ground")
        add_component!(network, "rope", RopeDrum(; radius_m=0.1, damping_N_m_s_rad=0.01, inertia=true,
            inertia_kg_m2=0.02, initial_velocity_rad_s=5.0), "s", "a", "b")
        add_component!(network, "mass_a", Mass(; mass_kg=2.0, initial_velocity_m_s=0.5), "a")
        add_component!(network, "spring_a", TranslationalSpring(; stiffness_N_m=100.0), "a", "ground")
        add_component!(network, "mass_b", Mass(; mass_kg=1.0, initial_velocity_m_s=-0.5), "b")
    elseif name == "R3"
        add_component!(network, "sensor", TranslationalMotionSensor(), "a", "ground")
        add_component!(network, "mass", Mass(; mass_kg=100.0, initial_velocity_m_s=0.5), "a")
        add_component!(network, "spring", AirSpring(), "a", "ground")
        add_component!(network, "support", TranslationalSpring(; stiffness_N_m=1e4), "a", "ground")
    elseif name == "R4"
        add_component!(network, "sensor", TranslationalMotionSensor(), "a", "ground")
        add_component!(network, "mass", Mass(; mass_kg=1.0, initial_velocity_m_s=3.0), "a")
        add_component!(network, "absorber", ShockAbsorber(; stiffness_N_m=1e3, damping_N_s_m=10.0,
            hard_stop=true, stop_model=:full_damped, upper_bound_m=0.05, lower_bound_m=-0.05, stop_stiffness_N_m=1e6, stop_damping_N_s_m=1e3), "a", "ground")
    else
        throw(ArgumentError("unknown case $name"))
    end
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    return system
end

# 공기 스프링 하중과 감쇠 표 (Simscape 기본값, 매끄러운 보간). h = 0.1 + x.
const AIR_LOAD = SmoothCurve([0.05, 0.07, 0.11, 0.14, 0.17, 0.20], [3000.0, 2000.0, 1500.0, 1200.0, 800.0, 100.0])
const AIR_DAMPING = SmoothCurve([0.05, 0.07, 0.11, 0.14, 0.17, 0.20], [10000.0, 6000.0, 3000.0, 1500.0, 1000.0, 1000.0])

function case_equations(name)
    if name == "R1"
        # 상태 (v, x, δ). δ = 케이블 늘어남 = x − 0.05.
        function rhs_r1!(dx, x, t)
            tension = 1e4 * max(x[3], 0.0)
            dx[1] = -tension / 1.0
            dx[2] = x[1]
            dx[3] = x[1]
            return nothing
        end
        return [1.0, 0.0, -0.05], rhs_r1!, x -> [x[1], x[2]]
    elseif name == "R2"
        # 자유도 하나 θ: x_A = r θ, x_B = −r θ. (J + r² (m_A + m_B)) ω' = −b ω − r k x_A.
        function rhs_r2!(dx, x, t)
            radius = 0.1
            effective_inertia = 0.02 + radius^2 * (2.0 + 1.0)
            dx[1] = (-0.01 * x[1] - radius * 100.0 * radius * x[2]) / effective_inertia
            dx[2] = x[1]
            return nothing
        end
        return [5.0, 0.0], rhs_r2!, x -> [x[1], x[2], 0.1 * x[1], 0.1 * x[2], -0.1 * x[1], -0.1 * x[2]]
    elseif name == "R3"
        function rhs_r3!(dx, x, t)
            height_m = 0.1 + x[2]
            force_N = curve_value(AIR_LOAD, height_m) - curve_value(AIR_DAMPING, height_m) * x[1] - 1e4 * x[2]
            dx[1] = force_N / 100.0
            dx[2] = x[1]
            return nothing
        end
        return [0.5, 0.0], rhs_r3!, x -> [x[1], x[2]]
    end
    # R4: 스프링 + 감쇠기 + 행정 끝 멈춤 (접촉 중 k_s (x − x_경계) + c_s v).
    function rhs_r4!(dx, x, t)
        velocity = x[1]
        position = x[2]
        force = 1e3 * position + 10.0 * velocity
        if position > 0.05
            force += 1e6 * (position - 0.05) + 1e3 * velocity
        elseif position < -0.05
            force += 1e6 * (position + 0.05) + 1e3 * velocity
        end
        dx[1] = -force
        dx[2] = velocity
        return nothing
    end
    return [3.0, 0.0], rhs_r4!, x -> [x[1], x[2]]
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
