# 작업 200: Driveline 스프링·감쇠기 시험 모델 S1~S10과 기준해를 만든다.
#
# 모든 모델은 자유도 하나다. 관성 J [kg·m²] (또는 질량 m [kg])가 절점 a에 있고,
# 시험 부품이 a와 기준 사이에 있다. 출력은 운동 센서의 (속도, 위치)다.
# 기준해는 블록 코드와 따로 손으로 세운 식이다.
# - S1~S8: m dv/dt = u(t) − q_test(x, v, t) − q_extra(x, v), dx/dt = v를 DOPRI5 (rtol 1e-12, atol 1e-14)로
#   기록 시각 사이마다 나눠 푼다.
# - S9, S10 (Torsional Spring-Damper): S9 스프링 + 감쇠기는 감쇠 진동 닫힌 해, S10 스프링 + 쿨롱 마찰은
#   속도 부호 구간마다 조화 운동을 잇고 고착을 확인한다.
module DrivelineSpringsDampersFixtures

using NuriNetwork
using NuriODE: DormandPrince, ODEProblem, solve_ode
using NuriSystem

export CASE_NAMES, build_case, case_system, reference_outputs, relative_error

const CASE_NAMES = ("S1", "S2", "S3", "S4", "S5", "S6", "S7", "S8", "S9", "S10", "S11", "S12")

# 모델 매개변수. kind는 :rotational 또는 :translational이다.
const CASES = Dict(
    # S11 비선형 회전 스프링 다항식 (twoSided 기본 계수) + 감쇠기 0.002, 관성 0.01, ω₀ = 5 rad/s.
    "S11" => (kind=:rotational, inertia=0.01, initial_velocity=5.0, force=0.0, stop_s=1.0,
        extra_stiffness=0.0, extra_damping=0.002),
    # S12 비선형 병진 감쇠기 다항식 (대칭 기본 계수) + 스프링 100, 질량 2, 힘 10 N.
    "S12" => (kind=:translational, inertia=2.0, initial_velocity=0.0, force=10.0, stop_s=2.0,
        extra_stiffness=100.0, extra_damping=0.0),
    # S1 비선형 회전 스프링 (굳어지는 표) + 선형 감쇠기 0.002, 관성 0.01, ω₀ = 5 rad/s.
    "S1" => (kind=:rotational, inertia=0.01, initial_velocity=5.0, force=0.0, stop_s=1.0,
        extra_stiffness=0.0, extra_damping=0.002),
    # S2 비선형 병진 스프링 (끝 값 외삽으로 포화) + 감쇠기 2, 질량 1, 힘 30 N.
    "S2" => (kind=:translational, inertia=1.0, initial_velocity=0.0, force=30.0, stop_s=2.0,
        extra_stiffness=0.0, extra_damping=2.0),
    # S3 비선형 회전 감쇠기 + 선형 스프링 2, 관성 0.02, ω₀ = 10 rad/s.
    "S3" => (kind=:rotational, inertia=0.02, initial_velocity=10.0, force=0.0, stop_s=2.0,
        extra_stiffness=2.0, extra_damping=0.0),
    # S4 비선형 병진 감쇠기 (비대칭 표), 질량 2, 힘 10 N.
    "S4" => (kind=:translational, inertia=2.0, initial_velocity=0.0, force=10.0, stop_s=2.0,
        extra_stiffness=0.0, extra_damping=0.0),
    # S5 가변 회전 스프링 K = 5 + 4 sin(2π t), K_min = 2, 관성 0.01, ω₀ = 2 rad/s.
    "S5" => (kind=:rotational, inertia=0.01, initial_velocity=2.0, force=0.0, stop_s=2.0,
        extra_stiffness=0.0, extra_damping=0.0),
    # S6 가변 병진 스프링 K = 200 + 150 sin(3 t), K_min = 100, 질량 0.5, v₀ = 1 m/s.
    "S6" => (kind=:translational, inertia=0.5, initial_velocity=1.0, force=0.0, stop_s=2.0,
        extra_stiffness=0.0, extra_damping=0.0),
    # S7 가변 회전 감쇠기 D = 0.01 + 0.02 sin(2π t), D_min = 0.001 + 스프링 1, 관성 0.01, ω₀ = 3 rad/s.
    "S7" => (kind=:rotational, inertia=0.01, initial_velocity=3.0, force=0.0, stop_s=2.0,
        extra_stiffness=1.0, extra_damping=0.0),
    # S8 가변 병진 감쇠기 D = 2 + 3 sin(5 t), D_min = 0.5 + 스프링 100, 질량 1, v₀ = 1 m/s.
    "S8" => (kind=:translational, inertia=1.0, initial_velocity=1.0, force=0.0, stop_s=2.0,
        extra_stiffness=100.0, extra_damping=0.0),
    # S9 비틀림 스프링-감쇠기 k = 100, c = 0.05 (스프링 + 감쇠기), 관성 0.01, ω₀ = 2 rad/s.
    "S9" => (kind=:rotational, inertia=0.01, initial_velocity=2.0, force=0.0, stop_s=0.5,
        extra_stiffness=0.0, extra_damping=0.0),
    # S10 스프링 k = 100 + 쿨롱 마찰 T_c = 0.3, r = 1.1 (감쇠 0), 관성 0.01, ω₀ = 2 rad/s.
    "S10" => (kind=:rotational, inertia=0.01, initial_velocity=2.0, force=0.0, stop_s=0.5,
        extra_stiffness=0.0, extra_damping=0.0),
)

# 시험 부품의 표와 입력 신호.
const S1_ANGLE_RAD = [-0.2, -0.1, 0.0, 0.1, 0.2]
const S1_TORQUE_N_M = [-3.0, -1.0, 0.0, 1.0, 3.0]
const S2_DEFORMATION_M = [-0.1, 0.0, 0.1]
const S2_FORCE_N = [-50.0, 0.0, 50.0]
const S3_VELOCITY_RAD_S = [-10.0, -5.0, 0.0, 5.0, 10.0]
const S3_TORQUE_N_M = [-1.0, -0.3, 0.0, 0.3, 1.0]
const S4_VELOCITY_M_S = [-2.0, 0.0, 1.0, 2.0]
const S4_FORCE_N = [-20.0, 0.0, 5.0, 20.0]
const TORSION_STIFFNESS_N_M_RAD = 100.0
const S11_COMPRESSION = [10.0, -0.1, 1.0, 0.0, 0.0]
const TORSION_DAMPING_N_M_S_RAD = 0.05
const S10_COULOMB_TORQUE_N_M = 0.3
const S10_STATIC_RATIO = 1.1

case_input(name, t) = case_input_signal(name)[2](t)

# 입력 신호 (SineWave 매개변수, 기준해용 함수). 입력이 없으면 nothing이다.
function case_input_signal(name)
    if name == "S5"
        return (amplitude=4.0, bias=5.0, angular_frequency_rad_s=2pi), t -> 5.0 + 4.0 * sin(2pi * t)
    elseif name == "S6"
        return (amplitude=150.0, bias=200.0, angular_frequency_rad_s=3.0), t -> 200.0 + 150.0 * sin(3.0 * t)
    elseif name == "S7"
        return (amplitude=0.02, bias=0.01, angular_frequency_rad_s=2pi), t -> 0.01 + 0.02 * sin(2pi * t)
    elseif name == "S8"
        return (amplitude=3.0, bias=2.0, angular_frequency_rad_s=5.0), t -> 2.0 + 3.0 * sin(5.0 * t)
    end
    return nothing
end

function test_component(name)
    if name == "S1"
        return NonlinearRotationalSpring(; parameterization=:table, deformation_rad=S1_ANGLE_RAD, torque_N_m=S1_TORQUE_N_M)
    elseif name == "S11"
        return NonlinearRotationalSpring(; compression_coefficients=S11_COMPRESSION)
    elseif name == "S12"
        return NonlinearTranslationalDamper()
    elseif name == "S2"
        return NonlinearTranslationalSpring(; parameterization=:table, deformation_m=S2_DEFORMATION_M, force_N=S2_FORCE_N,
            extrapolation=:nearest)
    elseif name == "S3"
        return NonlinearRotationalDamper(; parameterization=:table, velocity_rad_s=S3_VELOCITY_RAD_S, torque_N_m=S3_TORQUE_N_M)
    elseif name == "S4"
        return NonlinearTranslationalDamper(; parameterization=:table, velocity_m_s=S4_VELOCITY_M_S, force_N=S4_FORCE_N)
    elseif name == "S5"
        return VariableRotationalSpring(; minimum_stiffness_N_m_rad=2.0)
    elseif name == "S6"
        return VariableTranslationalSpring(; minimum_stiffness_N_m=100.0)
    elseif name == "S7"
        return VariableRotationalDamper(; minimum_damping_N_m_s_rad=0.001)
    elseif name == "S8"
        return VariableTranslationalDamper(; minimum_damping_N_s_m=0.5)
    elseif name == "S9"
        return TorsionalSpringDamper(; stiffness_N_m_rad=TORSION_STIFFNESS_N_M_RAD,
            damping_N_m_s_rad=TORSION_DAMPING_N_M_S_RAD)
    elseif name == "S10"
        return TorsionalSpringDamper(; stiffness_N_m_rad=TORSION_STIFFNESS_N_M_RAD, damping_N_m_s_rad=0,
            coulomb_torque_N_m=S10_COULOMB_TORQUE_N_M, static_kinetic_ratio=S10_STATIC_RATIO)
    end
    throw(ArgumentError("unknown case $name"))
end

"""
    build_case(name)

모델 이름으로 회로망을 만든다. 시험 부품에 입력이 있으면 회로망 입력 1이 그 입력이다.
"""
function build_case(name)
    case = CASES[name]
    network = PhysicalNetwork()
    if case.kind == :rotational
        add_component!(network, "sensor", RotationalMotionSensor(), "a", "ground")
        add_component!(network, "body", Inertia(; inertia_kg_m2=case.inertia,
            initial_velocity_rad_s=case.initial_velocity), "a")
        add_component!(network, "test", test_component(name), "a", "ground")
        if case.extra_stiffness > 0
            add_component!(network, "spring", RotationalSpring(; stiffness_N_m_rad=case.extra_stiffness),
                "a", "ground")
        end
        if case.extra_damping > 0
            add_component!(network, "damper", RotationalDamper(; damping_N_m_s_rad=case.extra_damping),
                "a", "ground")
        end
    else
        add_component!(network, "sensor", TranslationalMotionSensor(), "a", "ground")
        add_component!(network, "body", Mass(; mass_kg=case.inertia, initial_velocity_m_s=case.initial_velocity),
            "a")
        add_component!(network, "test", test_component(name), "a", "ground")
        if case.extra_stiffness > 0
            add_component!(network, "spring", TranslationalSpring(; stiffness_N_m=case.extra_stiffness),
                "a", "ground")
        end
        if case.extra_damping > 0
            add_component!(network, "damper", TranslationalDamper(; damping_N_s_m=case.extra_damping),
                "a", "ground")
        end
        if case.force != 0
            add_component!(network, "force", ControlledForceSource(), "a", "ground")
        end
    end
    return network
end

"""
    case_system(name)

회로망과 입력 신호 또는 일정한 힘 블록을 묶은 시스템을 만든다. 블록 이름 "net"의 출력이 (속도, 위치)다.
"""
function case_system(name)
    network = build_case(name)
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    signal = case_input_signal(name)
    if signal !== nothing
        parameters = signal[1]
        add_block!(system, "signal", SineWave(; amplitude=parameters.amplitude, bias=parameters.bias,
            angular_frequency_rad_s=parameters.angular_frequency_rad_s))
        connect!(system, ("signal", 1), ("net", 1))
    end
    # 일정한 힘은 ControlledForceSource의 입력으로 준다 (입력 신호가 없는 모델만 쓴다).
    if CASES[name].force != 0
        add_block!(system, "force", Constant(CASES[name].force))
        connect!(system, ("force", 1), ("net", 1))
    end
    return system
end

# 기준해: 시험 부품의 흐름량 q_test(x, v, t)를 블록 코드 없이 손으로 쓴다.
function piecewise_linear(breakpoints, values, x; nearest=false)
    if nearest && x <= breakpoints[1]
        return values[1]
    end
    if nearest && x >= breakpoints[end]
        return values[end]
    end
    # 구간을 찾는다. 표 밖은 끝 구간을 늘인다.
    i = 1
    while i < length(breakpoints) - 1 && x >= breakpoints[i + 1]
        i += 1
    end
    slope = (values[i + 1] - values[i]) / (breakpoints[i + 1] - breakpoints[i])
    return values[i] + slope * (x - breakpoints[i])
end

# 다항식 특성을 블록 코드 없이 다시 쓴다: x ≥ 0이면 Σ pᵢ xⁱ, x < 0이면 −Σ nᵢ |x|ⁱ.
function reference_polynomial(positive, negative, x)
    if x >= 0
        return sum(positive[i] * x^i for i in eachindex(positive))
    end
    return -sum(negative[i] * (-x)^i for i in eachindex(negative))
end

function reference_test_flow(name, x, v, t)
    if name == "S11"
        return reference_polynomial([1.0, 0.0, 0.1, 0.0, 0.01], S11_COMPRESSION, x)
    elseif name == "S12"
        return reference_polynomial([10.0, 0.0, 1.0, 0.0, 0.1], [10.0, 0.0, 1.0, 0.0, 0.1], v)
    elseif name == "S1"
        return piecewise_linear(S1_ANGLE_RAD, S1_TORQUE_N_M, x)
    elseif name == "S2"
        return piecewise_linear(S2_DEFORMATION_M, S2_FORCE_N, x; nearest=true)
    elseif name == "S3"
        return piecewise_linear(S3_VELOCITY_RAD_S, S3_TORQUE_N_M, v)
    elseif name == "S4"
        return piecewise_linear(S4_VELOCITY_M_S, S4_FORCE_N, v)
    elseif name == "S5"
        return max(case_input(name, t), 2.0) * x
    elseif name == "S6"
        return max(case_input(name, t), 100.0) * x
    elseif name == "S7"
        return max(case_input(name, t), 0.001) * v
    elseif name == "S8"
        return max(case_input(name, t), 0.5) * v
    end
    throw(ArgumentError("no ODE reference for $name"))
end

function ode_reference(name, times_s)
    case = CASES[name]
    # 상태 (v, x). m dv/dt = F − q_test − k x − c v.
    function rhs!(dx, x, t)
        velocity = x[1]
        position = x[2]
        test_flow = reference_test_flow(name, position, velocity, t)
        extra_flow = case.extra_stiffness * position + case.extra_damping * velocity
        dx[1] = (case.force - test_flow - extra_flow) / case.inertia
        dx[2] = velocity
        return nothing
    end
    method = DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-14)
    outputs = zeros(2, length(times_s))
    state = [case.initial_velocity, 0.0]
    outputs[:, 1] = state
    for k in 2:length(times_s)
        problem = ODEProblem(rhs!, state, (times_s[k - 1], times_s[k]))
        solution = solve_ode(problem, method)
        state = solution.x[:, end]
        outputs[:, k] = state
    end
    return outputs
end

# 감쇠 진동 J ψ'' + c ψ' + k ψ = 0, ψ(0) = 0, ψ'(0) = w₀의 닫힌 해 (ψ, ψ')다.
function contact_motion(initial_velocity, elapsed_s)
    stiffness = TORSION_STIFFNESS_N_M_RAD
    damping = TORSION_DAMPING_N_M_S_RAD
    inertia = CASES["S9"].inertia
    natural_rad_s = sqrt(stiffness / inertia)
    decay_1_s = damping / (2 * inertia)
    damped_rad_s = sqrt(natural_rad_s^2 - decay_1_s^2)
    envelope = exp(-decay_1_s * elapsed_s)
    deflection = initial_velocity / damped_rad_s * envelope * sin(damped_rad_s * elapsed_s)
    velocity = initial_velocity * envelope *
        (cos(damped_rad_s * elapsed_s) - decay_1_s / damped_rad_s * sin(damped_rad_s * elapsed_s))
    return deflection, velocity
end

# S9: 감쇠 진동 닫힌 해를 전 구간에 쓴다.
function damped_reference(times_s)
    outputs = zeros(2, length(times_s))
    for (k, t) in enumerate(times_s)
        deflection, velocity = contact_motion(CASES["S9"].initial_velocity, t)
        outputs[1, k] = velocity
        outputs[2, k] = deflection
    end
    return outputs
end

# S10: J ψ'' + k ψ + T_c sign(ψ') = 0. 속도 부호가 같은 구간마다 중심 c = −T_c sign(ψ')/k인 조화 운동이다.
# 속도가 0이 될 때 |k ψ| ≤ r T_c이면 그 뒤 멈춘다 (고착).
function coulomb_reference(times_s)
    case = CASES["S10"]
    stiffness = TORSION_STIFFNESS_N_M_RAD
    natural_rad_s = sqrt(stiffness / case.inertia)
    offset = S10_COULOMB_TORQUE_N_M / stiffness
    static_limit = S10_STATIC_RATIO * S10_COULOMB_TORQUE_N_M
    # 구간 (시작 시각, 시작 위치, 시작 속도, 중심, 길이)을 고착까지 만든다.
    segments = Tuple{Float64, Float64, Float64, Float64, Float64}[]
    start_s = 0.0
    position = 0.0
    velocity = case.initial_velocity
    while true
        direction = velocity != 0 ? sign(velocity) : -sign(position)
        center = -direction * offset
        a = position - center
        b = velocity / natural_rad_s
        phase = mod(atan(b, a), pi)
        duration_s = (phase > 0 ? phase : pi) / natural_rad_s
        push!(segments, (start_s, position, velocity, center, duration_s))
        start_s += duration_s
        position = center + a * cos(phase > 0 ? phase : pi) + b * sin(phase > 0 ? phase : pi)
        velocity = 0.0
        if abs(stiffness * position) <= static_limit
            push!(segments, (start_s, position, 0.0, position, Inf))
            break
        end
    end
    outputs = zeros(2, length(times_s))
    for (k, t) in enumerate(times_s)
        index = findlast(segment -> segment[1] <= t, segments)
        segment_start_s, x0, v0, center, _ = segments[index]
        tau = (t - segment_start_s) * natural_rad_s
        if v0 == 0 && x0 == center
            outputs[:, k] = [0.0, x0]
            continue
        end
        a = x0 - center
        b = v0 / natural_rad_s
        outputs[1, k] = natural_rad_s * (-a * sin(tau) + b * cos(tau))
        outputs[2, k] = center + a * cos(tau) + b * sin(tau)
    end
    return outputs
end

"""
    reference_outputs(name, times_s)

기록 시각마다 기준해 (속도, 위치)를 2 × n 행렬로 반환한다.
"""
function reference_outputs(name, times_s)
    if name == "S9"
        return damped_reference(times_s)
    elseif name == "S10"
        return coulomb_reference(times_s)
    end
    return ode_reference(name, times_s)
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
