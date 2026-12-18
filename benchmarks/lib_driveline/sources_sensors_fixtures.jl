# 작업 201: Driveline 사인·잡음 원천과 일률 센서의 시험 모델 P1~P8과 기준해를 만든다.
#
# 모든 모델은 원천 절점 s, 일률 센서 (s → b), 몸체 절점 a로 이뤄진다.
# - 흐름량 원천 (P1, P2, P5, P6): 원천이 s를 밀고, 센서를 지나 a에 관성 (질량)과 감쇠기 c, 스프링 k가 있다.
# - 위치량 원천 (P3, P4, P7, P8): 원천이 s의 속도를 정하고, 센서를 지나 b에서 스프링 k_c 또는 감쇠기 c_c로
#   a의 관성에 이어진다. a에는 감쇠기 c가 기준으로 이어진다.
# 출력은 운동 센서 (ω_a, θ_a)와 일률 P = q e_s다.
# 기준해는 블록 코드와 따로 손으로 세운 식을 DOPRI5 (rtol 1e-12, atol 1e-14)로 기록 시각 사이마다 푼다.
# 잡음 원천의 표본 경계는 기록 시각과 겹치지 않게 골랐다 (T_s = 0.0473 s, 0.0237 s).
# 기준해는 기록 시각과 표본 경계를 합친 시각 사이마다 풀어서 한 구간 안의 잡음 값이 일정하다.
# 잡음 값 n_k는 정의상 NoiseSequence (씨앗, k)의 값이다. 기준해는 그 값을 받아 동역학만 따로 푼다.
module DrivelineSourcesSensorsFixtures

using NuriNetwork
using NuriODE: DormandPrince, ODEProblem, solve_ode
using NuriSystem

export CASE_NAMES, CASES, case_system, reference_outputs, relative_error

const CASE_NAMES = ("P1", "P2", "P3", "P4", "P5", "P6", "P7", "P8")

const ROTATIONAL_WAVE = (amplitude=0.5, bias=0.1, frequency_Hz=2.0, phase_rad=0.3)
const TRANSLATIONAL_WAVE = (amplitude=20.0, bias=5.0, frequency_Hz=1.5, phase_rad=-0.4)
const ROTATIONAL_NOISE = (distribution=:gaussian, mean=0.1, standard_deviation=0.2, sample_time_s=0.0473, seed=7)
const TRANSLATIONAL_NOISE = (distribution=:uniform, minimum=-5.0, maximum=15.0, sample_time_s=0.0237, seed=11)

# kind: :rotational/:translational, source: 원천 종류, inertia [kg·m² 또는 kg], damping c, stiffness k (a와 기준 사이),
# coupling: 위치량 원천과 몸체 사이 부품 (:spring 또는 :damper), coupling_value (k_c 또는 c_c).
const CASES = Dict(
    "P1" => (kind=:rotational, source=:sine_flow, inertia=0.02, damping=0.05, stiffness=0.0,
        coupling=:none, coupling_value=0.0, stop_s=2.0),
    "P2" => (kind=:translational, source=:sine_flow, inertia=1.0, damping=2.0, stiffness=50.0,
        coupling=:none, coupling_value=0.0, stop_s=2.0),
    "P3" => (kind=:rotational, source=:sine_across, inertia=0.01, damping=0.02, stiffness=0.0,
        coupling=:spring, coupling_value=20.0, stop_s=2.0),
    "P4" => (kind=:translational, source=:sine_across, inertia=2.0, damping=1.0, stiffness=0.0,
        coupling=:spring, coupling_value=500.0, stop_s=2.0),
    "P5" => (kind=:rotational, source=:noise_flow, inertia=0.02, damping=0.05, stiffness=0.0,
        coupling=:none, coupling_value=0.0, stop_s=1.0),
    "P6" => (kind=:translational, source=:noise_flow, inertia=1.0, damping=2.0, stiffness=50.0,
        coupling=:none, coupling_value=0.0, stop_s=1.0),
    "P7" => (kind=:rotational, source=:noise_across, inertia=0.01, damping=0.02, stiffness=0.0,
        coupling=:damper, coupling_value=0.1, stop_s=1.0),
    "P8" => (kind=:translational, source=:noise_across, inertia=2.0, damping=1.0, stiffness=0.0,
        coupling=:spring, coupling_value=500.0, stop_s=1.0),
)

function source_component(case)
    rotational = case.kind == :rotational
    wave = rotational ? ROTATIONAL_WAVE : TRANSLATIONAL_WAVE
    noise = rotational ? ROTATIONAL_NOISE : TRANSLATIONAL_NOISE
    if case.source == :sine_flow && rotational
        return SinusoidalTorqueSource(; amplitude_N_m=wave.amplitude, bias_N_m=wave.bias,
            frequency_Hz=wave.frequency_Hz, phase_rad=wave.phase_rad)
    elseif case.source == :sine_flow
        return SinusoidalForceSource(; amplitude_N=wave.amplitude, bias_N=wave.bias,
            frequency_Hz=wave.frequency_Hz, phase_rad=wave.phase_rad)
    elseif case.source == :sine_across && rotational
        return SinusoidalRotationalVelocitySource(; amplitude_rad_s=wave.amplitude, bias_rad_s=wave.bias,
            frequency_Hz=wave.frequency_Hz, phase_rad=wave.phase_rad)
    elseif case.source == :sine_across
        return SinusoidalTranslationalVelocitySource(; amplitude_m_s=wave.amplitude, bias_m_s=wave.bias,
            frequency_Hz=wave.frequency_Hz, phase_rad=wave.phase_rad)
    elseif case.source == :noise_flow && rotational
        return TorqueNoiseSource(; noise...)
    elseif case.source == :noise_flow
        return ForceNoiseSource(; noise...)
    elseif case.source == :noise_across && rotational
        return RotationalVelocityNoiseSource(; noise...)
    end
    return TranslationalVelocityNoiseSource(; noise...)
end

function body_components(case)
    if case.kind == :rotational
        return (sensor=RotationalMotionSensor(), power=RotationalPowerSensor(),
            body=Inertia(; inertia_kg_m2=case.inertia),
            damper=(value) -> RotationalDamper(; damping_N_m_s_rad=value),
            spring=(value) -> RotationalSpring(; stiffness_N_m_rad=value))
    end
    return (sensor=TranslationalMotionSensor(), power=TranslationalPowerSensor(),
        body=Mass(; mass_kg=case.inertia),
        damper=(value) -> TranslationalDamper(; damping_N_s_m=value),
        spring=(value) -> TranslationalSpring(; stiffness_N_m=value))
end

"""
    case_system(name)

모델 이름으로 시스템을 만든다. 블록 "net"의 출력은 (속도, 위치, 일률)이다.
"""
function case_system(name)
    case = CASES[name]
    parts = body_components(case)
    network = PhysicalNetwork()
    add_component!(network, "sensor", parts.sensor, "a", "ground")
    # 결합 부품이 없으면 센서가 원천 절점 s와 몸체 절점 a를 바로 잇는다.
    body_side = case.coupling == :none ? "a" : "b"
    add_component!(network, "power", parts.power, "s", body_side)
    add_component!(network, "source", source_component(case), "s", "ground")
    add_component!(network, "body", parts.body, "a")
    add_component!(network, "damper", parts.damper(case.damping), "a", "ground")
    if case.stiffness > 0
        add_component!(network, "spring", parts.spring(case.stiffness), "a", "ground")
    end
    if case.coupling == :spring
        add_component!(network, "coupling", parts.spring(case.coupling_value), "b", "a")
    elseif case.coupling == :damper
        add_component!(network, "coupling", parts.damper(case.coupling_value), "b", "a")
    end
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    return system
end

# 원천 값 s(t)와 시간 미분. 잡음은 기록 구간 안에서 일정하므로 구간 번호로 값을 받는다.
function wave_value(wave, t)
    return wave.bias + wave.amplitude * sin(2pi * wave.frequency_Hz * t + wave.phase_rad)
end

function source_value(case, t, sample_index)
    rotational = case.kind == :rotational
    if case.source == :sine_flow || case.source == :sine_across
        return wave_value(rotational ? ROTATIONAL_WAVE : TRANSLATIONAL_WAVE, t)
    end
    noise = rotational ? ROTATIONAL_NOISE : TRANSLATIONAL_NOISE
    return noise_value(NoiseSequence(; noise...), sample_index)
end

function ode_reference(name, times_s)
    case = CASES[name]
    flow_source = case.source == :sine_flow || case.source == :noise_flow
    noise = case.kind == :rotational ? ROTATIONAL_NOISE : TRANSLATIONAL_NOISE
    sample_index = Ref(0)
    # 상태: (ω_a, θ_a, δ_c). δ_c는 결합 스프링의 변형이다 (없으면 0으로 남는다).
    function rhs!(dx, x, t)
        velocity = x[1]
        coupling_deformation = x[3]
        value = source_value(case, t, sample_index[])
        if flow_source
            coupling_flow = value
            source_velocity = velocity
        elseif case.coupling == :spring
            source_velocity = value
            coupling_flow = case.coupling_value * coupling_deformation
        else
            source_velocity = value
            coupling_flow = case.coupling_value * (source_velocity - velocity)
        end
        body_flow = coupling_flow - case.damping * velocity - case.stiffness * x[2]
        dx[1] = body_flow / case.inertia
        dx[2] = velocity
        dx[3] = source_velocity - velocity
        return nothing
    end
    method = DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-14)
    # 기록 시각과 표본 경계 k T_s를 합친 풀이 시각.
    boundaries_s = [k * noise.sample_time_s for k in 1:floor(Int, times_s[end] / noise.sample_time_s)]
    grid_s = sort(unique(vcat(times_s, boundaries_s)))
    outputs = zeros(3, length(times_s))
    state = [0.0, 0.0, 0.0]
    record = 1
    for k in eachindex(grid_s)
        if k > 1
            midpoint_s = (grid_s[k - 1] + grid_s[k]) / 2
            sample_index[] = floor(Int, midpoint_s / noise.sample_time_s)
            problem = ODEProblem(rhs!, state, (grid_s[k - 1], grid_s[k]))
            state = solve_ode(problem, method).x[:, end]
        end
        if record > length(times_s) || grid_s[k] != times_s[record]
            continue
        end
        # 기록 시각의 일률 P = q e_s.
        t = times_s[record]
        value = source_value(case, t, floor(Int, t / noise.sample_time_s))
        if flow_source
            power = value * state[1]
        elseif case.coupling == :spring
            power = case.coupling_value * state[3] * value
        else
            power = case.coupling_value * (value - state[1]) * value
        end
        outputs[1, record] = state[1]
        outputs[2, record] = state[2]
        outputs[3, record] = power
        record += 1
    end
    return outputs
end

"""
    reference_outputs(name, times_s)

기록 시각마다 기준해 (속도, 위치, 일률)를 3 × n 행렬로 반환한다.
"""
reference_outputs(name, times_s) = ode_reference(name, times_s)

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
