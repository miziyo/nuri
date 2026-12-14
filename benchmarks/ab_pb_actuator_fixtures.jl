# 각도·길이 구동기 시험 모델 R1, R2, L1, L2의 시스템과 비교 기준을 제공한다.
module ABPBActuatorFixtures

using NuriNetwork
using NuriSystem: BlockSystem, SineWave, add_block!, connect!

export AB_PB_ACTUATOR_MODELS, AB_PB_ACTUATOR_STEPS, AB_PB_ACTUATOR_INPUTS, AB_PB_ACTUATOR_REFERENCE_LIMITS,
    AB_PB_ACTUATOR_SIMSCAPE_LIMITS, ab_pb_actuator_input_start, build_ab_pb_actuator_network,
    build_ab_pb_actuator_system, ab_pb_actuator_end_s, ab_pb_actuator_reference, ab_pb_actuator_relative_error

const AB_PB_ACTUATOR_MODELS = ("R1", "R2", "L1", "L2")
const AB_PB_ACTUATOR_STEPS = 200

# 입력 S(t) = A sin(2πνt + φ) + b의 (A, b, ν [Hz], φ [rad])와 필터 시정수 τ [s], 끝 시각 [s].
const AB_PB_ACTUATOR_INPUTS = (
    R1=(amplitude=0.2, bias=0.0, frequency_Hz=1.0, phase_rad=0.0, time_constant_s=0.01, t_end_s=3.0),
    R2=(amplitude=0.1, bias=0.05, frequency_Hz=2.0, phase_rad=0.3, time_constant_s=0.001, t_end_s=2.0),
    L1=(amplitude=0.05, bias=0.2, frequency_Hz=0.5, phase_rad=0.0, time_constant_s=0.01, t_end_s=3.0),
    L2=(amplitude=0.02, bias=0.0, frequency_Hz=1.5, phase_rad=0.5, time_constant_s=0.001, t_end_s=2.0),
)

# 열은 DOPRI5, BDF, NDF 순이다. 각 열은 rtol 1e-6, 1e-8, 1e-10의 한계다.
# 독립 기준해는 ab_pb_actuator_reference.m의 행렬 지수 해다.
# 한계는 검수 에이전트 측정값 (2026-12-14)의 4배를 유효 숫자 1개로 올린 값이다.
const AB_PB_ACTUATOR_REFERENCE_LIMITS = (
    R1=((2e-7, 9e-10, 8e-12), (5e-5, 1e-6, 3e-8), (5e-5, 1e-6, 3e-8)),
    R2=((3e-8, 3e-10, 3e-12), (8e-6, 2e-7, 5e-9), (2e-5, 2e-7, 4e-9)),
    L1=((1e-7, 8e-10, 9e-12), (9e-5, 2e-6, 5e-8), (9e-5, 2e-6, 5e-8)),
    L2=((3e-8, 2e-10, 3e-12), (2e-5, 3e-7, 7e-9), (2e-5, 3e-7, 7e-9)),
)
# rtol 1e-10에서 simscape_ab_pb_actuator.m의 ode15s 결과와 비교하는 한계다.
const AB_PB_ACTUATOR_SIMSCAPE_LIMITS = (R1=2e-8, R2=9e-9, L1=6e-8, L2=2e-8)

"""
    ab_pb_actuator_input_start(name)

입력의 시작값 S(0) = A sin φ + b [rad 또는 m]. 구동기의 시작 상대 변위로 쓴다.
"""
function ab_pb_actuator_input_start(name)
    input = getproperty(AB_PB_ACTUATOR_INPUTS, Symbol(name))
    return input.amplitude * sin(input.phase_rad) + input.bias
end

function ab_pb_actuator_network_r1()
    input = AB_PB_ACTUATOR_INPUTS.R1
    network = PhysicalNetwork()
    add_component!(network, "motion", RotationalMotionSensorAB(; reference=:absolute), "n2")
    add_component!(network, "torque", TorqueSensorAB(), "ground", "a")
    actuator = RelativeAngleActuatorAB(; filter_time_constant_s=input.time_constant_s,
        initial_angle_rad=ab_pb_actuator_input_start("R1"))
    add_component!(network, "actuator", actuator, "a", "n1")
    spring = RotationalSpringAB(; stiffness_N_m_rad=1, unloaded_relative_angle_rad=0, initial_relative_angle_rad=0)
    add_component!(network, "spring", spring, "n1", "n2")
    add_component!(network, "inertia", InertiaAB(; inertia_kg_m2=0.01), "n2", "n3")
    add_component!(network, "damper", RotationalDamperAB(; damping_N_m_s_rad=0.02), "ground", "n2")
    return network
end

function ab_pb_actuator_network_r2()
    input = AB_PB_ACTUATOR_INPUTS.R2
    network = PhysicalNetwork()
    actuator = RelativeAngleActuatorAB(; filter_time_constant_s=input.time_constant_s,
        initial_angle_rad=ab_pb_actuator_input_start("R2"))
    add_component!(network, "actuator", actuator, "ground", "n1")
    add_component!(network, "damper", RotationalDamperAB(; damping_N_m_s_rad=0.05), "n1", "n2")
    add_component!(network, "inertia", InertiaAB(; inertia_kg_m2=0.01), "n2", "n3")
    spring = RotationalSpringAB(; stiffness_N_m_rad=0.5, unloaded_relative_angle_rad=0, initial_relative_angle_rad=0)
    add_component!(network, "spring", spring, "ground", "n2")
    add_component!(network, "motion2", RotationalMotionSensorAB(; reference=:absolute), "n2")
    add_component!(network, "motion1", RotationalMotionSensorAB(; reference=:absolute, velocity=false), "n1")
    return network
end

function ab_pb_actuator_network_l1()
    input = AB_PB_ACTUATOR_INPUTS.L1
    network = PhysicalNetwork()
    add_component!(network, "motion", TranslationalMotionSensorPB(; reference=:absolute), "n2")
    add_component!(network, "force", ForceSensorPB(), "ground", "a")
    actuator = LengthActuatorPB(; filter_time_constant_s=input.time_constant_s,
        initial_length_m=ab_pb_actuator_input_start("L1"))
    add_component!(network, "actuator", actuator, "a", "n1")
    spring = TranslationalSpringPB(; stiffness_N_m=100, rest_length_m=0.1, initial_length_m=0.1)
    add_component!(network, "spring", spring, "n1", "n2")
    add_component!(network, "mass", MassPB(; mass_kg=0.5), "n2")
    add_component!(network, "damper", TranslationalDamperPB(; damping_N_s_m=1), "ground", "n2")
    properties = MechanicalTranslationalPropertiesPB(; gravity_m_s2=9.81, incline_rad=π / 6)
    add_component!(network, "properties", properties, "n2")
    return network
end

function ab_pb_actuator_network_l2()
    input = AB_PB_ACTUATOR_INPUTS.L2
    network = PhysicalNetwork()
    actuator = LengthActuatorPB(; filter_time_constant_s=input.time_constant_s,
        initial_length_m=ab_pb_actuator_input_start("L2"))
    add_component!(network, "actuator", actuator, "ground", "n1")
    add_component!(network, "damper", TranslationalDamperPB(; damping_N_s_m=2), "n1", "n2")
    add_component!(network, "mass", MassPB(; mass_kg=0.2), "n2")
    spring = TranslationalSpringPB(; stiffness_N_m=50, rest_length_m=0, initial_length_m=0.05)
    add_component!(network, "spring", spring, "ground", "n2")
    add_component!(network, "motion2", TranslationalMotionSensorPB(; reference=:absolute), "n2")
    add_component!(network, "motion1", TranslationalMotionSensorPB(; reference=:absolute, velocity=false), "n1")
    return network
end

"""
    build_ab_pb_actuator_network(name)

R1, R2, L1, L2의 물리망을 만든다. 망 출력의 행 순서는 CSV 열 순서와 같다.
"""
function build_ab_pb_actuator_network(name)
    if name == "R1"
        return ab_pb_actuator_network_r1()
    elseif name == "R2"
        return ab_pb_actuator_network_r2()
    elseif name == "L1"
        return ab_pb_actuator_network_l1()
    elseif name == "L2"
        return ab_pb_actuator_network_l2()
    end
    throw(ArgumentError("unknown actuator model $name"))
end

"""
    build_ab_pb_actuator_system(name)

물리망에 S(t) = A sin(2πνt + φ) + b 입력을 연결한다. S의 단위는 R 모델에서 rad, L 모델에서 m다.
"""
function build_ab_pb_actuator_system(name)
    input = getproperty(AB_PB_ACTUATOR_INPUTS, Symbol(name))
    system = BlockSystem()
    source = SineWave(; amplitude=input.amplitude, bias=input.bias, frequency_Hz=input.frequency_Hz,
        phase_rad=input.phase_rad)
    add_block!(system, "u1", source)
    add_block!(system, "net", NetworkBlock(build_ab_pb_actuator_network(name)))
    connect!(system, ("u1", 1), ("net", 1))
    return system
end

"""
    ab_pb_actuator_end_s(name)

모델의 끝 시각 [s].
"""
ab_pb_actuator_end_s(name) = getproperty(AB_PB_ACTUATOR_INPUTS, Symbol(name)).t_end_s

"""
    ab_pb_actuator_reference(name; simscape=false)

CSV에서 기록 시각 t [s]와 y(t)를 읽는다. 출력 행렬의 행은 CSV의 센서 열이고, 열은 기록 시각이다.
simscape가 true이면 Simscape 기록을 읽는다.
"""
function ab_pb_actuator_reference(name; simscape=false)
    prefix = simscape ? "simscape_ab_pb_actuator" : "ab_pb_actuator_reference"
    header, rows... = readlines(joinpath(@__DIR__, "data", "$(prefix)_$name.csv"))
    records = Matrix{Float64}(undef, length(split(header, ',')), length(rows))
    for (i, row) in enumerate(rows)
        records[:, i] = parse.(Float64, split(row, ','))
    end
    return (times_s=records[1, :], outputs=records[2:end, :])
end

"""
    ab_pb_actuator_relative_error(outputs, reference)

센서마다 maxᵢ |yᵢ − y_ref,ᵢ| / maxᵢ |y_ref,ᵢ|를 계산한 뒤 가장 큰 값을 반환한다.
"""
function ab_pb_actuator_relative_error(outputs, reference)
    worst = 0.0
    for (output, expected) in zip(eachrow(outputs), eachrow(reference))
        scale = maximum(abs, expected)
        error = maximum(abs, output .- expected)
        worst = max(worst, error / scale)
    end
    return worst
end

end
