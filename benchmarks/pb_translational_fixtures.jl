# 위치 기반 병진 모델 P1~P3의 시스템과 비교 기준을 제공한다.
module PBTranslationalFixtures

using NuriNetwork
using NuriSystem: BlockSystem, SineWave, add_block!, connect!

const PB_MODELS = ("P1", "P2", "P3")
const PB_STOP_S = 5.0
const PB_STEPS = 200

# 열은 DOPRI5, BDF, NDF 순이다. 각 열은 rtol 1e-6, 1e-8, 1e-10의 한계다.
# 독립 기준해는 pb_translational_reference.m의 행렬 지수 해다.
const PB_REFERENCE_LIMITS = (
    P1=((2e-6, 2e-8, 2e-10), (2e-5, 4e-7, 9e-9), (2e-5, 4e-7, 9e-9)),
    P2=((2e-6, 2e-8, 2e-10), (2e-5, 3e-7, 6e-9), (2e-5, 3e-7, 6e-9)),
    P3=((2e-5, 1e-7, 1e-9), (2e-4, 3e-6, 6e-8), (2e-4, 3e-6, 6e-8)),
)
# rtol 1e-10에서 simscape_pb_translational.m의 ode15s 결과와 비교하는 한계다.
const PB_SIMSCAPE_LIMITS = (P1=4e-8, P2=2e-8, P3=8e-8)

function pb_network_p1(reverse_order)
    components = (
        ("spring1", TranslationalSpringPB(; stiffness_N_m=200, rest_length_m=0.05, initial_length_m=0.12), "ground", "n1"),
        ("mass1", MassWithLengthPB(; mass_kg=0.5, length_m=0.2), "n1", "n2"),
        ("force", ForceSensorPB(), "n2", "n3"),
        ("damper1", TranslationalDamperPB(; damping_N_s_m=2, initial_length_m=-0.32), "n3", "ground"),
        ("external_force", ExternalForceSourcePB(), "n2"),
        ("spring2", TranslationalSpringPB(; stiffness_N_m=100, rest_length_m=0.1, initial_length_m=0.08), "n3", "n4"),
        ("mass2", MassPB(; mass_kg=0.3, initial_velocity_m_s=0.5), "n4"),
        ("damper2", TranslationalDamperPB(; damping_N_s_m=1.5), "n4", "ground"),
        ("force_drive", ForceActuatorPB(), "n1", "n4"),
        ("properties", MechanicalTranslationalPropertiesPB(; gravity_m_s2=9.81, incline_rad=0.5235987755982988), "n4"),
        ("absolute_motion", TranslationalMotionSensorPB(; reference=:absolute), "n4"),
        ("relative_motion", TranslationalMotionSensorPB(; velocity=false), "n1", "n4"),
    )
    network = PhysicalNetwork()
    ordered = reverse_order ? reverse(components) : components
    for (name, component, nodes...) in ordered
        add_component!(network, name, component, nodes...)
    end
    return network
end

function pb_network_p2(interface_port)
    network = PhysicalNetwork()
    add_component!(network, "velocity_drive", TranslationalVelocityActuatorPB(), "ground", "n1")
    add_component!(network, "damper1", TranslationalDamperPB(; damping_N_s_m=0.1, initial_length_m=0), "ground", "n1")
    add_component!(network, "spring1", TranslationalSpringPB(; stiffness_N_m=300, rest_length_m=0), "n1", "n2")
    add_component!(network, "initial_length", InitialLengthPB(; length_m=0.15), "n1", "n2")
    add_component!(network, "mass", MassPB(; mass_kg=0.2), "n2")
    interface = TranslationalInterfacePB(; position_based_port=interface_port)
    if interface_port === :B
        add_component!(network, "interface", interface, "n2", "m1")
    else
        add_component!(network, "interface", interface, "m1", "n2")
    end
    add_component!(network, "old_mass", Mass(; mass_kg=0.1), "m1")
    add_component!(network, "old_damper", TranslationalDamper(; damping_N_s_m=2), "m1", "ground")
    add_component!(network, "spring2", TranslationalSpringPB(; stiffness_N_m=150, rest_length_m=0.05, initial_length_m=0.1), "n2", "n3")
    add_component!(network, "force", ForceSensorPB(), "n3", "n4")
    add_component!(network, "damper2", TranslationalDamperPB(; damping_N_s_m=0.5, initial_length_m=0.25), "ground", "n4")
    add_component!(network, "external_velocity", ExternalTranslationalVelocitySourcePB(), "n4")
    add_component!(network, "relative_motion", TranslationalMotionSensorPB(), "n1", "n4")
    add_component!(network, "absolute_motion", TranslationalMotionSensorPB(; reference=:absolute, velocity=false), "n2")
    return network
end

function pb_network_p3()
    network = PhysicalNetwork()
    add_component!(network, "spring1", TranslationalSpringPB(; stiffness_N_m=100, rest_length_m=0, initial_length_m=0.1), "ground", "n1")
    add_component!(network, "mass1", MassPB(; mass_kg=1), "n1")
    add_component!(network, "properties", MechanicalTranslationalPropertiesPB(; gravity_m_s2=3.7, incline_rad=0.3490658503988659), "n1")
    add_component!(network, "spring3", TranslationalSpringPB(; stiffness_N_m=50, rest_length_m=0, initial_length_m=0.2), "ground", "n3")
    add_component!(network, "mass3", MassPB(; mass_kg=0.5), "n3")
    add_component!(network, "mass2", MassPB(; mass_kg=0.4), "n2")
    add_component!(network, "interface1", TranslationalInterfacePB(), "n1", "m1")
    add_component!(network, "old_spring", TranslationalSpring(; stiffness_N_m=80), "m1", "m2")
    add_component!(network, "old_damper", TranslationalDamper(; damping_N_s_m=0.5), "m1", "m2")
    add_component!(network, "interface2", TranslationalInterfacePB(), "n2", "m2")
    add_component!(network, "external_force", ExternalForceSourcePB(), "n2")
    add_component!(network, "motion1", TranslationalMotionSensorPB(; reference=:absolute, velocity=false), "n1")
    add_component!(network, "motion3", TranslationalMotionSensorPB(; reference=:absolute, velocity=false), "n3")
    add_component!(network, "motion2", TranslationalMotionSensorPB(; reference=:absolute, position=false), "n2")
    return network
end

"""
    build_pb_network(name; reverse_order=false, interface_port=:B)

P1~P3의 물리망을 만든다. 위치 상태는 시작 길이 L(0) = s_F − s_B [m]에서 정해진다.
P1의 부품 순서를 뒤집거나 P2의 인터페이스 방향을 바꿔 같은 운동을 검증할 수 있다.
"""
function build_pb_network(name; reverse_order=false, interface_port=:B)
    if name == "P1"
        return pb_network_p1(reverse_order)
    elseif name == "P2"
        return pb_network_p2(interface_port)
    elseif name == "P3"
        return pb_network_p3()
    end
    throw(ArgumentError("unknown PB translational model $name"))
end

"""
    build_pb_system(name; reverse_order=false, interface_port=:B)

P1~P3의 물리망에 S(t) = A sin(2πνt + φ) + b 입력을 연결한다. ν의 단위는 Hz,
φ는 rad이며 S의 단위는 P1과 P3에서 N, P2에서 m/s다.
"""
function build_pb_system(name; reverse_order=false, interface_port=:B)
    network = build_pb_network(name; reverse_order, interface_port)
    system = BlockSystem()
    if name == "P1"
        add_block!(system, "u1", SineWave(; amplitude=2, bias=0, frequency_Hz=0.5, phase_rad=0))
        add_block!(system, "u2", SineWave(; amplitude=1, bias=0.5, frequency_Hz=0.3, phase_rad=0.5))
    elseif name == "P2"
        add_block!(system, "u1", SineWave(; amplitude=0.4, bias=0, frequency_Hz=0.25, phase_rad=0))
        add_block!(system, "u2", SineWave(; amplitude=0.1, bias=0, frequency_Hz=0.4, phase_rad=π / 2))
    elseif name == "P3"
        add_block!(system, "u1", SineWave(; amplitude=0.5, bias=0, frequency_Hz=0.5, phase_rad=0))
    end
    add_block!(system, "net", NetworkBlock(network))
    if name == "P1" && reverse_order
        connect!(system, ("u1", 1), ("net", 2))
        connect!(system, ("u2", 1), ("net", 1))
    else
        connect!(system, ("u1", 1), ("net", 1))
        if name != "P3"
            connect!(system, ("u2", 1), ("net", 2))
        end
    end
    return system
end

"""
    pb_translational_reference(name; simscape=false)

CSV에서 기록 시각 t [s]와 y(t) [m/s, m 또는 N]를 읽는다. 출력 행렬의 행은 CSV의
센서 열이고, 열은 기록 시각이다. simscape가 true이면 Simscape 기록을 읽는다.
"""
function pb_translational_reference(name; simscape=false)
    prefix = simscape ? "simscape_pb_translational" : "pb_translational_reference"
    header, rows... = readlines(joinpath(@__DIR__, "data", "$(prefix)_$name.csv"))
    records = Matrix{Float64}(undef, length(split(header, ',')), length(rows))
    for (i, row) in enumerate(rows)
        records[:, i] = parse.(Float64, split(row, ','))
    end
    return (times_s=records[1, :], outputs=records[2:end, :])
end

"""
    pb_translational_output_matrix(result, name; reverse_order=false)

망 출력 y(t)의 행을 CSV 열 순서로 정렬한다. 각 행은 센서에 따라 속도 [m/s],
위치 [m] 또는 힘 [N]이다.
"""
function pb_translational_output_matrix(result, name; reverse_order=false)
    outputs = result.outputs["net"]
    if name == "P1" && reverse_order
        return outputs[[2, 3, 4, 1], :]
    elseif name == "P1" || name == "P2"
        return outputs[[2, 3, 1, 4], :]
    end
    return outputs
end

"""
    pb_translational_relative_error(outputs, reference)

센서마다 maxᵢ |yᵢ − y_ref,ᵢ| / maxᵢ |y_ref,ᵢ|를 계산한 뒤 가장 큰 값을 반환한다.
"""
function pb_translational_relative_error(outputs, reference)
    worst = 0.0
    for (output, expected) in zip(eachrow(outputs), eachrow(reference))
        scale = maximum(abs, expected)
        error = maximum(abs, output .- expected)
        worst = max(worst, error / scale)
    end
    return worst
end

end
