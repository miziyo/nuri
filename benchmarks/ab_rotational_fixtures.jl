# 각도 기반 회전망 A1~A3과 두 기준 기록을 단위 테스트와 벤치마크에서 공유한다.
module ABRotationalFixtures

using NuriNetwork
using NuriSystem: BlockSystem, SineWave, add_block!, connect!

const AB_ROTATIONAL_MODELS = ("A1", "A2", "A3")
const AB_ROTATIONAL_STOP_S = 5.0
const AB_ROTATIONAL_STEPS = 200

# 각 행은 DOPRI5, BDF, NDF, 각 열은 rtol 1e-6, 1e-8, 1e-10 순이다.
const AB_REFERENCE_LIMITS = (
    A1=((3e-6, 3e-8, 3e-10), (2e-5, 6e-7, 2e-8), (2e-5, 6e-7, 2e-8)),
    A2=((2e-6, 2e-8, 2e-10), (2e-5, 3e-7, 6e-9), (1e-5, 3e-7, 6e-9)),
    A3=((3e-6, 2e-8, 1e-10), (6e-5, 2e-6, 3e-8), (7e-5, 2e-6, 3e-8)),
)
const AB_SIMSCAPE_LIMITS = (A1=3e-8, A2=6e-9, A3=3e-8)

"""
    build_ab_a1_network(; reverse_order=false)

스프링 토크 τ = −k (θ_rel − θ_u) [N·m]와 두 관성으로 이루어진 A1 망을 만든다.
reverse_order가 true이면 부품을 역순으로 추가한다.
"""
function build_ab_a1_network(; reverse_order=false)
    components = (
        ("spring1", RotationalSpringAB(; stiffness_N_m_rad=50, unloaded_relative_angle_rad=0.1,
            initial_relative_angle_rad=0.25), ("ground", "n1")),
        ("inertia1", InertiaAB(; inertia_kg_m2=0.2), ("n1", "n2")),
        ("spacer", RotationalSpacerAB(; relative_angle_rad=0.3), ("n2", "n3")),
        ("torque", TorqueSensorAB(), ("n3", "n4")),
        ("damper1", RotationalDamperAB(; damping_N_m_s_rad=0.4, initial_relative_angle_rad=-0.55), ("n4", "ground")),
        ("external_torque", ExternalTorqueSourceAB(), ("n3",)),
        ("spring2", RotationalSpringAB(; stiffness_N_m_rad=20, unloaded_relative_angle_rad=-0.05,
            initial_relative_angle_rad=0.1), ("n4", "n5")),
        ("inertia2", InertiaAB(; inertia_kg_m2=0.1, initial_velocity_rad_s=1), ("n5", "n6")),
        ("damper2", RotationalDamperAB(; damping_N_m_s_rad=0.3), ("n5", "ground")),
        ("torque_drive", TorqueActuatorAB(), ("n1", "n5")),
        ("absolute_motion", RotationalMotionSensorAB(; reference=:absolute), ("n5",)),
        ("relative_motion", RotationalMotionSensorAB(; velocity=false), ("n1", "n5")),
    )
    network = PhysicalNetwork()
    ordered_components = reverse_order ? reverse(components) : components
    for (name, component, nodes) in ordered_components
        add_component!(network, name, component, nodes...)
    end
    return network
end

function build_ab_a2_network(interface_port)
    network = PhysicalNetwork()
    add_component!(network, "velocity_drive", AngularVelocityActuatorAB(), "ground", "n1")
    add_component!(network, "damper1",
        RotationalDamperAB(; damping_N_m_s_rad=0.1, initial_relative_angle_rad=0), "ground", "n1")
    add_component!(network, "spring1", RotationalSpringAB(; stiffness_N_m_rad=30), "n1", "n2")
    add_component!(network, "initial_angle", InitialRelativeAngleAB(; relative_angle_rad=0.2), "n1", "n2")
    add_component!(network, "inerter", RotationalInerterAB(; inertance_kg_m2=0.05), "n2", "ground")
    interface = RotationalInterfaceAB(; angle_based_port=interface_port)
    interface_nodes = interface_port === :B ? ("n2", "m1") : ("m1", "n2")
    add_component!(network, "interface", interface, interface_nodes...)
    add_component!(network, "inertia", Inertia(; inertia_kg_m2=0.1), "m1")
    add_component!(network, "old_damper", RotationalDamper(; damping_N_m_s_rad=0.2), "m1", "ground")
    add_component!(network, "spring2",
        RotationalSpringAB(; stiffness_N_m_rad=15, initial_relative_angle_rad=0.1), "n2", "n3")
    add_component!(network, "torque", TorqueSensorAB(), "n3", "n4")
    add_component!(network, "damper2",
        RotationalDamperAB(; damping_N_m_s_rad=0.05, initial_relative_angle_rad=0.3), "ground", "n4")
    add_component!(network, "external_velocity", ExternalAngularVelocitySourceAB(), "n4")
    add_component!(network, "relative_motion", RotationalMotionSensorAB(), "n1", "n4")
    add_component!(network, "absolute_motion", RotationalMotionSensorAB(; reference=:absolute, velocity=false), "n2")
    return network
end

function build_ab_a3_network(unwrapped_sensor)
    network = PhysicalNetwork()
    add_component!(network, "inertia", InertiaAB(; inertia_kg_m2=0.5, initial_velocity_rad_s=3), "n1", "n2")
    add_component!(network, "torque_drive", TorqueActuatorAB(), "ground", "n1")
    add_component!(network, "damper",
        RotationalDamperAB(; damping_N_m_s_rad=0.05, initial_relative_angle_rad=0), "n1", "ground")
    add_component!(network, "wrapped_motion",
        RotationalMotionSensorAB(; reference=:absolute, wrap_angle=true, wrap_lower_rad=-π), "n1")
    if unwrapped_sensor
        add_component!(network, "unwrapped_motion", RotationalMotionSensorAB(; reference=:absolute, velocity=false), "n1")
    end
    return network
end

"""
    build_ab_rotational_system(name; reverse_order=false, interface_port=:B, unwrapped_sensor=false)

057a의 회전망 A1, A2 또는 A3에 S(t) = A sin(2πνt + φ) + b 입력을 연결한다.
A1의 부품 순서, A2의 인터페이스 방향, A3의 감싸지 않은 각도 [rad] 출력을 바꿔 검사할 수 있다.
"""
function build_ab_rotational_system(name; reverse_order=false, interface_port=:B, unwrapped_sensor=false)
    system = BlockSystem()
    if name == "A1"
        network = build_ab_a1_network(; reverse_order)
        add_block!(system, "u1", SineWave(; amplitude=0.5, frequency_Hz=0.5))
        add_block!(system, "u2", SineWave(; amplitude=0.2, bias=0.05, frequency_Hz=0.3, phase_rad=0.5))
    elseif name == "A2"
        network = build_ab_a2_network(interface_port)
        add_block!(system, "u1", SineWave(; amplitude=2, frequency_Hz=0.25))
        add_block!(system, "u2", SineWave(; amplitude=0.5, frequency_Hz=0.4, phase_rad=π / 2))
    elseif name == "A3"
        network = build_ab_a3_network(unwrapped_sensor)
        add_block!(system, "u1", SineWave(; amplitude=0.3, bias=0.4, frequency_Hz=0.2))
    else
        throw(ArgumentError("unknown AB rotational model $name"))
    end
    add_block!(system, "net", NetworkBlock(network))
    if name == "A1" && reverse_order
        connect!(system, ("u1", 1), ("net", 2))
        connect!(system, ("u2", 1), ("net", 1))
    else
        connect!(system, ("u1", 1), ("net", 1))
        if name != "A3"
            connect!(system, ("u2", 1), ("net", 2))
        end
    end
    return system
end

"""
    ab_rotational_reference(name; simscape=false)

기준 CSV에서 기록 시각 t [s]와 센서 출력 y(t) [rad/s, rad 또는 N·m]를 읽는다.
출력 행렬의 행은 CSV의 센서 열, 열은 기록 시각이다. simscape가 true이면 Simscape 기록을 읽는다.
"""
function ab_rotational_reference(name; simscape=false)
    prefix = simscape ? "simscape_ab_rotational" : "ab_rotational_reference"
    header, rows... = readlines(joinpath(@__DIR__, "data", "$(prefix)_$name.csv"))
    records = Matrix{Float64}(undef, length(split(header, ',')), length(rows))
    for (i, row) in enumerate(rows)
        records[:, i] = parse.(Float64, split(row, ','))
    end
    return (times_s=records[1, :], outputs=records[2:end, :])
end

"""
    ab_rotational_output_matrix(result, name; reverse_order=false)

망 출력 y(t)의 행을 A1~A3의 기준 CSV 센서 열과 같은 순서로 정렬한다.
각 행은 센서에 따라 각속도 [rad/s], 각도 [rad] 또는 토크 [N·m]다.
"""
function ab_rotational_output_matrix(result, name; reverse_order=false)
    outputs = result.outputs["net"]
    if name == "A3"
        return outputs[[1, 2], :]
    end
    # A1과 A2에서 토크 센서를 먼저 추가했지만 기준 기록의 토크는 세 번째다.
    if reverse_order
        return outputs[[2, 3, 4, 1], :]
    end
    return outputs[[2, 3, 1, 4], :]
end

"""
    ab_rotational_relative_error(outputs, reference)

센서별 상대 오차 maxᵢ |yⱼᵢ − y_ref,ⱼᵢ| / maxᵢ |y_ref,ⱼᵢ| 가운데 최대값을 반환한다.
"""
function ab_rotational_relative_error(outputs, reference)
    worst = 0.0
    for (output, expected) in zip(eachrow(outputs), eachrow(reference))
        scale = maximum(abs, expected)
        error = maximum(abs, output .- expected)
        worst = max(worst, error / scale)
    end
    return worst
end

end
