# Wheel and Axle (AB-PB) 시험 모델 W1, W2의 시스템과 비교 기준을 제공한다.
module WheelAxleABPBFixtures

using NuriNetwork
using NuriSystem: BlockSystem, SineWave, add_block!, connect!

export WHEEL_AXLE_AB_PB_MODELS, WHEEL_AXLE_AB_PB_STEPS, WHEEL_AXLE_AB_PB_INPUTS, WHEEL_AXLE_AB_PB_REFERENCE_LIMITS,
    WHEEL_AXLE_AB_PB_SIMSCAPE_LIMITS, build_wheel_axle_ab_pb_network, build_wheel_axle_ab_pb_system,
    wheel_axle_ab_pb_end_s, wheel_axle_ab_pb_reference, wheel_axle_ab_pb_relative_error

const WHEEL_AXLE_AB_PB_MODELS = ("W1", "W2")
const WHEEL_AXLE_AB_PB_STEPS = 200

# 입력 토크 τ(t) = A sin(2πνt + φ) + b [N·m]의 (A, b, ν [Hz], φ [rad])와 끝 시각 [s].
const WHEEL_AXLE_AB_PB_INPUTS = (
    W1=(amplitude=0.5, bias=1.2, frequency_Hz=0.5, phase_rad=0.0, t_end_s=3.0),
    W2=(amplitude=0.2, bias=0.0, frequency_Hz=1.5, phase_rad=0.4, t_end_s=2.0),
)

# 열은 DOPRI5, BDF, NDF 순이다. 각 열은 rtol 1e-6, 1e-8, 1e-10의 한계다.
# 독립 기준해는 wheel_axle_ab_pb_reference.m의 행렬 지수 해다.
# 한계는 검수 에이전트 측정값 (2026-12-14)의 4배를 유효 숫자 1개로 올린 값이다.
const WHEEL_AXLE_AB_PB_REFERENCE_LIMITS = (
    W1=((1e-6, 7e-9, 5e-11), (2e-5, 4e-7, 8e-9), (2e-5, 4e-7, 8e-9)),
    W2=((2e-5, 2e-7, 2e-9), (3e-4, 5e-6, 9e-8), (3e-4, 5e-6, 9e-8)),
)
# rtol 1e-10에서 simscape_wheel_axle_ab_pb.m의 ode15s 결과와 비교하는 한계다.
const WHEEL_AXLE_AB_PB_SIMSCAPE_LIMITS = (W1=7e-9, W2=9e-8)

function wheel_axle_ab_pb_network_w1()
    network = PhysicalNetwork()
    add_component!(network, "torque", TorqueActuatorAB(), "ground", "r1")
    add_component!(network, "inertia", InertiaAB(; inertia_kg_m2=0.02), "r1", "r9")
    add_component!(network, "wheel", WheelAndAxleABPB(; radius_m=0.05, orientation=:positive), "r1", "r2", "t1")
    add_component!(network, "rotational_damper", RotationalDamperAB(; damping_N_m_s_rad=0.01), "r2", "ground")
    add_component!(network, "motion", RotationalMotionSensorAB(; reference=:absolute), "r1")
    add_component!(network, "force", ForceSensorPB(), "t1", "t2")
    add_component!(network, "mass", MassPB(; mass_kg=2), "t2")
    properties = MechanicalTranslationalPropertiesPB(; gravity_m_s2=9.81, incline_rad=π / 2)
    add_component!(network, "properties", properties, "t2")
    add_component!(network, "translational_damper", TranslationalDamperPB(; damping_N_s_m=5), "ground", "t2")
    add_component!(network, "load_motion", TranslationalMotionSensorPB(; reference=:absolute, position=false), "t2")
    return network
end

function wheel_axle_ab_pb_network_w2()
    network = PhysicalNetwork()
    add_component!(network, "torque", TorqueActuatorAB(), "ground", "r2")
    add_component!(network, "inertia", InertiaAB(; inertia_kg_m2=0.005), "r2", "r9")
    add_component!(network, "wheel", WheelAndAxleABPB(; radius_m=0.1, orientation=:negative), "r1", "r2", "t1")
    rotational_spring = RotationalSpringAB(; stiffness_N_m_rad=2, unloaded_relative_angle_rad=0,
        initial_relative_angle_rad=0.1)
    add_component!(network, "rotational_spring", rotational_spring, "ground", "r1")
    add_component!(network, "mass", MassPB(; mass_kg=0.5), "t1")
    translational_spring = TranslationalSpringPB(; stiffness_N_m=200, rest_length_m=0.05, initial_length_m=0.08)
    add_component!(network, "translational_spring", translational_spring, "ground", "t1")
    add_component!(network, "translational_damper", TranslationalDamperPB(; damping_N_s_m=1), "ground", "t1")
    add_component!(network, "motion", RotationalMotionSensorAB(; reference=:absolute, velocity=false), "r1")
    add_component!(network, "load_motion", TranslationalMotionSensorPB(; reference=:absolute), "t1")
    return network
end

"""
    build_wheel_axle_ab_pb_network(name)

W1, W2의 물리망을 만든다. 망 출력의 행 순서는 CSV 열 순서와 같다.
"""
function build_wheel_axle_ab_pb_network(name)
    if name == "W1"
        return wheel_axle_ab_pb_network_w1()
    elseif name == "W2"
        return wheel_axle_ab_pb_network_w2()
    end
    throw(ArgumentError("unknown wheel and axle model $name"))
end

"""
    build_wheel_axle_ab_pb_system(name)

물리망의 토크 구동기에 τ(t) = A sin(2πνt + φ) + b [N·m] 입력을 연결한다.
"""
function build_wheel_axle_ab_pb_system(name)
    input = getproperty(WHEEL_AXLE_AB_PB_INPUTS, Symbol(name))
    system = BlockSystem()
    source = SineWave(; amplitude=input.amplitude, bias=input.bias, frequency_Hz=input.frequency_Hz,
        phase_rad=input.phase_rad)
    add_block!(system, "u1", source)
    add_block!(system, "net", NetworkBlock(build_wheel_axle_ab_pb_network(name)))
    connect!(system, ("u1", 1), ("net", 1))
    return system
end

"""
    wheel_axle_ab_pb_end_s(name)

모델의 끝 시각 [s].
"""
wheel_axle_ab_pb_end_s(name) = getproperty(WHEEL_AXLE_AB_PB_INPUTS, Symbol(name)).t_end_s

"""
    wheel_axle_ab_pb_reference(name; simscape=false)

CSV에서 기록 시각 t [s]와 y(t)를 읽는다. 출력 행렬의 행은 CSV의 센서 열이고, 열은 기록 시각이다.
simscape가 true이면 Simscape 기록을 읽는다.
"""
function wheel_axle_ab_pb_reference(name; simscape=false)
    prefix = simscape ? "simscape_wheel_axle_ab_pb" : "wheel_axle_ab_pb_reference"
    header, rows... = readlines(joinpath(@__DIR__, "data", "$(prefix)_$name.csv"))
    records = Matrix{Float64}(undef, length(split(header, ',')), length(rows))
    for (i, row) in enumerate(rows)
        records[:, i] = parse.(Float64, split(row, ','))
    end
    return (times_s=records[1, :], outputs=records[2:end, :])
end

"""
    wheel_axle_ab_pb_relative_error(outputs, reference)

센서마다 maxᵢ |yᵢ − y_ref,ᵢ| / maxᵢ |y_ref,ᵢ|를 계산한 뒤 가장 큰 값을 반환한다.
"""
function wheel_axle_ab_pb_relative_error(outputs, reference)
    worst = 0.0
    for (output, expected) in zip(eachrow(outputs), eachrow(reference))
        scale = maximum(abs, expected)
        error = maximum(abs, output .- expected)
        worst = max(worst, error / scale)
    end
    return worst
end

end
