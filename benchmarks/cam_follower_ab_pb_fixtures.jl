# Cam and Follower (AB-PB) 시험 모델 C1, C2의 시스템과 비교 기준을 제공한다.
module CamFollowerABPBFixtures

using NuriNetwork
using NuriSystem: BlockSystem, SineWave, add_block!, connect!

export CAM_FOLLOWER_AB_PB_MODELS, CAM_FOLLOWER_AB_PB_STEPS, CAM_FOLLOWER_AB_PB_INPUTS, CAM_FOLLOWER_AB_PB_REFERENCE_LIMITS,
    CAM_FOLLOWER_AB_PB_SIMSCAPE_LIMITS, CAM_FOLLOWER_C2_ANGLES_RAD, CAM_FOLLOWER_C2_LENGTHS_M,
    build_cam_follower_ab_pb_network, build_cam_follower_ab_pb_system, cam_follower_ab_pb_end_s,
    cam_follower_ab_pb_reference, cam_follower_ab_pb_relative_error

const CAM_FOLLOWER_AB_PB_MODELS = ("C1", "C2")
const CAM_FOLLOWER_AB_PB_STEPS = 200

# 축 각속도 입력 ω(t) = A sin(2πνt + φ) + b [rad/s]의 (A, b, ν [Hz], φ [rad]), 시작 각 θ0 [rad], 끝 시각 [s].
const CAM_FOLLOWER_AB_PB_INPUTS = (
    C1=(amplitude=2.0, bias=3.0, frequency_Hz=0.5, phase_rad=0.0, initial_angle_rad=0.0, t_end_s=4.0),
    C2=(amplitude=1.5, bias=-2.0, frequency_Hz=0.8, phase_rad=0.3, initial_angle_rad=0.4, t_end_s=3.0),
)

# C2의 고르지 않은 표: L(θ) = 0.1 + 0.03 cos θ + 0.01 sin 2θ, 편심 0.01 m.
const CAM_FOLLOWER_C2_ANGLES_RAD = [0.0, 0.9, 1.5, 2.4, 3.0, 3.9, 4.6, 5.2, 5.9]
const CAM_FOLLOWER_C2_LENGTHS_M = 0.1 .+ 0.03 .* cos.(CAM_FOLLOWER_C2_ANGLES_RAD) .+ 0.01 .* sin.(2 .* CAM_FOLLOWER_C2_ANGLES_RAD)

# 열은 DOPRI5, BDF, NDF 순이다. 각 열은 rtol 1e-6, 1e-8, 1e-10의 한계다.
# 독립 기준해는 cam_follower_ab_pb_reference.m의 ode89 해다 (MATLAB makima, RelTol 1e-13).
# 한계는 검수 에이전트 측정값 (2026-12-14)의 4배를 유효 숫자 1개로 올린 값이다.
# C2 DOPRI5 rtol 1e-10 (1.4e-8)은 rtol 1e-11 (3.6e-10)보다 40배 크다. 표 매듭 (보간의 2계 미분 불연속)을 지나는 스텝 때문으로 본다.
# rtol 1e-12, 1e-13에서 7.5e-11, 5.9e-12로 기준해에 수렴한다 (문제 기록 057f).
const CAM_FOLLOWER_AB_PB_REFERENCE_LIMITS = (
    C1=((2e-5, 2e-7, 5e-9), (2e-4, 2e-6, 5e-8), (2e-4, 2e-6, 5e-8)),
    C2=((1e-4, 2e-6, 6e-8), (8e-5, 2e-6, 5e-8), (7e-5, 2e-6, 5e-8)),
)
# rtol 1e-10에서 simscape_cam_follower_ab_pb.m의 ode15s 결과와 비교하는 한계다.
# 축 회전을 속도 원천으로 정하므로 Simscape 캠 토크의 부호가 비교한 운동과 힘에 영향을 주지 않는다.
const CAM_FOLLOWER_AB_PB_SIMSCAPE_LIMITS = (C1=2e-7, C2=6e-8)

function cam_follower_ab_pb_network_c1()
    input = CAM_FOLLOWER_AB_PB_INPUTS.C1
    network = PhysicalNetwork()
    add_component!(network, "velocity", AngularVelocityActuatorAB(), "ground", "r1")
    add_component!(network, "initial_angle", InitialRelativeAngleAB(; relative_angle_rad=input.initial_angle_rad), "ground", "r1")
    add_component!(network, "cam", CamAndFollowerABPB(), "r1", "r9", "ground", "t1")
    follower_spring = TranslationalSpringPB(; stiffness_N_m=200, rest_length_m=0.05, initial_length_m=0.05)
    add_component!(network, "follower_spring", follower_spring, "t1", "t2")
    add_component!(network, "mass", MassPB(; mass_kg=0.2), "t2")
    add_component!(network, "return_spring", TranslationalSpringPB(; stiffness_N_m=100, rest_length_m=0.2), "ground", "t2")
    add_component!(network, "damper", TranslationalDamperPB(; damping_N_s_m=0.5), "ground", "t2")
    add_component!(network, "follower_motion", TranslationalMotionSensorPB(; reference=:absolute, velocity=false), "t1")
    add_component!(network, "mass_motion", TranslationalMotionSensorPB(; reference=:absolute), "t2")
    return network
end

function cam_follower_ab_pb_network_c2()
    input = CAM_FOLLOWER_AB_PB_INPUTS.C2
    network = PhysicalNetwork()
    add_component!(network, "velocity", AngularVelocityActuatorAB(), "ground", "r1")
    add_component!(network, "initial_angle", InitialRelativeAngleAB(; relative_angle_rad=input.initial_angle_rad), "ground", "r1")
    cam = CamAndFollowerABPB(; angles_rad=CAM_FOLLOWER_C2_ANGLES_RAD, lengths_m=CAM_FOLLOWER_C2_LENGTHS_M, eccentricity_m=0.01)
    add_component!(network, "cam", cam, "r9", "r1", "ground", "t1")
    add_component!(network, "follower_position", TranslationalMotionSensorPB(; reference=:absolute, velocity=false), "t1")
    add_component!(network, "force", ForceSensorPB(), "t1", "t2")
    add_component!(network, "spring", TranslationalSpringPB(; stiffness_N_m=50, rest_length_m=0.08), "ground", "t2")
    add_component!(network, "damper", TranslationalDamperPB(; damping_N_s_m=2), "ground", "t2")
    add_component!(network, "follower_velocity", TranslationalMotionSensorPB(; reference=:absolute, position=false), "t1")
    add_component!(network, "axle_angle", RotationalMotionSensorAB(; reference=:absolute, velocity=false), "r1")
    return network
end

"""
    build_cam_follower_ab_pb_network(name)

C1, C2의 물리망을 만든다. 망 출력의 행 순서는 CSV 열 순서와 같다.
"""
function build_cam_follower_ab_pb_network(name)
    if name == "C1"
        return cam_follower_ab_pb_network_c1()
    elseif name == "C2"
        return cam_follower_ab_pb_network_c2()
    end
    throw(ArgumentError("unknown cam model $name"))
end

"""
    build_cam_follower_ab_pb_system(name)

물리망의 각속도 구동기에 ω(t) = A sin(2πνt + φ) + b [rad/s] 입력을 연결한다.
"""
function build_cam_follower_ab_pb_system(name)
    input = getproperty(CAM_FOLLOWER_AB_PB_INPUTS, Symbol(name))
    system = BlockSystem()
    source = SineWave(; amplitude=input.amplitude, bias=input.bias, frequency_Hz=input.frequency_Hz,
        phase_rad=input.phase_rad)
    add_block!(system, "u1", source)
    add_block!(system, "net", NetworkBlock(build_cam_follower_ab_pb_network(name)))
    connect!(system, ("u1", 1), ("net", 1))
    return system
end

"""
    cam_follower_ab_pb_end_s(name)

모델의 끝 시각 [s].
"""
cam_follower_ab_pb_end_s(name) = getproperty(CAM_FOLLOWER_AB_PB_INPUTS, Symbol(name)).t_end_s

"""
    cam_follower_ab_pb_reference(name; simscape=false)

CSV에서 기록 시각 t [s]와 y(t)를 읽는다. 출력 행렬의 행은 CSV의 센서 열이고, 열은 기록 시각이다.
simscape가 true이면 Simscape 기록을 읽는다.
"""
function cam_follower_ab_pb_reference(name; simscape=false)
    prefix = simscape ? "simscape_cam_follower_ab_pb" : "cam_follower_ab_pb_reference"
    header, rows... = readlines(joinpath(@__DIR__, "data", "$(prefix)_$name.csv"))
    records = Matrix{Float64}(undef, length(split(header, ',')), length(rows))
    for (i, row) in enumerate(rows)
        records[:, i] = parse.(Float64, split(row, ','))
    end
    return (times_s=records[1, :], outputs=records[2:end, :])
end

"""
    cam_follower_ab_pb_relative_error(outputs, reference)

센서마다 maxᵢ |yᵢ − y_ref,ᵢ| / maxᵢ |y_ref,ᵢ|를 계산한 뒤 가장 큰 값을 반환한다.
"""
function cam_follower_ab_pb_relative_error(outputs, reference)
    worst = 0.0
    for (output, expected) in zip(eachrow(outputs), eachrow(reference))
        scale = maximum(abs, expected)
        error = maximum(abs, output .- expected)
        worst = max(worst, error / scale)
    end
    return worst
end

end
