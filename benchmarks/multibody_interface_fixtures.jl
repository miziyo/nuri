# 작업 060b의 시험 모델 MI1, MI2: 수레-진자 기구 (직선 관절, 회전 관절)와 1D 기계 회로망을 인터페이스로 잇는다.
module MultibodyInterfaceFixtures

using NuriMultibody
using NuriNetwork
using NuriSystem: BlockSystem, add_block!, connect!, SineWave

export build_multibody_interface_system, multibody_interface_outputs, multibody_interface_record,
       multibody_interface_error, MULTIBODY_INTERFACE_LIMITS, MULTIBODY_INTERFACE_SIMSCAPE_LIMIT,
       MULTIBODY_INTERFACE_END_S, MULTIBODY_INTERFACE_STEPS

const MULTIBODY_INTERFACE_END_S = 4.0
const MULTIBODY_INTERFACE_STEPS = 200
const FILTER_S = 1e-3
# 독립 기준해와의 한계: 행은 DOPRI5, BDF, NDF, 열은 rtol 1e-6, 1e-8, 1e-10. 측정값의 4배를 유효 숫자 1개로 올렸다.
const MULTIBODY_INTERFACE_LIMITS = (
    MI1=((7e-6, 6e-8, 6e-10), (4e-5, 9e-7, 3e-8), (4e-5, 9e-7, 3e-8)),
    MI2=((2e-3, 2e-5, 7e-8), (3e-5, 9e-7, 2e-8), (3e-4, 9e-7, 8e-9)),
)
# Simscape 기록 (ode15s RelTol 1e-10)과의 한계. 기록은 기준해와 5.0e-9 (MI1), 2.6e-9 (MI2) 다르다.
const MULTIBODY_INTERFACE_SIMSCAPE_LIMIT = 1e-7
const CART_VELOCITY_M_S = 0.4
const PENDULUM_RATE_RAD_S = 1.5

"""
    cart_pendulum() -> MultibodyMechanism

World x축을 따라 가는 수레 (4 kg)와 수레에 매단 막대 (1 m × 0.1 m × 0.05 m, 2 kg) 진자다. 중력은 −y다.
직선 관절은 B의 z축을 따르므로 z를 World x로 돌리고, 관절 뒤에 되돌린다. 진자 각 0은 +x 방향이다.
두 관절 모두 힘·토크 입력을 받는다.
"""
function cart_pendulum()
    mechanism = Mechanism(; gravity_m_s2=[0.0, -9.80665, 0.0])
    y_axis = [0.0, 1.0, 0.0]
    rail = rigid_transform!(mechanism, world_frame(mechanism); rotation=axis_angle_rotation(y_axis, π / 2))
    slide = prismatic!(mechanism, rail; name="slide", position0_m=0.1, velocity0_m_s=CART_VELOCITY_M_S, force_input=true)
    cart = rigid_transform!(mechanism, slide; rotation=axis_angle_rotation(y_axis, -π / 2))
    add_solid!(mechanism, cart, Solid(Brick([0.4, 0.2, 0.2]); mass_kg=4.0, name="cart"))
    pin = revolute!(mechanism, cart; name="pin", angle0_rad=-0.8, rate0_rad_s=PENDULUM_RATE_RAD_S, torque_input=true)
    center = rigid_transform!(mechanism, pin; translation_m=[0.5, 0.0, 0.0])
    add_solid!(mechanism, center, Solid(Brick([1.0, 0.1, 0.05]); mass_kg=2.0, name="rod"))
    return MultibodyMechanism(mechanism)
end

"""
    interface_network(name) -> PhysicalNetwork

- MI1: 인터페이스 R — 스프링·감쇠기 — 질량 (관성) — 힘 (토크) 원천. 속도를 거르지 않는다.
- MI2: 인터페이스 R에 질량 (관성), 감쇠기, 힘 (토크) 원천을 바로 잇는다. 속도를 1e-3 s로 거른다.
입력: v, w, 힘 원천, 토크 원천. 출력: f, t, 질량 속도와 위치, 관성 각속도와 각.
"""
function interface_network(name)
    network = PhysicalNetwork()
    if name == "MI1"
        add_component!(network, "joint_v", TranslationalMultibodyInterface(), "rt", "ground")
        add_component!(network, "joint_w", RotationalMultibodyInterface(), "rr", "ground")
        add_component!(network, "kt", TranslationalSpring(; stiffness_N_m=300.0), "m", "rt")
        add_component!(network, "dt", TranslationalDamper(; damping_N_s_m=5.0), "m", "rt")
        add_component!(network, "kr", RotationalSpring(; stiffness_N_m_rad=40.0), "j", "rr")
        add_component!(network, "dr", RotationalDamper(; damping_N_m_s_rad=0.5), "j", "rr")
        add_component!(network, "mass", Mass(; mass_kg=1.5), "m")
        add_component!(network, "inertia", Inertia(; inertia_kg_m2=0.3), "j")
    else
        add_component!(network, "joint_v", TranslationalMultibodyInterface(; velocity_filter_s=FILTER_S,
            initial_velocity_m_s=CART_VELOCITY_M_S), "m", "ground")
        add_component!(network, "joint_w", RotationalMultibodyInterface(; velocity_filter_s=FILTER_S,
            initial_velocity_rad_s=PENDULUM_RATE_RAD_S), "j", "ground")
        add_component!(network, "dt", TranslationalDamper(; damping_N_s_m=5.0), "m", "ground")
        add_component!(network, "dr", RotationalDamper(; damping_N_m_s_rad=0.5), "j", "ground")
        add_component!(network, "mass", Mass(; mass_kg=1.5, initial_velocity_m_s=CART_VELOCITY_M_S), "m")
        add_component!(network, "inertia", Inertia(; inertia_kg_m2=0.3, initial_velocity_rad_s=PENDULUM_RATE_RAD_S), "j")
    end
    add_component!(network, "force", ControlledForceSource(), "m", "ground")
    add_component!(network, "torque", ControlledTorqueSource(), "j", "ground")
    add_component!(network, "mass_motion", TranslationalMotionSensor(), "m", "ground")
    add_component!(network, "inertia_motion", RotationalMotionSensor(), "j", "ground")
    return network
end

function build_multibody_interface_system(name)
    system = BlockSystem()
    add_block!(system, "force", SineWave(; amplitude=20.0, angular_frequency_rad_s=5.0))
    add_block!(system, "torque", SineWave(; amplitude=6.0, angular_frequency_rad_s=3.0, phase_rad=0.5))
    add_block!(system, "mechanism", cart_pendulum())
    add_block!(system, "net", NetworkBlock(interface_network(name)))
    # 기구 출력: 위치 (x, q), 속도 (v, w), 구속 잔차.
    connect!(system, ("mechanism", 3), ("net", 1))
    connect!(system, ("mechanism", 4), ("net", 2))
    connect!(system, ("force", 1), ("net", 3))
    connect!(system, ("torque", 1), ("net", 4))
    connect!(system, ("net", 1), ("mechanism", 1))
    connect!(system, ("net", 2), ("mechanism", 2))
    return system
end

"""
    multibody_interface_outputs(result) -> Matrix

기록 열 순서 (x, q, v, w, f, t, 질량 속도, 관성 각속도)로 출력을 모은다.
"""
function multibody_interface_outputs(result)
    mechanism = result.outputs["mechanism"]
    network = result.outputs["net"]
    return vcat(mechanism[1:4, :], network[[1, 2, 3, 5], :])
end

"""
    multibody_interface_record(name; simscape=true) -> Matrix

Simscape 기록 또는 독립 기준해 (행: 출력, 열: 시각)를 읽는다.
"""
function multibody_interface_record(name; simscape=true)
    prefix = simscape ? "simscape_multibody_interface" : "multibody_interface_reference"
    lines = readlines(joinpath(@__DIR__, "data", "$(prefix)_$(name).csv"))
    rows = [parse.(Float64, split(line, ',')) for line in lines[2:end]]
    return reduce(hcat, rows)[2:end, :]
end

"""
    multibody_interface_error(outputs, record) -> Float64

출력마다 최대 절대 차이를 기록의 최대 크기로 나눈 값의 최댓값이다.
"""
function multibody_interface_error(outputs, record)
    largest = 0.0
    for row in axes(record, 1)
        scale = maximum(abs, view(record, row, :))
        difference = maximum(abs, view(outputs, row, :) .- view(record, row, :))
        largest = max(largest, difference / scale)
    end
    return largest
end

end
