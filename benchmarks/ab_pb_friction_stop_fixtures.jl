# 057c 마찰·정지 시험 모델을 조립하고 기존 기준해와 Simscape 결과를 읽는다.
module ABPBFrictionStopFixtures

using NuriNetwork
using NuriSystem

include("friction_stop_fixtures.jl")
using .FrictionStopFixtures: read_friction_stop_csv, friction_stop_relative_error

export AB_PB_FRICTION_STOP_CASES, AB_PB_FRICTION_STOP_STEPS, build_ab_pb_friction_stop_system,
       ab_pb_friction_stop_end_s, ab_pb_friction_stop_reference, ab_pb_friction_stop_simscape,
       ab_pb_friction_stop_relative_error

const AB_PB_FRICTION_STOP_STEPS = 100
const DATA_PATH = joinpath(@__DIR__, "data")

# 057c의 B1 기준해 한계는 DOPRI5, BDF, NDF 순이다. 각 튜플은 rtol 1e-6, 1e-8, 1e-10 순이다.
const F1_LIMITS = ((2e-6, 2e-8, 2e-10), (5e-6, 4e-8, 7e-10), (7e-6, 5e-8, 2e-9))
const F2_LIMITS = ((5e-6, 3e-7, 2e-9), (2e-5, 5e-7, 9e-9), (2e-5, 6e-7, 8e-9))
# 모델별 B1 한계, B2 Simscape 차이 한계, B3 사건 수다.
const AB_PB_FRICTION_STOP_CASES = (
    ("F1", F1_LIMITS, 2e-9, 0),
    ("F1b", F1_LIMITS, 2e-9, 0),
    ("F1c", F1_LIMITS, 2e-9, 0),
    ("F2", F2_LIMITS, 8e-9, 0),
    ("F2b", F2_LIMITS, 8e-9, 0),
    ("H1", ((1e-4, 9e-7, 2e-8), (4e-4, 9e-6, 3e-7), (2e-4, 8e-6, 2e-7)), 4e-7, 15),
    ("H2", ((2e-3, 2e-5, 2e-7), (2e-2, 4e-4, 1e-5), (2e-2, 4e-4, 9e-6)), 2e-5, 43),
    ("H3", ((9e-6, 3e-7, 4e-9), (6e-5, 1e-6, 2e-8), (5e-5, 9e-7, 3e-8)), 5e-8, 21),
    ("I1", ((7e-7, 2e-8, 6e-10), (5e-4, 5e-6, 6e-8), (3e-4, 6e-6, 6e-8)), 2e-7, 22),
)

"""
    ab_pb_friction_stop_end_s(name)

v = dx/dt를 100개 간격으로 기록할 때 모델의 종료 시각 [s]을 반환한다.
"""
function ab_pb_friction_stop_end_s(name)
    if name == "H1"
        return 1.0
    elseif name == "H2"
        return 2.0
    elseif name == "I1"
        return 6.0
    end
    return 4.0
end

function add_pb_friction_model!(network, name, properties, external_normal_force_N)
    add_component!(network, "sensor", TranslationalMotionSensorPB(; reference=:absolute), "n1")
    coefficients = (breakaway_coefficient=0.5, breakaway_velocity_m_s=0.1,
        coulomb_coefficient=0.4, viscous_coefficient_N_s_m=100.0)
    if name == "F1"
        body = MassWithFrictionPB(; external_normal_force_N, coefficients...)
        add_component!(network, "mass", body, "n1")
    elseif name == "F1b"
        normal_force_N = 50.0
        if properties !== nothing
            normal_force_N = external_normal_force_N + properties.gravity_m_s2 * abs(cos(properties.incline_rad))
        end
        add_component!(network, "mass", MassPB(), "n1")
        friction = TranslationalFrictionPB(; normal_force_N, coefficients...)
        add_component!(network, "friction", friction, "ground", "n1")
    else
        body = MassWithLengthFrictionPB(; length_m=0.05, external_normal_force_N, coefficients...)
        add_component!(network, "mass", body, "n1", "n2")
    end
    spring = TranslationalSpringPB(; stiffness_N_m=20.0, rest_length_m=0.0, initial_length_m=0.0)
    add_component!(network, "spring", spring, "ground", "n1")
    add_component!(network, "force", ExternalForceSourcePB(), "n1")
    if properties !== nothing
        add_component!(network, "properties", properties, "n1")
    end
    return SineWave(; amplitude=30.0, frequency_Hz=0.5)
end

function add_ab_friction_model!(network, name)
    add_component!(network, "sensor", RotationalMotionSensorAB(; reference=:absolute), "n1")
    friction_parameters = (normal_force_N=1.0, radius_m=0.1, breakaway_coefficient=0.5,
        breakaway_velocity_rad_s=0.1, coulomb_coefficient=0.4, viscous_coefficient_N_m_s_rad=0.001)
    if name == "F2"
        add_component!(network, "inertia", InertiaWithFrictionAB(; friction_parameters...), "n1", "n2")
    else
        add_component!(network, "inertia", InertiaAB(), "n1", "n2")
        add_component!(network, "friction", RotationalFrictionAB(; friction_parameters...), "ground", "n1")
    end
    spring = RotationalSpringAB(; stiffness_N_m_rad=0.05, initial_relative_angle_rad=0.0)
    add_component!(network, "spring", spring, "ground", "n1")
    add_component!(network, "torque", ExternalTorqueSourceAB(), "n1")
    return SineWave(; amplitude=0.06, frequency_Hz=0.5)
end

function add_pb_stop_model!(network, name)
    initial_velocity_m_s = name == "H1" ? 1.0 : 0.0
    add_component!(network, "sensor", TranslationalMotionSensorPB(; reference=:absolute), "n1")
    add_component!(network, "mass", MassPB(; initial_velocity_m_s), "n1")

    # 간격은 위쪽에서 0.1 − x, 아래쪽에서 x + 0.1 [m]이다.
    if name == "H1"
        stop = TranslationalHardStopPB(; initial_length_m=0.1)
    elseif name == "H3"
        stop = TranslationalHardStopPB(; model=:full_damped, stiffness_N_m=1e4,
            damping_N_s_m=50.0, initial_length_m=0.1)
    else
        stop = TranslationalHardStopPB(; model=:impact, initial_length_m=0.1)
    end
    spacer = TranslationalSpacerPB(; length_m=0.1)
    add_component!(network, "upper_spacer", spacer, "ground", "w_up")
    add_component!(network, "upper_stop", stop, "n1", "w_up")
    add_component!(network, "lower_spacer", spacer, "w_lo", "ground")
    add_component!(network, "lower_stop", stop, "w_lo", "n1")
    if name == "H1"
        return nothing
    elseif name == "H3"
        add_component!(network, "damper", TranslationalDamperPB(; damping_N_s_m=1.0), "ground", "n1")
        add_component!(network, "force", ExternalForceSourcePB(), "n1")
        return SineWave(; amplitude=15.0, frequency_Hz=0.5)
    end
    add_component!(network, "force", ExternalForceSourcePB(), "n1")
    return SineWave(; amplitude=2.0, frequency_Hz=1 / 16, phase_rad=π / 2)
end

function add_ab_stop_model!(network)
    add_component!(network, "sensor", RotationalMotionSensorAB(; reference=:absolute), "n1")
    add_component!(network, "inertia", InertiaAB(; initial_velocity_rad_s=2.0), "n1", "i2")

    # 간격은 위쪽에서 0.1 − θ, 아래쪽에서 θ + 0.1 [rad]이다.
    stop = RotationalHardStopAB(; model=:full_undamped, stiffness_N_m_rad=100.0,
        damping_N_m_s_rad=0.01, initial_angle_rad=0.1)
    spacer = RotationalSpacerAB(; relative_angle_rad=0.1)
    add_component!(network, "upper_spacer", spacer, "ground", "w_up")
    add_component!(network, "upper_stop", stop, "n1", "w_up")
    add_component!(network, "lower_spacer", spacer, "w_lo", "ground")
    add_component!(network, "lower_stop", stop, "w_lo", "n1")
    add_component!(network, "torque", ExternalTorqueSourceAB(), "n1")
    return SineWave(; amplitude=0.02, frequency_Hz=1.0)
end

"""
    build_ab_pb_friction_stop_system(name; properties=nothing, external_normal_force_N=50.0 - 9.81)

마찰 또는 한쪽 정지면 힘을 받는 질량 m dv/dt = Σf [N] 또는 관성 J dω/dt = Στ [N·m]을
시험 망으로 만든다. 절점 n1의 속도와 변위는 절대 운동 센서에서 기록한다.
"""
function build_ab_pb_friction_stop_system(name; properties=nothing, external_normal_force_N=50.0 - 9.81)
    network = PhysicalNetwork()
    if name in ("F1", "F1b", "F1c")
        source = add_pb_friction_model!(network, name, properties, external_normal_force_N)
    elseif name in ("F2", "F2b")
        source = add_ab_friction_model!(network, name)
    elseif name in ("H1", "H3", "I1")
        source = add_pb_stop_model!(network, name)
    elseif name == "H2"
        source = add_ab_stop_model!(network)
    else
        throw(ArgumentError("unknown AB/PB friction or hard stop model: $name"))
    end
    system = BlockSystem()
    if source !== nothing
        add_block!(system, "src", source)
    end
    add_block!(system, "net", NetworkBlock(network))
    if source !== nothing
        connect!(system, ("src", 1), ("net", 1))
    end
    return system
end

"""
    ab_pb_friction_stop_reference(name)

기존 BigFloat RK4 기준해의 v = dx/dt와 x를 2 × 101 행렬로 읽는다.
"""
function ab_pb_friction_stop_reference(name)
    if name == "I1"
        return read_friction_stop_csv(joinpath(DATA_PATH, "impact_reference_I1.csv"))
    end
    reference_name = first(name, 2)
    return read_friction_stop_csv(joinpath(DATA_PATH, "friction_stop_reference_$reference_name.csv"))
end

"""
    ab_pb_friction_stop_simscape(name)

Simscape ode15s의 v = dx/dt와 x를 2 × 101 행렬로 읽는다.
"""
function ab_pb_friction_stop_simscape(name)
    return read_friction_stop_csv(joinpath(DATA_PATH, "simscape_ab_pb_friction_stop_$name.csv"))
end

"""
    ab_pb_friction_stop_relative_error(outputs, reference)

각 출력에서 max|출력 − 기준| / max|기준|을 구하고 가장 큰 값을 반환한다.
"""
ab_pb_friction_stop_relative_error(outputs, reference) = friction_stop_relative_error(outputs, reference)

end
