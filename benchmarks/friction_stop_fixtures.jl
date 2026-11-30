# 시제품과 같은 부품 순서로 F1, F2, H1, H2, H3을 만든다.
module FrictionStopFixtures

using NuriNetwork
using NuriSystem

export FRICTION_STOP_MODELS, FRICTION_STOP_STEPS, friction_stop_end_s, build_friction_stop_system,
       friction_stop_outputs, friction_stop_reference, friction_stop_simscape, friction_stop_relative_error

const FRICTION_STOP_MODELS = ("F1", "F2", "H1", "H2", "H3")
const FRICTION_STOP_STEPS = 100
const FRICTION_STOP_DATA = joinpath(@__DIR__, "data")

"""
    friction_stop_end_s(name)

시험 모델의 100개 기록 간격에 대한 종료 시각 t_end [s]를 돌려준다.
"""
function friction_stop_end_s(name)
    if name == "H1"
        return 1.0
    elseif name == "H2"
        return 2.0
    elseif name == "F1" || name == "F2" || name == "H3"
        return 4.0
    end
    throw(ArgumentError("unknown friction or hard stop model: $name"))
end

"""
    build_friction_stop_system(name)

물체의 운동 방정식 m dv/dt = 원천 − 마찰·접촉·스프링·감쇠 힘 [N]에 해당하는
시험 모델을 만든다. 회전에서는 질량 대신 관성 [kg·m²], 힘 대신 토크 [N·m]를 쓴다.
"""
function build_friction_stop_system(name)
    network = PhysicalNetwork()
    source = nothing
    if name == "F1"
        add_component!(network, "sensor", TranslationalMotionSensor(), "a", "ground")
        add_component!(network, "m", Mass(; mass_kg=1.0), "a")
        add_component!(network, "friction", TranslationalFriction(), "a", "ground")
        add_component!(network, "k", TranslationalSpring(; stiffness_N_m=20.0), "a", "ground")
        add_component!(network, "src", ControlledForceSource(), "a", "ground")
        source = SineWave(; amplitude=30.0, frequency_Hz=0.5)
    elseif name == "F2"
        add_component!(network, "sensor", RotationalMotionSensor(), "a", "ground")
        add_component!(network, "J", Inertia(; inertia_kg_m2=0.01), "a")
        friction = RotationalFriction(; breakaway_torque_N_m=0.05, breakaway_velocity_rad_s=0.1,
            coulomb_torque_N_m=0.04, viscous_coefficient_N_m_s_rad=0.001)
        add_component!(network, "friction", friction, "a", "ground")
        add_component!(network, "k", RotationalSpring(; stiffness_N_m_rad=0.05), "a", "ground")
        add_component!(network, "src", ControlledTorqueSource(), "a", "ground")
        source = SineWave(; amplitude=0.06, frequency_Hz=0.5)
    elseif name == "H1"
        add_component!(network, "sensor", TranslationalMotionSensor(), "a", "ground")
        add_component!(network, "m", Mass(; mass_kg=1.0, initial_velocity_m_s=1.0), "a")
        add_component!(network, "stop", TranslationalHardStop(), "a", "ground")
    elseif name == "H2"
        add_component!(network, "sensor", RotationalMotionSensor(), "a", "ground")
        add_component!(network, "J", Inertia(; inertia_kg_m2=0.01, initial_velocity_rad_s=2.0), "a")
        stop = RotationalHardStop(; model=:full_undamped, upper_stiffness_N_m_rad=100.0,
            lower_stiffness_N_m_rad=100.0, transition_rad=0.0)
        add_component!(network, "stop", stop, "a", "ground")
        add_component!(network, "src", ControlledTorqueSource(), "a", "ground")
        source = SineWave(; amplitude=0.02, frequency_Hz=1.0)
    elseif name == "H3"
        add_component!(network, "sensor", TranslationalMotionSensor(), "a", "ground")
        add_component!(network, "m", Mass(; mass_kg=1.0), "a")
        stop = TranslationalHardStop(; model=:full_damped, upper_stiffness_N_m=1e4, lower_stiffness_N_m=1e4,
            upper_damping_N_s_m=50.0, lower_damping_N_s_m=50.0, transition_m=0.0)
        add_component!(network, "stop", stop, "a", "ground")
        add_component!(network, "d", TranslationalDamper(; damping_N_s_m=1.0), "a", "ground")
        add_component!(network, "src", ControlledForceSource(), "a", "ground")
        source = SineWave(; amplitude=15.0, frequency_Hz=0.5)
    else
        throw(ArgumentError("unknown friction or hard stop model: $name"))
    end
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    if source !== nothing
        add_block!(system, "src", source)
        connect!(system, ("src", 1), ("net", 1))
    end
    return system
end

"""
    friction_stop_outputs(result)

운동 센서의 v = dx/dt [m/s 또는 rad/s]와 x [m 또는 rad]를 행으로 돌려준다.
"""
friction_stop_outputs(result) = result.outputs["net"]

function read_friction_stop_csv(path)
    rows = [parse.(Float64, split(line, ',')) for line in Iterators.drop(eachline(path), 1)]
    return reduce(hcat, [row[2:3] for row in rows])
end

"""
    friction_stop_reference(name)

dx/dt = v에 대한 BigFloat RK4 기준해의 속도와 위치를 2 × 101 행렬로 읽는다.
"""
function friction_stop_reference(name)
    return read_friction_stop_csv(joinpath(FRICTION_STOP_DATA, "friction_stop_reference_$name.csv"))
end

"""
    friction_stop_simscape(name)

dx/dt = v에 대한 Simscape ode15s 결과의 속도와 위치를 2 × 101 행렬로 읽는다.
"""
function friction_stop_simscape(name)
    return read_friction_stop_csv(joinpath(FRICTION_STOP_DATA, "simscape_friction_stop_$name.csv"))
end

"""
    friction_stop_relative_error(outputs, reference)

출력별 max|출력 − 기준| / max|기준|의 최댓값을 돌려준다.
"""
function friction_stop_relative_error(outputs, reference)
    worst_error = 0.0
    for i in axes(reference, 1)
        expected = view(reference, i, :)
        error = maximum(abs, view(outputs, i, :) .- expected)
        worst_error = max(worst_error, error / maximum(abs, expected))
    end
    return worst_error
end

end
