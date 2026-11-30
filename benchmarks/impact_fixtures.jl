# 시제품 build와 같은 순서와 이름으로 충돌 시험 모델을 만든다.
module ImpactFixtures

using NuriNetwork
using NuriSystem

export IMPACT_MODELS, IMPACT_STEPS, build_impact_system, impact_end_s, impact_outputs,
       impact_reference, impact_simscape, impact_relative_error

const IMPACT_MODELS = ("I1", "I2", "I3", "I4")
const IMPACT_STEPS = 100
const IMPACT_END_S = (I1=6.0, I2=3.0, I3=7.0, I4=3.0)
const IMPACT_OUTPUT_ROWS = (I1=[1, 2], I2=[1, 2, 3], I3=[1, 2, 3], I4=[1, 3, 6])
const IMPACT_DATA = joinpath(@__DIR__, "data")

"""
    impact_end_s(name)

기록 간격 Δt = t_end / 100을 정하는 모델 종료 시각 t_end [s]를 반환한다.
"""
impact_end_s(name) = getproperty(IMPACT_END_S, Symbol(name))

"""
    build_impact_system(name; linear_solver=:auto)

자유 구간에서 m dv/dt = ΣF 또는 J dω/dt = Στ를 풀고,
충돌에서 포트 상대 속도를 v⁺ = −e v⁻로 바꾸는 시험 모델을 만든다.
"""
function build_impact_system(name; linear_solver=:auto)
    network = PhysicalNetwork()
    source = nothing
    if name == "I1"
        add_component!(network, "sensA", TranslationalMotionSensor(), "a", "ground")
        add_component!(network, "m", Mass(; mass_kg=1.0), "a")
        add_component!(network, "stop", TranslationalHardStop(; model=:impact), "a", "ground")
        add_component!(network, "src", ControlledForceSource(), "a", "ground")
        source = SineWave(; amplitude=2.0, frequency_Hz=1 / 16, phase_rad=pi / 2)
    elseif name == "I2"
        add_component!(network, "sensA", TranslationalMotionSensor(), "a", "ground")
        add_component!(network, "sensB", TranslationalMotionSensor(), "b", "ground")
        add_component!(network, "ma", Mass(; mass_kg=1.0, initial_velocity_m_s=1.0), "a")
        add_component!(network, "mb", Mass(; mass_kg=0.5), "b")
        stop = TranslationalHardStop(; model=:impact, restitution=0.5)
        add_component!(network, "stop", stop, "a", "ground")
        add_component!(network, "k", TranslationalSpring(; stiffness_N_m=100.0), "a", "b")
    elseif name == "I3"
        add_component!(network, "sensA", RotationalMotionSensor(), "a", "ground")
        add_component!(network, "sensC", RotationalMotionSensor(), "c", "ground")
        add_component!(network, "Ja", Inertia(; inertia_kg_m2=0.01, initial_velocity_rad_s=2.0), "a")
        add_component!(network, "Jc", Inertia(; inertia_kg_m2=0.02, initial_velocity_rad_s=1.0), "c")
        stop = RotationalHardStop(; model=:impact, restitution=0.5)
        add_component!(network, "stop", stop, "a", "ground")
        add_component!(network, "gear", GearBox(; ratio=2), "a", "c")
        add_component!(network, "src", ControlledTorqueSource(), "a", "ground")
        source = SineWave(; amplitude=0.005, bias=-0.01, frequency_Hz=1.0)
    elseif name == "I4"
        add_component!(network, "sensA", TranslationalMotionSensor(), "a", "ground")
        add_component!(network, "sensB", TranslationalMotionSensor(), "b", "ground")
        add_component!(network, "sensR", TranslationalMotionSensor(), "a", "b")
        add_component!(network, "ma", Mass(; mass_kg=1.0, initial_velocity_m_s=1.0), "a")
        add_component!(network, "mb", Mass(; mass_kg=2.0), "b")
        stop = TranslationalHardStop(; model=:impact, restitution=0.6)
        add_component!(network, "stop", stop, "a", "b")
        add_component!(network, "k", TranslationalSpring(; stiffness_N_m=20.0), "b", "ground")
    else
        throw(ArgumentError("unknown hard stop impact model: $name"))
    end
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network; linear_solver))
    if source !== nothing
        add_block!(system, "src", source)
        connect!(system, ("src", 1), ("net", 1))
    end
    return system
end

"""
    impact_outputs(result, name)

운동 센서에서 모델별 비교에 쓰는 속도 dx/dt [m/s 또는 rad/s]와 위치 x [m 또는 rad]를 고른다.
"""
function impact_outputs(result, name)
    rows = getproperty(IMPACT_OUTPUT_ROWS, Symbol(name))
    return result.outputs["net"][rows, :]
end

function read_impact_csv(path)
    rows = [parse.(Float64, split(line, ','))[2:end] for line in Iterators.drop(eachline(path), 1)]
    return reduce(hcat, rows)
end

"""
    impact_reference(name)

독립 BigFloat RK4 기준해의 dx/dt와 x를 기록 101개에 대해 읽는다.
"""
impact_reference(name) = read_impact_csv(joinpath(IMPACT_DATA, "impact_reference_$name.csv"))

"""
    impact_simscape(name)

Simscape ode15s의 dx/dt와 x를 기록 101개에 대해 읽는다.
"""
impact_simscape(name) = read_impact_csv(joinpath(IMPACT_DATA, "simscape_impact_$name.csv"))

"""
    impact_relative_error(outputs, reference)

출력별 max|출력 − 기준| / max|기준| 중 최댓값을 반환한다.
"""
function impact_relative_error(outputs, reference)
    worst_error = 0.0
    for i in axes(reference, 1)
        expected = view(reference, i, :)
        error = maximum(abs, view(outputs, i, :) .- expected)
        worst_error = max(worst_error, error / maximum(abs, expected))
    end
    return worst_error
end

end
