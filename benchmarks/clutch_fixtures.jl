# 시제품 build와 같은 부품 순서와 이름으로 클러치 시험 모델 C1~C6을 만든다.
module ClutchFixtures

using NuriNetwork
using NuriODE: with_maximum_step
using NuriSystem

export CLUTCH_MODELS, CLUTCH_STEPS, build_clutch_system, clutch_end_s, clutch_method, clutch_outputs,
       clutch_reference, clutch_simscape, clutch_relative_error

const CLUTCH_MODELS = ("C1", "C2", "C3", "C4", "C5", "C6")
const CLUTCH_STEPS = 100
const CLUTCH_END_S = (C1=8.0, C2=5.0, C3=4.0, C4=8.0, C5=8.0, C6=8.0)
const CLUTCH_OUTPUT_ROWS = (C1=[1, 3], C2=[1, 3], C3=[1, 3], C4=[1, 3], C5=[1, 3], C6=[1, 2])
const CLUTCH_DATA = joinpath(@__DIR__, "data")

# Loaded-Contact Rotational Friction (C5, C6)의 유효 반지름 [m] (:annular, 바깥 0.15 m, 안 0.1 m).
const CLUTCH_C5_RADIUS = (0.15^3 - 0.1^3) / (0.15^2 - 0.1^2) / 3

"""
    clutch_end_s(name)

기록 간격 Δt = t_end / 100을 정하는 모델 종료 시각 t_end [s]를 반환한다.
"""
clutch_end_s(name) = getproperty(CLUTCH_END_S, Symbol(name))

"""
    clutch_method(name, method)

C6은 잠긴 동안 상태가 변하지 않아 입력에만 의존하는 풀림 감시 함수를 건너뛸 수 있으므로
`maximum_step_s` = t_end / 50 s를 준다 (Simulink 기본 최대 걸음과 같다). 043 뒤에는 사건이 있는 시스템의 기본값과 같다.
다른 모델은 그대로 돌려준다.
"""
function clutch_method(name, method)
    if name == "C6"
        return with_maximum_step(method, clutch_end_s(name) / 50)
    end
    return method
end

"""
    build_clutch_system(name; linear_solver=:auto)

C1~C6 시험 모델을 시제품 `models.jl`의 `build`와 같은 부품 추가 순서와 이름으로 만든다.
C3은 `UnidirectionalClutch` (입력 없음)를 쓰고 토크 블록이 회로망 입력 1이 된다
(시제품은 `FundamentalFrictionClutch(; unidirectional=true)`와 상수 입력 0 세 개를 쓴다. 결과는 같다).
"""
function build_clutch_system(name; linear_solver=:auto)
    network = PhysicalNetwork()
    sources = Pair{String, Any}[]
    if name == "C1"
        add_component!(network, "sensB", RotationalMotionSensor(), "b", "ground")
        add_component!(network, "sensF", RotationalMotionSensor(), "f", "ground")
        add_component!(network, "JB", Inertia(; inertia_kg_m2=0.5), "b")
        add_component!(network, "JF", Inertia(; inertia_kg_m2=1.0), "f")
        add_component!(network, "clutch", LogicControlledClutch(; kinetic_torque_N_m=1.0, static_torque_N_m=1.5),
            "b", "f")
        add_component!(network, "k", RotationalSpring(; stiffness_N_m_rad=4.0), "f", "ground")
        add_component!(network, "d", RotationalDamper(; damping_N_m_s_rad=1.0), "f", "ground")
        add_component!(network, "src", ControlledTorqueSource(), "b", "ground")
        push!(sources, "E" => Constant(1.0), "tau" => SineWave(; amplitude=2.5, bias=0.5, frequency_Hz=0.5))
    elseif name == "C2"
        add_component!(network, "sensB", RotationalMotionSensor(), "b", "ground")
        add_component!(network, "sensF", RotationalMotionSensor(), "f", "ground")
        add_component!(network, "JB", Inertia(; inertia_kg_m2=0.3, initial_velocity_rad_s=10.0), "b")
        add_component!(network, "JF", Inertia(; inertia_kg_m2=1.0), "f")
        clutch = LogicControlledClutch(; kinetic_torque_N_m=2.0, static_torque_N_m=3.0,
            transition=:time_constant, time_constant_s=0.1)
        add_component!(network, "clutch", clutch, "b", "f")
        add_component!(network, "d", RotationalDamper(; damping_N_m_s_rad=0.4), "f", "ground")
        add_component!(network, "src", ControlledTorqueSource(), "b", "ground")
        push!(sources, "E" => :steps, "tau" => SineWave(; amplitude=0.5, angular_frequency_rad_s=3.0))
    elseif name == "C3"
        add_component!(network, "sensH", RotationalMotionSensor(), "h", "ground")
        add_component!(network, "sensR", RotationalMotionSensor(), "r", "ground")
        add_component!(network, "JH", Inertia(; inertia_kg_m2=0.2), "h")
        add_component!(network, "JR", Inertia(; inertia_kg_m2=1.0), "r")
        add_component!(network, "clutch", UnidirectionalClutch(; direction=:positive), "h", "r")
        add_component!(network, "d", RotationalDamper(; damping_N_m_s_rad=0.5), "r", "ground")
        add_component!(network, "src", ControlledTorqueSource(), "h", "ground")
        push!(sources, "tau" => SineWave(; amplitude=1.5, bias=0.5, frequency_Hz=1.0))
    elseif name == "C4"
        add_component!(network, "sensA", TranslationalMotionSensor(), "a", "ground")
        add_component!(network, "sensB", TranslationalMotionSensor(), "b", "ground")
        add_component!(network, "ma", Mass(; mass_kg=1.0), "a")
        add_component!(network, "mb", Mass(; mass_kg=2.0), "b")
        add_component!(network, "k", TranslationalSpring(; stiffness_N_m=20.0), "a", "ground")
        friction = LoadedContactTranslationalFriction(; kinetic_coefficient=0.2, static_coefficient=0.3,
            threshold_force_N=1.0, viscous_N_s_m=0.1)
        add_component!(network, "friction", friction, "a", "b")
        add_component!(network, "src", ControlledForceSource(), "b", "ground")
        push!(sources, "N" => SineWave(; amplitude=5.0, bias=10.0, angular_frequency_rad_s=3.0),
            "force" => SineWave(; amplitude=6.0, angular_frequency_rad_s=1.5))
    elseif name == "C6"
        add_component!(network, "sensA", RotationalMotionSensor(), "a", "ground")
        add_component!(network, "JA", Inertia(; inertia_kg_m2=0.5, initial_velocity_rad_s=3.0), "a")
        brake = LoadedContactRotationalFriction(; geometry=:annular, outer_diameter_m=0.15,
            inner_diameter_m=0.1, kinetic_coefficient=0.3, static_coefficient=0.35, threshold_force_N=1.0)
        add_component!(network, "brake", brake, "a", "ground")
        add_component!(network, "src", ControlledTorqueSource(), "a", "ground")
        push!(sources, "N" => SineWave(; amplitude=50.0, bias=50.0, frequency_Hz=0.25, phase_rad=-pi / 2),
            "tau" => SineWave(; amplitude=1.2, angular_frequency_rad_s=2.0))
    else
        add_component!(network, "sensA", RotationalMotionSensor(), "a", "ground")
        add_component!(network, "sensC", RotationalMotionSensor(), "c", "ground")
        add_component!(network, "JA", Inertia(; inertia_kg_m2=0.5, initial_velocity_rad_s=3.0), "a")
        add_component!(network, "JC", Inertia(; inertia_kg_m2=1.0), "c")
        brake = LoadedContactRotationalFriction(; geometry=:annular, outer_diameter_m=0.15,
            inner_diameter_m=0.1, kinetic_coefficient=0.3, static_coefficient=0.35, threshold_force_N=1.0)
        add_component!(network, "brake", brake, "a", "c")
        add_component!(network, "k", RotationalSpring(; stiffness_N_m_rad=10.0), "c", "ground")
        add_component!(network, "d", RotationalDamper(; damping_N_m_s_rad=0.5), "c", "ground")
        add_component!(network, "src", ControlledTorqueSource(), "a", "ground")
        # N = 20 − 20 cos(πt/2) = 20 + 20 sin(πt/2 − π/2)
        push!(sources, "N" => SineWave(; amplitude=50.0, bias=50.0, frequency_Hz=0.25, phase_rad=-pi / 2),
            "tau" => SineWave(; amplitude=1.2, angular_frequency_rad_s=2.0))
    end
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network; linear_solver))
    for (port, (label, block)) in enumerate(sources)
        if block == :steps
            add_block!(system, "E1", Step(0.5, 0.0, 1.0; zero_crossing=true))
            add_block!(system, "E2", Step(3.0, 0.0, -1.0; zero_crossing=true))
            add_block!(system, label, Sum([1, 1]))
            connect!(system, ("E1", 1), (label, 1))
            connect!(system, ("E2", 1), (label, 2))
        else
            add_block!(system, label, block)
        end
        connect!(system, (label, 1), ("net", port))
    end
    return system
end

"""
    clutch_outputs(result, name)

운동 센서에서 모델별 비교에 쓰는 각속도·속도 [rad/s 또는 m/s]를 고른다.
"""
function clutch_outputs(result, name)
    rows = getproperty(CLUTCH_OUTPUT_ROWS, Symbol(name))
    return result.outputs["net"][rows, :]
end

function read_clutch_csv(path)
    rows = [parse.(Float64, split(line, ','))[2:end] for line in Iterators.drop(eachline(path), 1)]
    return reduce(hcat, rows)
end

"""
    clutch_reference(name)

독립 BigFloat RK4 기준해의 출력을 기록 101개에 대해 읽는다.
"""
clutch_reference(name) = read_clutch_csv(joinpath(CLUTCH_DATA, "clutch_reference_$name.csv"))

"""
    clutch_simscape(name)

Simscape ode15s 결과의 출력을 기록 101개에 대해 읽는다 (C1~C5만 있다).
"""
clutch_simscape(name) = read_clutch_csv(joinpath(CLUTCH_DATA, "simscape_clutch_$name.csv"))

"""
    clutch_relative_error(outputs, reference)

출력별 max|출력 − 기준| / max|기준| 중 최댓값을 반환한다.
"""
function clutch_relative_error(outputs, reference)
    worst_error = 0.0
    for i in axes(reference, 1)
        expected = view(reference, i, :)
        error = maximum(abs, view(outputs, i, :) .- expected)
        worst_error = max(worst_error, error / maximum(abs, expected))
    end
    return worst_error
end

end
