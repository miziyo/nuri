# 시제품 build와 같은 부품 순서와 이름으로 브레이크·디스크 클러치 시험 모델 D1~D4를 만든다.
# D3, D4는 시제품의 Gain 블록 없이 DiscFrictionClutch가 압력 [Pa]를 바로 받는다.
module BrakeFixtures

using NuriNetwork
using NuriSystem

export BRAKE_MODELS, BRAKE_STEPS, build_brake_system, brake_end_s, brake_outputs, brake_reference,
       brake_simscape, brake_relative_error

const BRAKE_MODELS = ("D1", "D2", "D3", "D4")
const BRAKE_STEPS = 100
const BRAKE_END_S = (D1=6.0, D2=6.0, D3=6.0, D4=5.0)
# 운동 센서 출력 (센서마다 각속도, 각)에서 비교에 쓰는 행: D1 [ω_a, θ_a], D2 [ω_a, ω_b], D3 [ω_b, ω_f], D4 [ω_b, ω_f].
const BRAKE_OUTPUT_ROWS = (D1=[1, 2], D2=[1, 3], D3=[1, 3], D4=[1, 3])
const BRAKE_DATA = joinpath(@__DIR__, "data")

"""
    brake_end_s(name)

기록 간격 Δt = t_end / 100을 정하는 모델 종료 시각 t_end [s]를 반환한다.
"""
brake_end_s(name) = getproperty(BRAKE_END_S, Symbol(name))

"""
    build_brake_system(name; linear_solver=:auto)

D1~D4 시험 모델을 시제품 `brake_prototype.jl`의 `build`와 같은 부품 추가 순서와 이름으로 만든다.
회로망 입력 순서는 브레이크 또는 클러치 입력 (F [N] 또는 P [Pa]), 토크 [N·m]다.

- D1: 관성 0.2 (8 rad/s), Band Brake, 토크 1 + 0.8 sin 2t, F = 3 + 4 sin 1.2t (두 번 0을 지난다).
- D2: 관성 0.5 (a, 6 rad/s), 비틀림 스프링 3, 관성 0.3 (b, 6 rad/s), Double-Shoe Brake (b), 토크 0.5 sin 3t (a),
  F = 20 + 15 sin 0.8t.
- D3: 관성 0.3 (b, 10 rad/s), 관성 1 (f), Disc Friction Clutch (b − f), 감쇠 0.5와 스프링 2 (f − 기준),
  토크 0.6 sin 2t (b), P = 10000 − 10000 cos 1.5t.
- D4: 관성 0.2 (b), 관성 0.5 (f), Disc Friction Clutch (:annular 0.15/0.1, nS 2, A 0.002, d_f 0.9,
  μ_s 0.4, μ_k 0.3, b 0.01), 스프링 5 (f − 기준), 토크 1 + 1.5 sin πt (b), P = 25000 Pa.
"""
function build_brake_system(name; linear_solver=:auto)
    network = PhysicalNetwork()
    sources = Pair{String, Any}[]
    if name == "D1"
        add_component!(network, "sens", RotationalMotionSensor(), "a", "ground")
        add_component!(network, "J", Inertia(; inertia_kg_m2=0.2, initial_velocity_rad_s=8.0), "a")
        add_component!(network, "brake", BandBrake(), "a")
        add_component!(network, "src", ControlledTorqueSource(), "a", "ground")
        push!(sources, "F" => SineWave(; amplitude=4.0, bias=3.0, angular_frequency_rad_s=1.2),
            "tau" => SineWave(; amplitude=0.8, bias=1.0, angular_frequency_rad_s=2.0))
    elseif name == "D2"
        add_component!(network, "sensA", RotationalMotionSensor(), "a", "ground")
        add_component!(network, "sensB", RotationalMotionSensor(), "b", "ground")
        add_component!(network, "JA", Inertia(; inertia_kg_m2=0.5, initial_velocity_rad_s=6.0), "a")
        add_component!(network, "JB", Inertia(; inertia_kg_m2=0.3, initial_velocity_rad_s=6.0), "b")
        add_component!(network, "k", RotationalSpring(; stiffness_N_m_rad=3.0), "a", "b")
        add_component!(network, "brake", DoubleShoeBrake(), "b")
        add_component!(network, "src", ControlledTorqueSource(), "a", "ground")
        push!(sources, "F" => SineWave(; amplitude=15.0, bias=20.0, angular_frequency_rad_s=0.8),
            "tau" => SineWave(; amplitude=0.5, angular_frequency_rad_s=3.0))
    elseif name == "D3"
        add_component!(network, "sensB", RotationalMotionSensor(), "b", "ground")
        add_component!(network, "sensF", RotationalMotionSensor(), "f", "ground")
        add_component!(network, "JB", Inertia(; inertia_kg_m2=0.3, initial_velocity_rad_s=10.0), "b")
        add_component!(network, "JF", Inertia(; inertia_kg_m2=1.0), "f")
        add_component!(network, "clutch", DiscFrictionClutch(), "b", "f")
        add_component!(network, "d", RotationalDamper(; damping_N_m_s_rad=0.5), "f", "ground")
        add_component!(network, "k", RotationalSpring(; stiffness_N_m_rad=2.0), "f", "ground")
        add_component!(network, "src", ControlledTorqueSource(), "b", "ground")
        # P = 10000 − 10000 cos(1.5 t) = 10000 + 10000 sin(1.5 t − π/2)
        push!(sources, "P" => SineWave(; amplitude=10000.0, bias=10000.0, angular_frequency_rad_s=1.5,
            phase_rad=-pi / 2), "tau" => SineWave(; amplitude=0.6, angular_frequency_rad_s=2.0))
    elseif name == "D4"
        add_component!(network, "sensB", RotationalMotionSensor(), "b", "ground")
        add_component!(network, "sensF", RotationalMotionSensor(), "f", "ground")
        add_component!(network, "JB", Inertia(; inertia_kg_m2=0.2), "b")
        add_component!(network, "JF", Inertia(; inertia_kg_m2=0.5), "f")
        clutch = DiscFrictionClutch(; geometry=:annular, outer_diameter_m=0.15, inner_diameter_m=0.1,
            surface_count=2, piston_area_m2=0.002, derating_factor=0.9, static_coefficient=0.4,
            kinetic_coefficient=0.3, viscous_N_m_s_rad=0.01)
        add_component!(network, "clutch", clutch, "b", "f")
        add_component!(network, "k", RotationalSpring(; stiffness_N_m_rad=5.0), "f", "ground")
        add_component!(network, "src", ControlledTorqueSource(), "b", "ground")
        push!(sources, "P" => Constant(25000.0), "tau" => SineWave(; amplitude=1.5, bias=1.0, frequency_Hz=0.5))
    else
        throw(ArgumentError("unknown brake model $name; available: $(join(BRAKE_MODELS, ", "))"))
    end
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network; linear_solver))
    for (port, (label, block)) in enumerate(sources)
        add_block!(system, label, block)
        connect!(system, (label, 1), ("net", port))
    end
    return system
end

"""
    brake_outputs(result, name)

운동 센서에서 모델별 비교에 쓰는 각속도 [rad/s]와 각 [rad]를 고른다.
"""
function brake_outputs(result, name)
    rows = getproperty(BRAKE_OUTPUT_ROWS, Symbol(name))
    return result.outputs["net"][rows, :]
end

function read_brake_csv(path)
    rows = [parse.(Float64, split(line, ','))[2:end] for line in Iterators.drop(eachline(path), 1)]
    return reduce(hcat, rows)
end

"""
    brake_reference(name)

독립 BigFloat RK4 기준해의 출력을 기록 101개에 대해 읽는다.
"""
brake_reference(name) = read_brake_csv(joinpath(BRAKE_DATA, "brake_reference_$name.csv"))

"""
    brake_simscape(name)

Simscape ode15s 결과의 출력을 기록 101개에 대해 읽는다.
"""
brake_simscape(name) = read_brake_csv(joinpath(BRAKE_DATA, "simscape_brake_$name.csv"))

"""
    brake_relative_error(outputs, reference)

출력별 max|출력 − 기준| / max|기준| 중 최댓값을 반환한다.
"""
function brake_relative_error(outputs, reference)
    worst_error = 0.0
    for i in axes(reference, 1)
        expected = view(reference, i, :)
        error = maximum(abs, view(outputs, i, :) .- expected)
        worst_error = max(worst_error, error / maximum(abs, expected))
    end
    return worst_error
end

end
