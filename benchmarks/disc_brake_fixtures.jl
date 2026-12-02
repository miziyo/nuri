# 시제품 build와 같은 부품 순서와 이름으로 Disc Brake 시험 모델 R1, R2를 만든다.
module DiscBrakeFixtures

using NuriNetwork
using NuriSystem

export DISC_BRAKE_MODELS, DISC_BRAKE_STEPS, build_disc_brake_system, disc_brake_end_s, disc_brake_outputs,
       disc_brake_reference, disc_brake_simscape, disc_brake_relative_error

const DISC_BRAKE_MODELS = ("R1", "R2")
const DISC_BRAKE_STEPS = 100
const DISC_BRAKE_END_S = (R1=6.0, R2=6.0)
# 운동 센서 출력 (센서마다 각속도, 각)에서 비교에 쓰는 행: R1 [ω_a, θ_a], R2 [ω_a, ω_b].
const DISC_BRAKE_OUTPUT_ROWS = (R1=[1, 2], R2=[1, 3])
const DISC_BRAKE_DATA = joinpath(@__DIR__, "data")

"""
    disc_brake_end_s(name)

기록 간격 Δt = t_end / 100을 정하는 모델 종료 시각 t_end [s]를 반환한다.
"""
disc_brake_end_s(name) = getproperty(DISC_BRAKE_END_S, Symbol(name))

"""
    build_disc_brake_system(name; linear_solver=:auto)

R1, R2 시험 모델을 시제품 `disc_prototype.jl`의 `build`와 같은 부품 추가 순서와 이름으로 만든다.
회로망 입력 순서는 압력 P [Pa], 토크 [N·m]다.

- R1: 관성 0.2 (a, 8 rad/s), Disc Brake (a; 기본값), 토크 1 + 0.8 sin 2t (a),
  P = 2e5 + 4e5 sin 1.2t Pa (3.054 s, 4.800 s에 0을 지난다).
- R2: 관성 0.5 (a, 6 rad/s), 관성 0.3 (b, 6 rad/s), 비틀림 스프링 3 (a − b),
  Disc Brake (b; R_m 0.12, D_b 0.015, N 4, μ_s 0.5, μ_k 0.4, ω_brk 0.25, k_v 0.3),
  토크 0.5 sin 3t (a), P = 0.5e5 + 2e5 sin 0.8t Pa (4.243 s에 0을 지난다).
"""
function build_disc_brake_system(name; linear_solver=:auto)
    network = PhysicalNetwork()
    sources = Pair{String, Any}[]
    if name == "R1"
        add_component!(network, "sens", RotationalMotionSensor(), "a", "ground")
        add_component!(network, "J", Inertia(; inertia_kg_m2=0.2, initial_velocity_rad_s=8.0), "a")
        add_component!(network, "brake", DiscBrake(), "a")
        add_component!(network, "src", ControlledTorqueSource(), "a", "ground")
        push!(sources, "P" => SineWave(; amplitude=4e5, bias=2e5, angular_frequency_rad_s=1.2),
            "tau" => SineWave(; amplitude=0.8, bias=1.0, angular_frequency_rad_s=2.0))
    elseif name == "R2"
        add_component!(network, "sensA", RotationalMotionSensor(), "a", "ground")
        add_component!(network, "sensB", RotationalMotionSensor(), "b", "ground")
        add_component!(network, "JA", Inertia(; inertia_kg_m2=0.5, initial_velocity_rad_s=6.0), "a")
        add_component!(network, "JB", Inertia(; inertia_kg_m2=0.3, initial_velocity_rad_s=6.0), "b")
        add_component!(network, "k", RotationalSpring(; stiffness_N_m_rad=3.0), "a", "b")
        brake = DiscBrake(; mean_radius_m=0.12, bore_diameter_m=0.015, pad_count=4, static_coefficient=0.5,
            kinetic_coefficient=0.4, breakaway_velocity_rad_s=0.25, viscous_N_m_s_rad=0.3)
        add_component!(network, "brake", brake, "b")
        add_component!(network, "src", ControlledTorqueSource(), "a", "ground")
        push!(sources, "P" => SineWave(; amplitude=2e5, bias=0.5e5, angular_frequency_rad_s=0.8),
            "tau" => SineWave(; amplitude=0.5, angular_frequency_rad_s=3.0))
    else
        throw(ArgumentError("unknown disc brake model $name; available: $(join(DISC_BRAKE_MODELS, ", "))"))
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
    disc_brake_outputs(result, name)

운동 센서에서 모델별 비교에 쓰는 각속도 [rad/s]와 각 [rad]를 고른다.
"""
function disc_brake_outputs(result, name)
    rows = getproperty(DISC_BRAKE_OUTPUT_ROWS, Symbol(name))
    return result.outputs["net"][rows, :]
end

function read_disc_brake_csv(path)
    rows = [parse.(Float64, split(line, ','))[2:end] for line in Iterators.drop(eachline(path), 1)]
    return reduce(hcat, rows)
end

"""
    disc_brake_reference(name)

독립 BigFloat RK4 기준해의 출력을 기록 101개에 대해 읽는다.
"""
disc_brake_reference(name) = read_disc_brake_csv(joinpath(DISC_BRAKE_DATA, "disc_brake_reference_$name.csv"))

"""
    disc_brake_simscape(name)

Simscape ode15s 결과의 출력을 기록 101개에 대해 읽는다.
"""
disc_brake_simscape(name) = read_disc_brake_csv(joinpath(DISC_BRAKE_DATA, "simscape_disc_brake_$name.csv"))

"""
    disc_brake_relative_error(outputs, reference)

출력별 max|출력 − 기준| / max|기준| 중 최댓값을 반환한다.
"""
function disc_brake_relative_error(outputs, reference)
    worst_error = 0.0
    for i in axes(reference, 1)
        expected = view(reference, i, :)
        error = maximum(abs, view(outputs, i, :) .- expected)
        worst_error = max(worst_error, error / maximum(abs, expected))
    end
    return worst_error
end

end
