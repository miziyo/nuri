# 시제품 build와 같은 부품 순서와 이름으로 Detent 시험 모델 N1, N2, N3을 만든다.
module DetentFixtures

using NuriNetwork
using NuriSystem

export DETENT_MODELS, DETENT_STEPS, build_detent_system, detent_end_s, detent_outputs,
       detent_reference, detent_simscape, detent_relative_error

const DETENT_MODELS = ("N1", "N2", "N3")
const DETENT_STEPS = 100
const DETENT_END_S = (N1=5.0, N2=5.0, N3=5.0)
# 운동 센서 출력 [속도, 위치]는 회로망 출력의 1, 2행이다 (위치는 센서 변위다. N3은 x − x0).
const DETENT_OUTPUT_ROWS = [1, 2]
const DETENT_DATA = joinpath(@__DIR__, "data")

"""
    detent_end_s(name)

기록 간격 Δt = t_end / 100을 정하는 모델 종료 시각 t_end [s]를 반환한다.
"""
detent_end_s(name) = getproperty(DETENT_END_S, Symbol(name))

"""
    build_detent_system(name; linear_solver=:auto)

N1, N2, N3 시험 모델을 시제품 `detent_prototype.jl`의 `build`와 같은 부품 추가 순서와 이름으로 만든다.
출력은 운동 센서의 [속도, 위치]이고 회로망 입력은 N2, N3의 외력 하나다.

- N1: 관성 0.001 (r, 3 rad/s), Rotational Detent (r − 기준; peak 0.05 N·m, W 20°, `:regular` K 3,
  μ_v 0.0005, r_f 0.05).
- N2: 관성 0.002 (r), Rotational Detent (r − 기준; 기본 표, `:smooth`, `:vector` 기본 중심, μ_v 0.01, r_f 0.02),
  비틀림 스프링 0.3 N·m/rad (r − 기준), 토크 0.4 sin 2t N·m (r).
- N3: 질량 0.2 kg (r), Translational Detent (r − 기준; peak 10 N, W 30 mm, μ_v 0.1, r_f 0.01, v_thr 0.05 m/s,
  x0 −20 mm), 직선 스프링 100 N/m (r − 기준), 힘 12 sin 2t N (r).
"""
function build_detent_system(name; linear_solver=:auto)
    network = PhysicalNetwork()
    sources = Pair{String, Any}[]
    if name == "N1"
        add_component!(network, "sens", RotationalMotionSensor(), "r", "ground")
        add_component!(network, "J", Inertia(; inertia_kg_m2=0.001, initial_velocity_rad_s=3.0), "r")
        detent = RotationalDetent(; peak_torque_N_m=0.05, notch_width_rad=20 * pi / 180, spacing=:regular,
            detent_count=3, viscous_N_m_s_rad=0.0005, friction_ratio=0.05)
        add_component!(network, "detent", detent, "r", "ground")
    elseif name == "N2"
        add_component!(network, "sens", RotationalMotionSensor(), "r", "ground")
        add_component!(network, "J", Inertia(; inertia_kg_m2=0.002), "r")
        detent = RotationalDetent(; parameterization=:tlu, interpolation=:smooth, spacing=:vector,
            viscous_N_m_s_rad=0.01, friction_ratio=0.02)
        add_component!(network, "detent", detent, "r", "ground")
        add_component!(network, "k", RotationalSpring(; stiffness_N_m_rad=0.3), "r", "ground")
        add_component!(network, "src", ControlledTorqueSource(), "r", "ground")
        push!(sources, "tau" => SineWave(; amplitude=0.4, angular_frequency_rad_s=2.0))
    elseif name == "N3"
        add_component!(network, "sens", TranslationalMotionSensor(), "r", "ground")
        add_component!(network, "M", Mass(; mass_kg=0.2), "r")
        detent = TranslationalDetent(; peak_force_N=10.0, notch_width_m=0.03, viscous_N_s_m=0.1,
            friction_ratio=0.01, threshold_velocity_m_s=0.05, initial_position_m=-0.02)
        add_component!(network, "detent", detent, "r", "ground")
        add_component!(network, "k", TranslationalSpring(; stiffness_N_m=100.0), "r", "ground")
        add_component!(network, "src", ControlledForceSource(), "r", "ground")
        push!(sources, "F" => SineWave(; amplitude=12.0, angular_frequency_rad_s=2.0))
    else
        throw(ArgumentError("unknown detent model $name; available: $(join(DETENT_MODELS, ", "))"))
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
    detent_outputs(result, name)

운동 센서의 속도 [rad/s 또는 m/s]와 위치 [rad 또는 m]를 고른다.
"""
detent_outputs(result, name) = result.outputs["net"][DETENT_OUTPUT_ROWS, :]

function read_detent_csv(path)
    rows = [parse.(Float64, split(line, ','))[2:end] for line in Iterators.drop(eachline(path), 1)]
    return reduce(hcat, rows)
end

"""
    detent_reference(name)

독립 BigFloat RK4 기준해의 출력을 기록 101개에 대해 읽는다.
"""
detent_reference(name) = read_detent_csv(joinpath(DETENT_DATA, "detent_reference_$name.csv"))

"""
    detent_simscape(name)

Simscape ode15s 결과의 출력을 기록 101개에 대해 읽는다.
"""
detent_simscape(name) = read_detent_csv(joinpath(DETENT_DATA, "simscape_detent_$name.csv"))

"""
    detent_relative_error(outputs, reference)

출력별 max|출력 − 기준| / max|기준| 중 최댓값을 반환한다.
"""
function detent_relative_error(outputs, reference)
    worst_error = 0.0
    for i in axes(reference, 1)
        expected = view(reference, i, :)
        error = maximum(abs, view(outputs, i, :) .- expected)
        worst_error = max(worst_error, error / maximum(abs, expected))
    end
    return worst_error
end

end
