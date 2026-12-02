# 시제품 build_model과 같은 부품 순서와 이름으로 Dog Clutch 시험 모델 G1, G2, G3을 만든다.
module DogClutchFixtures

using NuriNetwork
using NuriSystem

export DOG_CLUTCH_FIXTURE_MODELS, DOG_CLUTCH_STEPS, build_dog_clutch_system, dog_clutch_end_s, dog_clutch_outputs,
       dog_clutch_reference, dog_clutch_simscape, dog_clutch_relative_error

const DOG_CLUTCH_FIXTURE_MODELS = ("G1", "G2", "G3")
const DOG_CLUTCH_STEPS = 100
const DOG_CLUTCH_END_S = (G1=5.0, G2=6.0, G3=6.0)
# 출력 [ω_H, ω_R, X]는 회로망 출력의 1, 3, 5행이다 (센서 H의 각속도, 센서 R의 각속도, Dog Clutch의 X).
const DOG_CLUTCH_OUTPUT_ROWS = [1, 3, 5]
const DOG_CLUTCH_DATA = joinpath(@__DIR__, "data")

"""
    dog_clutch_end_s(name)

기록 간격 Δt = t_end / 100을 정하는 모델 종료 시각 t_end [s]를 반환한다.
"""
dog_clutch_end_s(name) = getproperty(DOG_CLUTCH_END_S, Symbol(name))

# 입력 신호 S를 영점 교차 계단 (시각 [s], 크기)의 합으로 만들어 회로망 입력 port에 잇는다.
function add_dog_clutch_step_signal!(system, steps, port)
    step_names = String[]
    for (k, (time_s, delta)) in enumerate(steps)
        step_name = "S$k"
        add_block!(system, step_name, NuriSystem.Step(time_s, 0.0, delta; zero_crossing=true))
        push!(step_names, step_name)
    end
    add_block!(system, "Ssum", NuriSystem.Sum(fill(1, length(step_names))))
    for (k, step_name) in enumerate(step_names)
        connect!(system, (step_name, 1), ("Ssum", k))
    end
    connect!(system, ("Ssum", 1), ("net", port))
    return nothing
end

"""
    build_dog_clutch_system(name; linear_solver=:auto)

G1, G2, G3 시험 모델을 시제품 `dog_models.jl`의 `build_model`과 같은 부품 추가 순서와 이름으로 만든다.
출력은 회로망의 [센서 H 각속도, 센서 H 각, 센서 R 각속도, 센서 R 각, Dog Clutch X] 순서다.

- G1 (논리): 관성 H 0.5 kg·m² (5 rad/s), 관성 R 1 kg·m², Dog Clutch (H − R), 감쇠 0.2 (H − 기준), 0.1 (R − 기준)
  N·m·s/rad, 토크 1 N·m (H), 4 N·m (R). S = 계단의 합: 0.52 s에 1, 3.03 s에 0, 3.12 s에 1.
- G2 (논리, 기어): 관성 H 1 kg·m² (0.3 rad/s), 관성 R 2 kg·m², Dog Clutch (H − r), Simple Gear 비 3 (r − 관성 R),
  스프링 4 N·m/rad (관성 R − 기준), 토크 0.5 sin 3t N·m (H). S: 0.21 s에 1, 2.53 s에 0, 3.47 s에 1.
- G3 (위치): 관성 H 0.4 kg·m² (3 rad/s), 관성 R 0.6 kg·m² (3.8 rad/s), Dog Clutch (H − R, PS), 감쇠 0.05 N·m·s/rad,
  스프링 0.5 N·m/rad (R − 기준), 토크 0.6 sin 2t N·m (H). z = 0.008 + 0.007 sin 1.5t [m].
"""
function build_dog_clutch_system(name; linear_solver=:auto)
    network = PhysicalNetwork()
    if name == "G1"
        add_component!(network, "sensH", RotationalMotionSensor(), "h", "ground")
        add_component!(network, "sensR", RotationalMotionSensor(), "r", "ground")
        add_component!(network, "JH", Inertia(; inertia_kg_m2=0.5, initial_velocity_rad_s=5.0), "h")
        add_component!(network, "JR", Inertia(; inertia_kg_m2=1.0), "r")
        add_component!(network, "dog", DogClutch(), "h", "r")
        add_component!(network, "dH", RotationalDamper(; damping_N_m_s_rad=0.2), "h", "ground")
        add_component!(network, "dR", RotationalDamper(; damping_N_m_s_rad=0.1), "r", "ground")
        add_component!(network, "srcH", ControlledTorqueSource(), "h", "ground")
        add_component!(network, "srcR", ControlledTorqueSource(), "r", "ground")
    elseif name == "G2"
        add_component!(network, "sensH", RotationalMotionSensor(), "h", "ground")
        add_component!(network, "sensR", RotationalMotionSensor(), "j", "ground")
        add_component!(network, "JH", Inertia(; inertia_kg_m2=1.0, initial_velocity_rad_s=0.3), "h")
        add_component!(network, "JR", Inertia(; inertia_kg_m2=2.0), "j")
        add_component!(network, "dog", DogClutch(), "h", "r")
        add_component!(network, "gear", SimpleGear(; ratio=3.0), "r", "j")
        add_component!(network, "k", RotationalSpring(; stiffness_N_m_rad=4.0), "j", "ground")
        add_component!(network, "srcH", ControlledTorqueSource(), "h", "ground")
    elseif name == "G3"
        add_component!(network, "sensH", RotationalMotionSensor(), "h", "ground")
        add_component!(network, "sensR", RotationalMotionSensor(), "r", "ground")
        add_component!(network, "JH", Inertia(; inertia_kg_m2=0.4, initial_velocity_rad_s=3.0), "h")
        add_component!(network, "JR", Inertia(; inertia_kg_m2=0.6, initial_velocity_rad_s=3.8), "r")
        add_component!(network, "dog", DogClutch(; linkage=:position), "h", "r")
        add_component!(network, "dR", RotationalDamper(; damping_N_m_s_rad=0.05), "r", "ground")
        add_component!(network, "kR", RotationalSpring(; stiffness_N_m_rad=0.5), "r", "ground")
        add_component!(network, "srcH", ControlledTorqueSource(), "h", "ground")
    else
        throw(ArgumentError("unknown dog clutch model $name; available: $(join(DOG_CLUTCH_FIXTURE_MODELS, ", "))"))
    end
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network; linear_solver))
    if name == "G1"
        add_dog_clutch_step_signal!(system, [(0.52, 1.0), (3.03, -1.0), (3.12, 1.0)], 1)
        add_block!(system, "tauH", Constant(1.0))
        connect!(system, ("tauH", 1), ("net", 2))
        add_block!(system, "tauR", Constant(4.0))
        connect!(system, ("tauR", 1), ("net", 3))
    elseif name == "G2"
        add_dog_clutch_step_signal!(system, [(0.21, 1.0), (2.53, -1.0), (3.47, 1.0)], 1)
        add_block!(system, "tauH", SineWave(; amplitude=0.5, angular_frequency_rad_s=3.0))
        connect!(system, ("tauH", 1), ("net", 2))
    else
        add_block!(system, "S", SineWave(; amplitude=0.007, bias=0.008, angular_frequency_rad_s=1.5))
        connect!(system, ("S", 1), ("net", 1))
        add_block!(system, "tauH", SineWave(; amplitude=0.6, angular_frequency_rad_s=2.0))
        connect!(system, ("tauH", 1), ("net", 2))
    end
    return system
end

"""
    dog_clutch_outputs(result)

센서 H의 각속도 ω_H [rad/s], 센서 R의 각속도 ω_R [rad/s]와 Dog Clutch 출력 X를 고른다.
"""
dog_clutch_outputs(result) = result.outputs["net"][DOG_CLUTCH_OUTPUT_ROWS, :]

# CSV는 첫 줄이 머리글이고 첫 열이 시각이다. 나머지 열 [ω_H, ω_R, X]를 행으로 모은다.
function read_dog_clutch_csv(path)
    rows = [parse.(Float64, split(line, ','))[2:end] for line in Iterators.drop(eachline(path), 1)]
    return reduce(hcat, rows)
end

"""
    dog_clutch_reference(name)

독립 BigFloat RK4 기준해의 [ω_H, ω_R, X]를 기록 101개에 대해 읽는다.
"""
dog_clutch_reference(name) = read_dog_clutch_csv(joinpath(DOG_CLUTCH_DATA, "dog_clutch_reference_$name.csv"))

"""
    dog_clutch_simscape(name)

Simscape ode15s 결과의 [ω_H, ω_R, X]를 기록 101개에 대해 읽는다.
"""
dog_clutch_simscape(name) = read_dog_clutch_csv(joinpath(DOG_CLUTCH_DATA, "simscape_dog_clutch_$name.csv"))

"""
    dog_clutch_relative_error(outputs, reference)

출력별 max|출력 − 기준| / max|기준| 중 최댓값을 반환한다.
"""
function dog_clutch_relative_error(outputs, reference)
    worst_error = 0.0
    for i in axes(reference, 1)
        expected = view(reference, i, :)
        error = maximum(abs, view(outputs, i, :) .- expected)
        worst_error = max(worst_error, error / maximum(abs, expected))
    end
    return worst_error
end

end
