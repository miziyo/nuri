# 시제품 build_fc_system, friction_probe, conserving_probe와 같은 부품 순서와 이름으로 Dog Clutch의 Friction clutch
# approximation 시험 모델 FC1~FC3과 검은 상자 시험 11개를 패키지 부품 `FrictionDogClutch`로 만든다.
module FrictionDogClutchFixtures

using NuriNetwork
using NuriSystem

export FRICTION_DOG_CLUTCH_FIXTURE_MODELS, FRICTION_DOG_CLUTCH_STEPS, FRICTION_PROBE_NAMES, FRICTION_PROBE_STEPS,
       build_friction_dog_clutch_system, friction_dog_clutch_end_s, friction_dog_clutch_outputs,
       friction_dog_clutch_reference, friction_dog_clutch_simscape, friction_dog_clutch_relative_error,
       build_friction_probe_system, friction_ps_probe_system, friction_conserving_probe_system,
       friction_probe_end_s, friction_probe_outputs, friction_probe_table, friction_probe_keep_mask,
       friction_probe_differences

const FRICTION_DOG_CLUTCH_FIXTURE_MODELS = ("FC1", "FC2", "FC3")
const FRICTION_DOG_CLUTCH_STEPS = 100
const FRICTION_DOG_CLUTCH_END_S = (FC1=3.0, FC2=4.0, FC3=1.0)
# 출력 [ω_H, ω_R, T, X]는 회로망 출력의 1, 3, 5, 6행이다
# (센서 sh의 각속도, 센서 sr의 각속도, 토크 센서 ts, 클러치 X).
const FRICTION_DOG_CLUTCH_OUTPUT_ROWS = [1, 3, 5, 6]
const FRICTION_PROBE_NAMES = ("G1", "G3", "G5", "G6", "H1", "H2", "H5", "H6", "H9", "B1", "B2")
const FRICTION_PROBE_STEPS = 1000
const FRICTION_PROBE_END_S = (G1=0.1, G3=0.5, G5=1.5, G6=1.5, H1=0.2, H2=0.2, H5=0.2, H6=0.2, H9=0.3, B1=0.4,
    B2=0.1)
# 검은 상자 시험의 출력 [T, X, ω_H, ω_R]는 회로망 출력의 1, 2, 3, 5행이다
# (토크 센서 ts, 클러치 X, 센서 sh의 각속도, 센서 sr의 각속도).
const FRICTION_PROBE_OUTPUT_ROWS = [1, 2, 3, 5]
const FRICTION_DOG_CLUTCH_DATA = joinpath(@__DIR__, "data")

"""
    friction_dog_clutch_end_s(name)

기록 간격 Δt = t_end / 100을 정하는 FC1~FC3 모델의 종료 시각 t_end [s]를 반환한다.
"""
friction_dog_clutch_end_s(name) = getproperty(FRICTION_DOG_CLUTCH_END_S, Symbol(name))

"""
    friction_probe_end_s(name)

검은 상자 시험 name의 종료 시각 t_end [s]를 반환한다. 기록 간격은 t_end / 1000이다.
"""
friction_probe_end_s(name) = getproperty(FRICTION_PROBE_END_S, Symbol(name))

# FC1~FC3의 클러치. 모두 최대 토크 10 N·m이고 그 밖은 기본값이다. FC1은 PS, FC2는 conserving이고 막힘 속도 5 rad/s,
# FC3은 conserving이고 direction negative, X(0) = −8 mm, 처음 잠김이다.
function friction_dog_clutch_component(name)
    if name == "FC2"
        return FrictionDogClutch(; shift_linkage=:conserving, max_torque_N_m=10.0, engagement_speed_rad_s=5.0)
    elseif name == "FC3"
        return FrictionDogClutch(; shift_linkage=:conserving, max_torque_N_m=10.0, direction=:negative,
            initial_position_m=-0.008, initial_engaged=true)
    end
    return FrictionDogClutch(; max_torque_N_m=10.0)
end

# 계단 합: Sum 블록 name 하나와 계단 블록 name_k (k번째 (시각 [s], 크기))를 더하고 연결한다.
function add_friction_steps!(system, name, steps)
    add_block!(system, name, NuriSystem.Sum(ones(length(steps))))
    for (k, (time_s, delta)) in enumerate(steps)
        add_block!(system, "$(name)_$k", NuriSystem.Step(time_s, 0.0, delta; zero_crossing=true))
        connect!(system, ("$(name)_$k", 1), (name, k))
    end
    return nothing
end

"""
    build_friction_dog_clutch_system(name; linear_solver=:auto)

FC1, FC2, FC3 시험 모델을 시제품 `build_fc_system`과 같은 부품 추가 순서와 이름으로 만든다.
회로망 출력은 [센서 sh 각속도, sh 각, 센서 sr 각속도, sr 각, 토크 센서 ts, 클러치 X] 순서다.
토크 센서 ts는 관성 H 마디 a와 클러치 H 마디 h 사이에 있다. 클러치 T_max는 10 N·m이다.

- FC1 (PS, 3 s): jh 0.05 kg·m² (a, 20 rad/s), jr 0.1 (b), 감쇠 dh 0.05 (a − 기준), dr 0.1 (b − 기준).
  τ_H = 계단 1.505 s +12, 1.805 s −12 N·m. z = 램프 0.01 m/s + 램프 −0.01 m/s (1 s부터) + 램프 −0.01 m/s (2 s부터).
- FC2 (conserving, 4 s): 막힘 속도 5 rad/s. jh 0.05 (a, 20), jr 0.1 (b), dh 0.05, dr 0.3, 질량 m 1 kg.
  τ_H = 계단 2.5 s +3 N·m. F = 계단 0 s +40, 2.0 s −100, 3.0 s +100 N.
- FC3 (conserving, 1 s): direction negative, X(0) = −8 mm, 처음 잠김. jh 0.01 (a, 0), jr 0.02 (b), 질량 m 0.5 kg.
  τ_H = 8 sin(4π t) N·m. F = 0.
"""
function build_friction_dog_clutch_system(name; linear_solver=:auto)
    if name != "FC1" && name != "FC2" && name != "FC3"
        throw(ArgumentError("unknown friction dog clutch model $name; available: $(join(FRICTION_DOG_CLUTCH_FIXTURE_MODELS, ", "))"))
    end
    clutch = friction_dog_clutch_component(name)
    network = PhysicalNetwork()
    add_component!(network, "sh", RotationalMotionSensor(), "a", "ground")
    add_component!(network, "sr", RotationalMotionSensor(), "b", "ground")
    if name == "FC3"
        add_component!(network, "jh", Inertia(; inertia_kg_m2=0.01), "a")
        add_component!(network, "jr", Inertia(; inertia_kg_m2=0.02), "b")
    else
        add_component!(network, "jh", Inertia(; inertia_kg_m2=0.05, initial_velocity_rad_s=20.0), "a")
        add_component!(network, "jr", Inertia(; inertia_kg_m2=0.1), "b")
        add_component!(network, "dh", RotationalDamper(; damping_N_m_s_rad=0.05), "a", "ground")
        if name == "FC2"
            add_component!(network, "dr", RotationalDamper(; damping_N_m_s_rad=0.3), "b", "ground")
        else
            add_component!(network, "dr", RotationalDamper(; damping_N_m_s_rad=0.1), "b", "ground")
        end
    end
    add_component!(network, "th", ControlledTorqueSource(), "a", "ground")
    add_component!(network, "ts", TorqueSensor(), "a", "h")
    if name == "FC1"
        add_component!(network, "dog", clutch, "h", "b")
    else
        add_component!(network, "dog", clutch, "h", "b", "s")
        if name == "FC2"
            add_component!(network, "m", Mass(; mass_kg=1.0), "s")
        else
            add_component!(network, "m", Mass(; mass_kg=0.5), "s")
        end
        add_component!(network, "fs", ControlledForceSource(), "s", "ground")
    end

    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network; linear_solver))
    if name == "FC1"
        add_friction_steps!(system, "tau", [(1.505, 12.0), (1.805, -12.0)])
        add_block!(system, "z", NuriSystem.Sum([1.0, 1.0, 1.0]))
        ramps = [(0.01, 0.0), (-0.01, 1.0), (-0.01, 2.0)]
        for (k, (slope, start_time_s)) in enumerate(ramps)
            add_block!(system, "z_$k", NuriSystem.Ramp(; slope, start_time_s))
            connect!(system, ("z_$k", 1), ("z", k))
        end
        connect!(system, ("tau", 1), ("net", 1))
        connect!(system, ("z", 1), ("net", 2))
    elseif name == "FC2"
        add_friction_steps!(system, "tau", [(2.5, 3.0)])
        add_friction_steps!(system, "f", [(0.0, 40.0), (2.0, -100.0), (3.0, 100.0)])
        connect!(system, ("tau", 1), ("net", 1))
        connect!(system, ("f", 1), ("net", 2))
    else
        add_block!(system, "tau", SineWave(; amplitude=8.0, angular_frequency_rad_s=4pi))
        add_block!(system, "f", Constant(0.0))
        connect!(system, ("tau", 1), ("net", 1))
        connect!(system, ("f", 1), ("net", 2))
    end
    return system
end

"""
    friction_dog_clutch_outputs(result)

센서 sh의 각속도 ω_H [rad/s], 센서 sr의 각속도 ω_R [rad/s], 토크 센서 ts의 T [N·m]와 클러치 X [m]를 고른다.
"""
friction_dog_clutch_outputs(result) = result.outputs["net"][FRICTION_DOG_CLUTCH_OUTPUT_ROWS, :]

# CSV 한 파일의 숫자 행렬이다. 첫 줄은 머리글이고 빈 줄은 건너뛴다. 줄마다 한 열이 된다.
function read_friction_dog_clutch_csv(path)
    columns = Vector{Float64}[]
    for line in Iterators.drop(eachline(path), 1)
        if isempty(strip(line))
            continue
        end
        push!(columns, parse.(Float64, split(line, ',')))
    end
    return reduce(hcat, columns)
end

"""
    friction_dog_clutch_reference(name)

독립 BigFloat RK4 기준해의 [ω_H, ω_R, T, X]를 기록 101개에 대해 읽는다 (시각 열은 뺀다).
"""
function friction_dog_clutch_reference(name)
    table = read_friction_dog_clutch_csv(joinpath(FRICTION_DOG_CLUTCH_DATA, "friction_dog_clutch_reference_$name.csv"))
    return table[2:end, :]
end

"""
    friction_dog_clutch_simscape(name)

Simscape ode15s 결과의 [ω_H, ω_R, T, X]를 기록 101개에 대해 읽는다 (시각 열은 뺀다).
"""
function friction_dog_clutch_simscape(name)
    table = read_friction_dog_clutch_csv(joinpath(FRICTION_DOG_CLUTCH_DATA, "simscape_friction_dog_clutch_$name.csv"))
    return table[2:end, :]
end

"""
    friction_dog_clutch_relative_error(outputs, reference)

출력별 max|출력 − 기준| / max|기준| 중 최댓값을 반환한다. 기준이 모두 0인 출력은 크기 1로 나눈다.
"""
function friction_dog_clutch_relative_error(outputs, reference)
    worst_error = 0.0
    for i in axes(reference, 1)
        expected = view(reference, i, :)
        scale = maximum(abs, expected)
        if scale == 0
            scale = 1.0
        end
        error = maximum(abs, view(outputs, i, :) .- expected)
        worst_error = max(worst_error, error / scale)
    end
    return worst_error
end

# ---------------------------------------------------------------------------------------------
# 검은 상자 시험 11개
# ---------------------------------------------------------------------------------------------

# 신호 블록 하나다. 신호는 (:constant, 값), (:ramp, 기울기), (:late_ramp, 처음 값, 기울기, 시작 시각 [s]) 중 하나다.
function friction_signal_block(signal)
    if signal[1] == :constant
        return Constant(signal[2])
    elseif signal[1] == :ramp
        return NuriSystem.Ramp(; slope=signal[2])
    elseif signal[1] == :late_ramp
        return NuriSystem.Ramp(; slope=signal[3], start_time_s=signal[4], initial_output=signal[2])
    end
    throw(ArgumentError("unknown signal $(signal[1]); available: constant, ramp, late_ramp"))
end

"""
    friction_ps_probe_system(clutch; hub_inertia_kg_m2=1, hub_velocity_rad_s=0, ring_inertia_kg_m2=2,
                             ring_velocity_rad_s=0, torque_signal=(:constant, 0.0), position_signal=(:constant, 0.013),
                             linear_solver=:auto)

PS 검은 상자 시험 모델을 시제품 `friction_probe`와 같은 부품 추가 순서와 이름으로 만든다. 관성 jh (a, 허브 쪽
`hub_inertia_kg_m2`, `hub_velocity_rad_s`), jr (b, `ring_inertia_kg_m2`, `ring_velocity_rad_s`), 토크 원천 th
(a − 기준, 입력 1 = 블록 tau), 토크 센서 ts (a − h), 클러치 dog (h − b, 입력 2 = 블록 z), 회전 운동 센서 sh (a), sr (b)를
이 순서로 더한다. 신호는 (:constant, 값), (:ramp, 기울기), (:late_ramp, 처음 값, 기울기, 시작 시각 [s])다.
회로망 출력은 [T, X, ω_H, θ_H, ω_R, θ_R] 순서다.
"""
function friction_ps_probe_system(clutch; hub_inertia_kg_m2=1.0, hub_velocity_rad_s=0.0, ring_inertia_kg_m2=2.0,
        ring_velocity_rad_s=0.0, torque_signal=(:constant, 0.0), position_signal=(:constant, 0.013),
        linear_solver=:auto)
    network = PhysicalNetwork()
    add_component!(network, "jh", Inertia(; inertia_kg_m2=hub_inertia_kg_m2,
        initial_velocity_rad_s=hub_velocity_rad_s), "a")
    add_component!(network, "jr", Inertia(; inertia_kg_m2=ring_inertia_kg_m2,
        initial_velocity_rad_s=ring_velocity_rad_s), "b")
    add_component!(network, "th", ControlledTorqueSource(), "a", "ground")
    add_component!(network, "ts", TorqueSensor(), "a", "h")
    add_component!(network, "dog", clutch, "h", "b")
    add_component!(network, "sh", RotationalMotionSensor(), "a", "ground")
    add_component!(network, "sr", RotationalMotionSensor(), "b", "ground")

    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network; linear_solver))
    add_block!(system, "tau", friction_signal_block(torque_signal))
    add_block!(system, "z", friction_signal_block(position_signal))
    connect!(system, ("tau", 1), ("net", 1))
    connect!(system, ("z", 1), ("net", 2))
    return system
end

"""
    friction_conserving_probe_system(clutch; hub_inertia_kg_m2=1, hub_velocity_rad_s=10, ring_inertia_kg_m2=2,
                                     ring_velocity_rad_s=0, torque_N_m=0, mass_kg=0.5, first_force_N=0,
                                     second_force_N=0, second_step_s=1, linear_solver=:auto)

conserving 검은 상자 시험 모델을 시제품 `conserving_probe`와 같은 부품 추가 순서와 이름으로 만든다. 관성 jh (a, 허브 쪽
`hub_inertia_kg_m2`, `hub_velocity_rad_s`), jr (b, `ring_inertia_kg_m2`, `ring_velocity_rad_s`), 토크 원천 th
(a − 기준, 입력 1 = 상수 `torque_N_m`), 토크 센서 ts (a − h), 클러치 dog (h − b − s), 질량 m (s), 힘 원천 fs
(s − 기준, 입력 2 = Step(0 s, 0, F1) + Step(t2, 0, F2)의 합), 회전 운동 센서 sh (a), sr (b)를 이 순서로 더한다.
회로망 출력은 [T, X, ω_H, θ_H, ω_R, θ_R] 순서다.
"""
function friction_conserving_probe_system(clutch; hub_inertia_kg_m2=1.0, hub_velocity_rad_s=10.0,
        ring_inertia_kg_m2=2.0, ring_velocity_rad_s=0.0, torque_N_m=0.0, mass_kg=0.5, first_force_N=0.0,
        second_force_N=0.0, second_step_s=1.0, linear_solver=:auto)
    network = PhysicalNetwork()
    add_component!(network, "jh", Inertia(; inertia_kg_m2=hub_inertia_kg_m2,
        initial_velocity_rad_s=hub_velocity_rad_s), "a")
    add_component!(network, "jr", Inertia(; inertia_kg_m2=ring_inertia_kg_m2,
        initial_velocity_rad_s=ring_velocity_rad_s), "b")
    add_component!(network, "th", ControlledTorqueSource(), "a", "ground")
    add_component!(network, "ts", TorqueSensor(), "a", "h")
    add_component!(network, "dog", clutch, "h", "b", "s")
    add_component!(network, "m", Mass(; mass_kg), "s")
    add_component!(network, "fs", ControlledForceSource(), "s", "ground")
    add_component!(network, "sh", RotationalMotionSensor(), "a", "ground")
    add_component!(network, "sr", RotationalMotionSensor(), "b", "ground")

    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network; linear_solver))
    add_block!(system, "tau", Constant(torque_N_m))
    connect!(system, ("tau", 1), ("net", 1))
    add_block!(system, "f1", NuriSystem.Step(0.0, 0.0, first_force_N; zero_crossing=true))
    add_block!(system, "f2", NuriSystem.Step(second_step_s, 0.0, second_force_N; zero_crossing=true))
    add_block!(system, "f", NuriSystem.Sum([1.0, 1.0]))
    connect!(system, ("f1", 1), ("f", 1))
    connect!(system, ("f2", 1), ("f", 2))
    connect!(system, ("f", 1), ("net", 2))
    return system
end

"""
    build_friction_probe_system(name; linear_solver=:auto)

검은 상자 시험 G1, G3, G5, G6 (PS), H1, H2, H5, H6, H9, B1, B2 (conserving)의 모델을 만든다. 클러치는 T_max 1000 N·m이고
시험에서 정한 매개변수만 기본값과 다르다.

- G1: ω_H0 10, z 0.013.   G3: τ 램프 1000 N·m/s, z 0.0075.   G5: ω_H0 10, z 램프 0.01 m/s.
- G6: τ 100, z = 0.0075에서 0.1 s부터 −0.001 m/s.
- H1: F1 50.   H2: F1 −50.   H5: F1 50, ω_e 1.   H6: F1 50, F2 −100, t2 0.1.   H9: F1 100, k_t 1e4, c_t 10.
- B1: τ −50, F1 50, ω_e 1.   B2: ω_H0 0.5, τ 100, ω_e 1, X(0) 5 mm.
"""
function build_friction_probe_system(name; linear_solver=:auto)
    if name == "G1"
        return friction_ps_probe_system(FrictionDogClutch(); hub_velocity_rad_s=10.0,
            position_signal=(:constant, 0.013), linear_solver)
    elseif name == "G3"
        return friction_ps_probe_system(FrictionDogClutch(); torque_signal=(:ramp, 1000.0),
            position_signal=(:constant, 0.0075), linear_solver)
    elseif name == "G5"
        return friction_ps_probe_system(FrictionDogClutch(); hub_velocity_rad_s=10.0,
            position_signal=(:ramp, 0.01), linear_solver)
    elseif name == "G6"
        return friction_ps_probe_system(FrictionDogClutch(); torque_signal=(:constant, 100.0),
            position_signal=(:late_ramp, 0.0075, -0.001, 0.1), linear_solver)
    elseif name == "H1"
        return friction_conserving_probe_system(FrictionDogClutch(; shift_linkage=:conserving);
            first_force_N=50.0, linear_solver)
    elseif name == "H2"
        return friction_conserving_probe_system(FrictionDogClutch(; shift_linkage=:conserving);
            first_force_N=-50.0, linear_solver)
    elseif name == "H5"
        clutch = FrictionDogClutch(; shift_linkage=:conserving, engagement_speed_rad_s=1.0)
        return friction_conserving_probe_system(clutch; first_force_N=50.0, linear_solver)
    elseif name == "H6"
        return friction_conserving_probe_system(FrictionDogClutch(; shift_linkage=:conserving);
            first_force_N=50.0, second_force_N=-100.0, second_step_s=0.1, linear_solver)
    elseif name == "H9"
        clutch = FrictionDogClutch(; shift_linkage=:conserving, stop_stiffness_N_m=1e4, stop_damping_N_s_m=10.0)
        return friction_conserving_probe_system(clutch; first_force_N=100.0, linear_solver)
    elseif name == "B1"
        clutch = FrictionDogClutch(; shift_linkage=:conserving, engagement_speed_rad_s=1.0)
        return friction_conserving_probe_system(clutch; torque_N_m=-50.0, first_force_N=50.0, linear_solver)
    elseif name == "B2"
        clutch = FrictionDogClutch(; shift_linkage=:conserving, engagement_speed_rad_s=1.0,
            initial_position_m=0.005)
        return friction_conserving_probe_system(clutch; hub_velocity_rad_s=0.5, torque_N_m=100.0, linear_solver)
    end
    throw(ArgumentError("unknown friction probe $name; available: $(join(FRICTION_PROBE_NAMES, ", "))"))
end

"""
    friction_probe_outputs(result)

토크 센서 ts의 T [N·m], 클러치 X [m], 센서 sh의 각속도 ω_H [rad/s], 센서 sr의 각속도 ω_R [rad/s]를 고른다.
"""
friction_probe_outputs(result) = result.outputs["net"][FRICTION_PROBE_OUTPUT_ROWS, :]

"""
    friction_probe_table(name)

Simscape 검은 상자 시험 결과를 [시각 [s]; T [N·m]; X [m]; ω_H [rad/s]; ω_R [rad/s]] 5행 × 1001열로 읽는다.
"""
friction_probe_table(name) = read_friction_dog_clutch_csv(joinpath(FRICTION_DOG_CLUTCH_DATA, "friction_probe_$name.csv"))

"""
    friction_probe_keep_mask(times_s, result)

기록 시각 times_s [s] 중 Nuri 사건 시각과 1e-9 s보다 멀리 떨어진 기록은 true, 사건 시각과 1e-9 s 안이면 false인
벡터를 반환한다. Simscape는 사건 시각의 기록에 사건 뒤 값을, Nuri는 사건 앞 값을 쓰기 때문에 그 기록은 뺀다.
"""
function friction_probe_keep_mask(times_s, result)
    event_times_s = [event.time_s for event in result.events]
    keep = trues(length(times_s))
    for i in eachindex(times_s)
        for event_time_s in event_times_s
            if abs(times_s[i] - event_time_s) <= 1e-9
                keep[i] = false
            end
        end
    end
    return keep
end

"""
    friction_probe_differences(result, table)

Nuri 결과와 Simscape 표 table (`friction_probe_table`)의 최대 절대 차이를
(토크 [N·m], X [m], ω_H와 ω_R 중 큰 값 [rad/s], 뺀 기록 수)로 반환한다. 사건 시각과 1e-9 s 안의 기록은 뺀다.
"""
function friction_probe_differences(result, table)
    keep = friction_probe_keep_mask(view(table, 1, :), result)
    outputs = friction_probe_outputs(result)
    torque_difference = maximum(abs, view(table, 2, keep) .- view(outputs, 1, keep))
    position_difference = maximum(abs, view(table, 3, keep) .- view(outputs, 2, keep))
    hub_velocity_difference = maximum(abs, view(table, 4, keep) .- view(outputs, 3, keep))
    ring_velocity_difference = maximum(abs, view(table, 5, keep) .- view(outputs, 4, keep))
    velocity_difference = max(hub_velocity_difference, ring_velocity_difference)
    return torque_difference, position_difference, velocity_difference, count(!, keep)
end

end
