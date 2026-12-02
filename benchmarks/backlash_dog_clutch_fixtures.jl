# 시제품 build_bk_system, probe_system, rattle_system과 같은 부품 순서와 이름으로 Dog Clutch의 Dynamic with backlash
# 시험 모델 BK1~BK3과 검은 상자 시험 9개를 패키지 부품 `BacklashDogClutch`로 만든다.
module BacklashDogClutchFixtures

using NuriNetwork
using NuriSystem

export BACKLASH_DOG_CLUTCH_FIXTURE_MODELS, BACKLASH_DOG_CLUTCH_STEPS, BACKLASH_PROBE_NAMES, BACKLASH_PROBE_STEPS,
       build_backlash_dog_clutch_system, backlash_dog_clutch_end_s, backlash_dog_clutch_outputs,
       backlash_dog_clutch_reference, backlash_dog_clutch_simscape, backlash_dog_clutch_relative_error,
       build_backlash_probe_system, backlash_probe_end_s, backlash_probe_outputs, backlash_probe_table,
       backlash_probe_keep_mask, backlash_probe_differences, backlash_ps_probe_system,
       backlash_conserving_probe_system, backlash_rattle_system

const BACKLASH_DOG_CLUTCH_FIXTURE_MODELS = ("BK1", "BK2", "BK3")
const BACKLASH_DOG_CLUTCH_STEPS = 100
const BACKLASH_DOG_CLUTCH_END_S = (BK1=3.0, BK2=4.0, BK3=1.0)
# 출력 [ω_H, ω_R, T, X]는 회로망 출력의 1, 3, 5, 6행이다
# (센서 sh의 각속도, 센서 sr의 각속도, 토크 센서 ts, 클러치 X).
const BACKLASH_DOG_CLUTCH_OUTPUT_ROWS = [1, 3, 5, 6]
const BACKLASH_PROBE_NAMES = ("K1", "L3", "L8", "D7", "D8", "E6", "R2", "R4", "G1")
const BACKLASH_PROBE_STEPS = 1000
const BACKLASH_PROBE_END_S = (K1=8.0, L3=20.0, L8=5.0, D7=0.5, D8=0.5, E6=0.1, R2=0.1, R4=0.1, G1=1.0)
# 검은 상자 시험의 출력 [T, X]는 회로망 출력의 1, 2행이다 (토크 센서 ts, 클러치 X).
const BACKLASH_PROBE_OUTPUT_ROWS = [1, 2]
const BACKLASH_DOG_CLUTCH_DATA = joinpath(@__DIR__, "data")

"""
    backlash_dog_clutch_end_s(name)

기록 간격 Δt = t_end / 100을 정하는 BK1~BK3 모델의 종료 시각 t_end [s]를 반환한다.
"""
backlash_dog_clutch_end_s(name) = getproperty(BACKLASH_DOG_CLUTCH_END_S, Symbol(name))

"""
    backlash_probe_end_s(name)

검은 상자 시험 name의 종료 시각 t_end [s]를 반환한다. 기록 간격은 t_end / 1000이다.
"""
backlash_probe_end_s(name) = getproperty(BACKLASH_PROBE_END_S, Symbol(name))

# BK1~BK3의 클러치. BK1은 PS, BK2와 BK3은 conserving이다. 나머지 매개변수는 기본값이다.
function backlash_dog_clutch_component(name)
    if name == "BK1"
        return BacklashDogClutch(; stiffness_N_m_rad=200.0, damping_N_m_s_rad=0.5)
    elseif name == "BK2"
        return BacklashDogClutch(; shift_linkage=:conserving, stiffness_N_m_rad=100.0, damping_N_m_s_rad=1.0,
            engagement_speed_rad_s=6.5)
    end
    return BacklashDogClutch(; shift_linkage=:conserving, stiffness_N_m_rad=100.0, damping_N_m_s_rad=1.0,
        direction=:negative, initial_position_m=-0.008, tooth_friction_coefficient=0.01, mean_radius_m=0.1)
end

"""
    build_backlash_dog_clutch_system(name; linear_solver=:auto)

BK1, BK2, BK3 시험 모델을 시제품 `build_bk_system`과 같은 부품 추가 순서와 이름으로 만든다.
회로망 출력은 [센서 sh 각속도, sh 각, 센서 sr 각속도, sr 각, 토크 센서 ts, 클러치 X] 순서다.

- BK1 (PS): 관성 jh 0.02 kg·m² (a, 10 rad/s), jr 0.05 (b), 감쇠 dr 0.2 N·m·s/rad (b − 기준), 토크 원천 th (a, 1 N·m),
  클러치 dog (h − b, k 200, c 0.5). 입력 z는 Ramp 넷의 합 (기울기 0.02, −0.02, −0.02, 0.02 m/s, 시작 0, 0.6, 2.0, 2.6 s).
- BK2 (conserving): jh 0.05 (a, 20 rad/s), jr 0.1 (b), 감쇠 dh 0.05 (a − 기준), dr 0.1 (b − 기준), dc 0.2 (a − b),
  토크 2 N·m, 클러치 dog (h − b − s, k 100, c 1, ω_e 6.5 rad/s), 질량 m 1 kg (s), 힘 fs = Step(0.1 s, 0, 30)
  + Step(3.0 s, 0, −60) [N].
- BK3 (conserving, direction negative, X(0) = −8 mm): jh 0.01 (a, 0), jr 0.02 (b), 감쇠 dr 0.5 (b − 기준),
  토크 80 sin(4π t) N·m, 클러치 (k 100, c 1, μ 0.01, R_m 0.1 m), 질량 m 2 kg (s), 힘 fs = −20 N.
"""
function build_backlash_dog_clutch_system(name; linear_solver=:auto)
    if name != "BK1" && name != "BK2" && name != "BK3"
        throw(ArgumentError("unknown backlash dog clutch model $name; available: $(join(BACKLASH_DOG_CLUTCH_FIXTURE_MODELS, ", "))"))
    end
    clutch = backlash_dog_clutch_component(name)
    network = PhysicalNetwork()
    system = BlockSystem()
    add_component!(network, "sh", RotationalMotionSensor(), "a", "ground")
    add_component!(network, "sr", RotationalMotionSensor(), "b", "ground")
    if name == "BK1"
        add_component!(network, "jh", Inertia(; inertia_kg_m2=0.02, initial_velocity_rad_s=10.0), "a")
        add_component!(network, "jr", Inertia(; inertia_kg_m2=0.05), "b")
        add_component!(network, "dr", RotationalDamper(; damping_N_m_s_rad=0.2), "b", "ground")
        add_component!(network, "th", ControlledTorqueSource(), "a", "ground")
        add_component!(network, "ts", TorqueSensor(), "a", "h")
        add_component!(network, "dog", clutch, "h", "b")
        add_block!(system, "net", NetworkBlock(network; linear_solver))
        add_block!(system, "tau", Constant(1.0))
        connect!(system, ("tau", 1), ("net", 1))
        # 변속 위치 z [m] = Ramp 넷의 합. 0.02 m/s로 0.6 s까지 올라 12 mm, 2.0 s부터 0.02 m/s로 내려 2.6 s에 0이다.
        slopes_m_s = (0.02, -0.02, -0.02, 0.02)
        start_times_s = (0.0, 0.6, 2.0, 2.6)
        add_block!(system, "z", NuriSystem.Sum([1.0, 1.0, 1.0, 1.0]))
        for i in 1:4
            add_block!(system, "r$i", NuriSystem.Ramp(; slope=slopes_m_s[i], start_time_s=start_times_s[i]))
            connect!(system, ("r$i", 1), ("z", i))
        end
        connect!(system, ("z", 1), ("net", 2))
        return system
    end
    if name == "BK2"
        add_component!(network, "jh", Inertia(; inertia_kg_m2=0.05, initial_velocity_rad_s=20.0), "a")
        add_component!(network, "jr", Inertia(; inertia_kg_m2=0.1), "b")
        add_component!(network, "dh", RotationalDamper(; damping_N_m_s_rad=0.05), "a", "ground")
        add_component!(network, "dr", RotationalDamper(; damping_N_m_s_rad=0.1), "b", "ground")
        add_component!(network, "dc", RotationalDamper(; damping_N_m_s_rad=0.2), "a", "b")
        ring_mass_kg = 1.0
    else
        add_component!(network, "jh", Inertia(; inertia_kg_m2=0.01), "a")
        add_component!(network, "jr", Inertia(; inertia_kg_m2=0.02), "b")
        add_component!(network, "dr", RotationalDamper(; damping_N_m_s_rad=0.5), "b", "ground")
        ring_mass_kg = 2.0
    end
    add_component!(network, "th", ControlledTorqueSource(), "a", "ground")
    add_component!(network, "ts", TorqueSensor(), "a", "h")
    add_component!(network, "dog", clutch, "h", "b", "s")
    add_component!(network, "m", Mass(; mass_kg=ring_mass_kg), "s")
    add_component!(network, "fs", ControlledForceSource(), "s", "ground")
    add_block!(system, "net", NetworkBlock(network; linear_solver))
    if name == "BK2"
        add_block!(system, "tau", Constant(2.0))
        add_block!(system, "f1", NuriSystem.Step(0.1, 0.0, 30.0; zero_crossing=true))
        add_block!(system, "f2", NuriSystem.Step(3.0, 0.0, -60.0; zero_crossing=true))
        add_block!(system, "f", NuriSystem.Sum([1.0, 1.0]))
        connect!(system, ("f1", 1), ("f", 1))
        connect!(system, ("f2", 1), ("f", 2))
    else
        add_block!(system, "tau", SineWave(; amplitude=80.0, angular_frequency_rad_s=4pi))
        add_block!(system, "f", Constant(-20.0))
    end
    connect!(system, ("tau", 1), ("net", 1))
    connect!(system, ("f", 1), ("net", 2))
    return system
end

"""
    backlash_dog_clutch_outputs(result)

센서 sh의 각속도 ω_H [rad/s], 센서 sr의 각속도 ω_R [rad/s], 토크 센서 ts의 T [N·m]와 클러치 X [m]를 고른다.
"""
backlash_dog_clutch_outputs(result) = result.outputs["net"][BACKLASH_DOG_CLUTCH_OUTPUT_ROWS, :]

# CSV 한 파일의 숫자 행렬이다. 첫 줄은 머리글이고 빈 줄은 건너뛴다. 줄마다 한 열이 된다.
function read_backlash_dog_clutch_csv(path)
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
    backlash_dog_clutch_reference(name)

독립 BigFloat RK4 기준해의 [ω_H, ω_R, T, X]를 기록 101개에 대해 읽는다 (시각 열은 뺀다).
"""
function backlash_dog_clutch_reference(name)
    table = read_backlash_dog_clutch_csv(joinpath(BACKLASH_DOG_CLUTCH_DATA, "backlash_dog_clutch_reference_$name.csv"))
    return table[2:end, :]
end

"""
    backlash_dog_clutch_simscape(name)

Simscape ode15s 결과의 [ω_H, ω_R, T, X]를 기록 101개에 대해 읽는다 (시각 열은 뺀다).
"""
function backlash_dog_clutch_simscape(name)
    table = read_backlash_dog_clutch_csv(joinpath(BACKLASH_DOG_CLUTCH_DATA, "simscape_backlash_dog_clutch_$name.csv"))
    return table[2:end, :]
end

"""
    backlash_dog_clutch_relative_error(outputs, reference)

출력별 max|출력 − 기준| / max|기준| 중 최댓값을 반환한다. 기준이 모두 0인 출력은 크기 1로 나눈다.
"""
function backlash_dog_clutch_relative_error(outputs, reference)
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
# 검은 상자 시험 9개
# ---------------------------------------------------------------------------------------------

# PS 시험: 각속도 원천 src (n − 기준, 입력 1 = ω), 토크 센서 ts (n − h), 클러치 dog (h − 기준, 입력 2 = z).
# z 신호: (:constant, 값 [m]), (:ramp, 기울기 [m/s]), (:triangle, 기울기 [m/s], 꺾임 시각 [s]).
function backlash_ps_probe_system(clutch, z_signal, omega_rad_s; linear_solver=:auto)
    network = PhysicalNetwork()
    add_component!(network, "src", ControlledAngularVelocitySource(), "n", "ground")
    add_component!(network, "ts", TorqueSensor(), "n", "h")
    add_component!(network, "dog", clutch, "h", "ground")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network; linear_solver))
    add_block!(system, "w", Constant(omega_rad_s))
    connect!(system, ("w", 1), ("net", 1))
    if z_signal[1] == :constant
        add_block!(system, "z", Constant(z_signal[2]))
    elseif z_signal[1] == :ramp
        add_block!(system, "z", NuriSystem.Ramp(; slope=z_signal[2], start_time_s=0.0))
    else
        # 삼각형 z = Ramp(v, 0) − Ramp(2v, 꺾임 시각).
        add_block!(system, "za", NuriSystem.Ramp(; slope=z_signal[2], start_time_s=0.0))
        add_block!(system, "zb", NuriSystem.Ramp(; slope=2 * z_signal[2], start_time_s=z_signal[3]))
        add_block!(system, "z", NuriSystem.Sum([1.0, -1.0]))
        connect!(system, ("za", 1), ("z", 1))
        connect!(system, ("zb", 1), ("z", 2))
    end
    connect!(system, ("z", 1), ("net", 2))
    return system
end

# conserving 시험: src (n − 기준, 입력 1 = ω), ts (n − h), dog (h − 기준 − s), 힘 원천 fs (s − 기준, 입력 2 = F),
# 직선 스프링 ks (s − 기준, 있을 때), 직선 운동 센서 ms (s − 기준), 질량 m (s, 있을 때).
function backlash_conserving_probe_system(clutch; omega_rad_s=0.0, force_N=0.0, spring_N_m=0.0, mass_kg=0.0,
        linear_solver=:auto)
    network = PhysicalNetwork()
    add_component!(network, "src", ControlledAngularVelocitySource(), "n", "ground")
    add_component!(network, "ts", TorqueSensor(), "n", "h")
    add_component!(network, "dog", clutch, "h", "ground", "s")
    add_component!(network, "fs", ControlledForceSource(), "s", "ground")
    if spring_N_m > 0
        add_component!(network, "ks", TranslationalSpring(; stiffness_N_m=spring_N_m), "s", "ground")
    end
    add_component!(network, "ms", TranslationalMotionSensor(), "s", "ground")
    if mass_kg > 0
        add_component!(network, "m", Mass(; mass_kg), "s")
    end
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network; linear_solver))
    add_block!(system, "w", Constant(omega_rad_s))
    connect!(system, ("w", 1), ("net", 1))
    add_block!(system, "f", Constant(force_N))
    connect!(system, ("f", 1), ("net", 2))
    return system
end

# 덜컹거림 시험 G1: 관성 jh 0.01 (a, ω_H0), 토크 센서 ts (a − h), 클러치 dog (h − b, PS, 입력 1 = z), 관성 jr 0.01 (b).
function backlash_rattle_system(clutch, z_m, omega_h_rad_s; linear_solver=:auto)
    network = PhysicalNetwork()
    add_component!(network, "jh", Inertia(; inertia_kg_m2=0.01, initial_velocity_rad_s=omega_h_rad_s), "a")
    add_component!(network, "ts", TorqueSensor(), "a", "h")
    add_component!(network, "dog", clutch, "h", "b")
    add_component!(network, "jr", Inertia(; inertia_kg_m2=0.01), "b")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network; linear_solver))
    add_block!(system, "z", Constant(z_m))
    connect!(system, ("z", 1), ("net", 1))
    return system
end

"""
    build_backlash_probe_system(name; linear_solver=:auto)

검은 상자 시험 K1, L3, L8, D7, D8, E6, R2, R4, G1의 모델을 시제품 `probe_system`, `rattle_system`과 같은
부품 추가 순서와 이름으로 만든다. 클러치는 k 100 N·m/rad, c 1 N·m·s/rad이고 그 밖은 기본값이다 (G1은 c 0.1).
회로망 출력은 [토크 센서 ts의 T, 클러치 X] 순서의 앞 두 행이다.

- K1 (PS): z 0.012 m 상수, ω 0.1 rad/s.  L3 (PS): z 삼각형 (0.001 m/s, 10 s에 꺾임), ω 0.02.  L8 (PS): z 램프 0.002 m/s, ω 0.2.
- D7, D8 (conserving): F 8, 6.5 N, ω 0.5 rad/s, 스프링 1000 N/m.
- E6 (conserving): F −50 N, X(0) 0.01 m, φ(0) 20°.  R2: F 50 N, 질량 1 kg, c_t 10 N·s/m.
  R4: R2와 같고 φ(0) 25°.
- G1 (덜컹거림): ω_H0 80 rad/s, z 0.012 m 상수, k 100, c 0.1.
"""
function build_backlash_probe_system(name; linear_solver=:auto)
    degrees = pi / 180
    if name == "K1"
        clutch = BacklashDogClutch(; stiffness_N_m_rad=100.0, damping_N_m_s_rad=1.0)
        return backlash_ps_probe_system(clutch, (:constant, 0.012), 0.1; linear_solver)
    elseif name == "L3"
        clutch = BacklashDogClutch(; stiffness_N_m_rad=100.0, damping_N_m_s_rad=1.0)
        return backlash_ps_probe_system(clutch, (:triangle, 0.001, 10.0), 0.02; linear_solver)
    elseif name == "L8"
        clutch = BacklashDogClutch(; stiffness_N_m_rad=100.0, damping_N_m_s_rad=1.0)
        return backlash_ps_probe_system(clutch, (:ramp, 0.002), 0.2; linear_solver)
    elseif name == "D7"
        clutch = BacklashDogClutch(; shift_linkage=:conserving, stiffness_N_m_rad=100.0, damping_N_m_s_rad=1.0)
        return backlash_conserving_probe_system(clutch; force_N=8.0, omega_rad_s=0.5, spring_N_m=1000.0, linear_solver)
    elseif name == "D8"
        clutch = BacklashDogClutch(; shift_linkage=:conserving, stiffness_N_m_rad=100.0, damping_N_m_s_rad=1.0)
        return backlash_conserving_probe_system(clutch; force_N=6.5, omega_rad_s=0.5, spring_N_m=1000.0, linear_solver)
    elseif name == "E6"
        clutch = BacklashDogClutch(; shift_linkage=:conserving, stiffness_N_m_rad=100.0, damping_N_m_s_rad=1.0,
            initial_position_m=0.01, initial_angle_rad=20 * degrees)
        return backlash_conserving_probe_system(clutch; force_N=-50.0, linear_solver)
    elseif name == "R2"
        clutch = BacklashDogClutch(; shift_linkage=:conserving, stiffness_N_m_rad=100.0, damping_N_m_s_rad=1.0,
            stop_damping_N_s_m=10.0)
        return backlash_conserving_probe_system(clutch; force_N=50.0, mass_kg=1.0, linear_solver)
    elseif name == "R4"
        clutch = BacklashDogClutch(; shift_linkage=:conserving, stiffness_N_m_rad=100.0, damping_N_m_s_rad=1.0,
            initial_angle_rad=25 * degrees, stop_damping_N_s_m=10.0)
        return backlash_conserving_probe_system(clutch; force_N=50.0, mass_kg=1.0, linear_solver)
    elseif name == "G1"
        clutch = BacklashDogClutch(; stiffness_N_m_rad=100.0, damping_N_m_s_rad=0.1)
        return backlash_rattle_system(clutch, 0.012, 80.0; linear_solver)
    end
    throw(ArgumentError("unknown backlash probe $name; available: $(join(BACKLASH_PROBE_NAMES, ", "))"))
end

"""
    backlash_probe_outputs(result)

토크 센서 ts의 T [N·m]와 클러치 X [m]를 고른다.
"""
backlash_probe_outputs(result) = result.outputs["net"][BACKLASH_PROBE_OUTPUT_ROWS, :]

"""
    backlash_probe_table(name)

Simscape 검은 상자 시험 결과를 [시각 [s]; T [N·m]; X [m]] 3행 × 1001열로 읽는다.
"""
backlash_probe_table(name) = read_backlash_dog_clutch_csv(joinpath(BACKLASH_DOG_CLUTCH_DATA, "backlash_probe_$name.csv"))

"""
    backlash_probe_keep_mask(times_s, result)

기록 시각 times_s [s] 중 Nuri 사건 시각과 1e-9 s보다 멀리 떨어진 기록은 true, 사건 시각과 1e-9 s 안이면 false인
벡터를 반환한다. Simscape는 사건 시각의 기록에 사건 뒤 값을, Nuri는 사건 앞 값을 쓰기 때문에 그 기록은 뺀다.
"""
function backlash_probe_keep_mask(times_s, result)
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
    backlash_probe_differences(result, table)

Nuri 결과와 Simscape 표 table (`backlash_probe_table`)의 최대 절대 차이를 (토크 [N·m], X [m], 뺀 기록 수)로 반환한다.
사건 시각과 1e-9 s 안의 기록은 뺀다.
"""
function backlash_probe_differences(result, table)
    keep = backlash_probe_keep_mask(view(table, 1, :), result)
    outputs = backlash_probe_outputs(result)
    torque_difference = maximum(abs, view(table, 2, keep) .- view(outputs, 1, keep))
    position_difference = maximum(abs, view(table, 3, keep) .- view(outputs, 2, keep))
    return torque_difference, position_difference, count(!, keep)
end

end
