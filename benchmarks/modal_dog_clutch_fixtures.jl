# 시제품 build_md_system, modal_probe와 같은 부품 순서와 이름으로 Dog Clutch의 Dynamic modal 시험 모델 MD1~MD3과
# 검은 상자 시험 16개를 패키지 부품 `ModalDogClutch`로 만든다.
# FA~FH의 Simscape 기준 CSV는 prototypes/048-modal-front-start/front_reference.m에서 만들었다.
module ModalDogClutchFixtures

using NuriNetwork
using NuriODE: with_maximum_step
using NuriSystem

export MODAL_DOG_CLUTCH_FIXTURE_MODELS, MODAL_DOG_CLUTCH_STEPS, MODAL_PROBE_NAMES, MODAL_PROBE_STEPS,
       build_modal_dog_clutch_system, modal_dog_clutch_end_s, modal_dog_clutch_method, modal_dog_clutch_outputs,
       modal_dog_clutch_reference, modal_dog_clutch_simscape, modal_dog_clutch_relative_error,
       build_modal_probe_system, modal_probe_system, modal_probe_end_s, modal_probe_outputs, modal_probe_table,
       modal_probe_keep_mask, modal_probe_differences

const MODAL_DOG_CLUTCH_FIXTURE_MODELS = ("MD1", "MD2", "MD3")
const MODAL_DOG_CLUTCH_STEPS = 100
const MODAL_DOG_CLUTCH_END_S = (MD1=4.0, MD2=2.0, MD3=1.0)
# 출력 [ω_H, ω_R, T, X]는 회로망 출력의 1, 3, 5, 6행이다
# (센서 sh의 각속도, 센서 sr의 각속도, 토크 센서 ts, 클러치 X).
const MODAL_DOG_CLUTCH_OUTPUT_ROWS = [1, 3, 5, 6]
const MODAL_PROBE_NAMES = ("N3", "N6", "Q1", "Q4", "Q6", "S2", "S4", "S6",
    "FA", "FB", "FC", "FD", "FE", "FF", "FG", "FH")
const MODAL_PROBE_STEPS = 1000
const MODAL_PROBE_END_S = (N3=0.3, N6=0.3, Q1=0.1, Q4=0.1, Q6=0.1, S2=0.5, S4=0.1, S6=0.2,
    FA=0.05, FB=0.05, FC=0.05, FD=0.01, FE=0.01, FF=0.01, FG=0.01, FH=0.05)
# 검은 상자 시험의 출력 [T, X, ω_H, ω_R]는 회로망 출력의 1, 2, 3, 5행이다
# (토크 센서 ts, 클러치 X, 센서 sh의 각속도, 센서 sr의 각속도).
const MODAL_PROBE_OUTPUT_ROWS = [1, 2, 3, 5]
const MODAL_DOG_CLUTCH_DATA = joinpath(@__DIR__, "data")

"""
    modal_dog_clutch_end_s(name)

기록 간격 Δt = t_end / 100을 정하는 MD1~MD3 모델의 종료 시각 t_end [s]를 반환한다.
"""
modal_dog_clutch_end_s(name) = getproperty(MODAL_DOG_CLUTCH_END_S, Symbol(name))

"""
    modal_probe_end_s(name)

검은 상자 시험 name의 종료 시각 t_end [s]를 반환한다. 기록 간격은 t_end / 1000이다.
"""
modal_probe_end_s(name) = getproperty(MODAL_PROBE_END_S, Symbol(name))

"""
    modal_dog_clutch_method(name, method)

MD3은 링이 앞 멈춤에 붙은 동안 상태가 거의 변하지 않아 DOPRI5 걸음이 커진다. 떠남 감시 함수 (g3)는 사인 힘
(입력)에만 기대므로 한 걸음 (0.65 → 약 1.0 s)이 교차 두 번을 건너뛰어 걸음 양 끝이 모두 음수가 되고,
rtol 1e-7~1e-9에서 0.75 s의 떠남을 놓친다. 그래서 MD3에만 `maximum_step_s` = t_end / 50 s를 준다
(Simulink 기본 최대 걸음과 같고 032의 C6과 같다). 입력에만 기대는 감시 함수를 큰 걸음이 건너뛰는 일반 결함은
작업 043이 고쳤다. 043 뒤에는 이 값이 사건이 있는 시스템의 기본값과 같다. MD1과 MD2는 풀이법을 그대로 돌려준다.
"""
function modal_dog_clutch_method(name, method)
    if name == "MD3"
        return with_maximum_step(method, modal_dog_clutch_end_s(name) / 50)
    end
    return method
end

# MD1~MD3의 클러치. MD1은 기본값, MD2는 direction negative와 X(0) = −13 mm, MD3은 뒤 멈춤 없음 (k_b 1e5,
# c_b 50 N·s/m, X(0) = 1 mm)이다.
function modal_dog_clutch_component(name)
    if name == "MD2"
        return ModalDogClutch(; direction=:negative, initial_position_m=-0.013)
    elseif name == "MD3"
        return ModalDogClutch(; back_stop=false, block_stiffness_N_m=1e5, block_damping_N_s_m=50.0,
            initial_position_m=0.001)
    end
    return ModalDogClutch()
end

# 계단 합: Sum 블록 name 하나와 계단 블록 name_k (k번째 (시각 [s], 크기))를 더하고 연결한다.
function add_modal_steps!(system, name, steps)
    add_block!(system, name, NuriSystem.Sum(ones(length(steps))))
    for (k, (time_s, delta)) in enumerate(steps)
        add_block!(system, "$(name)_$k", NuriSystem.Step(time_s, 0.0, delta; zero_crossing=true))
        connect!(system, ("$(name)_$k", 1), (name, k))
    end
    return nothing
end

"""
    build_modal_dog_clutch_system(name; linear_solver=:auto)

MD1, MD2, MD3 시험 모델을 시제품 `build_md_system`과 같은 부품 추가 순서와 이름으로 만든다.
회로망 출력은 [센서 sh 각속도, sh 각, 센서 sr 각속도, sr 각, 토크 센서 ts, 클러치 X] 순서다.
토크 센서 ts는 관성 H 마디 a와 클러치 H 마디 h 사이에 있다.

- MD1 (4 s): jh 0.05 kg·m² (a, 20 rad/s), jr 0.1 (b), 감쇠 dh 0.05 (a − 기준), dr 0.1 (b − 기준),
  dc 2 N·m·s/rad (a − b), 질량 m 1 kg. τ_H = 계단 0.5 s +2, 2.5 s −2 N·m.
  F = 계단 0 s +40, 1.0 s −100, 2.0 s +120 N. 클러치는 기본값.
- MD2 (2 s): 클러치 direction negative, X(0) = −13 mm. jh 0.02 (a, 5 rad/s), jr 0.04 (b, 5 rad/s), dr 0.3 (b − 기준),
  m 0.5 kg. τ_H = 1.5 sin(3π t) N·m. F = −30 + 계단 0.5 s +45, 0.56 s −45, 1.0 s +90 N.
- MD3 (1 s): 클러치 back_stop 끔, k_b 1e5 N/m, c_b 50 N·s/m, X(0) = 1 mm. jh 0.01 (a, 3 rad/s), jr 0.01 (b),
  dc 0.05 (a − b), m 0.2 kg. τ_H = 0.04 N·m. F = 30 sin(4π t) N.

MD3은 `modal_dog_clutch_method`로 최대 걸음을 준다.
"""
function build_modal_dog_clutch_system(name; linear_solver=:auto)
    if name != "MD1" && name != "MD2" && name != "MD3"
        throw(ArgumentError("unknown modal dog clutch model $name; available: $(join(MODAL_DOG_CLUTCH_FIXTURE_MODELS, ", "))"))
    end
    clutch = modal_dog_clutch_component(name)
    network = PhysicalNetwork()
    add_component!(network, "sh", RotationalMotionSensor(), "a", "ground")
    add_component!(network, "sr", RotationalMotionSensor(), "b", "ground")
    if name == "MD1"
        add_component!(network, "jh", Inertia(; inertia_kg_m2=0.05, initial_velocity_rad_s=20.0), "a")
        add_component!(network, "jr", Inertia(; inertia_kg_m2=0.1), "b")
        add_component!(network, "dh", RotationalDamper(; damping_N_m_s_rad=0.05), "a", "ground")
        add_component!(network, "dr", RotationalDamper(; damping_N_m_s_rad=0.1), "b", "ground")
        add_component!(network, "dc", RotationalDamper(; damping_N_m_s_rad=2.0), "a", "b")
        ring_mass_kg = 1.0
    elseif name == "MD2"
        add_component!(network, "jh", Inertia(; inertia_kg_m2=0.02, initial_velocity_rad_s=5.0), "a")
        add_component!(network, "jr", Inertia(; inertia_kg_m2=0.04, initial_velocity_rad_s=5.0), "b")
        add_component!(network, "dr", RotationalDamper(; damping_N_m_s_rad=0.3), "b", "ground")
        ring_mass_kg = 0.5
    else
        add_component!(network, "jh", Inertia(; inertia_kg_m2=0.01, initial_velocity_rad_s=3.0), "a")
        add_component!(network, "jr", Inertia(; inertia_kg_m2=0.01), "b")
        add_component!(network, "dc", RotationalDamper(; damping_N_m_s_rad=0.05), "a", "b")
        ring_mass_kg = 0.2
    end
    add_component!(network, "th", ControlledTorqueSource(), "a", "ground")
    add_component!(network, "ts", TorqueSensor(), "a", "h")
    add_component!(network, "dog", clutch, "h", "b", "s")
    add_component!(network, "m", Mass(; mass_kg=ring_mass_kg), "s")
    add_component!(network, "fs", ControlledForceSource(), "s", "ground")

    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network; linear_solver))
    if name == "MD1"
        add_modal_steps!(system, "tau", [(0.5, 2.0), (2.5, -2.0)])
        add_modal_steps!(system, "f", [(0.0, 40.0), (1.0, -100.0), (2.0, 120.0)])
    elseif name == "MD2"
        add_block!(system, "tau", SineWave(; amplitude=1.5, angular_frequency_rad_s=3pi))
        add_modal_steps!(system, "fstep", [(0.5, 45.0), (0.56, -45.0), (1.0, 90.0)])
        add_block!(system, "fbase", Constant(-30.0))
        add_block!(system, "f", NuriSystem.Sum([1.0, 1.0]))
        connect!(system, ("fbase", 1), ("f", 1))
        connect!(system, ("fstep", 1), ("f", 2))
    else
        add_block!(system, "tau", Constant(0.04))
        add_block!(system, "f", SineWave(; amplitude=30.0, angular_frequency_rad_s=4pi))
    end
    connect!(system, ("tau", 1), ("net", 1))
    connect!(system, ("f", 1), ("net", 2))
    return system
end

"""
    modal_dog_clutch_outputs(result)

센서 sh의 각속도 ω_H [rad/s], 센서 sr의 각속도 ω_R [rad/s], 토크 센서 ts의 T [N·m]와 클러치 X [m]를 고른다.
"""
modal_dog_clutch_outputs(result) = result.outputs["net"][MODAL_DOG_CLUTCH_OUTPUT_ROWS, :]

# CSV 한 파일의 숫자 행렬이다. 첫 줄은 머리글이고 빈 줄은 건너뛴다. 줄마다 한 열이 된다.
function read_modal_dog_clutch_csv(path)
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
    modal_dog_clutch_reference(name)

독립 BigFloat RK4 기준해의 [ω_H, ω_R, T, X]를 기록 101개에 대해 읽는다 (시각 열은 뺀다).
"""
function modal_dog_clutch_reference(name)
    table = read_modal_dog_clutch_csv(joinpath(MODAL_DOG_CLUTCH_DATA, "modal_dog_clutch_reference_$name.csv"))
    return table[2:end, :]
end

"""
    modal_dog_clutch_simscape(name)

Simscape ode15s 결과의 [ω_H, ω_R, T, X]를 기록 101개에 대해 읽는다 (시각 열은 뺀다).
"""
function modal_dog_clutch_simscape(name)
    table = read_modal_dog_clutch_csv(joinpath(MODAL_DOG_CLUTCH_DATA, "simscape_modal_dog_clutch_$name.csv"))
    return table[2:end, :]
end

"""
    modal_dog_clutch_relative_error(outputs, reference)

출력별 max|출력 − 기준| / max|기준| 중 최댓값을 반환한다. 기준이 모두 0인 출력은 크기 1로 나눈다.
"""
function modal_dog_clutch_relative_error(outputs, reference)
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
# 검은 상자 시험 16개
# ---------------------------------------------------------------------------------------------

"""
    modal_probe_system(clutch; hub_inertia_kg_m2=0.01, hub_velocity_rad_s=0, ring_inertia_kg_m2=0.02,
                       ring_velocity_rad_s=0, torque_N_m=0, mass_kg=0.5, first_force_N=0, second_force_N=0,
                       second_step_s=1, linear_solver=:auto)

검은 상자 시험 모델을 시제품 `modal_probe`와 같은 부품 추가 순서와 이름으로 만든다. 관성 jh (a, 허브 쪽
`hub_inertia_kg_m2`, `hub_velocity_rad_s`), jr (b, `ring_inertia_kg_m2`, `ring_velocity_rad_s`), 토크 원천 th
(a − 기준, 입력 1 = 상수 `torque_N_m`), 토크 센서 ts (a − h), 클러치 dog (h − b − s), 질량 m (s), 힘 원천 fs
(s − 기준, 입력 2 = Step(0 s, 0, F1) + Step(t2, 0, F2)의 합), 회전 운동 센서 sh (a), sr (b)를 이 순서로 더한다.
회로망 출력은 [T, X, ω_H, θ_H, ω_R, θ_R] 순서다.
"""
function modal_probe_system(clutch; hub_inertia_kg_m2=0.01, hub_velocity_rad_s=0.0, ring_inertia_kg_m2=0.02,
        ring_velocity_rad_s=0.0, torque_N_m=0.0, mass_kg=0.5, first_force_N=0.0, second_force_N=0.0,
        second_step_s=1.0, linear_solver=:auto)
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
    build_modal_probe_system(name; linear_solver=:auto)

검은 상자 시험 N3, N6, Q1, Q4, Q6, S2, S4, S6, FA~FH의 모델을 만든다 (`modal_probe_system`). 기본값은 J_H 0.01,
ω_H0 0, J_R 0.02, ω_R0 0, τ_H 0, 질량 0.5 kg, F1 0, F2 0, t2 1 s이고 클러치는 기본값이다.

- N3: ω_H0 0.3, F1 50.   N6: ω_H0 1, τ_H −1, F1 50.   Q1: F1 50.
- Q4: F1 −50, X(0) 5 mm.   Q6: ω_H0 1, F1 50, k_b 1e4, c_b 10.
- S2: ω_H0 1, F1 50, F2 −150, t2 0.3, k_b 1e4.   S4: F1 −50, F2 100, t2 0.05.
- S6: ω_H0 0.3, τ_H 0.01, F1 50, F2 −100, t2 0.1.
- FA, FB, FC: X(0) 13 mm, F1은 각각 −50, −5, +50 N.
- FD: X(0) 13 mm, F1 −50 N, f_tol 100 N.   FE: 방향 `:negative`, X(0) −13 mm, F1 +50 N.
- FF: X(0) 15 mm, gap 5 mm, F1 −50 N.   FG: X(0) 13 mm, F1 −50 N, v_tol 0 m/s.
- FH: X(0) 12.999 mm, F1 −50 N. FA~FH의 Simscape 기준은 `front_reference.m`에서 만들었다.
"""
function build_modal_probe_system(name; linear_solver=:auto)
    if name == "N3"
        return modal_probe_system(ModalDogClutch(); hub_velocity_rad_s=0.3, first_force_N=50.0, linear_solver)
    elseif name == "N6"
        return modal_probe_system(ModalDogClutch(); hub_velocity_rad_s=1.0, torque_N_m=-1.0, first_force_N=50.0,
            linear_solver)
    elseif name == "Q1"
        return modal_probe_system(ModalDogClutch(); first_force_N=50.0, linear_solver)
    elseif name == "Q4"
        return modal_probe_system(ModalDogClutch(; initial_position_m=0.005); first_force_N=-50.0, linear_solver)
    elseif name == "Q6"
        clutch = ModalDogClutch(; block_stiffness_N_m=1e4, block_damping_N_s_m=10.0)
        return modal_probe_system(clutch; hub_velocity_rad_s=1.0, first_force_N=50.0, linear_solver)
    elseif name == "S2"
        clutch = ModalDogClutch(; block_stiffness_N_m=1e4)
        return modal_probe_system(clutch; hub_velocity_rad_s=1.0, first_force_N=50.0, second_force_N=-150.0,
            second_step_s=0.3, linear_solver)
    elseif name == "S4"
        return modal_probe_system(ModalDogClutch(); first_force_N=-50.0, second_force_N=100.0,
            second_step_s=0.05, linear_solver)
    elseif name == "S6"
        return modal_probe_system(ModalDogClutch(); hub_velocity_rad_s=0.3, torque_N_m=0.01, first_force_N=50.0,
            second_force_N=-100.0, second_step_s=0.1, linear_solver)
    elseif name == "FA"
        return modal_probe_system(ModalDogClutch(; initial_position_m=0.013); first_force_N=-50.0, linear_solver)
    elseif name == "FB"
        return modal_probe_system(ModalDogClutch(; initial_position_m=0.013); first_force_N=-5.0, linear_solver)
    elseif name == "FC"
        return modal_probe_system(ModalDogClutch(; initial_position_m=0.013); first_force_N=50.0, linear_solver)
    elseif name == "FD"
        clutch = ModalDogClutch(; initial_position_m=0.013, force_tolerance_N=100.0)
        return modal_probe_system(clutch; first_force_N=-50.0, linear_solver)
    elseif name == "FE"
        clutch = ModalDogClutch(; direction=:negative, initial_position_m=-0.013)
        return modal_probe_system(clutch; first_force_N=50.0, linear_solver)
    elseif name == "FF"
        clutch = ModalDogClutch(; initial_position_m=0.015, ring_hub_gap_m=0.005)
        return modal_probe_system(clutch; first_force_N=-50.0, linear_solver)
    elseif name == "FG"
        clutch = ModalDogClutch(; initial_position_m=0.013, velocity_tolerance_m_s=0.0)
        return modal_probe_system(clutch; first_force_N=-50.0, linear_solver)
    elseif name == "FH"
        return modal_probe_system(ModalDogClutch(; initial_position_m=0.012999); first_force_N=-50.0, linear_solver)
    end
    throw(ArgumentError("unknown modal probe $name; available: $(join(MODAL_PROBE_NAMES, ", "))"))
end

"""
    modal_probe_outputs(result)

토크 센서 ts의 T [N·m], 클러치 X [m], 센서 sh의 각속도 ω_H [rad/s], 센서 sr의 각속도 ω_R [rad/s]를 고른다.
"""
modal_probe_outputs(result) = result.outputs["net"][MODAL_PROBE_OUTPUT_ROWS, :]

"""
    modal_probe_table(name)

Simscape 검은 상자 시험 결과를 [시각 [s]; T [N·m]; X [m]; ω_H [rad/s]; ω_R [rad/s]] 5행 × 1001열로 읽는다.
"""
modal_probe_table(name) = read_modal_dog_clutch_csv(joinpath(MODAL_DOG_CLUTCH_DATA, "modal_probe_$name.csv"))

"""
    modal_probe_keep_mask(times_s, result)

기록 시각 times_s [s] 중 Nuri 사건 시각과 1e-9 s보다 멀리 떨어진 기록은 true, 사건 시각과 1e-9 s 안이면 false인
벡터를 반환한다. Simscape는 사건 시각의 기록에 사건 뒤 값을, Nuri는 사건 앞 값을 쓰기 때문에 그 기록은 뺀다.
"""
function modal_probe_keep_mask(times_s, result)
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
    modal_probe_differences(result, table)

Nuri 결과와 Simscape 표 table (`modal_probe_table`)의 최대 절대 차이를
(토크 [N·m], X [m], ω_H와 ω_R 중 큰 값 [rad/s], 뺀 기록 수)로 반환한다. 사건 시각과 1e-9 s 안의 기록은 뺀다.
"""
function modal_probe_differences(result, table)
    keep = modal_probe_keep_mask(view(table, 1, :), result)
    outputs = modal_probe_outputs(result)
    torque_difference = maximum(abs, view(table, 2, keep) .- view(outputs, 1, keep))
    position_difference = maximum(abs, view(table, 3, keep) .- view(outputs, 2, keep))
    hub_velocity_difference = maximum(abs, view(table, 4, keep) .- view(outputs, 3, keep))
    ring_velocity_difference = maximum(abs, view(table, 5, keep) .- view(outputs, 4, keep))
    velocity_difference = max(hub_velocity_difference, ring_velocity_difference)
    return torque_difference, position_difference, velocity_difference, count(!, keep)
end

end
