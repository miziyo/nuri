# 작업 046의 시험 모델을 만든다: Synchronizer SY1~SY6, Double-Sided Synchronizer DS1~DS3, 처음 상태 시험 모델
# SI1~SI4 (Synchronizer)와 DY1, DY2, DY4, DY5 (Double-Sided). 부품 순서, 이름, 매개변수는
# prototypes/046-synchronizer/sy_nuri.jl, ds_nuri.jl, init_nuri.jl의 손 조립 모델과 같다.
# SI2의 Simscape 기준 CSV는 prototypes/046-synchronizer/init_probe.m의 SI2 결과다.
# 합성 부품 `sync` 하나를 넣는 조립 (`assembly=:composite`)과, 같은 모델을 하위 부품과 안쪽 마디 "sync/sc"로
# 손 조립한 것 (`assembly=:hand`)을 모두 만든다. 하위 부품 순서와 마디는 합성 부품과 같다.
module SynchronizerFixtures

using NuriNetwork
using NuriSystem

export SYNCHRONIZER_FIXTURE_MODELS, SYNCHRONIZER_INITIAL_STATE_MODELS, SYNCHRONIZER_STEPS,
       SYNCHRONIZER_INITIAL_STATE_STEPS, SYNCHRONIZER_END_S, build_synchronizer_system,
       build_initial_state_system, synchronizer_outputs, synchronizer_reference, synchronizer_simscape,
       synchronizer_initial_state_simscape, synchronizer_relative_error

const SYNCHRONIZER_FIXTURE_MODELS = ("SY1", "SY2", "SY3", "SY4", "SY5", "SY6", "DS1", "DS2", "DS3")
const SYNCHRONIZER_INITIAL_STATE_MODELS = ("SI1", "SI2", "SI3", "SI4", "DY1", "DY2", "DY4", "DY5")
# 모든 시험 모델은 3 s까지 푼다. SY, DS는 기록 301개, 처음 상태 시험은 기록 3001개다.
const SYNCHRONIZER_STEPS = 300
const SYNCHRONIZER_INITIAL_STATE_STEPS = 3000
const SYNCHRONIZER_END_S = 3.0
const SYNCHRONIZER_DATA = joinpath(@__DIR__, "data")

# Synchronizer 출력 [ω_H, ω_R, X1, X2]는 회로망 출력의 1, 3, 5, 6행이다
# (센서 sh의 각속도, 센서 sr의 각속도, dog X, cone X).
const SYNCHRONIZER_OUTPUT_ROWS = [1, 3, 5, 6]
# Double-Sided 출력 [ω_HA, ω_R, ω_HB, X1, X2]는 회로망 출력의 1, 3, 5, 7, 8행이다
# (센서 sa, sr, sb의 각속도, dog A X, cone A X).
const DOUBLE_SYNCHRONIZER_OUTPUT_ROWS = [1, 3, 5, 7, 8]

# 힘 합의 항이다. (:ramp, 시작 시각 [s], 기울기 [N/s]), (:step, 시각 [s], 크기 [N]), (:constant, 0, 값 [N]).
const SYNCHRONIZER_RAMP_LOAD = ((:ramp, 0.0, 800.0), (:ramp, 0.9, -800.0), (:step, 2.0, -1500.0))
const SYNCHRONIZER_OVERFLOW_LOAD = ((:step, 0.0, 300.0), (:step, 0.5, 400.0), (:step, 2.0, -1500.0))
const SYNCHRONIZER_LOCKED_LOAD = ((:step, 0.5, -780.0), (:constant, 0.0, 0.0), (:constant, 0.0, 0.0))
const SYNCHRONIZER_CONE_LOCKED_LOAD = ((:step, 0.0, 450.0), (:ramp, 0.5, 800.0), (:ramp, 0.8, -800.0))
const DOUBLE_SYNCHRONIZER_LOAD = ((:ramp, 0.0, 800.0), (:ramp, 0.9, -800.0), (:step, 1.5, -1500.0),
    (:step, 2.5, 780.0))
const SYNCHRONIZER_INITIAL_LOAD = ((:step, 0.5, -780.0),)
const DOUBLE_SYNCHRONIZER_INITIAL_LOAD = ((:step, 0.5, 300.0),)

# Synchronizer 시험 모델의 구성이다. speeds는 (ω_H0, ω_R0) [rad/s], dog_x와 cone_x는 처음 위치 [m]다.
function single_model(; dog_model, load, initial_state=:unlocked, dog_x=0.0, cone_x=0.0, speeds=(20.0, 0.0))
    return (; kind=:single, dog_model, initial_state, dog_x, cone_x, speeds, load, motion_sensor=false)
end

# Double-Sided 시험 모델의 구성이다. speeds는 (ω_HA0, ω_R0, ω_HB0) [rad/s]다.
# 직선 센서 ms는 SY, DS 시험 모델에만 있고 처음 상태 시험 모델 DY*에는 없다.
function double_model(; dog_model, load, initial_state=:unlocked, dog_x=0.0, cone_x=0.0,
        speeds=(20.0, 0.0, -10.0), motion_sensor=true)
    return (; kind=:double, dog_model, initial_state, dog_x, cone_x, speeds, load, motion_sensor)
end

const SYNCHRONIZER_MODEL_CONFIGS = Dict(
    "SY1" => single_model(; dog_model=:clutch, load=SYNCHRONIZER_RAMP_LOAD),
    "SY2" => single_model(; dog_model=:backlash, load=SYNCHRONIZER_RAMP_LOAD),
    "SY3" => single_model(; dog_model=:dynamicmodal, load=SYNCHRONIZER_RAMP_LOAD),
    "SY4" => single_model(; dog_model=:clutch, load=SYNCHRONIZER_OVERFLOW_LOAD),
    "SY5" => single_model(; dog_model=:clutch, load=SYNCHRONIZER_LOCKED_LOAD, initial_state=:locked,
        dog_x=0.015, cone_x=0.0032, speeds=(10.0, 10.0)),
    "SY6" => single_model(; dog_model=:clutch, load=SYNCHRONIZER_CONE_LOCKED_LOAD, initial_state=:cone_locked,
        dog_x=0.0042, cone_x=0.0035, speeds=(10.0, 10.0)),
    "DS1" => double_model(; dog_model=:clutch, load=DOUBLE_SYNCHRONIZER_LOAD),
    "DS2" => double_model(; dog_model=:backlash, load=DOUBLE_SYNCHRONIZER_LOAD),
    "DS3" => double_model(; dog_model=:dynamicmodal, load=DOUBLE_SYNCHRONIZER_LOAD),
    "SI1" => single_model(; dog_model=:backlash, load=SYNCHRONIZER_INITIAL_LOAD, initial_state=:locked,
        dog_x=0.015, cone_x=0.0032, speeds=(10.0, 10.0)),
    "SI2" => single_model(; dog_model=:dynamicmodal, load=SYNCHRONIZER_INITIAL_LOAD, initial_state=:locked,
        dog_x=0.015, cone_x=0.0032, speeds=(10.0, 10.0)),
    "SI3" => single_model(; dog_model=:dynamicmodal, load=SYNCHRONIZER_INITIAL_LOAD, initial_state=:locked,
        dog_x=0.014, cone_x=0.0032, speeds=(10.0, 10.0)),
    "SI4" => single_model(; dog_model=:dynamicmodal, load=SYNCHRONIZER_INITIAL_LOAD, initial_state=:cone_locked,
        dog_x=0.014, cone_x=0.0032, speeds=(10.0, 10.0)),
    "DY1" => double_model(; dog_model=:clutch, load=DOUBLE_SYNCHRONIZER_INITIAL_LOAD, initial_state=:locked_a,
        cone_x=-0.0035, speeds=(10.0, 10.0, 10.0), motion_sensor=false),
    "DY2" => double_model(; dog_model=:clutch, load=DOUBLE_SYNCHRONIZER_INITIAL_LOAD, initial_state=:cone_locked_a,
        cone_x=-0.0035, speeds=(10.0, 10.0, 10.0), motion_sensor=false),
    "DY4" => double_model(; dog_model=:clutch, load=DOUBLE_SYNCHRONIZER_INITIAL_LOAD, initial_state=:cone_locked_b,
        cone_x=0.0035, speeds=(10.0, 10.0, 10.0), motion_sensor=false),
    "DY5" => double_model(; dog_model=:clutch, load=DOUBLE_SYNCHRONIZER_INITIAL_LOAD, initial_state=:locked_b,
        cone_x=0.0035, speeds=(10.0, 10.0, 10.0), motion_sensor=false),
)

# ---------------------------------------------------------------------------------------------
# 합성 부품 조립
# ---------------------------------------------------------------------------------------------

# 모델 구성에 맞는 합성 부품 `sync`다. 매개변수는 Simscape 기본값이고 dog 모델과 처음 상태, 처음 위치만 모델마다 다르다.
function composite_synchronizer(config)
    if config.kind == :single
        return Synchronizer(; dog_model=config.dog_model, initial_state=config.initial_state,
            dog_initial_position_m=config.dog_x, cone_initial_position_m=config.cone_x)
    end
    return DoubleSidedSynchronizer(; dog_model=config.dog_model, initial_state=config.initial_state,
        dog_initial_position_m=config.dog_x, cone_initial_position_m=config.cone_x)
end

# ---------------------------------------------------------------------------------------------
# 손 조립: 하위 부품 (dog, cone, detent)을 손으로 만들고 안쪽 마디 "sync/sc"로 잇는다.
# 합성 부품의 하위 부품과 같은 값을 쓰되 `Synchronizer` 생성자를 거치지 않고 부품 생성자를 직접 부른다.
# ---------------------------------------------------------------------------------------------

# dog 모델에 맞는 Dog Clutch다. 연결 매개변수 (간격 5 mm, 이빨 높이 10 mm, 겹침 3 mm, 멈춤 강성 1e6 N/m, 감쇠 1e3 N·s/m)는
# Synchronizer 기본값이다. clutch만 잠김 표시를 받는다.
function hand_dog_part(dog_model; direction, back_stop, linkage_viscous_N_s_m, initial_engaged, initial_position_m)
    if dog_model == :clutch
        return FrictionDogClutch(; shift_linkage=:conserving, max_torque_N_m=1000.0, mean_radius_m=0.05,
            ring_hub_gap_m=0.005, tooth_height_m=0.01, engagement_overlap_m=0.003,
            initial_engaged=initial_engaged, back_stop=back_stop, stop_stiffness_N_m=1e6,
            stop_damping_N_s_m=1e3, linkage_viscous_N_s_m=linkage_viscous_N_s_m, direction=direction,
            initial_position_m=initial_position_m)
    elseif dog_model == :backlash
        return BacklashDogClutch(; shift_linkage=:conserving, ring_hub_gap_m=0.005, tooth_height_m=0.01,
            engagement_overlap_m=0.003, back_stop=back_stop, stop_stiffness_N_m=1e6, stop_damping_N_s_m=1e3,
            linkage_viscous_N_s_m=linkage_viscous_N_s_m, direction=direction,
            initial_position_m=initial_position_m)
    end
    return ModalDogClutch(; ring_hub_gap_m=0.005, tooth_height_m=0.01, engagement_overlap_m=0.003,
        back_stop=back_stop, engaged_viscous_N_s_m=100.0, direction=direction,
        initial_position_m=initial_position_m)
end

# Cone Clutch (간격 3 mm, 링 점성 0)다. initial_locked가 true이면 처음 잠김이다.
function hand_cone_part(; initial_locked, direction, back_stop, initial_position_m)
    if initial_locked
        cone_state = :locked
    else
        cone_state = :unlocked
    end
    return ConeClutch(; shift_linkage=:conserving, ring_hub_gap_m=0.003, linkage_viscous_N_s_m=0.0,
        initial_state=cone_state, back_stop=back_stop, direction=direction, initial_position_m=initial_position_m)
end

# 중심 매듭 (0)을 뺀 12점 표의 Translational Detent다. 위치는 노치 폭 3 mm의 절반 1.5 mm에 비율을 곱하고
# 힘은 peak 500 N에 비율을 곱한다.
function hand_detent_part(initial_position_m)
    position_ratios = [-1, -5 / 6, -2 / 3, -1 / 2, -1 / 3, -1 / 6, 1 / 6, 1 / 3, 1 / 2, 2 / 3, 5 / 6, 1]
    force_ratios = [0, -0.25, -0.75, -1, -0.75, -0.25, 0.25, 0.75, 1, 0.75, 0.25, 0]
    return TranslationalDetent(; parameterization=:tlu, relative_positions_m=position_ratios .* 0.0015,
        forces_N=force_ratios .* 500.0, interpolation=:linear, initial_position_m=initial_position_m)
end

# Synchronizer를 하위 부품 셋으로 손 조립한다. 포트는 dog (H, R, S), cone (B = R, F = H, sc), detent (S, sc)다.
function add_hand_synchronizer!(network, config)
    dog = hand_dog_part(config.dog_model; direction=:positive, back_stop=true, linkage_viscous_N_s_m=100.0,
        initial_engaged=config.initial_state == :locked, initial_position_m=config.dog_x)
    cone = hand_cone_part(; initial_locked=config.initial_state in (:cone_locked, :locked), direction=:positive,
        back_stop=true, initial_position_m=config.cone_x)
    detent = hand_detent_part(config.dog_x - config.cone_x)
    add_component!(network, "sync/dog", dog, "h", "r", "s")
    add_component!(network, "sync/cone", cone, "r", "h", "sync/sc")
    add_component!(network, "sync/detent", detent, "s", "sync/sc")
    return nothing
end

# Double-Sided Synchronizer를 하위 부품 다섯으로 손 조립한다. A는 direction :negative, B는 :positive이고
# 네 부품 모두 back_stop이 없다. clutch와 backlash dog의 링 점성은 100/2 = 50 N·s/m이다.
function add_hand_double_synchronizer!(network, config)
    dog_a = hand_dog_part(config.dog_model; direction=:negative, back_stop=false, linkage_viscous_N_s_m=50.0,
        initial_engaged=config.initial_state == :locked_a, initial_position_m=config.dog_x)
    cone_a = hand_cone_part(; initial_locked=config.initial_state in (:locked_a, :cone_locked_a),
        direction=:negative, back_stop=false, initial_position_m=config.cone_x)
    dog_b = hand_dog_part(config.dog_model; direction=:positive, back_stop=false, linkage_viscous_N_s_m=50.0,
        initial_engaged=config.initial_state == :locked_b, initial_position_m=config.dog_x)
    cone_b = hand_cone_part(; initial_locked=config.initial_state in (:cone_locked_b, :locked_b),
        direction=:positive, back_stop=false, initial_position_m=config.cone_x)
    detent = hand_detent_part(config.dog_x - config.cone_x)
    add_component!(network, "sync/dog_a", dog_a, "ha", "r", "s")
    add_component!(network, "sync/cone_a", cone_a, "r", "ha", "sync/sc")
    add_component!(network, "sync/dog_b", dog_b, "hb", "r", "s")
    add_component!(network, "sync/cone_b", cone_b, "r", "hb", "sync/sc")
    add_component!(network, "sync/detent", detent, "s", "sync/sc")
    return nothing
end

# ---------------------------------------------------------------------------------------------
# 회로망과 시스템
# ---------------------------------------------------------------------------------------------

# Synchronizer 시험 회로망: 센서 sh (h), sr (r), 관성 jh 0.05 (h), jr 0.1 (r), 감쇠 dh 0.05 (h − 기준), dr 0.3 (r − 기준),
# sync (h, r, s), 질량 m 1 kg (s), 힘 원천 fs (s − 기준). 회로망 출력은 [sh ω, sh θ, sr ω, sr θ, X1, X2] 순서다.
function single_network(config, assembly)
    network = PhysicalNetwork()
    add_component!(network, "sh", RotationalMotionSensor(), "h", "ground")
    add_component!(network, "sr", RotationalMotionSensor(), "r", "ground")
    add_component!(network, "jh", Inertia(; inertia_kg_m2=0.05, initial_velocity_rad_s=config.speeds[1]), "h")
    add_component!(network, "jr", Inertia(; inertia_kg_m2=0.1, initial_velocity_rad_s=config.speeds[2]), "r")
    add_component!(network, "dh", RotationalDamper(; damping_N_m_s_rad=0.05), "h", "ground")
    add_component!(network, "dr", RotationalDamper(; damping_N_m_s_rad=0.3), "r", "ground")
    if assembly == :hand
        add_hand_synchronizer!(network, config)
    else
        add_component!(network, "sync", composite_synchronizer(config), "h", "r", "s")
    end
    add_component!(network, "m", Mass(; mass_kg=1.0), "s")
    add_component!(network, "fs", ControlledForceSource(), "s", "ground")
    return network
end

# Double-Sided 시험 회로망: 센서 sa (ha), sr (r), sb (hb), 관성 ja 0.05 (ha), jb 0.05 (hb), jr 0.1 (r),
# 감쇠 da 0.05, db 0.05, dr 0.3 (모두 기준으로), sync (ha, r, hb, s), 질량 m 1 kg (s), 힘 원천 fs (s − 기준),
# 직선 센서 ms (s − 기준, SY·DS 시험 모델만). 회로망 출력은 [sa ω, sa θ, sr ω, sr θ, sb ω, sb θ, X1, X2, ...] 순서다.
function double_network(config, assembly)
    network = PhysicalNetwork()
    add_component!(network, "sa", RotationalMotionSensor(), "ha", "ground")
    add_component!(network, "sr", RotationalMotionSensor(), "r", "ground")
    add_component!(network, "sb", RotationalMotionSensor(), "hb", "ground")
    add_component!(network, "ja", Inertia(; inertia_kg_m2=0.05, initial_velocity_rad_s=config.speeds[1]), "ha")
    add_component!(network, "jb", Inertia(; inertia_kg_m2=0.05, initial_velocity_rad_s=config.speeds[3]), "hb")
    add_component!(network, "jr", Inertia(; inertia_kg_m2=0.1, initial_velocity_rad_s=config.speeds[2]), "r")
    add_component!(network, "da", RotationalDamper(; damping_N_m_s_rad=0.05), "ha", "ground")
    add_component!(network, "db", RotationalDamper(; damping_N_m_s_rad=0.05), "hb", "ground")
    add_component!(network, "dr", RotationalDamper(; damping_N_m_s_rad=0.3), "r", "ground")
    if assembly == :hand
        add_hand_double_synchronizer!(network, config)
    else
        add_component!(network, "sync", composite_synchronizer(config), "ha", "r", "hb", "s")
    end
    add_component!(network, "m", Mass(; mass_kg=1.0), "s")
    add_component!(network, "fs", ControlledForceSource(), "s", "ground")
    if config.motion_sensor
        add_component!(network, "ms", TranslationalMotionSensor(), "s", "ground")
    end
    return network
end

# 힘 합 블록 f와 항 블록 f_1, f_2, ...를 더하고 연결한다. f의 출력은 회로망 입력 1 (힘 원천 fs)이다.
function add_synchronizer_load!(system, load)
    add_block!(system, "f", NuriSystem.Sum(ones(length(load))))
    for (index, (kind, time_s, value)) in enumerate(load)
        if kind == :ramp
            add_block!(system, "f_$index", NuriSystem.Ramp(; slope=value, start_time_s=time_s))
        elseif kind == :step
            add_block!(system, "f_$index", NuriSystem.Step(time_s, 0.0, value; zero_crossing=true))
        else
            add_block!(system, "f_$index", Constant(value))
        end
    end
    for index in eachindex(load)
        connect!(system, ("f_$index", 1), ("f", index))
    end
    connect!(system, ("f", 1), ("net", 1))
    return nothing
end

function build_model_system(config, assembly, linear_solver)
    if assembly != :composite && assembly != :hand
        throw(ArgumentError("assembly must be :composite or :hand"))
    end
    if config.kind == :single
        network = single_network(config, assembly)
    else
        network = double_network(config, assembly)
    end
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network; linear_solver))
    add_synchronizer_load!(system, config.load)
    return system
end

"""
    build_synchronizer_system(name; linear_solver=:auto, assembly=:composite)

시험 모델 SY1~SY6 (Synchronizer), DS1~DS3 (Double-Sided)를 만든다. 시제품 `sy_nuri.jl`, `ds_nuri.jl`과 같은 부품
순서와 이름이다. 힘 F는 힘 원천 fs (s − 기준)에 걸고, 블록은 net, f (`Sum`), f_1, f_2, ...다.
`assembly=:composite`는 합성 부품 `sync` 하나를 넣고, `:hand`는 같은 모델을 하위 부품 (sync/dog, sync/cone,
sync/detent 또는 sync/dog_a, sync/cone_a, sync/dog_b, sync/cone_b, sync/detent)과 안쪽 마디 sync/sc로 손 조립한다.

- SY1 (clutch), SY2 (backlash), SY3 (dynamicmodal): unlocked, 위치 0, ω_H0 20 rad/s, ω_R0 0.
  F = 램프 800 N/s (0 s) + 램프 -800 N/s (0.9 s) + 계단 -1500 N (2.0 s).
- SY4 (clutch): SY1과 같은 처음 상태. F = 계단 +300 N (0 s), +400 N (0.5 s), -1500 N (2.0 s).
- SY5 (clutch): locked, dog 15 mm, cone 3.2 mm, 10/10 rad/s. F = 계단 -780 N (0.5 s).
- SY6 (clutch): cone_locked, dog 4.2 mm, cone 3.5 mm, 10/10 rad/s. F = 계단 450 N (0 s) + 램프 800 (0.5 s) + 램프 -800 (0.8 s).
- DS1 (clutch), DS2 (backlash), DS3 (dynamicmodal): ω_HA0 20, ω_HB0 -10 rad/s, F = 램프 800 (0 s) + 램프 -800 (0.9 s) +
  계단 -1500 (1.5 s) + 계단 +780 (2.5 s). 직선 센서 ms가 있다.
"""
function build_synchronizer_system(name; linear_solver=:auto, assembly=:composite)
    if name ∉ SYNCHRONIZER_FIXTURE_MODELS
        throw(ArgumentError("unknown synchronizer model $name; available: $(join(SYNCHRONIZER_FIXTURE_MODELS, ", "))"))
    end
    return build_model_system(SYNCHRONIZER_MODEL_CONFIGS[name], assembly, linear_solver)
end

"""
    build_initial_state_system(name; linear_solver=:auto)

처음 상태 시험 모델 SI1~SI4 (Synchronizer)와 DY1, DY2, DY4, DY5 (Double-Sided)를 합성 부품으로 만든다.
SI*는 ω_H0 = ω_R0 = 10 rad/s, cone 3.2 mm, F = 계단 -780 N (0.5 s)이고 SI1은 backlash dog 15 mm (locked),
SI2는 dynamicmodal dog 15 mm (locked), SI3은 dynamicmodal dog 14 mm (locked),
SI4는 dynamicmodal dog 14 mm (cone_locked)다.
DY*는 세 속도가 모두 10 rad/s, dog 처음 위치 0, F = 계단 +300 N (0.5 s)이고 직선 센서가 없다.
DY1은 locked_a, DY2는 cone_locked_a (cone -3.5 mm), DY4는 cone_locked_b, DY5는 locked_b (cone +3.5 mm)다.
"""
function build_initial_state_system(name; linear_solver=:auto)
    if name ∉ SYNCHRONIZER_INITIAL_STATE_MODELS
        throw(ArgumentError("unknown initial state model $name; available: $(join(SYNCHRONIZER_INITIAL_STATE_MODELS, ", "))"))
    end
    return build_model_system(SYNCHRONIZER_MODEL_CONFIGS[name], :composite, linear_solver)
end

"""
    synchronizer_outputs(result, name)

시험 모델 name (SY와 SI1~SI4는 Synchronizer, DS와 DY는 Double-Sided)의 출력을 고른다.
Synchronizer는 [ω_H, ω_R, X1, X2] 4행, Double-Sided는 [ω_HA, ω_R, ω_HB, X1, X2] 5행이다 (단위 rad/s와 m).
"""
function synchronizer_outputs(result, name)
    if !haskey(SYNCHRONIZER_MODEL_CONFIGS, name)
        throw(ArgumentError("unknown synchronizer model $name"))
    end
    if SYNCHRONIZER_MODEL_CONFIGS[name].kind == :single
        return result.outputs["net"][SYNCHRONIZER_OUTPUT_ROWS, :]
    end
    return result.outputs["net"][DOUBLE_SYNCHRONIZER_OUTPUT_ROWS, :]
end

# CSV 한 파일의 숫자 행렬이다. 첫 줄은 머리글이고 빈 줄은 건너뛴다. 줄마다 한 열이 된다.
function read_synchronizer_csv(path)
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
    synchronizer_reference(name)

손 조립 회로망의 DOPRI5 rtol 1e-13 기준해에서 SY, DS 모델의 출력을 기록 301개에 대해 읽는다 (시각 열은 뺀다).
"""
function synchronizer_reference(name)
    table = read_synchronizer_csv(joinpath(SYNCHRONIZER_DATA, "synchronizer_reference_$name.csv"))
    return table[2:end, :]
end

"""
    synchronizer_simscape(name)

Simscape ode15s (RelTol 1e-10) 결과에서 SY, DS 모델의 출력을 기록 301개에 대해 읽는다 (시각 열은 뺀다).
"""
function synchronizer_simscape(name)
    table = read_synchronizer_csv(joinpath(SYNCHRONIZER_DATA, "simscape_synchronizer_$name.csv"))
    return table[2:end, :]
end

"""
    synchronizer_initial_state_simscape(name)

Simscape ode15s (RelTol 1e-10) 결과에서 처음 상태 시험 모델의 출력을 기록 3001개에 대해 읽는다 (시각 열은 뺀다).
SI2는 `prototypes/046-synchronizer/init_probe.m`의 SI2 결과다.
"""
function synchronizer_initial_state_simscape(name)
    table = read_synchronizer_csv(joinpath(SYNCHRONIZER_DATA, "synchronizer_init_$name.csv"))
    return table[2:end, :]
end

"""
    synchronizer_relative_error(outputs, reference)

출력별 max|출력 - 기준| / max|기준| 중 최댓값을 반환한다. 기준이 모두 0인 출력은 크기 1로 나눈다.
"""
function synchronizer_relative_error(outputs, reference)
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

end
