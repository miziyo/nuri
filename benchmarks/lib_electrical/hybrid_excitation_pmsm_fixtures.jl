# 작업 312z: Hybrid Excitation PMSM 시험 회로와 PC Simscape 기록 읽기.
#
# 사례는 PC 측정 스크립트 benchmarks/matlab/lib_electrical_312z_probe.m의 motor_cases와 같다 (docs/problems/312z-pc-probe.md
# 3절). 블록 기본값, 중성점과 f−는 접지. 상 단자와 f+에 이상 전압원 (접지 기준).
# - hm_voltage: 축 20 rad/s, 0.002 s에 상전압 (50, −20, −40) V, 계자 10 V (0.010 s에 30 V).
# - hm_field: 축 20 rad/s, 상 단자 0 V (단락), 0.002 s에 계자 0 → 30 V.
# - hm_free: 축 자유 (축에 관성 0.001 kg·m²), 전압은 hm_voltage와 같다. Simscape 시작 풀이가 i_f(0) = 3.507 A,
#   i_d(0) = −7.6e-4 A로 정했다. 시작 전류 키워드에 기록 t = 0 값을 준다.
# 기록 열 [i_a, i_b, i_c, i_d, i_q, i_0, i_f, T_e, 각 [deg], 속도].
module ElectricalHybridExcitationFixtures

using NuriNetwork
using NuriSystem

export HESM_CASES, hesm_system, record_hesm, hesm_errors

# 이름 => (상전압 [V] (0.002 s부터), 계자 계단 (시각, 앞, 뒤), 축 구동)
const HESM_CASES = Dict{String, NamedTuple}(
    "hm_voltage" => (; phase_V=(50.0, -20.0, -40.0), field=(0.010, 10.0, 30.0), drive=:speed),
    "hm_field" => (; phase_V=(0.0, 0.0, 0.0), field=(0.002, 0.0, 30.0), drive=:speed),
    "hm_free" => (; phase_V=(50.0, -20.0, -40.0), field=(0.010, 10.0, 30.0), drive=:free))

const HESM_SPEED_RAD_S = 20.0
const HESM_PHASE_STEP_S = 2e-3

function hesm_system(name; keywords...)
    case = HESM_CASES[name]
    record = record_hesm(name)
    start = case.drive === :speed ? (; initial_speed_rad_s=HESM_SPEED_RAD_S) :
            (; initial_field_current_A=record["if_A"][1], initial_d_current_A=record["id_A"][1])
    network = PhysicalNetwork()
    for phase in ("a", "b", "c")
        add_component!(network, "i_$phase", CurrentSensor(), "s$phase", phase)
    end
    add_component!(network, "machine", HybridExcitationPMSM(; start..., instrumented=true, keywords...), "a", "b", "c",
        "ground", "f", "ground", "shaft", "ground")
    for phase in ("a", "b", "c")
        add_component!(network, "source_$phase", ControlledVoltageSource(), "s$phase", "ground")
    end
    add_component!(network, "source_f", ControlledVoltageSource(), "f", "ground")
    if case.drive === :speed
        # 이상 각속도 원천을 축에 바로 달면 축 속도 상태가 입력에 묶여 (종속 상태) 풀 수 없다. 아주 단단한 감쇠기
        # (1e8 N·m·s/rad)로 잇는다: 속도 차이는 T_e/B ≤ 3e-6 rad/s.
        add_component!(network, "drive", ControlledAngularVelocitySource(), "drive", "ground")
        add_component!(network, "coupling", RotationalDamper(; damping_N_m_s_rad=1e8), "drive", "shaft")
    else
        add_component!(network, "load", Inertia(; inertia_kg_m2=1e-3), "shaft")
    end
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    for (k, volt) in enumerate(case.phase_V)
        add_block!(system, "phase_$k", Step(HESM_PHASE_STEP_S, 0.0, volt; zero_crossing=true))
        connect!(system, ("phase_$k", 1), ("net", k))
    end
    add_block!(system, "field", Step(case.field...; zero_crossing=true))
    connect!(system, ("field", 1), ("net", 4))
    if case.drive === :speed
        add_block!(system, "speed", Constant(HESM_SPEED_RAD_S))
        connect!(system, ("speed", 1), ("net", 5))
    end
    return system
end

function record_hesm(name)
    lines = readlines(joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_312z_$(name).csv"))
    header = split(lines[1], ',')
    data = reduce(hcat, [parse.(Float64, split(line, ',')) for line in lines[2:end]])
    return Dict(String(header[k]) => data[k, :] for k in eachindex(header))
end

# (기록 열, 회로망 출력 행). 기계 출력의 각은 [rad]이라 비교 때 도로 바꾼다.
const HESM_COLUMNS = [("ia_A", 1), ("ib_A", 2), ("ic_A", 3), ("id_A", 4), ("iq_A", 5), ("i0_A", 6), ("if_A", 7),
    ("electric_torque_Nm", 8), ("angle_deg", 9), ("speed_rad_per_s", 10)]

# 열마다 (최대 차이)/(기록 최대 크기, 1 이상).
function hesm_errors(name, solver; keywords...)
    record = record_hesm(name)
    times_s = record["t_s"]
    result = simulate(hesm_system(name; keywords...), solver; t_end=times_s[end], n_steps=length(times_s) - 1)
    values = copy(result.outputs["net"])
    values[9, :] .= rad2deg.(values[9, :])
    errors = Dict(column => maximum(abs, values[row, :] .- record[column]) / max(maximum(abs, record[column]), 1.0)
                  for (column, row) in HESM_COLUMNS)
    return errors, values, record
end

end
