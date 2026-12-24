# 작업 312z: Simplified Generator 시험 회로와 PC Simscape 기록 읽기.
#
# 사례는 PC 측정 스크립트 benchmarks/matlab/lib_electrical_312z_probe.m의 generator_cases와 같다 (docs/problems/312z-pc-probe.md
# 2절). 블록 기본값, 전력 지령 0.5 pu, 중성점과 케이스는 접지.
# - gn_no_load: 축을 2π 30 rad/s로 돌린다. 상마다 10 kΩ (Y, 별점은 1 kΩ으로 접지).
# - gn_load, gn_short: gn_no_load에 0.1 s에 상마다 5 Ω / 0.01 Ω을 스위치 (닫힘 1 mΩ, 열림 1e-8 S)로 별점에 더한다.
# - gn_shaft: 축 자유 (처음 188.5 rad/s), 축에 −100 N·m (기록의 축 토크 값), 상마다 5 Ω (별점은 1 kΩ으로 접지).
# Simscape는 θ의 시작값을 시작 풀이에서 정한다. 사례마다 기록 t = 0의 θ를 시작값으로 준다.
module ElectricalSimplifiedGeneratorFixtures

using NuriNetwork
using NuriSystem

export GENERATOR_CASES, generator_system, record_generator, generator_errors

# 이름 => (축 구동, 0.1 s에 더하는 상 저항 [Ω] (없으면 nothing), 끝 시각)
const GENERATOR_CASES = Dict{String, NamedTuple}(
    "gn_no_load" => (; drive=:speed, switched_Ohm=nothing),
    "gn_load" => (; drive=:speed, switched_Ohm=5.0),
    "gn_short" => (; drive=:speed, switched_Ohm=0.01),
    "gn_shaft" => (; drive=:torque, switched_Ohm=nothing))

const GENERATOR_SPEED_RAD_S = 60pi
const GENERATOR_SWITCH_S = 0.1

function generator_system(name; keywords...)
    case = GENERATOR_CASES[name]
    record = record_generator(name)
    network = PhysicalNetwork()
    start_speed = case.drive === :speed ? GENERATOR_SPEED_RAD_S : 188.5
    generator = SimplifiedGenerator(; initial_angle_rad=record["angle_rad"][1], initial_speed_rad_s=start_speed,
        instrumented=true, keywords...)
    for phase in ("a", "b", "c")
        add_component!(network, "v_$phase", VoltageSensor(), "g$phase", "ground")
    end
    for phase in ("a", "b", "c")
        add_component!(network, "i_$phase", CurrentSensor(), "g$phase", phase)
    end
    add_component!(network, "generator", generator, "shaft", "ground", "ga", "gb", "gc", "ground")
    if case.drive === :speed
        # 이상 각속도 원천을 축에 바로 달면 축 속도 상태가 입력에 묶여 (종속 상태) 풀 수 없다. 아주 단단한 감쇠기
        # (1e8 N·m·s/rad)로 잇는다: 속도 차이는 τ/B ≤ 4e-6 rad/s, 시정수 J/B = 1e-8 s.
        add_component!(network, "drive", ControlledAngularVelocitySource(), "drive", "ground")
        add_component!(network, "coupling", RotationalDamper(; damping_N_m_s_rad=1e8), "drive", "shaft")
    else
        add_component!(network, "push", ControlledTorqueSource(), "shaft", "ground")
    end
    load_Ohm = case.drive === :speed ? 1e4 : 5.0
    for phase in ("a", "b", "c")
        add_component!(network, "load_$phase", Resistor(; resistance_Ohm=load_Ohm), phase, "star")
    end
    add_component!(network, "star_R", Resistor(; resistance_Ohm=1e3), "star", "ground")
    if case.switched_Ohm !== nothing
        for phase in ("a", "b", "c")
            add_component!(network, "extra_$phase", Resistor(; resistance_Ohm=case.switched_Ohm), phase, "s$phase")
            add_component!(network, "switch_$phase", ElectricalSwitch(; closed_resistance_Ohm=1e-3,
                open_conductance_S=1e-8, threshold=0.5), "s$phase", "star")
        end
    end
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    add_block!(system, "order", Constant(0.5))
    connect!(system, ("order", 1), ("net", 1))
    add_block!(system, "shaft", Constant(case.drive === :speed ? GENERATOR_SPEED_RAD_S : -100.0))
    connect!(system, ("shaft", 1), ("net", 2))
    if case.switched_Ohm !== nothing
        add_block!(system, "close", Step(GENERATOR_SWITCH_S, 0.0, 1.0; zero_crossing=true))
        for k in 3:5
            connect!(system, ("close", 1), ("net", k))
        end
    end
    return system
end

function record_generator(name)
    lines = readlines(joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_312z_$(name).csv"))
    header = split(lines[1], ',')
    data = reduce(hcat, [parse.(Float64, split(line, ',')) for line in lines[2:end]])
    return Dict(String(header[k]) => data[k, :] for k in eachindex(header))
end

# (기록 열, 회로망 출력 행).
const GENERATOR_COLUMNS = [("va_V", 1), ("vb_V", 2), ("vc_V", 3), ("i_out_a_A", 4), ("i_out_b_A", 5),
    ("i_out_c_A", 6), ("e_inner_a_V", 7), ("e_inner_b_V", 8), ("e_inner_c_V", 9), ("shaft_rad_per_s", 10),
    ("shaft_torque_Nm", 11), ("electric_torque_Nm", 12), ("filtered_power_W", 13), ("mechanical_power_pu", 14),
    ("speed_change_pu", 15), ("angle_rad", 16)]

# 열마다 (최대 차이)/(기록 최대 크기). 각 θ는 절대 차이 [rad]다. 기록 t = 0 점과 스위치 시각 (0.1 s)의 점은 뺀다
# (Simscape 기록은 스위치가 닫힌 뒤의 대수 값을 그 시각에 적는다).
function generator_errors(name, solver; keywords...)
    record = record_generator(name)
    times_s = record["t_s"]
    result = simulate(generator_system(name; keywords...), solver; t_end=times_s[end], n_steps=length(times_s) - 1)
    values = result.outputs["net"]
    switched = GENERATOR_CASES[name].switched_Ohm !== nothing
    kept = [k > 1 && (!switched || abs(times_s[k] - GENERATOR_SWITCH_S) > 1e-9) for k in eachindex(times_s)]
    errors = Dict{String, Float64}()
    for (column, row) in GENERATOR_COLUMNS
        scale = column == "angle_rad" ? 1.0 : max(maximum(abs, record[column]), 1e-9)
        errors[column] = maximum(abs, values[row, kept] .- record[column][kept]) / scale
    end
    return errors, values, record
end

end
