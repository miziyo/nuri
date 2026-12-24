# 작업 313a: Piezo Linear·Rotary Actuator 시험 회로와 PC Simscape 기록 읽기.
#
# 사례는 PC 측정 스크립트 benchmarks/matlab/lib_electrical_312z_probe.m의 piezo_cases와 같다
# (docs/problems/312z-pc-probe.md 5절). 입력은 주파수 f, 전압 실효값 V (이 순서). 속도를 정한 사례는 f, V, 속도를
# 1 s 동안 직선으로 바꾼다. 축이 자유인 사례는 f를 고정하고 0.01 s에 V를 켜고 중간에 끈다 (계단 두 개의 합이라 끈
# 뒤에는 정확히 0이다). 기록 열: f, V, 전류 실효값, 속도, 부품으로 들어가는 힘 (토크) = −(작동 힘, 관성 제외).
module ElectricalPiezoActuatorFixtures

using NuriNetwork
using NuriSystem

include(joinpath(@__DIR__, "generic_actuator_fixtures.jl"))
using .ElectricalGenericActuatorFixtures: RampAcrossSource

export PIEZO_ACTUATOR_CASES, piezo_actuator_system, record_piezo_actuator, piezo_actuator_errors

line(first, last) = (; start=first, slope=last - first)

linear_case(hertz, volt, speed) = (; linear=true, hertz=line(hertz...), volt=line(volt...), speed=line(speed...),
    switch=nothing, stop=1.0, steps=999)
rotary_case(hertz, volt, speed) = (; linear=false, hertz=line(hertz...), volt=line(volt...), speed=line(speed...),
    switch=nothing, stop=1.0, steps=999)

# 이름 => (직선형, f (시작, 기울기), V, 속도 또는 nothing, 켜고 끄기 (값, 켜는 시각, 끄는 시각), 끝 시각, 걸음 수)
const PIEZO_ACTUATOR_CASES = Dict{String, NamedTuple}(
    "pz_l_speed" => linear_case((92e3, 92e3), (5.7, 5.7), (-0.1, 0.3)),
    "pz_l_frequency" => linear_case((85e3, 100e3), (5.7, 5.7), (0.02, 0.02)),
    "pz_l_voltage" => linear_case((92e3, 92e3), (-8.0, 8.0), (0.02, 0.02)),
    "pz_l_hold" => linear_case((92e3, 92e3), (0.0, 0.0), (-0.05, 0.05)),
    "pz_l_free" => (; linear=true, hertz=line(92e3, 92e3), volt=nothing, speed=nothing, switch=(5.7, 0.01, 0.02),
        stop=0.03, steps=3000),
    "pz_r_speed" => rotary_case((40e3, 40e3), (130.0, 130.0), (-10.0, 30.0)),
    "pz_r_offset" => rotary_case((40.5e3, 40.5e3), (130.0, 130.0), (-10.0, 30.0)),
    "pz_r_frequency" => rotary_case((38e3, 42e3), (130.0, 130.0), (5.0, 5.0)),
    "pz_r_voltage" => rotary_case((40e3, 40e3), (-130.0, 130.0), (5.0, 5.0)),
    "pz_r_hold" => rotary_case((40e3, 40e3), (0.0, 0.0), (-1.0, 1.0)),
    "pz_r_free" => (; linear=false, hertz=line(40e3, 40e3), volt=nothing, speed=nothing, switch=(130.0, 0.01, 0.06),
        stop=0.1, steps=2000))

piezo_device(case; keywords...) = case.linear ? PiezoLinearActuator(; keywords...) :
    PiezoRotaryActuator(; keywords...)

"""
    piezo_actuator_system(name; keywords...)

시험 회로의 BlockSystem이다. 회로망 입력 (f, V). 출력: 전류 실효값 [A], 속도, 속도를 정한 사례는 속도원이 이동자를
미는 힘 (토크).
"""
function piezo_actuator_system(name; keywords...)
    case = PIEZO_ACTUATOR_CASES[name]
    domain = case.linear ? MechanicalTranslational : MechanicalRotational
    initial = case.speed === nothing ? 0.0 : case.speed.start
    network = PhysicalNetwork()
    if case.linear
        device = piezo_device(case; initial_speed_m_s=initial, keywords...)
    else
        device = piezo_device(case; initial_speed_rad_s=initial, keywords...)
    end
    add_component!(network, "device", device, "shaft", "ground")
    if case.speed !== nothing
        add_component!(network, "drive", RampAcrossSource{domain}(case.speed.start, case.speed.slope), "drive",
            "ground")
        sensor = case.linear ? ForceSensor() : TorqueSensor()
        add_component!(network, "load", sensor, "drive", "shaft")
    end
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    add_block!(system, "hertz", Ramp(; slope=case.hertz.slope, start_time_s=0.0, initial_output=case.hertz.start))
    connect!(system, ("hertz", 1), ("net", 1))
    if case.switch === nothing
        add_block!(system, "volt", Ramp(; slope=case.volt.slope, start_time_s=0.0, initial_output=case.volt.start))
        connect!(system, ("volt", 1), ("net", 2))
    else
        level, on_s, off_s = case.switch
        add_block!(system, "on", Step(on_s, 0.0, level; zero_crossing=true))
        add_block!(system, "off", Step(off_s, 0.0, -level; zero_crossing=true))
        add_block!(system, "volt", Sum([1, 1]))
        connect!(system, ("on", 1), ("volt", 1))
        connect!(system, ("off", 1), ("volt", 2))
        connect!(system, ("volt", 1), ("net", 2))
    end
    return system
end

function record_piezo_actuator(name)
    lines = readlines(joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_312z_$(name).csv"))
    header = split(lines[1], ',')
    data = reduce(hcat, [parse.(Float64, split(line, ',')) for line in lines[2:end]])
    return Dict(String(header[k]) => data[k, :] for k in eachindex(header))
end

"""
    piezo_actuator_errors(name, solver; keywords...)

열마다 최대 차이 (기록 단위)를 돌려준다. 비교: 전류 실효값, 속도, 속도를 정한 사례의 힘 (토크). 센서가 잰 힘은
관성 힘 m dv/dt를 포함하므로 m × (속도원 기울기)를 빼서 기록 (관성 제외)과 맞춘다. 축이 자유인 사례는 전압을
켜고 끄는 두 시각의 점을 뺀다 (Nuri는 사건 시각에 사건 전 값을, Simscape는 사건 뒤 값을 적는다).
"""
function piezo_actuator_errors(name, solver; keywords...)
    case = PIEZO_ACTUATOR_CASES[name]
    record = record_piezo_actuator(name)
    times_s = record["t_s"]
    system = piezo_actuator_system(name; keywords...)
    result = simulate(system, solver; t_end=case.stop, n_steps=case.steps)
    values = result.outputs["net"]
    speed_column = case.linear ? "speed_m_per_s" : "speed_rad_per_s"
    load_column = case.linear ? "force_into_block_N" : "torque_into_block_Nm"
    errors = Dict("i_rms_A" => 0.0, speed_column => 0.0)
    if case.speed !== nothing
        errors[load_column] = 0.0
        inertia = piezo_device(case; keywords...).inertia
    end
    for k in eachindex(times_s)
        column = findfirst(t -> abs(t - times_s[k]) <= 1e-9 * case.stop, result.t)
        if column === nothing
            continue
        end
        # 켜고 끄는 순간의 점은 뺀다: Nuri 출력은 사건 직전 값 (왼쪽 극한), Simscape 기록은 사건 직후 값이다.
        if case.switch !== nothing && (times_s[k] == case.switch[2] || times_s[k] == case.switch[3])
            continue
        end
        errors["i_rms_A"] = max(errors["i_rms_A"], abs(values[1, column] - record["i_rms_A"][k]))
        errors[speed_column] = max(errors[speed_column], abs(values[2, column] - record[speed_column][k]))
        if case.speed !== nothing
            load = values[3, column] - inertia * case.speed.slope
            errors[load_column] = max(errors[load_column], abs(load - record[load_column][k]))
        end
    end
    return errors, values, record
end

end
