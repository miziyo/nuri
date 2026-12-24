# 작업 313a: Generic Rotary·Linear Actuator 시험 회로와 PC Simscape 기록 읽기.
#
# 사례는 PC 측정 스크립트 benchmarks/matlab/lib_electrical_312z_probe.m의 generic_cases와 같다
# (docs/problems/312z-pc-probe.md 4절). 전원 + 단자는 p, − 단자와 케이스는 접지다. 기록 열: 전원 전압, + 단자로
# 들어가는 전류, 축 속도, 전기 토크 (힘), 포트 토크 (힘) = J dω/dt + λ ω − T (축을 미는 바깥 토크).
# 속도를 정한 사례는 이상적인 속도원 (시각의 직선 함수)으로 축을 돌린다.
module ElectricalGenericActuatorFixtures

using NuriNetwork
using NuriSystem
import NuriNetwork: port_domains, component_internals, evaluate!, time_derivative!

export GENERIC_ACTUATOR_CASES, generic_actuator_system, record_generic_actuator, generic_actuator_errors,
    RampAcrossSource

"""
    RampAcrossSource

시험용 위치량 원천 (도메인 D, 생성은 `RampAcrossSource{D}(start, slope)`) e_R − e_C = start + slope t다. 시간 미분을 알려 주므로 관성 상태를 가진 부품을 바로 돌릴 수 있다
(입력으로 주는 속도원은 입력의 미분을 몰라 쓸 수 없다).
"""
struct RampAcrossSource{D} <: NuriNetwork.Component
    start::Float64
    slope::Float64
end

port_domains(::RampAcrossSource{D}) where {D} = (D, D)
component_internals(::RampAcrossSource) = 1

@inline function evaluate!(residual, jacobian, component::RampAcrossSource, view, point, mode)
    value = component.start + component.slope * point.t
    return NuriNetwork.evaluate_across_source!(residual, jacobian, view, point, value)
end

@inline function time_derivative!(rate, component::RampAcrossSource, view, point, mode)
    return NuriNetwork.add_equation!(rate, view, 1, -component.slope)
end

ramp(first, last, duration_s) = (; start=first, slope=(last - first) / duration_s)
constant(value) = (; start=value, slope=0.0)

const RPM = pi / 30
const AVERAGE = (; current_model=:average)
const PWM = (; current_model=:pwm)

# 이름 => (직선형, 키워드, 전압 (시작, 기울기), 속도 (시작, 기울기) 또는 nothing (축 자유), 끝 시각, 걸음 수)
const GENERIC_ACTUATOR_CASES = Dict{String, NamedTuple}(
    "ga_r_speed" => (; linear=false, keywords=AVERAGE, volt=constant(12.0), speed=ramp(-250.0, 350.0, 1.0),
        stop=1.0, steps=1000),
    "ga_r_pwm" => (; linear=false, keywords=PWM, volt=constant(12.0), speed=ramp(-250.0, 350.0, 1.0), stop=1.0,
        steps=1000),
    "ga_r_table" => (; linear=false, keywords=(; AVERAGE..., speeds_rad_s=[-1000, 0, 1000, 2000, 3000] .* RPM,
        torques_N_m=[0.05, 0.04, 0.025, 0.012, -0.004]), volt=constant(6.0), speed=ramp(-250.0, 350.0, 1.0),
        stop=1.0, steps=1000),
    "ga_l_speed" => (; linear=true, keywords=AVERAGE, volt=constant(12.0), speed=ramp(-20.0, 40.0, 1.0), stop=1.0,
        steps=1000),
    "ga_r_voltage" => (; linear=false, keywords=AVERAGE, volt=ramp(-20.0, 20.0, 1.0), speed=constant(50.0),
        stop=1.0, steps=999),
    "ga_r_voltage_pwm" => (; linear=false, keywords=PWM, volt=ramp(-20.0, 20.0, 1.0), speed=constant(50.0),
        stop=1.0, steps=999),
    "ga_r_free" => (; linear=false, keywords=(; AVERAGE..., damping_N_m_s_rad=1e-5), volt=constant(12.0),
        speed=nothing, stop=4.0, steps=1000))

"""
    generic_actuator_system(name; keywords...)

시험 회로의 BlockSystem이다. 출력: 전류 [A] (p → 부품 +), 축 속도, 축을 미는 바깥 토크 (힘). 축이 자유이면 셋째
출력은 0이다.
"""
function generic_actuator_system(name; keywords...)
    case = GENERIC_ACTUATOR_CASES[name]
    domain = case.linear ? MechanicalTranslational : MechanicalRotational
    network = PhysicalNetwork()
    add_component!(network, "supply", RampAcrossSource{Electrical}(case.volt.start, case.volt.slope), "p", "ground")
    add_component!(network, "current", CurrentSensor(), "p", "vp")
    # 속도를 정한 사례는 처음 속도를 속도원과 맞춘다.
    initial = case.speed === nothing ? 0.0 : case.speed.start
    if case.linear
        device = GenericLinearActuator(; case.keywords..., initial_speed_m_s=initial, keywords...)
    else
        device = GenericRotaryActuator(; case.keywords..., initial_speed_rad_s=initial, keywords...)
    end
    add_component!(network, "device", device, "vp", "ground", "shaft", "ground")
    if case.linear
        add_component!(network, "motion", TranslationalMotionSensor(), "shaft", "ground")
    else
        add_component!(network, "motion", RotationalMotionSensor(), "shaft", "ground")
    end
    if case.speed !== nothing
        add_component!(network, "drive", RampAcrossSource{domain}(case.speed.start, case.speed.slope), "drive",
            "ground")
        if case.linear
            add_component!(network, "load", ForceSensor(), "drive", "shaft")
        else
            add_component!(network, "load", TorqueSensor(), "drive", "shaft")
        end
    end
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    return system
end

function record_generic_actuator(name)
    lines = readlines(joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_312z_$(name).csv"))
    header = split(lines[1], ',')
    data = reduce(hcat, [parse.(Float64, split(line, ',')) for line in lines[2:end]])
    return Dict(String(header[k]) => data[k, :] for k in eachindex(header))
end

"""
    generic_actuator_errors(name, solver; keywords...)

열마다 최대 차이 (기록 단위)와 판정에서 뺀 점의 표시를 돌려준다. 비교: 전류 i_A, 속도, 포트 토크 (힘).
모든 기록 점을 비교한다. ga_r_voltage_pwm도 PWM 문턱 6 V 근처와 V = 0 근처의 점을 빼지 않는다 (기록 간격이 문턱과
0을 정확히 밟지 않고, 문턱은 모드 사건으로 잡으므로 근처 점도 맞는다).
"""
function generic_actuator_errors(name, solver; keywords...)
    case = GENERIC_ACTUATOR_CASES[name]
    record = record_generic_actuator(name)
    times_s = record["t_s"]
    result = simulate(generic_actuator_system(name; keywords...), solver; t_end=case.stop, n_steps=case.steps)
    values = result.outputs["net"]
    model_times_s = result.t
    speed_column = case.linear ? "speed_m_per_s" : "speed_rad_per_s"
    load_column = case.linear ? "port_force_N" : "port_torque_Nm"
    errors = Dict("i_A" => 0.0, speed_column => 0.0, load_column => 0.0)
    for k in eachindex(times_s)
        # 기록 시각과 같은 모델 시각 (등간격 출력)을 찾는다.
        column = findfirst(t -> abs(t - times_s[k]) <= 1e-9 * max(1.0, case.stop), model_times_s)
        if column === nothing
            continue
        end
        errors["i_A"] = max(errors["i_A"], abs(values[1, column] - record["i_A"][k]))
        errors[speed_column] = max(errors[speed_column], abs(values[2, column] - record[speed_column][k]))
        if case.speed !== nothing
            # 센서는 drive에서 shaft로 흐르는 토크를 잰다: 축을 미는 토크다.
            errors[load_column] = max(errors[load_column], abs(values[4, column] - record[load_column][k]))
        end
    end
    return errors, values, record
end

end
