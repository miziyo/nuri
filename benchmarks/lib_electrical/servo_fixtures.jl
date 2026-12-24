# 작업 312u: RC Servo 시험 회로와 PC Simscape 기록 읽기.
#
# 사례는 PC 측정 스크립트 benchmarks/matlab/lib_electrical_312t_probe.m의 servo_cases와 같다 (docs/problems/312t-pc-probe.md).
# 펄스 5 V, 20 ms마다 (지연 1 ms, 오름·내림 1 µs). 요구 각 θ의 펄스 폭은 (550 + θ/180·1780) µs − 0.8 µs다 (문턱 3 V에서
# 잰 폭과 PW의 차이). 처음 각 90도. 미는 토크는 시각표 사이를 직선으로 잇는다.
module ElectricalServoFixtures

using NuriNetwork
using NuriSystem

export SERVO_CASES, servo_system, record_servo, servo_errors

demand_width_s(degree) = (550 + degree / 180 * 1780) * 1e-6 - 0.8e-6

train(volt, width_s) = (; kind=:pulse, volt, width_s)
demand(degree) = train(5.0, demand_width_s(degree))
const LOST = (; kind=:table, times_s=[0, 0.001, 0.001001, 0.003, 0.003001, 0.021, 0.021001, 0.0225, 0.022501, 0.1],
    values=[0, 0, 5, 5, 0, 0, 5, 5, 0, 0])
battery(volt) = (; kind=:battery, volt)
const BROWNOUT = (; kind=:table, times_s=[0, 0.05, 0.051, 0.15, 0.151], values=[4.8, 4.8, 0, 0, 4.8])
const OPEN = (; kind=:open)

# 이름 => (servo 키워드, 신호, 전원, 축 관성, 미는 토크 (시각, 값), 끝 시각, 걸음 수)
const SERVO_CASES = Dict{String, NamedTuple}(
    "rc_step" => (; keywords=(;), signal=demand(100), supply=battery(4.8), inertia=0.0, push=nothing, stop=0.1, steps=2000),
    "rc_resolution" => (; keywords=(; resolution_deg=2), signal=demand(100), supply=battery(4.8), inertia=0.0,
        push=nothing, stop=0.1, steps=2000),
    "rc_error" => (; keywords=(; measurement_error_deg=3), signal=demand(100), supply=battery(4.8), inertia=0.0,
        push=nothing, stop=0.1, steps=2000),
    "rc_inertia" => (; keywords=(;), signal=demand(100), supply=battery(4.8), inertia=1e-4, push=nothing, stop=0.15,
        steps=6000),
    "rc_supply6" => (; keywords=(;), signal=demand(120), supply=battery(6.0), inertia=0.0, push=nothing, stop=0.15,
        steps=1500),
    "rc_supply1" => (; keywords=(;), signal=demand(120), supply=battery(1.0), inertia=0.0, push=nothing, stop=0.3,
        steps=1500),
    "rc_parameters" => (; keywords=(; stall_torque_N_m=5 * 0.0981, time_60_deg_s=0.2, backdrive_torque_N_m=0.2 * 0.0981,
        gear_ratio=100), signal=demand(120), supply=battery(4.8), inertia=0.0, push=nothing, stop=0.15, steps=1500),
    "rc_load" => (; keywords=(;), signal=demand(180), supply=battery(4.8), inertia=0.0,
        push=([0, 0.02, 0.025], [0, 0, -0.12]), stop=0.5, steps=5000),
    "rc_push" => (; keywords=(;), signal=demand(96), supply=battery(4.8), inertia=1e-4,
        push=([0, 0.1, 0.4], [0, 0, 0.4]), stop=0.4, steps=8000),
    "rc_unpowered" => (; keywords=(;), signal=demand(96), supply=battery(0.0), inertia=1e-3,
        push=([0, 0.1, 0.4], [0, 0, 0.4]), stop=0.4, steps=2000),
    "rc_open" => (; keywords=(;), signal=demand(96), supply=OPEN, inertia=1e-3, push=([0, 0.1, 0.4], [0, 0, 0.1]),
        stop=0.4, steps=2000),
    "rc_long" => (; keywords=(; pulse_width_range_s=[1000e-6, 2000e-6]), signal=train(5.0, 2.4e-3),
        supply=battery(4.8), inertia=0.0, push=nothing, stop=0.5, steps=2000),
    "rc_short" => (; keywords=(; pulse_width_range_s=[1000e-6, 2000e-6]), signal=train(5.0, 0.5e-3),
        supply=battery(4.8), inertia=0.0, push=nothing, stop=0.5, steps=2000),
    "rc_endstop" => (; keywords=(; endstop_angles_deg=[60, 100]), signal=demand(180), supply=battery(4.8), inertia=0.0,
        push=nothing, stop=0.1, steps=2000),
    "rc_weak_pulse" => (; keywords=(;), signal=train(2.9, 2e-3), supply=battery(4.8), inertia=0.0, push=nothing,
        stop=0.1, steps=1000),
    "rc_lost" => (; keywords=(;), signal=LOST, supply=battery(4.8), inertia=0.0, push=nothing, stop=0.2, steps=2000),
    "rc_brownout" => (; keywords=(;), signal=demand(180), supply=BROWNOUT, inertia=0.0, push=nothing, stop=0.3,
        steps=3000),
    "rc_inside" => (; keywords=(; initial_angle_deg=95.92), signal=demand(96.0674), supply=battery(4.8), inertia=0.0,
        push=nothing, stop=0.05, steps=1000))

# 시각표 (t, τ)를 직선으로 잇는 신호: 시각마다 기울기를 바꾸는 Ramp 합. 마지막 시각 뒤에는 값을 유지한다.
function push_signal!(system, times_s, values)
    slopes = [(values[k + 1] - values[k]) / (times_s[k + 1] - times_s[k]) for k in 1:(length(times_s) - 1)]
    push!(slopes, 0.0)
    add_block!(system, "push", Sum(ones(Int, length(slopes))))
    for k in eachindex(slopes)
        change = k == 1 ? slopes[1] : slopes[k] - slopes[k - 1]
        add_block!(system, "push_$k", Ramp(; slope=change, start_time_s=times_s[k], initial_output=k == 1 ? values[1] : 0.0))
        connect!(system, ("push_$k", 1), ("push", k))
    end
    return system
end

function servo_system(name; keywords...)
    case = SERVO_CASES[name]
    network = PhysicalNetwork()
    system = BlockSystem()
    signal = case.signal
    if signal.kind === :pulse
        add_component!(network, "pulse", PulseVoltageSource(; initial_V=0, pulsed_V=signal.volt, delay_s=1e-3,
            rise_s=1e-6, fall_s=1e-6, width_s=signal.width_s, period_s=20e-3), "signal", "ground")
    else
        add_component!(network, "pulse", PiecewiseLinearVoltageSource(; times_s=signal.times_s,
            voltages_V=signal.values), "signal", "ground")
    end
    supply = case.supply
    if supply.kind === :battery
        add_component!(network, "battery", DCVoltageSource(; voltage_V=supply.volt), "battery", "ground")
    elseif supply.kind === :table
        add_component!(network, "battery", PiecewiseLinearVoltageSource(; times_s=supply.times_s,
            voltages_V=supply.values), "battery", "ground")
    else
        add_component!(network, "battery", Resistor(; resistance_Ohm=1e6), "battery", "ground")
    end
    add_component!(network, "supply_current", CurrentSensor(), "battery", "vp")
    add_component!(network, "servo", RCServo(; case.keywords..., instrumented=true, keywords...), "signal", "vp",
        "ground", "shaft", "ground")
    if case.inertia > 0
        add_component!(network, "load", Inertia(; inertia_kg_m2=case.inertia), "shaft")
    end
    if case.push !== nothing
        add_component!(network, "push", ControlledTorqueSource(), "ground", "shaft")
    end
    add_block!(system, "net", NetworkBlock(network))
    if case.push !== nothing
        push_signal!(system, case.push...)
        connect!(system, ("push", 1), ("net", 1))
    end
    return system
end

function record_servo(name)
    lines = readlines(joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_312t_$(name).csv"))
    header = split(lines[1], ',')
    data = reduce(hcat, [parse.(Float64, split(line, ',')) for line in lines[2:end]])
    return Dict(String(header[k]) => data[k, :] for k in eachindex(header))
end

# (기록 열, 회로망 출력 행): 전원 전류, 각, 요구 각, 펄스 폭.
const SERVO_COLUMNS = [("supply_A", 1), ("angle_deg", 2), ("demand_deg", 3), ("pulse_width_ms", 4)]

# 열마다 최대 차이 (기록 단위). 끝 시각의 마지막 점까지 비교한다.
function servo_errors(name, solver; keywords...)
    record = record_servo(name)
    times_s = record["t_s"]
    result = simulate(servo_system(name; keywords...), solver; t_end=times_s[end], n_steps=length(times_s) - 1)
    values = result.outputs["net"]
    return Dict(column => maximum(abs, values[row, :] .- record[column]) for (column, row) in SERVO_COLUMNS), values,
        record
end

end
