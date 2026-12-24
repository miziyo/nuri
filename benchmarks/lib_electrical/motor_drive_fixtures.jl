# 작업 313d: Motor & Drive (System Level) 시험 회로와 PC Simscape 기록 읽기.
#
# 사례는 PC 측정 스크립트 benchmarks/matlab/lib_electrical_313c_probe.m의 drive_cases와 같다
# (docs/problems/313c-pc-probe.md 6절). 24 V 직류 전원, 케이스는 접지다. 기록 열: 단자 전압, + 단자로 들어가는 전류,
# 속도, 지연한 지령, 한계, 전기 토크, 포트 토크 (축을 미는 바깥 토크 = J dω/dt + λ ω − T), 소산 전력 (P_loss + λ ω²).
# 속도를 정한 사례는 이상적인 속도원 (시각의 직선 함수)으로 축을 돌린다.
module ElectricalMotorDriveFixtures

using NuriNetwork
using NuriSystem
import NuriNetwork: port_domains, component_internals, evaluate!, time_derivative!

export MOTOR_DRIVE_CASES, motor_drive_system, record_motor_drive, motor_drive_errors

"""
    DriveRampAcrossSource

시험용 각속도 원천 ω_R − ω_C = start + slope t다. 시간 미분을 알려 주므로 관성 상태를 가진 부품을 바로 돌릴 수 있다.
"""
struct DriveRampAcrossSource <: NuriNetwork.Component
    start::Float64
    slope::Float64
end

port_domains(::DriveRampAcrossSource) = (MechanicalRotational, MechanicalRotational)
component_internals(::DriveRampAcrossSource) = 1

@inline function evaluate!(residual, jacobian, component::DriveRampAcrossSource, view, point, mode)
    return NuriNetwork.evaluate_across_source!(residual, jacobian, view, point, component.start + component.slope * point.t)
end

@inline function time_derivative!(rate, component::DriveRampAcrossSource, view, point, mode)
    return NuriNetwork.add_equation!(rate, view, 1, -component.slope)
end

const SUPPLY_V = 24.0
const SINGLE = (; efficiency_percent=80, efficiency_speed_rad_s=300, efficiency_torque_N_m=0.05, iron_loss_W=0.4,
    base_loss_W=0.3)
const FAST = (; time_constant_s=1e-4)
const WIDE = (; limit_torques_N_m=[0.10, 0.08, 0.05, 0.04], limit_speeds_rad_s=[0, 200, 500, 1500])

# md_free의 처음 지연 지령: Simscape 초기화가 T_f(0)을 거의 λ ω₀ (= 1e-3 N·m)로 정했다 (기록 t = 0 값을 그대로 쓴다).
const MD_FREE_INITIAL_TORQUE_N_M = 0.000999974209045

speed_sweep(last) = (; start=-last, slope=2last)
speed_constant(value) = (; start=value, slope=0.0)

# 이름 => (키워드, 속도 (시작, 기울기) 또는 nothing (축 자유), 지령, 스위치 계단 시각 또는 nothing, 끝 시각)
# 지령: (:constant, 값), (:step, 시각, 값), (:ramp, 시작, 끝), (:sine, 진폭, 주파수 [Hz]).
const MOTOR_DRIVE_CASES = Dict{String, NamedTuple}(
    "md_step" => (; keywords=SINGLE, speed=speed_constant(100.0), order=(:step, 0.02, 0.05), switch=nothing,
        stop=0.2),
    "md_speed" => (; keywords=(; SINGLE..., FAST...), speed=speed_sweep(900.0), order=(:constant, 0.2),
        switch=nothing, stop=1.0),
    "md_power" => (; keywords=(; SINGLE..., FAST..., limit_model=:torque_power, max_torque_N_m=0.1, max_power_W=30),
        speed=speed_sweep(900.0), order=(:constant, 0.2), switch=nothing, stop=1.0),
    "md_loss" => (; keywords=(; FAST..., WIDE..., loss_model=:loss_table), speed=speed_sweep(1300.0),
        order=(:constant, 0.039), switch=nothing, stop=1.0),
    "md_loss_torque" => (; keywords=(; FAST..., loss_model=:loss_table), speed=speed_constant(50.0),
        order=(:ramp, -0.12, 0.12), switch=nothing, stop=1.0),
    "md_efficiency" => (; keywords=(; FAST..., loss_model=:efficiency_table), speed=speed_sweep(500.0),
        order=(:constant, 0.045), switch=nothing, stop=1.0),
    "md_envelope" => (; keywords=(; SINGLE..., FAST..., limit_model=:table_2d), speed=speed_sweep(900.0),
        order=(:constant, 0.2), switch=nothing, stop=1.0),
    "md_overtorque" => (; keywords=(; SINGLE..., time_constant_s=1e-3, overtorque=true,
        intermittent_torques_N_m=[0.3, 0.24, 0.15, 0], overtorque_time_s=0.05, recovery_time_s=0.12),
        speed=speed_constant(100.0), order=(:sine, 0.2, 4.0), switch=nothing, stop=1.0),
    "md_switch" => (; keywords=(; SINGLE..., enable_switch=true), speed=speed_constant(100.0),
        order=(:constant, 0.05), switch=0.1, stop=0.2),
    "md_free" => (; keywords=(; SINGLE..., inertia_kg_m2=1e-4, initial_speed_rad_s=100.0,
        initial_torque_N_m=MD_FREE_INITIAL_TORQUE_N_M), speed=nothing,
        order=(:step, 0.05, 0.05), switch=nothing, stop=0.5))

function order_block(order, stop_s)
    kind = order[1]
    if kind === :constant
        return Constant(order[2])
    elseif kind === :step
        return Step(order[2], 0.0, order[3]; zero_crossing=true)
    elseif kind === :ramp
        return Ramp(; slope=(order[3] - order[2]) / stop_s, start_time_s=0.0, initial_output=order[2])
    end
    return SineWave(; amplitude=order[2], frequency_Hz=order[3])
end

"""
    motor_drive_system(name; keywords...)

시험 회로의 BlockSystem이다. 출력: 전류 [A], 속도, 지연한 지령, 한계, 전기 토크, 소산 전력, (속도를 정한 사례)
속도원이 축을 미는 토크.
"""
function motor_drive_system(name; keywords...)
    case = MOTOR_DRIVE_CASES[name]
    network = PhysicalNetwork()
    system = BlockSystem()
    add_component!(network, "supply", DCVoltageSource(; voltage_V=SUPPLY_V), "supply", "ground")
    add_component!(network, "current", CurrentSensor(), "supply", "p")
    initial = case.speed === nothing ? (;) : (; initial_speed_rad_s=case.speed.start)
    device = MotorDriveSystemLevel(; case.keywords..., initial..., instrumented=true, keywords...)
    add_component!(network, "device", device, "p", "ground", "shaft", "ground")
    if case.speed !== nothing
        add_component!(network, "drive", DriveRampAcrossSource(case.speed.start, case.speed.slope), "drive", "ground")
        add_component!(network, "load", TorqueSensor(), "drive", "shaft")
    end
    add_block!(system, "net", NetworkBlock(network))
    add_block!(system, "order", order_block(case.order, case.stop))
    connect!(system, ("order", 1), ("net", 1))
    if case.switch !== nothing
        add_block!(system, "switch", Step(case.switch, 1.0, 0.0; zero_crossing=true))
        connect!(system, ("switch", 1), ("net", 2))
    end
    return system
end

function record_motor_drive(name)
    lines = readlines(joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_313c_$(name).csv"))
    header = split(lines[1], ',')
    data = reduce(hcat, [parse.(Float64, split(line, ',')) for line in lines[2:end]])
    return Dict(String(header[k]) => data[k, :] for k in eachindex(header))
end

# (기록 열, 모델 출력 행)
const DRIVE_COLUMNS = [("i_A", 1), ("speed_rad_per_s", 2), ("lagged_order_Nm", 3), ("limit_Nm", 4),
    ("electric_torque_Nm", 5), ("loss_W", 6), ("port_torque_Nm", 7)]

"""
    motor_drive_skipped(name, column, time_s, speed_rad_s, torque_N_m)

판정에서 빼는 점이면 참이다.
- 한계 기록의 t = 0 (모든 사례)과 md_step의 0–0.02 s (계단 시각 포함): 기록이 갱신되지 않았다 (지령이 0이라 토크에는
  영향이 없다, 측정 문서 9절).
- md_switch의 스위치 시각 (0.1 s) 한 점의 전류, 전기 토크, 소산 전력, 포트 토크: 기록은 사건 뒤 값 (켜짐), 모델 출력은
  사건 직전 값 (꺼짐)을 적는다.
- md_loss, md_efficiency에서 ω' = sign(T) ω가 손실 표의 가장 낮은 속도 (−400 rad/s)보다 작은 점의 전류와 소산 전력:
  Simscape는 거울처럼 접어 읽고 Nuri는 끝 값으로 고정한다 (측정 문서 8절, 정한 결정).
"""
function motor_drive_skipped(name, column, time_s, speed_rad_s, torque_N_m)
    if column == "limit_Nm" && (time_s == 0 || (name == "md_step" && time_s <= 0.02))
        return true
    end
    if name == "md_switch" && time_s == 0.1 && column in ("i_A", "electric_torque_Nm", "loss_W", "port_torque_Nm")
        return true
    end
    if name in ("md_loss", "md_efficiency") && column in ("i_A", "loss_W")
        return sign(torque_N_m) * speed_rad_s < -400
    end
    return false
end

"""
    motor_drive_errors(name, solver; keywords...)

열마다 최대 차이 (기록 단위)를 돌려준다. `motor_drive_skipped`의 점을 뺀 모든 기록 점을 비교한다. 축이 자유인
md_free는 포트 토크를 비교하지 않는다 (기록 0).
"""
function motor_drive_errors(name, solver; keywords...)
    case = MOTOR_DRIVE_CASES[name]
    record = record_motor_drive(name)
    times_s = record["t_s"]
    result = simulate(motor_drive_system(name; keywords...), solver; t_end=case.stop,
        n_steps=length(times_s) - 1)
    values = result.outputs["net"]
    model_times_s = result.t
    errors = Dict{String, Float64}()
    for (column, row) in DRIVE_COLUMNS
        if column == "port_torque_Nm" && case.speed === nothing
            continue
        end
        errors[column] = 0.0
    end
    for k in eachindex(times_s)
        index = findfirst(t -> abs(t - times_s[k]) <= 1e-9 * max(1.0, case.stop), model_times_s)
        if index === nothing
            continue
        end
        for (column, row) in DRIVE_COLUMNS
            if haskey(errors, column) &&
               !motor_drive_skipped(name, column, times_s[k], record["speed_rad_per_s"][k],
                   record["electric_torque_Nm"][k])
                errors[column] = max(errors[column], abs(values[row, index] - record[column][k]))
            end
        end
    end
    return errors, values, record
end

end
