# 작업 313d: FEM-Parameterized Linear·Rotary Actuator 시험 회로와 PC Simscape 기록 읽기.
#
# 사례는 PC 측정 스크립트 benchmarks/matlab/lib_electrical_313c_probe.m의 actuator_cases와 같다
# (docs/problems/313c-pc-probe.md 2절). 표는 부품의 기본 표와 같다 (직선형의 위치 [mm]는 m로 바꿨다).
# 전원 + 단자는 p, − 단자와 케이스는 접지다. 기록 열: 단자 전압, 권선 전류, 위치 [mm 또는 deg], 속도, 자기력 (토크),
# (자속 표 방식) 자속. 속도를 정한 사례는 이상적인 속도원 (시각의 직선 함수)으로 이동자를 민다.
module ElectricalFEMActuatorFixtures

using NuriNetwork
using NuriSystem
import NuriNetwork: port_domains, component_internals, evaluate!, time_derivative!

export FEM_ACTUATOR_CASES, fem_actuator_system, record_fem_actuator, fem_actuator_errors

"""
    FEMRampAcrossSource

시험용 위치량 원천 (도메인 D) e_R − e_C = start + slope t다. 시간 미분을 알려 주므로 관성 상태를 가진 부품을
바로 밀 수 있다.
"""
struct FEMRampAcrossSource{D} <: NuriNetwork.Component
    start::Float64
    slope::Float64
end

port_domains(::FEMRampAcrossSource{D}) where {D} = (D, D)
component_internals(::FEMRampAcrossSource) = 1

@inline function evaluate!(residual, jacobian, component::FEMRampAcrossSource, view, point, mode)
    return NuriNetwork.evaluate_across_source!(residual, jacobian, view, point, component.start + component.slope * point.t)
end

@inline function time_derivative!(rate, component::FEMRampAcrossSource, view, point, mode)
    return NuriNetwork.add_equation!(rate, view, 1, -component.slope)
end

const MM = 1e-3
const WIDE = (; stroke_m=[-10, 10] .* MM, damping_N_s_m=0, mass_kg=1e-6)
const ROTARY = (; damping_N_m_s_rad=0, inertia_kg_m2=1e-9)

# 이름 => (회전형, 키워드, 처음 위치 [m 또는 rad], 속도 (일정) 또는 nothing (자유), 전류 (시작, 끝) 또는 nothing,
#          끝 시각, 걸음 수)
const FEM_ACTUATOR_CASES = Dict{String, NamedTuple}(
    "fa_l_position" => (; rotary=false, keywords=WIDE, position=-0.3MM, speed=0.0028, current=(0.3, 0.3),
        stop=1.0, steps=1000),
    "fa_l_current" => (; rotary=false, keywords=WIDE, position=0.3MM, speed=0.0, current=(-0.5, 1.5), stop=1.0,
        steps=1000),
    "fa_l_smooth" => (; rotary=false, keywords=(; WIDE..., interpolation=:smooth), position=-0.3MM, speed=0.0028,
        current=(0.3, 0.3), stop=1.0, steps=1000),
    "fa_l_calculated" => (; rotary=false, keywords=(; WIDE..., force_model=:calculated), position=-0.3MM,
        speed=0.0028, current=(0.3, 0.3), stop=1.0, steps=1000),
    "fa_l_flux" => (; rotary=false, keywords=(; WIDE..., parameterization=:flux, force_model=:calculated),
        position=-0.3MM, speed=0.0028, current=(0.3, 0.3), stop=1.0, steps=1000),
    "fa_l_free" => (; rotary=false, keywords=(; stroke_m=[0.2, 2] .* MM, stop_stiffness_N_m=1e5,
        stop_damping_N_s_m=50, magnetizing_resistance_Ohm=200), position=1.5MM, speed=nothing, current=nothing,
        stop=0.08, steps=1600),
    "fa_r_cyclic" => (; rotary=true, keywords=ROTARY, position=deg2rad(-60), speed=10pi / 3, current=(0.3, 0.3),
        stop=1.0, steps=1200),
    "fa_r_smooth" => (; rotary=true, keywords=(; ROTARY..., interpolation=:smooth), position=deg2rad(-60),
        speed=10pi / 3, current=(0.3, 0.3), stop=1.0, steps=1200))

# fa_l_free: 12 V 계단 (1 ms), 이동자와 케이스 사이 용수철 400 N/m (처음 변형 0).
const FREE_STEP_S = 1e-3
const FREE_VOLTAGE_V = 12.0
const FREE_SPRING_N_M = 400.0

"""
    fem_actuator_system(name; keywords...)

시험 회로의 BlockSystem이다. 출력: 단자 전압 [V], 권선 전류 [A], 위치, 속도, 자기력 (토크), 자속 [Wb],
(속도를 정한 사례) 속도원이 이동자를 미는 힘 (토크).
"""
function fem_actuator_system(name; keywords...)
    case = FEM_ACTUATOR_CASES[name]
    domain = case.rotary ? MechanicalRotational : MechanicalTranslational
    network = PhysicalNetwork()
    system = BlockSystem()
    if case.current === nothing
        add_component!(network, "supply", ControlledVoltageSource(), "p", "ground")
    else
        # 직선을 [−1 s, 끝 + 1 s]로 늘려 둔다 (t = 0과 끝 시각에서도 기울기가 맞게).
        first, last = case.current
        slope = (last - first) / case.stop
        add_component!(network, "supply", WaveformCurrentSource(PiecewiseLinearWaveform([-1.0, case.stop + 1],
            [first - slope, last + slope])), "p", "ground")
    end
    add_component!(network, "voltage", VoltageSensor(), "p", "ground")
    initial_current = case.current === nothing ? 0.0 : case.current[1]
    initial_speed = case.speed === nothing ? 0.0 : case.speed
    if case.rotary
        device = FEMRotaryActuator(; case.keywords..., initial_current_A=initial_current,
            initial_angle_rad=case.position, initial_speed_rad_s=initial_speed, instrumented=true, keywords...)
    else
        device = FEMLinearActuator(; case.keywords..., initial_current_A=initial_current,
            initial_position_m=case.position, initial_speed_m_s=initial_speed, instrumented=true, keywords...)
    end
    add_component!(network, "device", device, "p", "ground", "shaft", "ground")
    if case.speed === nothing
        add_component!(network, "spring", TranslationalSpring(; stiffness_N_m=FREE_SPRING_N_M), "shaft", "ground")
    else
        add_component!(network, "drive", FEMRampAcrossSource{domain}(case.speed, 0.0), "drive", "ground")
        if case.rotary
            add_component!(network, "load", TorqueSensor(), "drive", "shaft")
        else
            add_component!(network, "load", ForceSensor(), "drive", "shaft")
        end
    end
    add_block!(system, "net", NetworkBlock(network))
    if case.current === nothing
        add_block!(system, "step", Step(FREE_STEP_S, 0.0, FREE_VOLTAGE_V; zero_crossing=true))
        connect!(system, ("step", 1), ("net", 1))
    end
    return system
end

function record_fem_actuator(name)
    lines = readlines(joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_313c_$(name).csv"))
    header = split(lines[1], ',')
    data = reduce(hcat, [parse.(Float64, split(line, ',')) for line in lines[2:end]])
    return Dict(String(header[k]) => data[k, :] for k in eachindex(header))
end

"""
    fem_actuator_errors(name, solver; keywords...)

열마다 최대 차이 (기록 단위)를 돌려준다. 비교: 단자 전압, 권선 전류, 위치 [mm 또는 deg], 속도, 자기력 (토크),
(fa_l_flux) 자속. 모든 기록 점을 비교한다. 다만 fa_l_free의 단자 전압은 계단 시각 (1 ms)의 한 점을 뺀다
(기록은 계단 뒤 값 12 V, 모델 출력은 사건 직전 값 0 V를 적는다. 다른 열은 연속이라 그 점도 비교한다).
"""
function fem_actuator_errors(name, solver; keywords...)
    case = FEM_ACTUATOR_CASES[name]
    record = record_fem_actuator(name)
    times_s = record["t_s"]
    result = simulate(fem_actuator_system(name; keywords...), solver; t_end=case.stop, n_steps=case.steps)
    values = result.outputs["net"]
    model_times_s = result.t
    position_scale = case.rotary ? 180 / pi : 1 / MM
    columns = case.rotary ?
        [("v_V", 1, 1.0), ("i_A", 2, 1.0), ("position_deg", 3, position_scale), ("speed_rad_per_s", 4, 1.0),
            ("magnetic_torque_Nm", 5, 1.0)] :
        [("v_V", 1, 1.0), ("i_A", 2, 1.0), ("position_mm", 3, position_scale), ("speed_m_per_s", 4, 1.0),
            ("magnetic_force_N", 5, 1.0)]
    if haskey(record, "flux_Wb")
        push!(columns, ("flux_Wb", 6, 1.0))
    end
    errors = Dict(column => 0.0 for (column, _, _) in columns)
    for k in eachindex(times_s)
        index = findfirst(t -> abs(t - times_s[k]) <= 1e-9 * max(1.0, case.stop), model_times_s)
        if index === nothing
            continue
        end
        for (column, row, scale) in columns
            if column == "v_V" && case.current === nothing && abs(times_s[k] - FREE_STEP_S) <= 1e-12
                continue
            end
            errors[column] = max(errors[column], abs(values[row, index] * scale - record[column][k]))
        end
    end
    return errors, values, record
end

end
