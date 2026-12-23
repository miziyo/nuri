# 작업 503f 사판 (Swash Plate)과 밸브판 오리피스 (Valve Plate Orifice (IL))의 시험 모델 S1, S2, V1, V2다.
# 사판 (S1 기본, S2 다른 매개변수): 구동기 A는 질량 2 kg, 스프링 2e4 N/m, 감쇠 50 N·s/m (바닥으로)와
#   힘 원천 F(t) = 200 + 100 sin(2πt) N이 민다. 피스톤 P는 스프링 1e5 N/m, 감쇠 300 N·s/m로 바닥에 붙는다.
#   축 S는 각속도 원천 ω(t) = 100 + 20 sin(2πt) rad/s가 돌린다. 시작 구동기 변위 4 mm, 회전자 각 0.
#   출력: x_A, v_A, x_P, v_P (운동 센서, 시작 0), θ (축 운동 센서).
# 밸브판 오리피스 (V1 기본, V2 다른 매개변수): 지정 압력 저장조 n0 (2 MPa) → 유량 센서 → a → 오리피스 → b.
#   b에 체적실 1e-4 m³ (시작 1 atm)와 층류 누설 (d 6.3 mm, L 1 m) → 대기 저장조 n1. 물성 ρ 870, β 1.5e9, ν 2e-5.
#   회전각 입력은 경사 3 rad/s (V2는 −0.7 rad에서 시작). 출력: ṁ (n0에서 a로), p_b.
# 기준해: 블록 식은 Simscape 탐침 기록으로 단위 시험에서 따로 확인했으므로, 같은 회로를 BDF rtol 1e-12로 푼 기록을 쓴다.
module PumpAuxiliaryFixtures

using NuriNetwork
using NuriODE: BDF
using NuriSystem: BlockSystem, Ramp, SineWave, add_block!, connect!, simulate

export PUMP_AUXILIARY_MODELS, PUMP_AUXILIARY_STEPS, PUMP_AUXILIARY_END_S, build_pump_auxiliary_system,
    pump_auxiliary_reference, pump_auxiliary_simscape, pump_auxiliary_relative_error

const PUMP_AUXILIARY_MODELS = ("S1", "S2", "V1", "V2")
const PUMP_AUXILIARY_STEPS = 100
const PUMP_AUXILIARY_END_S = 2.0
const IL_FLUID = (density_kg_m3=870, bulk_modulus_Pa=1.5e9, kinematic_viscosity_m2_s=2e-5, air_fraction=0)
const LEAKAGE = (diameter_m=6.3e-3, length_m=1.0)
const OTHER_PLATE = (actuator_arm_m=0.08, pitch_radius_m=0.03, offset_m=0.012, viscous_friction_N_s_m=20)
const OTHER_ORIFICE = (piston_pitch_radius_m=0.04, orifice_diameter_m=0.006, pressure_angle_rad=0.1,
    phase_angle_rad=0.7, leakage_area_m2=1e-8, smoothing_factor=0.2)

function swash_plate_network(name)
    keywords = name == "S2" ? OTHER_PLATE : (;)
    network = PhysicalNetwork()
    add_component!(network, "force", ControlledForceSource(), "a", "ground")
    add_component!(network, "speed", ControlledAngularVelocitySource(), "s", "ground")
    add_component!(network, "actuator", Mass(; mass_kg=2.0), "a")
    add_component!(network, "actuator_spring", TranslationalSpring(; stiffness_N_m=2e4), "a", "ground")
    add_component!(network, "actuator_damper", TranslationalDamper(; damping_N_s_m=50.0), "a", "ground")
    add_component!(network, "plate", SwashPlate(; keywords..., initial_actuator_displacement_m=0.004), "a", "p", "s")
    add_component!(network, "piston_spring", TranslationalSpring(; stiffness_N_m=1e5), "p", "ground")
    add_component!(network, "piston_damper", TranslationalDamper(; damping_N_s_m=300.0), "p", "ground")
    add_component!(network, "actuator_motion", TranslationalMotionSensor(), "a", "ground")
    add_component!(network, "piston_motion", TranslationalMotionSensor(), "p", "ground")
    add_component!(network, "shaft_motion", RotationalMotionSensor(), "s", "ground")
    return network
end

function valve_plate_network(name)
    keywords = name == "V2" ? OTHER_ORIFICE : (;)
    network = PhysicalNetwork()
    add_component!(network, "properties", IsothermalLiquidPropertiesIL(; IL_FLUID...), "n0")
    add_component!(network, "supply", ReservoirIL(; pressure_spec=:specified, reservoir_pressure_Pa=2e6), "n0")
    add_component!(network, "flow", FlowRateSensorIL(), "n0", "a")
    add_component!(network, "orifice", ValvePlateOrificeIL(; keywords...), "a", "b")
    add_component!(network, "chamber", ConstantVolumeChamberIL(; volume_m3=1e-4, initial_pressure_Pa=101325), "b")
    add_component!(network, "leakage", LaminarLeakageIL(; LEAKAGE...), "b", "n1")
    add_component!(network, "atmosphere", ReservoirIL(), "n1")
    add_component!(network, "sensor", PressureSensorIL(; pressure_measure=:absolute), "b")
    return network
end

"""
    build_pump_auxiliary_system(name)

S1, S2 출력: v_A, x_A, v_P, x_P, ω, θ (센서 순서). V1, V2 출력: ṁ [kg/s], p_b [Pa].
"""
function build_pump_auxiliary_system(name)
    system = BlockSystem()
    if name[1] == 'S'
        add_block!(system, "force", SineWave(; amplitude=100.0, bias=200.0, frequency_Hz=1.0, phase_rad=0.0))
        add_block!(system, "speed", SineWave(; amplitude=20.0, bias=100.0, frequency_Hz=1.0, phase_rad=0.0))
        add_block!(system, "net", NetworkBlock(swash_plate_network(name)))
        connect!(system, ("force", 1), ("net", 1))
        connect!(system, ("speed", 1), ("net", 2))
        return system
    end
    start_rad = name == "V2" ? -0.7 : 0.0
    add_block!(system, "angle", Ramp(; slope=3.0, initial_output=start_rad, zero_crossing=false))
    add_block!(system, "net", NetworkBlock(valve_plate_network(name)))
    connect!(system, ("angle", 1), ("net", 1))
    return system
end

"""
    pump_auxiliary_reference(name)

같은 회로를 BDF (rtol 1e-12)로 푼 기록 시각마다의 출력이다.
"""
function pump_auxiliary_reference(name)
    times_s = collect(range(0.0, PUMP_AUXILIARY_END_S; length=PUMP_AUXILIARY_STEPS + 1))
    method = BDF(; relative_tolerance=1e-12, absolute_tolerance=1e-15)
    result = simulate(build_pump_auxiliary_system(name), method; t_end=PUMP_AUXILIARY_END_S,
        n_steps=PUMP_AUXILIARY_STEPS)
    return (times_s=times_s, outputs=result.outputs["net"])
end

"""
    pump_auxiliary_simscape(name)

Simscape 기록 `benchmarks/data/simscape_lib_fluid_systems_pump_auxiliary_<name>.csv`가 있으면 읽고, 없으면 nothing이다.
"""
function pump_auxiliary_simscape(name)
    path = joinpath(dirname(@__DIR__), "data", "simscape_lib_fluid_systems_pump_auxiliary_$name.csv")
    if !isfile(path)
        return nothing
    end
    header, rows... = readlines(path)
    records = Matrix{Float64}(undef, length(split(header, ',')), length(rows))
    for (i, row) in enumerate(rows)
        records[:, i] = parse.(Float64, split(row, ','))
    end
    return (times_s=records[1, :], outputs=records[2:end, :])
end

"""
    pump_auxiliary_relative_error(outputs, reference)

행마다 최대 절대 오차를 그 행 기준값의 최대 크기로 나눈 값 가운데 최댓값이다.
"""
function pump_auxiliary_relative_error(outputs, reference)
    worst = 0.0
    for row in axes(reference, 1)
        worst = max(worst, maximum(abs, outputs[row, :] .- reference[row, :]) / maximum(abs, reference[row, :]))
    end
    return worst
end

end
