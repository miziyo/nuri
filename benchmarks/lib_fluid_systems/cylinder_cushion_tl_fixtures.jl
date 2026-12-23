# 작업 502h 실린더 쿠션 (TL)의 시험 모델 K3이다.
# 회로: 502b T1 (단동 작동기 (TL), 물 표, 질량·스프링·감쇠기)의 공급 쪽에 쿠션을 넣는다.
#   n0 (열액체 설정, 대기 저장조) → 질량 유량 원천 (0.15 sin(2πt) + 0.15 kg/s) → s, s → 흐름 저항 → n0,
#   쿠션 A = s, B = a (방 A), C = 바닥, R = 피스톤 r. a → 흐름 저항 → n0.
# 쿠션 매개변수는 K1과 같고 피스톤 면적 (포트 면적)은 1e-3 m² (작동기 면적)다.
# 기준해는 같은 회로의 BDF rtol 1e-12 풀이다. 식 자체는 단위 시험이 IL 식과 따로 대조하고, Simscape 기록이 확인한다.
module CylinderCushionTLFixtures

using NuriNetwork
using NuriODE: BDF
using NuriSystem: BlockSystem, SineWave, add_block!, connect!, simulate

include("fluid_actuators_fixtures.jl")
using .FluidActuatorsFixtures

export CYLINDER_CUSHION_TL_MODELS, CYLINDER_CUSHION_TL_STEPS, CYLINDER_CUSHION_TL_END_S, CYLINDER_CUSHION_TL,
    build_cylinder_cushion_tl_system, cylinder_cushion_tl_reference, cylinder_cushion_tl_simscape,
    cylinder_cushion_tl_relative_error

const CYLINDER_CUSHION_TL_MODELS = ("K3",)
const CYLINDER_CUSHION_TL_STEPS = FLUID_ACTUATORS_STEPS
const CYLINDER_CUSHION_TL_END_S = FLUID_ACTUATORS_END_S
const CYLINDER_CUSHION_TL = (piston_area_m2=1e-3, plunger_area_m2=1e-4, plunger_length_m=0.05, initial_position_m=0.02,
    cushion_orifice_area_m2=1e-5, plunger_leakage_area_m2=1e-7, cracking_pressure_Pa=1e4, maximum_pressure_Pa=1e5,
    check_valve_maximum_area_m2=1e-4, check_valve_leakage_area_m2=1e-10, smoothing_factor=0.01)

"""
    build_cylinder_cushion_tl_network(; cushion=true)

K3 회로망이다. `cushion = false`이면 쿠션 대신 s와 a를 같은 마디로 둔다 (쿠션이 작용하는지 보는 시험용).
출력: v, x, p_a, T_a, p_s, T_s.
"""
function build_cylinder_cushion_tl_network(; cushion=true)
    spec = FluidActuatorsFixtures.FLUID_ACTUATORS.T1
    properties, reservoir, source, resistance, sensor = FluidActuatorsFixtures.medium_parts(:tl)
    supply = cushion ? "s" : "a"
    network = PhysicalNetwork()
    add_component!(network, "properties", properties, "n0")
    add_component!(network, "atmosphere", reservoir, "n0")
    add_component!(network, "source", source, "n0", supply)
    add_component!(network, "resistance_S", resistance, supply, "n0")
    if cushion
        add_component!(network, "cushion", CylinderCushionTL(; CYLINDER_CUSHION_TL...), "s", "a", "ground", "r")
    end
    add_component!(network, "resistance_A", resistance, "a", "n0")
    add_component!(network, "load", Mass(; mass_kg=FluidActuatorsFixtures.LOAD.mass), "r")
    add_component!(network, "spring", TranslationalSpring(; stiffness_N_m=FluidActuatorsFixtures.LOAD.spring,
        initial_deformation_m=FluidActuatorsFixtures.START), "r", "ground")
    add_component!(network, "damper", TranslationalDamper(; damping_N_s_m=FluidActuatorsFixtures.LOAD.damping), "r", "ground")
    add_component!(network, "motion", TranslationalMotionSensor(; initial_position_m=FluidActuatorsFixtures.START), "r",
        "ground")
    add_component!(network, "actuator", FluidActuatorsFixtures.actuator(spec), "a", "r", "ground", "h")
    add_component!(network, "sensor_A", sensor, "a")
    add_component!(network, "sensor_S", PressureTemperatureSensorTL(; temperature=true), supply)
    return network
end

function build_cylinder_cushion_tl_system(name; cushion=true)
    if name != "K3"
        throw(ArgumentError("unknown model $name"))
    end
    amplitude, bias = FluidActuatorsFixtures.FLUID_ACTUATORS.T1.inflow
    system = BlockSystem()
    add_block!(system, "u", SineWave(; amplitude, bias, frequency_Hz=1.0, phase_rad=0.0))
    add_block!(system, "net", NetworkBlock(build_cylinder_cushion_tl_network(; cushion)))
    connect!(system, ("u", 1), ("net", 1))
    return system
end

"""
    cylinder_cushion_tl_reference(name)

같은 회로의 BDF rtol 1e-12 풀이 (v, x, p_a, T_a, p_s, T_s).
"""
function cylinder_cushion_tl_reference(name)
    times_s = collect(range(0.0, CYLINDER_CUSHION_TL_END_S; length=CYLINDER_CUSHION_TL_STEPS + 1))
    result = simulate(build_cylinder_cushion_tl_system(name), BDF(; relative_tolerance=1e-12, absolute_tolerance=1e-15);
        t_end=CYLINDER_CUSHION_TL_END_S, n_steps=CYLINDER_CUSHION_TL_STEPS)
    return (times_s=times_s, outputs=result.outputs["net"])
end

"""
    cylinder_cushion_tl_simscape(name)

Simscape 기록 `benchmarks/data/simscape_lib_fluid_systems_cylinder_cushion_tl_<name>.csv`가 있으면 읽고, 없으면 nothing이다.
"""
function cylinder_cushion_tl_simscape(name)
    path = joinpath(dirname(@__DIR__), "data", "simscape_lib_fluid_systems_cylinder_cushion_tl_$name.csv")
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

cylinder_cushion_tl_relative_error(outputs, reference) = fluid_actuators_relative_error(outputs, reference)

end
