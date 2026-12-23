# 작업 502f 위치 기반 작동기 (IL-PB)의 시험 모델 P1 (단동), P2 (복동)이다.
# 502 L1, L2와 같은 회로를 위치 기반 부품으로 잇는다: B는 바닥, F에 질량 (MassPB), B–F에 스프링 (쉬는 길이 = 막대 길이,
# 시작 길이 L₀ = 막대 + 0.02 m)과 감쇠기, 운동 센서. 피스톤 변위 x = L − L_rod이므로 식이 502 L1, L2와 같다.
# 독립 기준해는 502의 기준해 (il_actuators_fixtures.jl, DOPRI5 rtol 1e-12)에서 x에 L_rod를 더한 것이다.
module ILPBActuatorsFixtures

using NuriNetwork
using NuriSystem: BlockSystem, SineWave, add_block!, connect!

include("il_actuators_fixtures.jl")
using .ILActuatorsFixtures

export ILPB_ACTUATORS_MODELS, ILPB_ACTUATORS_STEPS, ILPB_ACTUATORS_END_S, build_ilpb_actuators_system, ilpb_actuator,
    ilpb_actuators_reference, ilpb_actuators_simscape, ilpb_actuators_relative_error

const ILPB_ACTUATORS_MODELS = ("P1", "P2")
const ILPB_ACTUATORS_STEPS = IL_ACTUATORS_STEPS
const ILPB_ACTUATORS_END_S = IL_ACTUATORS_END_S
const ROD_LENGTH_M = 0.1
# P1, P2가 따르는 502 모델.
const SOURCE_MODEL = (P1="L1", P2="L2")

source_spec(name) = getproperty(IL_ACTUATORS, Symbol(getproperty(SOURCE_MODEL, Symbol(name))))

function ilpb_actuator(name)
    spec = source_spec(name)
    p_A = ILActuatorsFixtures.start_pressure_A(spec)
    common = (stroke_m=spec.stroke, rod_length_m=ROD_LENGTH_M, stiffness_N_m=spec.stop_stiffness,
        damping_N_s_m=spec.stop_damping, transition_m=spec.transition)
    if spec.chambers == 1
        return SingleActingActuatorILPB(; piston_area_m2=spec.factor_A, dead_volume_m3=spec.dead_A,
            initial_pressure_Pa=p_A, common...)
    end
    return DoubleActingActuatorILPB(; piston_area_A_m2=spec.factor_A, piston_area_B_m2=spec.factor_B,
        dead_volume_A_m3=spec.dead_A, dead_volume_B_m3=spec.dead_B, initial_pressure_A_Pa=p_A,
        initial_pressure_B_Pa=ILActuatorsFixtures.ATMOSPHERIC_PA, common...)
end

"""
    build_ilpb_actuators_network(name; actuator=ilpb_actuator(name))

n0 (물성, 대기 저장조) → 질량 유량 원천 (입력) → a → 방 Af, a → 층류 누설 → n0, (복동) b → 층류 누설 → n0.
B는 바닥, F는 마디 f. 출력: v_F, L, p_A, (p_B). 단위 시험은 `actuator`로 다른 배치를 넣는다.
"""
function build_ilpb_actuators_network(name; actuator=ilpb_actuator(name))
    spec = source_spec(name)
    network = PhysicalNetwork()
    add_component!(network, "properties", IsothermalLiquidPropertiesIL(; ILActuatorsFixtures.IL_ACTUATORS_FLUID...), "n0")
    add_component!(network, "atmosphere", ReservoirIL(), "n0")
    add_component!(network, "source", FlowRateSourceIL(), "n0", "a")
    add_component!(network, "leakage_A", LaminarLeakageIL(; ILActuatorsFixtures.LEAKAGE...), "a", "n0")
    if spec.chambers == 2
        add_component!(network, "leakage_B", LaminarLeakageIL(; ILActuatorsFixtures.LEAKAGE...), "b", "n0")
        add_component!(network, "actuator", actuator, "a", "b", "ground", "f")
    else
        add_component!(network, "actuator", actuator, "a", "ground", "f")
    end
    add_component!(network, "load", MassPB(; mass_kg=spec.inertia), "f")
    add_component!(network, "spring", TranslationalSpringPB(; stiffness_N_m=spec.spring, rest_length_m=ROD_LENGTH_M,
        initial_length_m=ROD_LENGTH_M + spec.start), "ground", "f")
    add_component!(network, "damper", TranslationalDamperPB(; damping_N_s_m=spec.damping), "ground", "f")
    add_component!(network, "motion", TranslationalMotionSensorPB(), "ground", "f")
    add_component!(network, "pressure_A", PressureSensorIL(; pressure_measure=:absolute), "a")
    if spec.chambers == 2
        add_component!(network, "pressure_B", PressureSensorIL(; pressure_measure=:absolute), "b")
    end
    return network
end

function build_ilpb_actuators_system(name; actuator=ilpb_actuator(name))
    amplitude, bias, frequency_Hz = ILActuatorsFixtures.INFLOW
    system = BlockSystem()
    add_block!(system, "u", SineWave(; amplitude, bias, frequency_Hz, phase_rad=0.0))
    add_block!(system, "net", NetworkBlock(build_ilpb_actuators_network(name; actuator)))
    connect!(system, ("u", 1), ("net", 1))
    return system
end

"""
    ilpb_actuators_reference(name)

502 기준해 (v, x, p_A, (p_B))에서 x 대신 L = x + L_rod를 쓴다.
"""
function ilpb_actuators_reference(name)
    reference = il_actuators_reference(getproperty(SOURCE_MODEL, Symbol(name)))
    outputs = copy(reference.outputs)
    outputs[2, :] .+= ROD_LENGTH_M
    return (times_s=reference.times_s, outputs=outputs)
end

"""
    ilpb_actuators_simscape(name)

Simscape 기록 `benchmarks/data/simscape_lib_fluid_systems_ilpb_actuators_<name>.csv`가 있으면 읽고, 없으면 nothing이다.
"""
function ilpb_actuators_simscape(name)
    path = joinpath(dirname(@__DIR__), "data", "simscape_lib_fluid_systems_ilpb_actuators_$name.csv")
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

ilpb_actuators_relative_error(outputs, reference) = il_actuators_relative_error(outputs, reference)

end
