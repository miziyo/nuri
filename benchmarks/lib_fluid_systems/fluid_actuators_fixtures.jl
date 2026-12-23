# 작업 502b 작동기 (TL, G, MA)의 시험 모델 T1, T2 (TL 단동·복동), G1, G2 (기체), M1, M2 (습공기),
# 502c 혼합 복동 X1 (G-IL: 방 A 등온 액체, 방 B 기체), X2 (TL-G: 방 A 열액체, 방 B 기체)다.
# 회로: 대기 저장조 n0 → 질량 유량 원천 (입력) → 방 A, 방 A → 흐름 저항 → n0, (복동) 방 B → 흐름 저항 → n0.
# 혼합은 방 B 매질의 저장조 n1을 따로 둔다.
# 열 포트는 잇지 않는다 (단열). 피스톤에는 질량, 스프링, 감쇠기가 바닥에 이어진다 (502 L1과 같다).
# 기준해: 문서가 정한 구성 (Foundation 기계 변환기 + Translational Hard Stop)을 부품으로 직접 이은 회로다.
# 이 기준해는 펼침 (포트·방향·방 B 변위·행정 끝)만 확인한다. 식 자체는 Simscape 기록으로 확인한다.
module FluidActuatorsFixtures

using NuriNetwork
using NuriSystem: BlockSystem, SineWave, add_block!, connect!

include(joinpath(dirname(@__DIR__), "thermal_liquid_pipe_fixtures.jl"))
using .ThermalLiquidPipeFixtures: thermal_liquid_water_table_keywords

export FLUID_ACTUATORS_MODELS, FLUID_ACTUATORS_STEPS, FLUID_ACTUATORS_END_S, FLUID_ACTUATORS, build_fluid_actuators_system,
    fluid_actuators_outputs, fluid_actuators_simscape, fluid_actuators_relative_error

const FLUID_ACTUATORS_MODELS = ("T1", "T2", "G1", "G2", "M1", "M2", "X1", "X2")
const FLUID_ACTUATORS_STEPS = 100
const FLUID_ACTUATORS_END_S = 1.0
const ATMOSPHERIC_PA = 101325.0
const START = 0.02
const PISTON = (area_A=1e-3, area_B=6e-4, dead_A=1e-4, dead_B=1e-4, stroke=0.1)
const LOAD = (mass=5.0, spring=2e3, damping=200.0)
const STOP = (stiffness_N_m=1e7, damping_N_s_m=1e3, transition_m=1e-4)

# 원천은 일률 없음 (power_spec :none)으로 흘린 유체의 온도가 저장조 온도와 같다.
# 방마다 매질 (media)과 방 A 유입 ṁ(t) = A sin(2πt) + b [kg/s]. 흐름 저항 (Δp_nom [Pa], ṁ_nom [kg/s])은 매질로 정한다.
# 등온 액체 방은 흐름 저항 대신 층류 누설 (502와 같은 관)로 대기에 잇는다. 기체·습공기 포트 면적 1e-4 m².
const FLUID_ACTUATORS = (
    T1=(media=(:tl,), inflow=(0.15, 0.15)),
    T2=(media=(:tl, :tl), inflow=(0.15, 0.15)),
    G1=(media=(:g,), inflow=(1.5e-3, 1.5e-3)),
    G2=(media=(:g, :g), inflow=(1.5e-3, 1.5e-3)),
    M1=(media=(:ma,), inflow=(1.5e-3, 1.5e-3)),
    M2=(media=(:ma, :ma), inflow=(1.5e-3, 1.5e-3)),
    X1=(media=(:il, :g), inflow=(0.05, 0.05)),
    X2=(media=(:tl, :g), inflow=(0.15, 0.15)),
)
const RESISTANCES = (tl=(3e6, 0.3), g=(6e5, 3e-3), ma=(6e5, 3e-3))
const IL_FLUID = (density_kg_m3=870, bulk_modulus_Pa=1.5e9, kinematic_viscosity_m2_s=2e-5, air_fraction=0)
const IL_LEAKAGE = (diameter_m=2e-3, length_m=0.1)
const PORT_AREA_M2 = 1e-4

start_pressure_A() = ATMOSPHERIC_PA + LOAD.spring * START / PISTON.area_A

function actuator(spec)
    common = (stroke_m=PISTON.stroke, initial_displacement_m=START, STOP...)
    medium = first(spec.media)
    if spec.media == (:il, :g)
        return DoubleActingActuatorGIL(; piston_area_A_m2=PISTON.area_A, piston_area_B_m2=PISTON.area_B,
            area_B_m2=PORT_AREA_M2, dead_volume_A_m3=PISTON.dead_A, dead_volume_B_m3=PISTON.dead_B,
            initial_pressure_A_Pa=start_pressure_A(), initial_pressure_B_Pa=ATMOSPHERIC_PA, common...)
    elseif spec.media == (:tl, :g)
        return DoubleActingActuatorTLG(; piston_area_A_m2=PISTON.area_A, piston_area_B_m2=PISTON.area_B,
            area_B_m2=PORT_AREA_M2, dead_volume_A_m3=PISTON.dead_A, dead_volume_B_m3=PISTON.dead_B,
            initial_pressure_A_Pa=start_pressure_A(), initial_pressure_B_Pa=ATMOSPHERIC_PA, common...)
    end
    if length(spec.media) == 1
        keywords = (piston_area_m2=PISTON.area_A, dead_volume_m3=PISTON.dead_A, initial_pressure_Pa=start_pressure_A(),
            common...)
        medium === :tl && return SingleActingActuatorTL(; keywords...)
        medium === :g && return SingleActingActuatorG(; area_A_m2=PORT_AREA_M2, keywords...)
        return SingleActingActuatorMA(; area_A_m2=PORT_AREA_M2, keywords...)
    end
    keywords = (piston_area_A_m2=PISTON.area_A, piston_area_B_m2=PISTON.area_B, dead_volume_A_m3=PISTON.dead_A,
        dead_volume_B_m3=PISTON.dead_B, initial_pressure_A_Pa=start_pressure_A(), initial_pressure_B_Pa=ATMOSPHERIC_PA,
        common...)
    medium === :tl && return DoubleActingActuatorTL(; keywords...)
    medium === :g && return DoubleActingActuatorG(; area_A_m2=PORT_AREA_M2, area_B_m2=PORT_AREA_M2, keywords...)
    return DoubleActingActuatorMA(; area_A_m2=PORT_AREA_M2, area_B_m2=PORT_AREA_M2, keywords...)
end

# 같은 구성을 Foundation 부품으로 직접 잇는다 (기준해).
function foundation_parts(spec)
    built = actuator(spec)
    return built.chambers, built.hard_stop
end

function medium_parts(medium)
    if medium === :il
        return (IsothermalLiquidPropertiesIL(; IL_FLUID...), ReservoirIL(), FlowRateSourceIL(),
            LaminarLeakageIL(; IL_LEAKAGE...), PressureSensorIL(; pressure_measure=:absolute))
    end
    nominal_drop, nominal_flow = getproperty(RESISTANCES, medium)
    if medium === :tl
        return (ThermalLiquidSettingsTL(; thermal_liquid_water_table_keywords()...), ReservoirTL(; area_m2=PORT_AREA_M2),
            FlowRateSourceTL(; power_spec=:none, area_m2=PORT_AREA_M2),
            FlowResistanceTL(; nominal_pressure_drop_Pa=nominal_drop, nominal_mass_flow_kg_s=nominal_flow,
                area_m2=PORT_AREA_M2),
            PressureTemperatureSensorTL(; temperature=true))
    elseif medium === :g
        return (GasPropertiesG(), ReservoirG(; area_m2=PORT_AREA_M2),
            FlowRateSourceG(; power_spec=:none, area_A_m2=PORT_AREA_M2, area_B_m2=PORT_AREA_M2),
            FlowResistanceG(; nominal_pressure_drop_Pa=nominal_drop, nominal_mass_flow_kg_s=nominal_flow,
                area_m2=PORT_AREA_M2),
            PressureTemperatureSensorG(; temperature=true))
    end
    return (MoistAirPropertiesMA(), ReservoirMA(; area_m2=PORT_AREA_M2),
        FlowRateSourceMA(; power_spec=:none, area_A_m2=PORT_AREA_M2, area_B_m2=PORT_AREA_M2),
        FlowResistanceMA(; nominal_pressure_drop_Pa=nominal_drop, nominal_mass_flow_kg_s=nominal_flow,
            area_m2=PORT_AREA_M2),
        PressureTemperatureSensorMA(; temperature=true))
end

"""
    build_fluid_actuators_network(name; foundation=false)

n0 (물성, 대기 저장조) → 원천 (입력 ṁ) → a → 방 A, a → 흐름 저항 → n0. 복동은 b → 흐름 저항 → n0.
열 포트 h (ha, hb)는 잇지 않는다. R은 마디 r, C는 바닥. r에 질량, r–바닥에 스프링 (시작 변형 0.02 m)·감쇠기·운동 센서.
foundation이면 작동기 대신 변환기와 Hard Stop을 직접 잇는다. 출력: v, x, p_A, T_A, (p_B, T_B).
"""
function build_fluid_actuators_network(name; foundation=false)
    spec = getproperty(FLUID_ACTUATORS, Symbol(name))
    chamber_count = length(spec.media)
    parts = map(medium_parts, spec.media)
    properties, reservoir, source, resistance, sensor = parts[1]
    network = PhysicalNetwork()
    add_component!(network, "properties", properties, "n0")
    add_component!(network, "atmosphere", reservoir, "n0")
    add_component!(network, "source", source, "n0", "a")
    add_component!(network, "resistance_A", resistance, "a", "n0")
    add_component!(network, "load", Mass(; mass_kg=LOAD.mass), "r")
    add_component!(network, "spring", TranslationalSpring(; stiffness_N_m=LOAD.spring, initial_deformation_m=START),
        "r", "ground")
    add_component!(network, "damper", TranslationalDamper(; damping_N_s_m=LOAD.damping), "r", "ground")
    add_component!(network, "motion", TranslationalMotionSensor(; initial_position_m=START), "r", "ground")
    liquid_nodes = chamber_count == 2 ? ("a", "b") : ("a",)
    heat_nodes = chamber_count == 2 ? ("ha", "hb") : ("h",)
    has_heat = map(!=(:il), spec.media)
    if chamber_count == 2
        mixed = spec.media[1] != spec.media[2]
        reservoir_B = mixed ? "n1" : "n0"
        if mixed
            add_component!(network, "properties_B", parts[2][1], "n1")
            add_component!(network, "atmosphere_B", parts[2][2], "n1")
        end
        add_component!(network, "resistance_B", parts[2][4], "b", reservoir_B)
    end
    if foundation
        chambers, stop = foundation_parts(spec)
        for k in eachindex(chambers)
            if has_heat[k]
                add_component!(network, "chamber$k", chambers[k], liquid_nodes[k], "r", "ground", heat_nodes[k])
            else
                add_component!(network, "chamber$k", chambers[k], liquid_nodes[k], "r", "ground")
            end
        end
        add_component!(network, "stop", stop, "r", "ground")
    else
        used_heat = [heat_nodes[k] for k in eachindex(liquid_nodes) if has_heat[k]]
        add_component!(network, "actuator", actuator(spec), liquid_nodes..., "r", "ground", used_heat...)
    end
    for k in eachindex(liquid_nodes)
        add_component!(network, "sensor$k", parts[k][5], liquid_nodes[k])
    end
    return network
end

function build_fluid_actuators_system(name; foundation=false)
    spec = getproperty(FLUID_ACTUATORS, Symbol(name))
    amplitude, bias = spec.inflow
    system = BlockSystem()
    add_block!(system, "u", SineWave(; amplitude, bias, frequency_Hz=1.0, phase_rad=0.0))
    add_block!(system, "net", NetworkBlock(build_fluid_actuators_network(name; foundation)))
    connect!(system, ("u", 1), ("net", 1))
    return system
end

"""
    fluid_actuators_outputs(name, outputs)

회로망 출력에서 비교할 행 (v, x, p_A, T_A, (p_B, T_B))만 고른다 (등온 액체 방은 T 없음). 습공기 변환기는 방마다
출력 10개 (습도 등)를 내므로 운동 센서 뒤의 그 행을 뺀다.
"""
function fluid_actuators_outputs(name, outputs)
    spec = getproperty(FLUID_ACTUATORS, Symbol(name))
    if first(spec.media) === :ma
        skipped = 10 * length(spec.media)
        rows = [1, 2, (3 + skipped):size(outputs, 1)...]
        return outputs[rows, :]
    end
    return outputs
end

"""
    fluid_actuators_simscape(name)

Simscape 기록 `benchmarks/data/simscape_lib_fluid_systems_fluid_actuators_<name>.csv`가 있으면 읽고, 없으면 nothing이다.
"""
function fluid_actuators_simscape(name)
    path = joinpath(dirname(@__DIR__), "data", "simscape_lib_fluid_systems_fluid_actuators_$name.csv")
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
    fluid_actuators_relative_error(outputs, reference)

행마다 최대 절대 오차를 그 행 기준값의 최대 크기로 나눈 값 가운데 최댓값이다.
"""
function fluid_actuators_relative_error(outputs, reference)
    worst = 0.0
    for row in axes(reference, 1)
        worst = max(worst, maximum(abs, outputs[row, :] .- reference[row, :]) / maximum(abs, reference[row, :]))
    end
    return worst
end

end
