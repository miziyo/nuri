# 작업 503h 제트 펌프의 시험 모델 J1 (IL 기본), J2 (IL 다른 기하·손실), J3 (IL 흡입 정방향), J4 (TL)이다.
# 회로: 구동 저장조 n_a (압력 입력 p_A(t) = 2 MPa + 1 MPa sin(2πt)) → 유량 센서 → a → 펌프 A.
#   흡입 대기 저장조 n_s → 유량 센서 → s → 펌프 S. 펌프 B → b. b에 체적실 1e-4 m³ (시작 1 atm)와
#   고정 국부 조임 (면적 4e-5 m², C_d 0.64, Re_c 150, 포트 면적 1 m²) → 대기 저장조 n0. 물성 ρ 870, β 1.5e9, ν 2e-5, 공기 0.
#   J1, J2는 출구 압력이 높아 흡입이 거의 늘 역류한다. J3은 출구 조임을 3e-4 m²로 열어 흡입이 정방향이다 (0.76~3.97 kg/s).
# 회로 (J4, TL, 물 표): 구동 저장조 (지정 압력 2.5 MPa, 313.15 K, 면적 0.01) → 유량 센서 → a → 펌프 A. 흡입 대기 저장조 (293.15 K)
#   → 유량 센서 → s → 펌프 S. 펌프 B → b → 흐름 저항 (TL) (5e5 Pa에서 10 kg/s, 면적 0.01) → 다른 대기 저장조 n1.
#   입력이 없어 출력은 시간에 따라 변하지 않는다 (정상 상태의 열액체 식 확인). 출력: ṁ_A, ṁ_S [kg/s], p_b [Pa], T_b [K].
# 출력: ṁ_A, ṁ_S [kg/s], p_b [Pa].
# 기준해: 블록 식은 Simscape 탐침 기록으로 단위 시험에서 따로 확인했으므로, 같은 회로를 BDF rtol 1e-12로 푼 기록을 쓴다.
module JetPumpFixtures

using NuriNetwork
using NuriODE: BDF
using NuriSystem: BlockSystem, SineWave, add_block!, connect!, simulate

include(joinpath(dirname(@__DIR__), "thermal_liquid_pipe_fixtures.jl"))
using .ThermalLiquidPipeFixtures: thermal_liquid_water_table_keywords

export JET_PUMP_MODELS, JET_PUMP_STEPS, JET_PUMP_END_S,
    JET_PUMP, build_jet_pump_system, jet_pump_reference,
    jet_pump_simscape, jet_pump_relative_error

const JET_PUMP_MODELS = ("J1", "J2", "J3", "J4")
const JET_PUMP_STEPS = 100
const JET_PUMP_END_S = 2.0
const IL_FLUID = (density_kg_m3=870, bulk_modulus_Pa=1.5e9, kinematic_viscosity_m2_s=2e-5, air_fraction=0)
# 모델마다 펌프 매개변수.
const JET_PUMP = (
    J1=(;),
    J2=(nozzle_area_m2=2e-4, nozzle_throat_ratio=0.4, diffuser_ratio=0.3, nozzle_loss=0.2, suction_loss=0.3,
        throat_loss=0.45, diffuser_loss=0.25),
    J3=(;),
    J4=(;),
)
# 출구 조임 면적 [m²] (IL).
const LOAD_AREA = (J1=4e-5, J2=4e-5, J3=3e-4)

function jet_pump_tl_network()
    network = PhysicalNetwork()
    add_component!(network, "settings", ThermalLiquidSettingsTL(; thermal_liquid_water_table_keywords()...), "ns")
    add_component!(network, "drive", ReservoirTL(; pressure_spec=:specified, reservoir_pressure_Pa=2.5e6,
        reservoir_temperature_K=313.15), "na")
    add_component!(network, "drive_flow", FlowRateSensorTL(; energy_flow=false), "na", "a")
    add_component!(network, "suction", ReservoirTL(), "ns")
    add_component!(network, "suction_flow", FlowRateSensorTL(; energy_flow=false), "ns", "s")
    add_component!(network, "pump", JetPumpTL(), "a", "s", "b")
    add_component!(network, "load", FlowResistanceTL(; nominal_pressure_drop_Pa=5e5, nominal_mass_flow_kg_s=10.0,
        area_m2=0.01), "b", "n1")
    add_component!(network, "outlet", ReservoirTL(), "n1")
    add_component!(network, "sensor", PressureTemperatureSensorTL(; temperature=true), "b")
    return network
end

function jet_pump_network(name)
    if name == "J4"
        return jet_pump_tl_network()
    end
    keywords = getproperty(JET_PUMP, Symbol(name))
    network = PhysicalNetwork()
    add_component!(network, "properties", IsothermalLiquidPropertiesIL(; IL_FLUID...), "n0")
    add_component!(network, "drive", ReservoirIL(; pressure_input=true), "na")
    add_component!(network, "drive_flow", FlowRateSensorIL(), "na", "a")
    add_component!(network, "suction", ReservoirIL(), "ns")
    add_component!(network, "suction_flow", FlowRateSensorIL(), "ns", "s")
    add_component!(network, "pump", JetPumpIL(; keywords...), "a", "s", "b")
    add_component!(network, "chamber", ConstantVolumeChamberIL(; volume_m3=1e-4, initial_pressure_Pa=101325), "b")
    add_component!(network, "load", LocalRestrictionIL(; restriction_type=:fixed,
        restriction_area_m2=getproperty(LOAD_AREA, Symbol(name)), port_area_m2=1), "b", "n0")
    add_component!(network, "atmosphere", ReservoirIL(), "n0")
    add_component!(network, "sensor", PressureSensorIL(; pressure_measure=:absolute), "b")
    return network
end

"""
    build_jet_pump_system(name)

출력: ṁ_A, ṁ_S [kg/s], p_b [Pa] (J4는 T_b [K]가 뒤에 붙는다).
"""
function build_jet_pump_system(name)
    system = BlockSystem()
    if name == "J4"
        add_block!(system, "net", NetworkBlock(jet_pump_tl_network()))
        return system
    end
    add_block!(system, "drive", SineWave(; amplitude=1e6, bias=2e6, frequency_Hz=1.0, phase_rad=0.0))
    add_block!(system, "net", NetworkBlock(jet_pump_network(name)))
    connect!(system, ("drive", 1), ("net", 1))
    return system
end

"""
    jet_pump_reference(name)

같은 회로를 BDF (rtol 1e-12)로 푼 기록 시각마다의 출력이다.
"""
function jet_pump_reference(name)
    times_s = collect(range(0.0, JET_PUMP_END_S; length=JET_PUMP_STEPS + 1))
    method = BDF(; relative_tolerance=1e-12, absolute_tolerance=1e-15)
    result = simulate(build_jet_pump_system(name), method; t_end=JET_PUMP_END_S,
        n_steps=JET_PUMP_STEPS)
    return (times_s=times_s, outputs=result.outputs["net"])
end

"""
    jet_pump_simscape(name)

Simscape 기록 `benchmarks/data/simscape_lib_fluid_systems_jet_pump_<name>.csv`가 있으면 읽고, 없으면 nothing이다.
"""
function jet_pump_simscape(name)
    path = joinpath(dirname(@__DIR__), "data", "simscape_lib_fluid_systems_jet_pump_$name.csv")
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
    jet_pump_relative_error(outputs, reference)

행마다 최대 절대 오차를 그 행 기준값의 최대 크기로 나눈 값 가운데 최댓값이다.
"""
function jet_pump_relative_error(outputs, reference)
    worst = 0.0
    for row in axes(reference, 1)
        worst = max(worst, maximum(abs, outputs[row, :] .- reference[row, :]) / maximum(abs, reference[row, :]))
    end
    return worst
end

end
