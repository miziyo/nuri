# 열액체 기본 망 시험 모델의 시스템과 비교 기준을 제공한다.
module ThermalLiquidBasicFixtures

using NuriNetwork
using NuriSystem: BlockSystem, SineWave, add_block!, connect!

export THERMAL_LIQUID_BASIC_MODELS, THERMAL_LIQUID_BASIC_STEPS, THERMAL_LIQUID_BASIC_INPUTS,
    THERMAL_LIQUID_BASIC_END_S, THERMAL_LIQUID_BASIC_REFERENCE_LIMITS,
    THERMAL_LIQUID_BASIC_SIMSCAPE_LIMITS, THERMAL_LIQUID_T1_FLUID, build_thermal_liquid_basic_network,
    build_thermal_liquid_basic_system, thermal_liquid_basic_record, thermal_liquid_basic_relative_error

const THERMAL_LIQUID_BASIC_MODELS = ("T1", "T2")
const THERMAL_LIQUID_BASIC_STEPS = 200
const THERMAL_LIQUID_BASIC_END_S = (T1=2.0, T2=4.0)

# 입력 u(t) = A sin(2πνt + φ) + b의 (A, b, ν [Hz], φ [rad]). 망 입력 순서와 같다.
# T1: 압력 원천 p_B − p_A [Pa].
# T2: 저장조 압력 [Pa], 저장조 온도 [K], 조임 면적 [m²], 부피 유량 [m³/s].
const THERMAL_LIQUID_BASIC_INPUTS = (
    T1=((1.5e5, 2e5, 0.5, 0.0),),
    T2=((3e6, 4e6, 0.5, 0.0), (30.0, 330.0, 0.25, 0.0), (1e-5, 3e-5, 1.0, 0.0), (0.5e-4, 1e-4, 0.5, 1.0)),
)

# 열은 DOPRI5, BDF, NDF 순이다. 각 열은 rtol 1e-6, 1e-8, 1e-10의 한계다.
# 독립 기준해는 thermal_liquid_basic_reference.m의 ode89 해다 (RelTol 1e-13).
# 한계는 검수 에이전트 측정값 (2026-12-15)의 4배를 유효 숫자 1개로 올린 값이다.
const THERMAL_LIQUID_BASIC_REFERENCE_LIMITS = (
    T1=((5e-6, 3e-8, 2e-10), (3e-6, 4e-8, 2e-9), (4e-6, 3e-8, 2e-9)),
    # T2 측정 (DOPRI5 / BDF / NDF, rtol 1e-6, 1e-8, 1e-10):
    # 7.8e-7, 5.9e-9, 4.3e-11 / 8.2e-7, 5.9e-8, 1.6e-10 / 2.9e-6, 1.0e-8, 1.8e-10.
    # 기준해와 Simscape 기록의 차이는 7.3e-11이다.
    T2=((4e-6, 3e-8, 2e-10), (4e-6, 3e-7, 7e-10), (2e-5, 5e-8, 8e-10)),
)
# rtol 1e-10에서 simscape_thermal_liquid_basic.m의 ode15s 결과와 비교하는 한계다.
# T1: 독립 기준해와 Simscape 기록의 차이는 4.5e-10이다. 측정 최대 4.3e-10 (DOPRI5)의 4배를 올림했다.
# T2: Simscape 기록은 RelTol 1e-10, AbsTol 1e-10이다 (AbsTol 1e-13은 t ≈ 6e-14 s에서 멈춘다).
#     측정 최대 2.1e-10 (BDF, 출력 phi)의 4배를 올림했다.
const THERMAL_LIQUID_BASIC_SIMSCAPE_LIMITS = (T1=2e-9, T2=9e-10)

# T1 기름 물성표 (thermal_liquid_basic_models.m과 같다). 행: 250, 350, 450 K. 열: 1e5, 1.5e6, 5e7 Pa.
const THERMAL_LIQUID_T1_FLUID = (
    temperatures_K=[250.0, 350.0, 450.0],
    pressures_Pa=[1e5, 1.5e6, 5e7],
    density_kg_m3=[905 906 930; 840 841.5 870; 775 777 810],
    bulk_modulus_Pa=[1.8e9 1.85e9 2.6e9; 1.5e9 1.55e9 2.3e9; 1.2e9 1.25e9 2.0e9],
    expansion_1_K=[6.8e-4 6.7e-4 5.5e-4; 7.4e-4 7.3e-4 6.0e-4; 8.2e-4 8.1e-4 6.6e-4],
    internal_energy_J_kg=[-90e3 -90.5e3 -100e3; 105e3 104e3 92e3; 310e3 309e3 296e3],
    specific_heat_J_kgK=[1900 1898 1880; 2050 2048 2030; 2220 2218 2200],
    kinematic_viscosity_m2_s=[2e-4 2.05e-4 3e-4; 1.2e-5 1.22e-5 1.6e-5; 2.5e-6 2.55e-6 3.2e-6],
    conductivity_W_mK=[0.140 0.141 0.150; 0.132 0.133 0.142; 0.124 0.125 0.134],
    atmospheric_temperature_K=293.15,
    atmospheric_pressure_Pa=101325,
    air_fraction=0.01,
    air_gas_constant_J_kgK=287,
    air_dissolution=true,
    critical_pressure_Pa=2e6,
)

# 머리 줄 하나가 있는 쉼표 구분 CSV의 숫자를 행렬 (행 = 파일 행)로 읽는다.
function read_csv_numbers(path)
    rows = readlines(path)[2:end]
    values = [parse.(Float64, split(row, ',')) for row in rows if !isempty(row)]
    return permutedims(reduce(hcat, values))
end

# T2 물 물성표: benchmarks/data/thermal_liquid_water_iapws.csv (export_thermal_liquid_water.jl이 쓴다).
# MATLAB 모델과 같은 숫자를 쓰려고 파일에서 읽는다. 행: 온도 11개, 열: 압력 12개. 공기 0.5 %, 용해 없음.
function thermal_liquid_water_table_keywords()
    data = read_csv_numbers(joinpath(@__DIR__, "data", "thermal_liquid_water_iapws.csv"))
    temperatures_K = unique(data[:, 1])
    pressures_Pa = unique(data[:, 2])
    # 파일은 온도마다 압력을 차례로 적는다: 행 (i − 1)·12 + j가 (Tᵢ, pⱼ)다.
    table(column) = permutedims(reshape(data[:, column], length(pressures_Pa), length(temperatures_K)))
    return (temperatures_K=temperatures_K, pressures_Pa=pressures_Pa, density_kg_m3=table(3),
        bulk_modulus_Pa=table(4), expansion_1_K=table(5), internal_energy_J_kg=table(6),
        specific_heat_J_kgK=table(7), kinematic_viscosity_m2_s=table(8), conductivity_W_mK=table(9),
        air_fraction=0.005, air_dissolution=false)
end

function thermal_liquid_network_t1()
    network = PhysicalNetwork()
    add_component!(network, "settings", ThermalLiquidSettingsTL(; THERMAL_LIQUID_T1_FLUID...), "n0")
    inlet = ReservoirTL(; pressure_spec=:specified, reservoir_pressure_Pa=5e5, reservoir_temperature_K=330,
        area_m2=1e-3)
    add_component!(network, "inlet", inlet, "n0")
    add_component!(network, "pressure_source", PressureSourceTL(; area_m2=1e-3), "n0", "n1")
    add_component!(network, "flow_sensor", FlowRateSensorTL(; volumetric_flow=true), "n1", "n2")
    restriction = LocalRestrictionTL(; restriction_type=:fixed, restriction_area_m2=2e-5, area_m2=1e-3,
        discharge_coefficient=0.7, critical_reynolds=100)
    add_component!(network, "restriction", restriction, "n2", "n3")
    chamber = ConstantVolumeChamberTL(; volume_m3=5e-4, port_count=2, area_A_m2=1e-3, area_B_m2=1e-3,
        initial_pressure_Pa=3e5, initial_temperature_K=300)
    add_component!(network, "chamber", chamber, "n3", "n4", "h")
    resistance = FlowResistanceTL(; nominal_pressure_drop_Pa=2e5, nominal_mass_flow_kg_s=0.2, area_m2=1e-3)
    add_component!(network, "resistance", resistance, "n4", "n5")
    add_component!(network, "outlet", ReservoirTL(; area_m2=1e-3), "n5")
    add_component!(network, "thermal_resistance", ThermalResistance(; resistance_K_W=0.05), "h", "hm")
    thermal_mass = ThermalMass(; mass_kg=1, specific_heat_J_kg_K=500, initial_temperature_K=290)
    add_component!(network, "thermal_mass", thermal_mass, "hm")
    add_component!(network, "cap", CapTL(), "n3")
    add_component!(network, "infinite", InfiniteFlowResistanceTL(), "n4", "n0")
    add_component!(network, "chamber_sensor", PressureTemperatureSensorTL(; temperature=true), "n3")
    difference = PressureTemperatureSensorTL(; reference=:difference, temperature=true)
    add_component!(network, "absolute_difference", difference, "n4", "ground")
    thermodynamic = ThermodynamicPropertiesSensorTL(; internal_energy=true, specific_heat=true)
    add_component!(network, "thermodynamic_sensor", thermodynamic, "n2")
    transport = TransportPropertiesSensorTL(; kinematic_viscosity=true, thermal_conductivity=true,
        prandtl_number=true)
    add_component!(network, "transport_sensor", transport, "n2")
    return network
end

function thermal_liquid_network_t2()
    network = PhysicalNetwork()
    add_component!(network, "settings", ThermalLiquidSettingsTL(; thermal_liquid_water_table_keywords()...), "n0")
    add_component!(network, "inlet", ReservoirTL(; pressure_input=true, temperature_input=true, area_m2=1e-3), "n0")
    restriction = LocalRestrictionTL(; maximum_area_m2=1e-4, area_m2=1e-3, discharge_coefficient=0.64,
        critical_reynolds=150)
    add_component!(network, "restriction", restriction, "n0", "n1")
    chamber = ConstantVolumeChamberTL(; volume_m3=1e-3, port_count=3, area_A_m2=1e-3, area_B_m2=1e-3,
        area_C_m2=1e-3, initial_pressure_Pa=4e6, initial_temperature_K=320)
    add_component!(network, "chamber", chamber, "n1", "n2", "n3", "h")
    add_component!(network, "flow_source", FlowRateSourceTL(; flow_type=:volumetric, area_m2=1e-3), "n2", "n4")
    add_component!(network, "flow_sensor", FlowRateSensorTL(), "n4", "n5")
    add_component!(network, "outlet", ReservoirTL(; area_m2=1e-3), "n5")
    resistance = FlowResistanceTL(; nominal_pressure_drop_Pa=5e6, nominal_mass_flow_kg_s=0.3, area_m2=1e-3)
    add_component!(network, "resistance", resistance, "n3", "n6")
    add_component!(network, "drain", ReservoirTL(; area_m2=1e-3), "n6")
    add_component!(network, "thermal_resistance", ThermalResistance(; resistance_K_W=0.05), "h", "hm")
    thermal_mass = ThermalMass(; mass_kg=2, specific_heat_J_kg_K=500, initial_temperature_K=300)
    add_component!(network, "thermal_mass", thermal_mass, "hm")
    gauge = PressureTemperatureSensorTL(; pressure_spec=:gauge, temperature=true)
    add_component!(network, "gauge_sensor", gauge, "n1")
    add_component!(network, "density_sensor", ThermodynamicPropertiesSensorTL(), "n1")
    transport = TransportPropertiesSensorTL(; thermal_conductivity=true)
    add_component!(network, "transport_sensor", transport, "n1")
    add_component!(network, "drain_sensor", PressureTemperatureSensorTL(; temperature=true), "n3")
    return network
end

"""
    build_thermal_liquid_basic_network(name)

시험 모델 name ("T1", "T2")의 물리 망을 만든다. 출력 순서는 Simscape 기록의 열 순서와 같다.
"""
function build_thermal_liquid_basic_network(name)
    if name == "T1"
        return thermal_liquid_network_t1()
    end
    if name == "T2"
        return thermal_liquid_network_t2()
    end
    throw(ArgumentError("unknown thermal liquid model $name"))
end

"""
    build_thermal_liquid_basic_system(name)

입력 사인파 블록과 망 블록 "net"을 이은 시스템을 만든다.
"""
function build_thermal_liquid_basic_system(name)
    system = BlockSystem()
    inputs = getproperty(THERMAL_LIQUID_BASIC_INPUTS, Symbol(name))
    # 사례 파일과 같은 블록 순서 (입력 원천 먼저, 망 나중)로 만든다.
    for (k, (amplitude, bias, frequency_Hz, phase_rad)) in enumerate(inputs)
        add_block!(system, "u$k", SineWave(; amplitude, bias, frequency_Hz, phase_rad))
    end
    add_block!(system, "net", NetworkBlock(build_thermal_liquid_basic_network(name)))
    for k in eachindex(inputs)
        connect!(system, ("u$k", 1), ("net", k))
    end
    return system
end

"""
    thermal_liquid_basic_record(name; simscape=true)

기록 CSV (benchmarks/data)의 시각과 출력 (행 = 출력, 열 = 시각)을 읽는다.
`simscape = true`이면 Simscape 기록, false이면 독립 기준해 기록이다.
"""
function thermal_liquid_basic_record(name; simscape=true)
    prefix = simscape ? "simscape_thermal_liquid_basic_" : "reference_thermal_liquid_basic_"
    data = read_csv_numbers(joinpath(@__DIR__, "data", prefix * name * ".csv"))
    return (t=data[:, 1], outputs=permutedims(data[:, 2:end]))
end

"""
    thermal_liquid_basic_relative_error(outputs, reference)

출력마다 max|y − y_ref|/max|y_ref|를 구하고 그 최댓값을 반환한다.
"""
function thermal_liquid_basic_relative_error(outputs, reference)
    worst = 0.0
    for row in axes(reference, 1)
        scale = maximum(abs, reference[row, :])
        worst = max(worst, maximum(abs, outputs[row, :] .- reference[row, :]) / scale)
    end
    return worst
end

end
