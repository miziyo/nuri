# 기체 기본 망 시험 모델의 시스템과 비교 기준을 제공한다.
module GasBasicFixtures

using NuriNetwork
using NuriSystem: BlockSystem, SineWave, add_block!, connect!

export GAS_BASIC_MODELS, GAS_BASIC_STEPS, GAS_BASIC_INPUTS, GAS_BASIC_END_S, GAS_BASIC_REFERENCE_LIMITS,
    GAS_BASIC_SIMSCAPE_LIMITS, GAS_G2_PROPERTIES, build_gas_basic_network, build_gas_basic_system,
    gas_basic_record, gas_basic_relative_error

const GAS_BASIC_MODELS = ("G1", "G2")
const GAS_BASIC_STEPS = 200
const GAS_BASIC_END_S = (G1=4.0, G2=2.0)

# 입력 u(t) = A sin(2πνt + φ) + b의 (A, b, ν [Hz], φ [rad]). 망 입력 순서와 같다.
# G1: 저장조 압력 [Pa], 저장조 온도 [K], 조임 면적 [m²].
# G2: 압력 원천 p_B − p_A [Pa], 부피 유량 [m³/s].
const GAS_BASIC_INPUTS = (
    G1=((2.5e5, 3e5, 0.5, 0.0), (40.0, 300.0, 0.25, 0.0), (0.8e-5, 1e-5, 1.0, 0.0)),
    G2=((1.5e5, 0.2e5, 1.0, 0.0), (0.5e-3, 1e-3, 0.5, 1.0)),
)

# 열은 DOPRI5, BDF, NDF 순이다. 각 열은 rtol 1e-6, 1e-8, 1e-10의 한계다 (atol = 1e-3 rtol).
# 독립 기준해는 gas_basic_reference.m의 ode89 해다 (RelTol 1e-13).
# 한계는 검수 에이전트 측정값 (2026-12-16)의 4배를 유효 숫자 1개로 올린 값이다.
const GAS_BASIC_REFERENCE_LIMITS = (
    # G1 측정 (DOPRI5 / BDF / NDF, rtol 1e-6, 1e-8, 1e-10):
    # 8.6e-4, 3.7e-5, 5.0e-8 / 1.1e-4, 1.9e-6, 2.5e-8 / 1.4e-4, 2.3e-6, 2.4e-8.
    # 기준해와 Simscape 기록의 차이는 1.5e-9다. 오차는 rtol과 함께 준다 (DOPRI5 rtol 1e-12에서 1.5e-10).
    G1=((4e-3, 2e-4, 3e-7), (5e-4, 8e-6, 2e-7), (6e-4, 1e-5, 1e-7)),
    # G2 측정: 9.5e-4, 4.2e-6, 2.7e-7 / 4.5e-4, 1.0e-5, 2.1e-7 / 4.7e-4, 1.0e-5, 2.0e-7.
    # 가장 큰 오차는 흐름이 뒤집힐 때 조임 앞뒤 절점 온도 차 (출력 dT21)다. 기준해와 Simscape 기록의 차이는 7.3e-9다.
    G2=((4e-3, 2e-5, 2e-6), (2e-3, 5e-5, 9e-7), (2e-3, 5e-5, 9e-7)),
)
# rtol 1e-10에서 simscape_gas_basic.m의 ode15s 결과와 비교하는 한계다.
# G1: Simscape 기록은 RelTol 1e-10, AbsTol 1e-13이다. 측정 최대 5.0e-8 (DOPRI5)의 4배를 올림했다.
# G2: Simscape 기록은 AbsTol 1e-9다 (1e-10 이하에서 시작 직후 멈춘다). 측정 최대 2.7e-7 (DOPRI5)의 4배를 올림했다.
const GAS_BASIC_SIMSCAPE_LIMITS = (G1=3e-7, G2=2e-6)

# G2 기체 물성 (gas_basic_models.m과 같다): 헬륨과 비슷한 완전 기체.
const GAS_G2_PROPERTIES = (
    gas_constant_J_kgK=2077.0,
    compressibility_factor=1.02,
    reference_temperature_K=300.0,
    reference_enthalpy_J_kg=1.5e6,
    specific_heat_J_kgK=5193.0,
    dynamic_viscosity_Pa_s=2e-5,
    thermal_conductivity_W_mK=0.15,
    atmospheric_temperature_K=300.0,
    atmospheric_pressure_Pa=1e5,
    reversal_mach=2e-3,
)

# 머리 줄 하나가 있는 쉼표 구분 CSV의 숫자를 행렬 (행 = 파일 행)로 읽는다.
function read_csv_numbers(path)
    rows = readlines(path)[2:end]
    values = [parse.(Float64, split(row, ',')) for row in rows if !isempty(row)]
    return permutedims(reduce(hcat, values))
end

# G1: 기본 공기. 입력 저장조 → Mach 센서 → 가변 국부 조임 (막힘과 역류) → 2포트 체적실 (열 저항, 열 질량)
# → 유동 저항 → 유량 센서 → 대기 저장조.
function gas_network_g1()
    network = PhysicalNetwork()
    inlet = ReservoirG(; pressure_input=true, temperature_input=true, area_m2=1e-3)
    add_component!(network, "inlet", inlet, "n0")
    add_component!(network, "mach_sensor", MachNumberSensorG(; area_m2=1e-5), "n0", "n1")
    restriction = LocalRestrictionG(; maximum_area_m2=2e-5, area_m2=1e-3)
    add_component!(network, "restriction", restriction, "n1", "n2")
    chamber = ConstantVolumeChamberG(; volume_m3=5e-3, port_count=2, area_A_m2=1e-3, area_B_m2=1e-3,
        initial_pressure_Pa=2e5, initial_temperature_K=300)
    add_component!(network, "chamber", chamber, "n2", "n3", "h")
    resistance = FlowResistanceG(; nominal_pressure_drop_Pa=1e5, nominal_mass_flow_kg_s=0.01, area_m2=1e-3)
    add_component!(network, "resistance", resistance, "n3", "n4")
    add_component!(network, "flow_sensor", FlowRateSensorG(; volumetric_flow=true), "n4", "n5")
    add_component!(network, "outlet", ReservoirG(; area_m2=1e-3), "n5")
    add_component!(network, "thermal_resistance", ThermalResistance(; resistance_K_W=0.5), "h", "hm")
    thermal_mass = ThermalMass(; mass_kg=0.5, specific_heat_J_kg_K=500, initial_temperature_K=300)
    add_component!(network, "thermal_mass", thermal_mass, "hm")
    add_component!(network, "chamber_sensor", PressureTemperatureSensorG(; temperature=true), "n2")
    gauge = PressureTemperatureSensorG(; pressure_spec=:gauge)
    add_component!(network, "gauge_sensor", gauge, "n0")
    thermodynamic = ThermodynamicPropertiesSensorG(; enthalpy=true, specific_heat=true, entropy=true)
    add_component!(network, "thermodynamic_sensor", thermodynamic, "n2")
    transport = TransportPropertiesSensorG(; kinematic_viscosity=true, thermal_conductivity=true,
        prandtl_number=true)
    add_component!(network, "transport_sensor", transport, "n2")
    return network
end

# G2: 헬륨과 비슷한 기체. 저장조 → 등엔트로피 압력 원천 (흐름이 뒤집힘) → 고정 국부 조임 → 3포트 체적실
# → 부피 유량 원천 (실제 조건) → 유량 센서 (표준 조건) → 고정 국부 조임 → 대기,
# 체적실 C → 질량 유량 원천 (일률 없음) → 대기. 막음과 무한 저항.
function gas_network_g2()
    network = PhysicalNetwork()
    add_component!(network, "properties", GasPropertiesG(; GAS_G2_PROPERTIES...), "n0")
    inlet = ReservoirG(; pressure_spec=:specified, reservoir_pressure_Pa=2e5, reservoir_temperature_K=320,
        area_m2=1e-3)
    add_component!(network, "inlet", inlet, "n0")
    add_component!(network, "pressure_source", PressureSourceG(; area_A_m2=1e-3, area_B_m2=1e-3), "n0", "n1")
    inlet_restriction = LocalRestrictionG(; restriction_type=:fixed, restriction_area_m2=3e-5, area_m2=1e-3)
    add_component!(network, "inlet_restriction", inlet_restriction, "n1", "n2")
    chamber = ConstantVolumeChamberG(; volume_m3=2e-3, port_count=3, area_A_m2=1e-3, area_B_m2=1e-3,
        area_C_m2=1e-3, initial_pressure_Pa=2e5, initial_temperature_K=310)
    add_component!(network, "chamber", chamber, "n2", "n3", "n6", "h")
    flow_source = FlowRateSourceG(; flow_type=:volumetric, volumetric_flow_conditions=:actual, area_A_m2=1e-3,
        area_B_m2=1e-3)
    add_component!(network, "flow_source", flow_source, "n3", "n4")
    standard = FlowRateSensorG(; volumetric_flow=true, volumetric_flow_conditions=:standard)
    add_component!(network, "flow_sensor", standard, "n4", "n5")
    outlet_restriction = LocalRestrictionG(; restriction_type=:fixed, restriction_area_m2=4e-5, area_m2=1e-3)
    add_component!(network, "outlet_restriction", outlet_restriction, "n5", "n8")
    add_component!(network, "outlet", ReservoirG(; area_m2=1e-3), "n8")
    mass_source = FlowRateSourceG(; source_type=:constant, mass_flow_kg_s=2e-4, power_spec=:none,
        area_A_m2=1e-3, area_B_m2=1e-3)
    add_component!(network, "mass_source", mass_source, "n6", "n7")
    add_component!(network, "drain", ReservoirG(; area_m2=1e-3), "n7")
    add_component!(network, "thermal_resistance", ThermalResistance(; resistance_K_W=2.0), "h", "hm")
    thermal_mass = ThermalMass(; mass_kg=0.2, specific_heat_J_kg_K=500, initial_temperature_K=320)
    add_component!(network, "thermal_mass", thermal_mass, "hm")
    add_component!(network, "cap", CapG(), "n3")
    add_component!(network, "infinite", InfiniteFlowResistanceG(), "n6", "n0")
    difference = PressureTemperatureSensorG(; reference=:difference, temperature=true)
    add_component!(network, "difference_sensor", difference, "n2", "n1")
    add_component!(network, "chamber_sensor", PressureTemperatureSensorG(; temperature=true), "n2")
    return network
end

"""
    build_gas_basic_network(name)

시험 모델 name ("G1", "G2")의 물리 망을 만든다. 출력 순서는 Simscape 기록의 열 순서와 같다.
"""
function build_gas_basic_network(name)
    if name == "G1"
        return gas_network_g1()
    end
    if name == "G2"
        return gas_network_g2()
    end
    throw(ArgumentError("unknown gas model $name"))
end

"""
    build_gas_basic_system(name; linear_solver=:dense)

입력 사인파 블록과 망 블록 "net"을 이은 시스템을 만든다.
"""
function build_gas_basic_system(name; linear_solver=:dense)
    system = BlockSystem()
    inputs = getproperty(GAS_BASIC_INPUTS, Symbol(name))
    # 사례 파일과 같은 블록 순서 (입력 원천 먼저, 망 나중)로 만든다.
    for (k, (amplitude, bias, frequency_Hz, phase_rad)) in enumerate(inputs)
        add_block!(system, "u$k", SineWave(; amplitude, bias, frequency_Hz, phase_rad))
    end
    add_block!(system, "net", NetworkBlock(build_gas_basic_network(name); linear_solver))
    for k in eachindex(inputs)
        connect!(system, ("u$k", 1), ("net", k))
    end
    return system
end

"""
    gas_basic_record(name; simscape=true)

기록 CSV (benchmarks/data)의 시각과 출력 (행 = 출력, 열 = 시각)을 읽는다.
`simscape = true`이면 Simscape 기록, false이면 독립 기준해 기록이다.
"""
function gas_basic_record(name; simscape=true)
    prefix = simscape ? "simscape_gas_basic_" : "reference_gas_basic_"
    data = read_csv_numbers(joinpath(@__DIR__, "data", prefix * name * ".csv"))
    return (t=data[:, 1], outputs=permutedims(data[:, 2:end]))
end

"""
    gas_basic_relative_error(outputs, reference)

출력마다 max|y − y_ref|/max|y_ref|를 구하고 그 최댓값을 반환한다.
"""
function gas_basic_relative_error(outputs, reference)
    worst = 0.0
    for row in axes(reference, 1)
        scale = maximum(abs, reference[row, :])
        worst = max(worst, maximum(abs, outputs[row, :] .- reference[row, :]) / scale)
    end
    return worst
end

end
