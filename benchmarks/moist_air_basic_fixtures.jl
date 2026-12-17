# 습공기 기본 망 시험 모델의 시스템과 비교 기준을 제공한다.
module MoistAirBasicFixtures

using NuriNetwork
using NuriSystem: BlockSystem, SineWave, MeasurementSelectorMA, add_block!, connect!

export MOIST_AIR_BASIC_MODELS, MOIST_AIR_BASIC_STEPS, MOIST_AIR_BASIC_INPUTS, MOIST_AIR_BASIC_END_S,
    MOIST_AIR_BASIC_REFERENCE_LIMITS, MOIST_AIR_BASIC_SIMSCAPE_LIMITS, build_moist_air_basic_network,
    build_moist_air_basic_system, moist_air_basic_record, moist_air_basic_relative_error,
    MOIST_AIR_SENSORS_REFERENCE_LIMITS, MOIST_AIR_SENSORS_SIMSCAPE_LIMIT, moist_air_network_ma3,
    build_moist_air_sensors_system, moist_air_sensors_outputs, MOIST_AIR_SOURCES_INPUTS,
    MOIST_AIR_SOURCES_REFERENCE_LIMITS, MOIST_AIR_SOURCES_SIMSCAPE_LIMIT, moist_air_network_ma4,
    build_moist_air_sources_system, MOIST_AIR_MOISTURE_INPUTS, MOIST_AIR_MOISTURE_REFERENCE_LIMITS,
    MOIST_AIR_MOISTURE_SIMSCAPE_LIMIT, moist_air_network_ma5, build_moist_air_moisture_system,
    MOIST_AIR_PIPE_INPUTS, MOIST_AIR_CONVERTER_INPUTS, MOIST_AIR_PIPE_REFERENCE_LIMITS,
    MOIST_AIR_PIPE_SIMSCAPE_LIMITS, moist_air_network_ma6, moist_air_network_ma7, build_moist_air_pipe_system

const MOIST_AIR_BASIC_MODELS = ("MA1", "MA2")
const MOIST_AIR_BASIC_STEPS = 200
const MOIST_AIR_BASIC_END_S = (MA1=4.0, MA2=4.0)

# 입력 u(t) = A sin(2πνt + φ) + b의 (A, b, ν [Hz], φ [rad]). 망 입력 순서와 같다.
# MA1: 저장조 압력 [Pa], 저장조 온도 [K], 저장조 상대 습도 [-], 조임 면적 [m²].
# MA2: 온도 원천 [K].
const MOIST_AIR_BASIC_INPUTS = (
    # MA1 압력의 위상 0.2 rad: 조임 흐름이 뒤집히는 시각이 출력 시각에서 떨어진다 (출력 시각의 |ṁ| ≥ 1.4e-4 kg/s).
    MA1=((0.4e5, 1.2e5, 0.5, 0.2), (10.0, 320.0, 0.25, 0.0), (0.05, 0.15, 0.5, 1.0), (0.5e-5, 1e-5, 1.0, 0.0)),
    MA2=((20.0, 295.0, 0.25, π),),
)

# 열은 DOPRI5, BDF, NDF 순이다. 각 열은 rtol 1e-6, 1e-8, 1e-10의 한계다 (atol = 1e-3 rtol).
# 독립 기준해는 moist_air_basic_reference.m의 ode89 해다 (RelTol 1e-13).
# 한계는 검수 에이전트 측정값 (2026-12-16)의 4배를 유효 숫자 1개로 올린 값이다.
const MOIST_AIR_BASIC_REFERENCE_LIMITS = (
    # MA1 측정 (DOPRI5 / BDF / NDF, rtol 1e-6, 1e-8, 1e-10):
    # 4.40e-3, 7.60e-6, 3.23e-8 / 5.90e-5, 1.31e-6, 2.92e-8 / 5.91e-5, 1.96e-6, 2.63e-8.
    # 기준해와 Simscape 기록의 차이는 2.4e-8 (출력 dT21)이다.
    MA1=((2e-2, 4e-5, 2e-7), (3e-4, 6e-6, 2e-7), (3e-4, 8e-6, 2e-7)),
    # MA2 측정: 8.52e-4, 8.49e-6, 1.89e-7 / 6.11e-5, 1.61e-6, 3.32e-8 / 2.70e-4, 2.11e-6, 8.07e-8.
    # 기준해와 Simscape 기록의 차이는 1.6e-8이다.
    MA2=((4e-3, 4e-5, 8e-7), (3e-4, 7e-6, 2e-7), (2e-3, 9e-6, 4e-7)),
)
# rtol 1e-10에서 simscape_moist_air_basic.m의 ode15s 결과 (RelTol 1e-10, AbsTol 1e-13)와 비교하는 한계다.
# MA1: 측정 최대 4.99e-8 (DOPRI5)의 4배를 올림했다. MA2: 측정 최대 1.87e-7 (DOPRI5)의 4배를 올림했다.
const MOIST_AIR_BASIC_SIMSCAPE_LIMITS = (MA1=2e-7, MA2=8e-7)

# 머리 줄 하나가 있는 쉼표 구분 CSV의 숫자를 행렬 (행 = 파일 행)로 읽는다.
function read_csv_numbers(path)
    rows = readlines(path)[2:end]
    values = [parse.(Float64, split(row, ',')) for row in rows if !isempty(row)]
    return permutedims(reduce(hcat, values))
end

# MA1: 흐름 뒤집힘, 포화 없음. 입력 저장조 → 유량 센서 → 가변 국부 조임 → 3포트 체적실 (열 저항, 열 질량)
# → 유동 저항 (K₂) → 대기 저장조 (x_w 지정). 체적실 C → 유동 저항 (K₁) → 저장조 (HR 지정). 막음, 무한 저항.
function moist_air_network_ma1()
    network = PhysicalNetwork()
    add_component!(network, "properties", MoistAirPropertiesMA(), "n0")
    inlet = ReservoirMA(; pressure_input=true, temperature_input=true, humidity_input=true, area_m2=1e-3)
    add_component!(network, "inlet", inlet, "n0")
    flow_sensor = FlowRateSensorMA(; volumetric_flow=true, energy_flow=true, vapor_flow=true)
    add_component!(network, "flow_sensor", flow_sensor, "n0", "n1")
    restriction = LocalRestrictionMA(; maximum_area_m2=2e-5, area_m2=1e-3)
    add_component!(network, "restriction", restriction, "n1", "n2")
    chamber = ConstantVolumeChamberMA(; volume_m3=2e-3, port_count=3, area_A_m2=1e-3, area_B_m2=1e-3,
        area_C_m2=1e-3, initial_pressure_Pa=1e5, initial_temperature_K=315, initial_humidity=0.2)
    add_component!(network, "chamber", chamber, "n2", "n3", "n6", "h")
    outlet_resistance = FlowResistanceMA(; nominal_pressure_drop_Pa=2e4, nominal_mass_flow_kg_s=0.01, area_m2=1e-3)
    add_component!(network, "outlet_resistance", outlet_resistance, "n3", "n4")
    outlet = ReservoirMA(; humidity_spec=:specific_humidity, humidity_value=0.005, area_m2=1e-3)
    add_component!(network, "outlet", outlet, "n4")
    side_resistance = FlowResistanceMA(; nominal_pressure_drop_Pa=3e4, nominal_mass_flow_kg_s=0.005,
        nominal_density_kg_m3=1.2, area_m2=1e-3)
    add_component!(network, "side_resistance", side_resistance, "n6", "n7")
    side = ReservoirMA(; pressure_spec=:specified, reservoir_pressure_Pa=1.1e5, temperature_spec=:specified,
        reservoir_temperature_K=310, humidity_spec=:humidity_ratio, humidity_value=0.004, area_m2=1e-3)
    add_component!(network, "side", side, "n7")
    add_component!(network, "cap", CapMA(), "n6")
    add_component!(network, "infinite", InfiniteFlowResistanceMA(), "n7", "n0")
    add_component!(network, "thermal_resistance", ThermalResistance(; resistance_K_W=0.5), "h", "hm")
    thermal_mass = ThermalMass(; mass_kg=0.5, specific_heat_J_kg_K=500, initial_temperature_K=315)
    add_component!(network, "thermal_mass", thermal_mass, "hm")
    add_component!(network, "chamber_sensor", PressureTemperatureSensorMA(; temperature=true), "n2")
    difference = PressureTemperatureSensorMA(; reference=:difference, temperature=true)
    add_component!(network, "difference_sensor", difference, "n2", "n1")
    add_component!(network, "gauge_sensor", PressureTemperatureSensorMA(; pressure_spec=:gauge), "n3")
    return network
end

# MA2: 응결. 지정 저장조 (습구 온도 지정) → 고정 국부 조임 → 2포트 체적실 (열 저항으로 입력 온도 원천)
# → 유량 센서 (표준 조건) → 유동 저항 → 저장조 (몰분율 지정). 물성 블록은 p_atm과 D_w를 바꾼다.
function moist_air_network_ma2()
    network = PhysicalNetwork()
    properties = MoistAirPropertiesMA(; atmospheric_pressure_Pa=0.95e5, vapor_diffusivity_m2_s=30e-6)
    add_component!(network, "properties", properties, "n0")
    inlet = ReservoirMA(; pressure_spec=:specified, reservoir_pressure_Pa=1.3e5, temperature_spec=:specified,
        reservoir_temperature_K=300, humidity_spec=:wet_bulb_temperature, humidity_value=297, area_m2=1e-3)
    add_component!(network, "inlet", inlet, "n0")
    restriction = LocalRestrictionMA(; restriction_type=:fixed, restriction_area_m2=2e-5, area_m2=1e-3)
    add_component!(network, "restriction", restriction, "n0", "n1")
    chamber = ConstantVolumeChamberMA(; volume_m3=1e-3, port_count=2, area_A_m2=1e-3, area_B_m2=1e-3,
        condensation_time_constant_s=0.05, initial_pressure_Pa=1.1e5, initial_temperature_K=298,
        initial_humidity=0.8)
    add_component!(network, "chamber", chamber, "n1", "n2", "h")
    flow_sensor = FlowRateSensorMA(; volumetric_flow=true, vapor_flow=true, volumetric_flow_conditions=:standard)
    add_component!(network, "flow_sensor", flow_sensor, "n2", "n3")
    resistance = FlowResistanceMA(; nominal_pressure_drop_Pa=2e4, nominal_mass_flow_kg_s=0.01, area_m2=1e-3)
    add_component!(network, "resistance", resistance, "n3", "n4")
    outlet = ReservoirMA(; temperature_spec=:specified, reservoir_temperature_K=295,
        humidity_spec=:mole_fraction, humidity_value=0.015, area_m2=1e-3)
    add_component!(network, "outlet", outlet, "n4")
    add_component!(network, "thermal_resistance", ThermalResistance(; resistance_K_W=0.2), "h", "s")
    add_component!(network, "source", ControlledTemperatureSource(), "ground", "s")
    return network
end

"""
    build_moist_air_basic_network(name)

시험 모델 name ("MA1", "MA2")의 물리 망을 만든다. 출력 순서는 Simscape 기록의 열 순서와 같다.
"""
function build_moist_air_basic_network(name)
    if name == "MA1"
        return moist_air_network_ma1()
    end
    if name == "MA2"
        return moist_air_network_ma2()
    end
    throw(ArgumentError("unknown moist air model $name"))
end

"""
    build_moist_air_basic_system(name; linear_solver=:dense)

입력 사인파 블록과 망 블록 "net"을 이은 시스템을 만든다.
"""
function build_moist_air_basic_system(name; linear_solver=:dense)
    system = BlockSystem()
    inputs = getproperty(MOIST_AIR_BASIC_INPUTS, Symbol(name))
    # 사례 파일과 같은 블록 순서 (입력 원천 먼저, 망 나중)로 만든다.
    for (k, (amplitude, bias, frequency_Hz, phase_rad)) in enumerate(inputs)
        add_block!(system, "u$k", SineWave(; amplitude, bias, frequency_Hz, phase_rad))
    end
    add_block!(system, "net", NetworkBlock(build_moist_air_basic_network(name); linear_solver))
    for k in eachindex(inputs)
        connect!(system, ("u$k", 1), ("net", k))
    end
    return system
end

"""
    moist_air_basic_record(name; simscape=true)

기록 CSV (benchmarks/data)의 시각과 출력 (행 = 출력, 열 = 시각)을 읽는다.
`simscape = true`이면 Simscape 기록, false이면 독립 기준해 기록이다.
"""
function moist_air_basic_record(name; simscape=true)
    prefix = simscape ? "simscape_moist_air_basic_" : "reference_moist_air_basic_"
    data = read_csv_numbers(joinpath(@__DIR__, "data", prefix * name * ".csv"))
    return (t=data[:, 1], outputs=permutedims(data[:, 2:end]))
end

# 작업 059e2 MA3 (MA2 + 센서 + Measurement Selector 둘)의 한계. 열은 DOPRI5, BDF, NDF 순이고
# 각 열은 rtol 1e-6, 1e-8, 1e-10의 한계다 (atol = 1e-3 rtol). 측정값의 4배를 유효 숫자 1개로 올린 값이다.
# 측정 (DOPRI5 / BDF / NDF, rtol 1e-6, 1e-8, 1e-10): 8.52e-4, 8.49e-6, 1.89e-7 / 6.11e-5, 1.61e-6, 3.32e-8 /
# 2.70e-4, 2.11e-6, 8.07e-8. MA2와 같다: 가장 큰 오차는 응결 유량 W다. 기준해와 Simscape 기록의 차이는 1.2e-8이다.
const MOIST_AIR_SENSORS_REFERENCE_LIMITS = ((4e-3, 4e-5, 8e-7), (3e-4, 7e-6, 2e-7), (2e-3, 9e-6, 4e-7))
# rtol 1e-10에서 Simscape ode15s 결과 (RelTol 1e-10, AbsTol 1e-13)와의 한계: 측정 최대 1.92e-7 (DOPRI5)의 4배를 올림했다.
const MOIST_AIR_SENSORS_SIMSCAPE_LIMIT = 8e-7

"""
    moist_air_network_ma3()

작업 059e2 MA3: MA2 망 뒤에 체적실 출구 절점 n2의 센서를 더한다. 출력 1~15:
MA2 출력 (W, F 9개, ṁ, V̇_std, ṁ_w), 습구 온도, 상대 습도, h·ρ·c_p·s (기준 온도 액체, 혼합), μ·ν·k·Pr.
"""
function moist_air_network_ma3()
    network = moist_air_network_ma2()
    add_component!(network, "wet_bulb_sensor", MoistureTraceGasSensorMA(; humidity_spec=:wet_bulb_temperature), "n2")
    add_component!(network, "humidity_sensor", MoistureTraceGasSensorMA(), "n2")
    thermodynamic_sensor = ThermodynamicPropertiesSensorMA(; enthalpy=true, density=true, specific_heat=true,
        entropy=true, enthalpy_reference=:reference_temperature_liquid)
    add_component!(network, "thermodynamic_sensor", thermodynamic_sensor, "n2")
    transport_sensor = TransportPropertiesSensorMA(; kinematic_viscosity=true, thermal_conductivity=true,
        prandtl_number=true)
    add_component!(network, "transport_sensor", transport_sensor, "n2")
    return network
end

"""
    build_moist_air_sensors_system(; linear_solver=:dense)

MA3 시스템: 입력 원천, 망, 체적실 F (망 출력 2~10)를 받는 Measurement Selector 둘
(`selector_a`: 상대 습도·질량 분율, `selector_b`: 습도비·몰분율).
"""
function build_moist_air_sensors_system(; linear_solver=:dense)
    system = BlockSystem()
    for (k, (amplitude, bias, frequency_Hz, phase_rad)) in enumerate(MOIST_AIR_BASIC_INPUTS.MA2)
        add_block!(system, "u$k", SineWave(; amplitude, bias, frequency_Hz, phase_rad))
    end
    add_block!(system, "net", NetworkBlock(moist_air_network_ma3(); linear_solver))
    add_block!(system, "selector_a", MeasurementSelectorMA())
    add_block!(system, "selector_b", MeasurementSelectorMA(; moisture_spec=:humidity_ratio, trace_gas_spec=:mole_fraction))
    connect!(system, ("u1", 1), ("net", 1))
    for k in 1:9
        connect!(system, ("net", k + 1), ("selector_a", k))
        connect!(system, ("net", k + 1), ("selector_b", k))
    end
    return system
end

"""
    moist_air_sensors_outputs(result)

MA3 기록과 같은 순서의 출력 행렬: 망 출력 15개, 선택기 a 5개, 선택기 b 5개.
"""
moist_air_sensors_outputs(result) =
    vcat(result.outputs["net"], result.outputs["selector_a"], result.outputs["selector_b"])

"""
    moist_air_basic_relative_error(outputs, reference)

출력마다 max|y − y_ref|/max|y_ref|를 구하고 그 최댓값을 반환한다.
기준이 늘 0인 출력 (체적실 F의 미량 기체와 물방울 자리, MA1의 응결 유량)은 절대 오차 max|y|를 쓴다.
"""
function moist_air_basic_relative_error(outputs, reference)
    worst = 0.0
    for row in axes(reference, 1)
        scale = maximum(abs, reference[row, :])
        if scale == 0
            worst = max(worst, maximum(abs, outputs[row, :]))
            continue
        end
        worst = max(worst, maximum(abs, outputs[row, :] .- reference[row, :]) / scale)
    end
    return worst
end

# 작업 059e3a MA4 (압력·유량 원천, 수분 분리기, 체적실 둘). 입력 (A, b, ν [Hz], φ [rad]):
# 압력 원천의 압력 차 [Pa], 유량 원천의 실제 조건 부피 유량 [m³/s].
const MOIST_AIR_SOURCES_INPUTS = ((2e3, 5e3, 0.5, 0.0), (2e-3, 0.0, 0.5, 0.3))
# 열은 DOPRI5, BDF, NDF 순이고 각 열은 rtol 1e-6, 1e-8, 1e-10의 한계다 (atol = 1e-3 rtol).
# 독립 기준해는 moist_air_basic_reference.m의 MA4 해 (ode89, RelTol 1e-13)다. 기준해와 Simscape 기록은 서로 1.6e-9 안에서 같다.
# 한계는 검수 에이전트 측정값 (2026-12-17)의 4배를 유효 숫자 1개로 올린 값이다.
# 최대 오차는 모두 분리기 W에서 난다. W는 두 체적실 압력 차 (약 100 Pa)의 함수라서 압력 오차가 크게 불어난다.
# rtol을 줄이면 함께 준다 (BDF rtol 1e-12에서 4.0e-9).
const MOIST_AIR_SOURCES_REFERENCE_LIMITS = (
    # DOPRI5 측정: 4.498e-3, 1.771e-5, 5.206e-7.
    (2e-2, 8e-5, 3e-6),
    # BDF 측정: 6.283e-4, 1.028e-5, 1.847e-7.
    (3e-3, 5e-5, 8e-7),
    # NDF 측정: 1.451e-3, 8.372e-6, 1.132e-7.
    (6e-3, 4e-5, 5e-7),
)
# Simscape 기록 (ode15s, RelTol 1e-10)과의 오차, rtol 1e-10. 측정: DOPRI5 5.214e-7, BDF 1.853e-7, NDF 1.128e-7.
const MOIST_AIR_SOURCES_SIMSCAPE_LIMIT = 3e-6

"""
    moist_air_network_ma4()

작업 059e3a MA4: 저장조 n0 (1e5 Pa, 300 K, RH 0.6) → 압력 원천 (입력 1, 등엔트로피) → n1 → 유동 저항
(1e4 Pa, 0.01 kg/s, 층류 비 0.1) → n2 → 체적실 1 (A n2, B n3, 0.1 m³) → 수분 분리기 (제거 비 0.5, 응결,
1e4 Pa, 0.01 kg/s, 층류 비 0.1) → n4 → 체적실 2 (A n4, B n5) → 유량 원천 (실제 조건 부피 유량, 입력 2, 등엔트로피)
→ n6 → 유량 센서 → n7 → 저장조 (1e5 Pa, 310 K, RH 0.3). n6에 압력·온도 센서. 포트 면적은 모두 1e-3 m²다.
출력 28개: 체적실 1 (W, F 9개), 분리기 (W, D), 체적실 2 (W, F 9개), 유량 센서 (ṁ, V̇ 실제, Φ, ṁ_w), n6 (p, T).
"""
function moist_air_network_ma4()
    area_m2 = 1e-3
    reservoir(p, T, RH) = ReservoirMA(; pressure_spec=:specified, reservoir_pressure_Pa=p, temperature_spec=:specified,
        reservoir_temperature_K=T, humidity_spec=:relative_humidity, humidity_value=RH, area_m2)
    chamber(p, T, RH) = ConstantVolumeChamberMA(; volume_m3=0.1, port_count=2, area_A_m2=area_m2, area_B_m2=area_m2,
        initial_pressure_Pa=p, initial_temperature_K=T, humidity_spec=:relative_humidity, initial_humidity=RH)
    network = PhysicalNetwork()
    add_component!(network, "properties", MoistAirPropertiesMA(), "n0")
    add_component!(network, "inlet", reservoir(1e5, 300.0, 0.6), "n0")
    add_component!(network, "pressure_source", PressureSourceMA(; area_A_m2=area_m2, area_B_m2=area_m2), "n0", "n1")
    resistance = FlowResistanceMA(; nominal_pressure_drop_Pa=1e4, nominal_mass_flow_kg_s=0.01, area_m2,
        laminar_fraction=0.1)
    add_component!(network, "resistance", resistance, "n1", "n2")
    add_component!(network, "chamber_1", chamber(1.05e5, 300.0, 0.5), "n2", "n3", "h1")
    separator = MoistureSeparatorMA(; fraction_vapor_removed=0.5, vapor_condensed=true, nominal_pressure_drop_Pa=1e4,
        nominal_mass_flow_kg_s=0.01, area_m2, laminar_fraction=0.1)
    add_component!(network, "separator", separator, "n3", "n4")
    add_component!(network, "chamber_2", chamber(1.05e5, 305.0, 0.4), "n4", "n5", "h2")
    flow_source = FlowRateSourceMA(; flow_type=:volumetric, volumetric_flow_conditions=:actual, area_A_m2=area_m2,
        area_B_m2=area_m2)
    add_component!(network, "flow_source", flow_source, "n5", "n6")
    sensor = FlowRateSensorMA(; volumetric_flow=true, energy_flow=true, vapor_flow=true)
    add_component!(network, "flow_sensor", sensor, "n6", "n7")
    add_component!(network, "outlet", reservoir(1e5, 310.0, 0.3), "n7")
    add_component!(network, "node_sensor", PressureTemperatureSensorMA(; temperature=true), "n6")
    return network
end

"""
    build_moist_air_sources_system(; linear_solver=:dense)

MA4 시스템: 입력 사인파 둘 (압력 차, 부피 유량)과 망 블록 "net".
"""
function build_moist_air_sources_system(; linear_solver=:dense)
    system = BlockSystem()
    for (k, (amplitude, bias, frequency_Hz, phase_rad)) in enumerate(MOIST_AIR_SOURCES_INPUTS)
        add_block!(system, "u$k", SineWave(; amplitude, bias, frequency_Hz, phase_rad))
    end
    add_block!(system, "net", NetworkBlock(moist_air_network_ma4(); linear_solver))
    for k in eachindex(MOIST_AIR_SOURCES_INPUTS)
        connect!(system, ("u$k", 1), ("net", k))
    end
    return system
end


# 작업 059e3b MA5 (체적실 습기 원천). 입력 (A, b, ν [Hz], φ [rad]): 습기 원천의 M [kg/s], 습기 온도 T [K].
const MOIST_AIR_MOISTURE_INPUTS = ((2e-4, 0.0, 0.5, 0.3), (10.0, 320.0, 0.25, 0.0))
# 열은 DOPRI5, BDF, NDF 순이고 각 열은 rtol 1e-6, 1e-8, 1e-10의 한계다 (atol = 1e-3 rtol).
# 독립 기준해는 moist_air_basic_reference.m의 MA5 해 (ode89, RelTol 1e-13)다. 기준해와 Simscape 기록은 서로 1.8e-10 안에서 같다.
# 한계는 검수 에이전트 측정값 (2026-12-17)의 4배를 유효 숫자 1개로 올린 값이다.
# DOPRI5의 최대 오차는 습기 원천 M이 0을 지나는 시각 (약 0.90 s, 엔탈피 온도가 바뀌는 꺾임) 근처의 체적실 2 상대 습도다.
# rtol을 줄이면 함께 준다 (rtol 1e-11에서 8.6e-9, 1e-12에서 7.1e-10).
const MOIST_AIR_MOISTURE_REFERENCE_LIMITS = (
    # DOPRI5 측정: 1.288e-5, 1.160e-6, 1.458e-7.
    (6e-5, 5e-6, 6e-7),
    # BDF 측정: 2.301e-5, 4.338e-7, 1.023e-8.
    (1e-4, 2e-6, 5e-8),
    # NDF 측정: 4.031e-5, 3.412e-7, 7.766e-9.
    (2e-4, 2e-6, 4e-8),
)
# Simscape 기록 (ode15s, RelTol 1e-10)과의 오차, rtol 1e-10. 측정: DOPRI5 1.457e-7, BDF 1.031e-8, NDF 7.938e-9.
const MOIST_AIR_MOISTURE_SIMSCAPE_LIMIT = 6e-7

"""
    moist_air_network_ma5()

작업 059e3b MA5: 물성의 T_atm = 305 K. 저장조 n0 (1e5 Pa, 300 K, RH 0.4) → 유동 저항 (1e4 Pa, 0.01 kg/s, 층류 비 0.1)
→ n1 → 체적실 1 (A n1, B n2, 0.1 m³, 상수 습기 원천: 수증기 1e-4 kg/s, 대기 온도) → n2 → 유동 저항 → n3
→ 체적실 2 (A n3, 0.1 m³, 입력 습기 원천 S 포트 s). s에 Moisture Source (입력, 액체에서 증발)와 Trace Gas Source (입력).
망 입력: (1) M, (2) T (습기 원천), (3) M, (4) T (미량 기체 원천). 출력 20개: 체적실 1 (W, F 9개), 체적실 2 (W, F 9개).
"""
function moist_air_network_ma5()
    area_m2 = 1e-3
    reservoir = ReservoirMA(; pressure_spec=:specified, reservoir_pressure_Pa=1e5, temperature_spec=:specified,
        reservoir_temperature_K=300.0, humidity_spec=:relative_humidity, humidity_value=0.4, area_m2)
    resistance = FlowResistanceMA(; nominal_pressure_drop_Pa=1e4, nominal_mass_flow_kg_s=0.01, area_m2,
        laminar_fraction=0.1)
    initial = (volume_m3=0.1, initial_pressure_Pa=1e5, initial_temperature_K=300.0, humidity_spec=:relative_humidity,
        initial_humidity=0.5)
    chamber_1 = ConstantVolumeChamberMA(; port_count=2, area_A_m2=area_m2, area_B_m2=area_m2, initial...,
        moisture_trace_gas_source=:constant, moisture_mass_flow_kg_s=1e-4, moisture_temperature_spec=:atmospheric)
    chamber_2 = ConstantVolumeChamberMA(; port_count=1, area_A_m2=area_m2, initial...,
        moisture_trace_gas_source=:controlled)
    network = PhysicalNetwork()
    add_component!(network, "properties", MoistAirPropertiesMA(; atmospheric_temperature_K=305.0), "n0")
    add_component!(network, "inlet", reservoir, "n0")
    add_component!(network, "resistance_1", resistance, "n0", "n1")
    add_component!(network, "chamber_1", chamber_1, "n1", "n2", "h1")
    add_component!(network, "resistance_2", resistance, "n2", "n3")
    add_component!(network, "chamber_2", chamber_2, "n3", "h2", "s")
    add_component!(network, "moisture_source", MoistureSourceMA(; vapor_from_liquid=true), "s")
    add_component!(network, "trace_gas_source", TraceGasSourceMA(), "s")
    return network
end

"""
    build_moist_air_moisture_system(; linear_solver=:dense)

MA5 시스템: 입력 사인파 둘 (M, T)과 망 블록 "net". 미량 기체 원천도 같은 두 입력을 받는다.
"""
function build_moist_air_moisture_system(; linear_solver=:dense)
    system = BlockSystem()
    for (k, (amplitude, bias, frequency_Hz, phase_rad)) in enumerate(MOIST_AIR_MOISTURE_INPUTS)
        add_block!(system, "u$k", SineWave(; amplitude, bias, frequency_Hz, phase_rad))
    end
    add_block!(system, "net", NetworkBlock(moist_air_network_ma5(); linear_solver))
    connect!(system, ("u1", 1), ("net", 1))
    connect!(system, ("u2", 1), ("net", 2))
    connect!(system, ("u1", 1), ("net", 3))
    connect!(system, ("u2", 1), ("net", 4))
    return system
end


# 작업 059f MA6 (관 둘)과 MA7 (기계 변환기 둘). 입력 (A, b, ν [Hz], φ [rad]).
# MA6: (1) 입구 저장조 압력 [Pa]. MA7: (1) 입구 압력 [Pa], (2) 습기 원천 M [kg/s], (3) 습기 온도 T [K], (4) 회전 각도 [rad].
const MOIST_AIR_PIPE_INPUTS = ((2e4, 101325.0, 0.25, 0.3),)
const MOIST_AIR_CONVERTER_INPUTS = ((3e4, 1.2e5, 0.5, 0.3), (1e-6, 1e-6, 0.5, 0.0), (0.0, 330.0, 0.5, 0.0),
    (1.0, -1.0, 0.25, 0.0))
# 한계: 측정값의 4배를 유효 숫자 1개로 올린 값. 이름 → 풀이기 (DOPRI5, BDF, NDF)마다 rtol 1e-6, 1e-8, 1e-10의 한계.
# 가장 큰 오차는 응결 유량 W (MA6 관 2, MA7 병진 변환기)다. W = (x_w − x_ws) ρ V/τ (τ = 1 ms)라서 x_w 오차가 1/τ배로 커진다.
# 다른 출력은 rtol 1e-10에서 1e-7 아래다.
# 측정 (2026-12-17): MA6 DOPRI5 8.6e-3, 5.7e-5, 8.5e-7; BDF 2.4e-4, 1.6e-5, 1.7e-7; NDF 1.8e-3, 1.7e-5, 1.6e-7.
# MA7 DOPRI5 2.7e-3, 2.7e-5, 4.1e-7; BDF 4.4e-5, 4.1e-6, 1.3e-7; NDF 7.1e-5, 2.8e-6, 6.9e-8.
const MOIST_AIR_PIPE_REFERENCE_LIMITS = Dict(
    "MA6" => ((4e-2, 3e-4, 4e-6), (1e-3, 7e-5, 7e-7), (8e-3, 7e-5, 7e-7)),
    "MA7" => ((2e-2, 2e-4, 2e-6), (2e-4, 2e-5, 6e-7), (3e-4, 2e-5, 3e-7)),
)
# Simscape 기록 (rtol 1e-10, 세 풀이기 중 가장 큰 차이)의 한계. 측정: MA6 8.5e-7 (DOPRI5), MA7 4.0e-7 (DOPRI5).
const MOIST_AIR_PIPE_SIMSCAPE_LIMITS = Dict("MA6" => 4e-6, "MA7" => 2e-6)

"""
    moist_air_network_ma6()

작업 059f MA6: 입력 압력 저장조 n0 (305 K, RH 0.8, 1e-3 m²) → Pipe 1 (5 m, 1e-3 m², D_h 0.0357 m, 벽 응결,
벽 h1 → 열 저항 0.05 K/W → 열 질량 2 kg·500 J/(kg·K), 285 K) → n1 → Pipe 2 (2 m, 상수 습기 원천 2e-5 kg/s, 대기 온도,
열 포트 h2는 비움) → n2 → 대기 저장조 (RH 0.5). 관의 시작 상태: 101325 Pa, 300 K, RH 0.6.
출력 20개: Pipe 1 (W, F 9개), Pipe 2 (W, F 9개).
"""
function moist_air_network_ma6()
    area_m2 = 1e-3
    initial = (initial_pressure_Pa=101325, initial_temperature_K=300.0, humidity_spec=:relative_humidity,
        initial_humidity=0.6)
    network = PhysicalNetwork()
    add_component!(network, "properties", MoistAirPropertiesMA(), "n0")
    inlet = ReservoirMA(; pressure_input=true, temperature_spec=:specified, reservoir_temperature_K=305.0,
        humidity_spec=:relative_humidity, humidity_value=0.8, area_m2)
    add_component!(network, "inlet", inlet, "n0")
    pipe_1 = PipeMA(; length_m=5, area_m2, hydraulic_diameter_m=0.0357, wall_condensation=true, initial...)
    add_component!(network, "pipe_1", pipe_1, "n0", "n1", "h1")
    add_component!(network, "thermal_resistance", ThermalResistance(; resistance_K_W=0.05), "h1", "hm")
    thermal_mass = ThermalMass(; mass_kg=2, specific_heat_J_kg_K=500, initial_temperature_K=285)
    add_component!(network, "thermal_mass", thermal_mass, "hm")
    pipe_2 = PipeMA(; length_m=2, area_m2, hydraulic_diameter_m=0.0357, moisture_trace_gas_source=:constant,
        moisture_mass_flow_kg_s=2e-5, moisture_temperature_spec=:atmospheric, initial...)
    add_component!(network, "pipe_2", pipe_2, "n1", "n2", "h2")
    outlet = ReservoirMA(; humidity_spec=:relative_humidity, humidity_value=0.5, area_m2)
    add_component!(network, "outlet", outlet, "n2")
    return network
end

"""
    moist_air_network_ma7()

작업 059f MA7: 입력 압력 저장조 n0 (310 K, RH 0.5, 1e-4 m²) → 유동 저항 (1e4 Pa, 1e-3 kg/s, 층류 비 0.1) → n1
= 병진 변환기 (접면 1e-3 m², V_dead 2e-5 m³, x0 0.01 m, 1.2e5 Pa, 300 K, RH 0.5, 입력 습기 원천 S 포트 s;
R = m1: 질량 1 kg, 스프링 2e4 N/m, 감쇠기 20 N·s/m; 벽 h1 → 열 저항 2 K/W → 열 질량 0.2 kg·500, 300 K)
→ 유동 저항 → n2 = 회전 변환기 (음 방향, 각도 입력, D 2e-5 m³/rad, V_dead 5e-5 m³, 지정 환경 압력 1.5e5 Pa,
1.2e5 Pa, 310 K, RH 0.4, 상수 습기 원천 5e-7 kg/s, 대기 온도, 단열; 축: 관성 1e-3, 감쇠기 0.02).
s에 Moisture Source (입력 M, T, 수증기). 출력 20개: 병진 변환기 (W, F), 회전 변환기 (W, F).
"""
function moist_air_network_ma7()
    area_m2 = 1e-4
    network = PhysicalNetwork()
    add_component!(network, "properties", MoistAirPropertiesMA(), "n0")
    inlet = ReservoirMA(; pressure_input=true, temperature_spec=:specified, reservoir_temperature_K=310.0,
        humidity_spec=:relative_humidity, humidity_value=0.5, area_m2)
    add_component!(network, "inlet", inlet, "n0")
    resistance = FlowResistanceMA(; nominal_pressure_drop_Pa=1e4, nominal_mass_flow_kg_s=1e-3, area_m2,
        laminar_fraction=0.1)
    add_component!(network, "resistance_1", resistance, "n0", "n1")
    translational = TranslationalMechanicalConverterMA(; interface_area_m2=1e-3, dead_volume_m3=2e-5,
        area_A_m2=area_m2, initial_displacement_m=0.01, initial_pressure_Pa=1.2e5, initial_temperature_K=300,
        humidity_spec=:relative_humidity, initial_humidity=0.5, moisture_trace_gas_source=:controlled)
    add_component!(network, "translational", translational, "n1", "m1", "ground", "h1", "s")
    add_component!(network, "moisture_source", MoistureSourceMA(), "s")
    add_component!(network, "mass", Mass(; mass_kg=1), "m1")
    add_component!(network, "spring", TranslationalSpring(; stiffness_N_m=2e4), "m1", "ground")
    add_component!(network, "damper", TranslationalDamper(; damping_N_s_m=20), "m1", "ground")
    add_component!(network, "thermal_resistance", ThermalResistance(; resistance_K_W=2), "h1", "hm")
    thermal_mass = ThermalMass(; mass_kg=0.2, specific_heat_J_kg_K=500, initial_temperature_K=300)
    add_component!(network, "thermal_mass", thermal_mass, "hm")
    add_component!(network, "resistance_2", resistance, "n1", "n2")
    rotational = RotationalMechanicalConverterMA(; volume_displacement_m3_rad=2e-5, dead_volume_m3=5e-5,
        area_A_m2=area_m2, orientation=:negative, rotation_spec=:input_signal, environment_spec=:specified,
        environment_pressure_Pa=1.5e5, initial_pressure_Pa=1.2e5, initial_temperature_K=310,
        humidity_spec=:relative_humidity, initial_humidity=0.4, moisture_trace_gas_source=:constant,
        moisture_mass_flow_kg_s=5e-7, moisture_temperature_spec=:atmospheric)
    add_component!(network, "rotational", rotational, "n2", "sh", "ground", "h2")
    add_component!(network, "inertia", Inertia(; inertia_kg_m2=1e-3), "sh")
    add_component!(network, "rotational_damper", RotationalDamper(; damping_N_m_s_rad=0.02), "sh", "ground")
    return network
end

"""
    build_moist_air_pipe_system(name; linear_solver=:dense)

MA6 또는 MA7 시스템: 입력 사인파 (`MOIST_AIR_PIPE_INPUTS` 또는 `MOIST_AIR_CONVERTER_INPUTS`)와 망 블록 "net".
입력 k는 망 입력 k에 잇는다.
"""
function build_moist_air_pipe_system(name; linear_solver=:dense)
    if name == "MA6"
        inputs = MOIST_AIR_PIPE_INPUTS
        network = moist_air_network_ma6()
    elseif name == "MA7"
        inputs = MOIST_AIR_CONVERTER_INPUTS
        network = moist_air_network_ma7()
    else
        throw(ArgumentError("unknown moist air pipe model $name"))
    end
    # 블록 순서는 사례 파일과 같다 (입력 사인파, 다음에 망).
    system = BlockSystem()
    for (k, (amplitude, bias, frequency_Hz, phase_rad)) in enumerate(inputs)
        add_block!(system, "u$k", SineWave(; amplitude, bias, frequency_Hz, phase_rad))
    end
    add_block!(system, "net", NetworkBlock(network; linear_solver))
    for k in eachindex(inputs)
        connect!(system, ("u$k", 1), ("net", k))
    end
    return system
end

end
