# 2상 유체 기본 망 시험 모델의 시스템과 비교 기준을 제공한다.
module TwoPhaseBasicFixtures

using NuriNetwork
using NuriSystem: BlockSystem, SineWave, add_block!, connect!

export TWO_PHASE_BASIC_MODELS, TWO_PHASE_BASIC_STEPS, TWO_PHASE_BASIC_END_S, TWO_PHASE_BASIC_INPUTS,
    TWO_PHASE_BASIC_REFERENCE_LIMITS, TWO_PHASE_BASIC_SIMSCAPE_LIMITS, TWO_PHASE_P1_RESERVOIRS, TWO_PHASE_P1_CHAMBERS,
    build_two_phase_basic_network, build_two_phase_basic_system, two_phase_network_p1, two_phase_basic_record,
    TWO_PHASE_P2_RESERVOIRS, two_phase_network_p2, add_two_phase_property_sensors!, TWO_PHASE_SENSORS_REFERENCE_LIMITS,
    TWO_PHASE_SENSORS_SIMSCAPE_LIMIT, TWO_PHASE_SOURCES_REFERENCE_LIMITS, TWO_PHASE_SOURCES_SIMSCAPE_LIMITS,
    TWO_PHASE_P3_BRANCHES, two_phase_network_p3, TWO_PHASE_PIPE_REFERENCE_LIMITS, TWO_PHASE_PIPE_SIMSCAPE_LIMITS,
    two_phase_basic_relative_error

const TWO_PHASE_BASIC_MODELS = ("TP1", "TP2")
const TWO_PHASE_BASIC_STEPS = 200
const TWO_PHASE_BASIC_END_S = (TP1=4.0, TP2=4.0, TP3=4.0, TP4=4.0, TP5=4.0, TP6=4.0, TP7=4.0)

# 입력 u(t) = A sin(2πνt + φ) + b의 (A, b, ν [Hz], φ [rad]). 망 입력 순서와 같다.
# TP1: 조임 면적 [m²]. TP2: 온도 원천 [K]. TP4: 압력 차 [Pa], 온도 원천 [K], 부피 유량 [m³/s].
# TP5: 온도 원천 [K], 질량 유량 [kg/s]. TP6: 압력 차 [Pa], 온도 원천 [K]. TP7: 압력 차 [Pa], 각도 [rad].
const TWO_PHASE_BASIC_INPUTS = (
    TP1=((1.5e-7, 3e-7, 0.5, 0.3),),
    TP2=((40.0, 340.0, 0.25, 0.0),),
    TP3=((40.0, 340.0, 0.25, 0.0),),
    TP4=((5e4, 2.5e5, 0.5, 0.0), (30.0, 470.0, 0.25, 0.0), (1e-3, 2e-3, 0.5, 0.5)),
    TP5=((30.0, 395.0, 0.25, 0.0), (0.003, 0.001, 0.5, 0.3)),
    TP6=((3e4, 1e4, 0.5, 0.0), (20.0, 420.0, 0.25, 0.0)),
    TP7=((5e4, 0.0, 0.5, 0.3), (1.0, -1.0, 0.25, 0.0)),
)

# 열은 DOPRI5, BDF, NDF 순이다. 각 열은 rtol 1e-6, 1e-8, 1e-10의 한계다 (atol = 1e-3 rtol).
# 독립 기준해는 two_phase_basic_reference.m의 ode89 해다 (RelTol 1e-13).
# 한계는 검수 에이전트 측정값의 4배를 유효 숫자 1개로 올린 값이다.
const TWO_PHASE_BASIC_REFERENCE_LIMITS = (
    # TP1 측정 (2026-12-17, DOPRI5 / BDF / NDF, rtol 1e-6, 1e-8, 1e-10):
    # 2.00e-4, 1.09e-6, 2.78e-8 / 7.87e-6, 7.35e-8, 1.91e-9 / 7.52e-6, 6.85e-8, 1.61e-9.
    # 기준해와 Simscape 기록의 차이는 1.1e-9이다.
    TP1=((8e-4, 5e-6, 2e-7), (4e-5, 3e-7, 8e-9), (4e-5, 3e-7, 7e-9)),
    # TP2 측정: 1.98e-5, 2.88e-6, 6.58e-8 / 8.69e-6, 1.46e-7, 3.33e-9 / 9.80e-6, 1.56e-7, 3.05e-9.
    # 기준해와 Simscape 기록의 차이는 7.6e-10이다.
    TP2=((8e-5, 2e-5, 3e-7), (4e-5, 6e-7, 2e-8), (4e-5, 7e-7, 2e-8)),
)
# rtol 1e-10에서 simscape_two_phase_basic.m의 ode15s 결과 (RelTol 1e-10, AbsTol 1e-13)와 비교하는 한계다.
# TP1: 측정 최대 2.73e-8 (DOPRI5)의 4배를 올림했다. TP2: 측정 최대 6.60e-8 (DOPRI5)의 4배를 올림했다.
const TWO_PHASE_BASIC_SIMSCAPE_LIMITS = (TP1=2e-7, TP2=3e-7)

# 작업 059g2 TP3 (TP2 + 절점 n2의 물성 센서)의 한계. 열은 DOPRI5, BDF, NDF 순이고 각 열은 rtol 1e-6, 1e-8, 1e-10이다.
# 기준은 two_phase_basic_reference.m의 TP2 해 (ode89, RelTol 1e-13)의 절점 값에서 따로 계산한 센서 값이다.
# 측정 (2026-12-17, DOPRI5 / BDF / NDF): 2.48e-5, 2.88e-6, 6.58e-8 / 9.13e-6, 2.37e-7, 4.80e-9 / 9.95e-6, 2.38e-7, 4.91e-9.
# 한계는 측정값의 4배를 유효 숫자 1개로 올린 값이다. 기준해와 Simscape 기록의 차이는 9.8e-10이다.
const TWO_PHASE_SENSORS_REFERENCE_LIMITS = ((1e-4, 2e-5, 3e-7), (4e-5, 1e-6, 2e-8), (4e-5, 1e-6, 2e-8))
# rtol 1e-10에서 Simscape 기록 (ode15s, RelTol 1e-10)과 비교하는 한계다. 측정 최대 6.60e-8 (DOPRI5)의 4배를 올림했다.
const TWO_PHASE_SENSORS_SIMSCAPE_LIMIT = 3e-7

# 작업 059g3 TP4, TP5 (원천)의 한계. 열은 DOPRI5, BDF, NDF 순이고 각 열은 rtol 1e-6, 1e-8, 1e-10이다.
# 기준은 two_phase_basic_reference.m의 ode89 해 (RelTol 1e-13)다. 기준해와 Simscape 기록의 차이: TP4 7.0e-10, TP5 5.1e-10.
# 한계는 측정값의 4배를 유효 숫자 1개로 올린 값이다.
const TWO_PHASE_SOURCES_REFERENCE_LIMITS = (
    # TP4 측정 (2026-12-17, DOPRI5 / BDF / NDF): 1.68e-4, 2.55e-6, 1.60e-8 / 1.24e-4, 1.82e-6, 5.38e-8 /
    # 9.23e-5, 2.60e-6, 5.06e-8.
    TP4=((7e-4, 2e-5, 7e-8), (5e-4, 8e-6, 3e-7), (4e-4, 2e-5, 3e-7)),
    # TP5 측정: 6.05e-5, 2.27e-6, 1.57e-8 / 3.65e-6, 6.00e-8, 2.28e-9 / 4.58e-6, 7.86e-8, 2.32e-9.
    TP5=((3e-4, 1e-5, 7e-8), (2e-5, 3e-7, 1e-8), (2e-5, 4e-7, 1e-8)),
)
# rtol 1e-10에서 Simscape 기록 (ode15s, RelTol 1e-10)과 비교하는 한계다.
# TP4: 측정 최대 5.39e-8 (BDF)의 4배를 올림했다. TP5: 측정 최대 1.58e-8 (DOPRI5)의 4배를 올림했다.
const TWO_PHASE_SOURCES_SIMSCAPE_LIMITS = (TP4=3e-7, TP5=7e-8)

# 작업 059h TP6, TP7 (관과 기계 변환기)의 한계. 열은 DOPRI5, BDF, NDF 순이고 각 열은 rtol 1e-6, 1e-8, 1e-10이다.
# 기준은 two_phase_basic_reference.m의 ode89 해 (RelTol 1e-13)다. 기준해와 Simscape 기록의 차이: TP6 1.6e-8, TP7 6.5e-8.
# 한계는 측정값의 4배를 유효 숫자 하나로 올림했다.
const TWO_PHASE_PIPE_REFERENCE_LIMITS = (
    # TP6 측정 (2026-12-17, DOPRI5 / BDF / NDF): 1.74e-4, 1.17e-6, 6.19e-8 / 1.69e-5, 9.48e-7, 1.96e-8 /
    # 3.92e-5, 1.17e-6, 1.93e-8.
    TP6=((7e-4, 5e-6, 3e-7), (7e-5, 4e-6, 8e-8), (2e-4, 5e-6, 8e-8)),
    # TP7 측정: 6.79e-5, 3.34e-7, 1.12e-7 / 8.88e-5, 2.27e-6, 5.61e-8 / 9.44e-5, 2.81e-6, 5.66e-8.
    TP7=((3e-4, 2e-6, 5e-7), (4e-4, 1e-5, 3e-7), (4e-4, 2e-5, 3e-7)),
)
# rtol 1e-10에서 Simscape 기록과의 차이 한계. TP6: 측정 최대 6.16e-8 (DOPRI5)의 4배를 올림했다.
# TP7: 측정 최대 6.53e-8 (DOPRI5)의 4배를 올림했다.
const TWO_PHASE_PIPE_SIMSCAPE_LIMITS = (TP6=3e-7, TP7=3e-7)

# 머리 줄 하나가 있는 쉼표 구분 CSV의 숫자를 행렬 (행 = 파일 행)로 읽는다.
function read_csv_numbers(path)
    rows = readlines(path)[2:end]
    values = [parse.(Float64, split(row, ',')) for row in rows if !isempty(row)]
    return permutedims(reduce(hcat, values))
end

# TP1: 끓음 (flash). 과냉 액체 저장조 (2 MPa, 480 K) → 가변 국부 조임 → 2포트 체적실 (1.3e5 Pa, 건도 0.2, 열 저항과 열 질량)
# → 유동 저항 (K₂) → 유량 센서 → 대기 저장조. 체적실 B 절점에 막음, 대기 절점과 입구 절점 사이에 무한 저항.
# 체적실은 건도 0.17~0.2의 혼합물에 머문다.
function two_phase_network_tp1()
    network = PhysicalNetwork()
    add_component!(network, "properties", TwoPhaseFluidProperties2P(), "n0")
    inlet = Reservoir2P(; pressure_spec=:specified, reservoir_pressure_Pa=2e6, energy_spec=:temperature,
        reservoir_temperature_K=480.0, area_m2=1e-3)
    add_component!(network, "inlet", inlet, "n0")
    add_component!(network, "restriction", LocalRestriction2P(; maximum_area_m2=1e-6, area_m2=1e-3), "n0", "n1")
    chamber = ConstantVolumeChamber2P(; volume_m3=1e-3, port_count=2, area_A_m2=1e-3, area_B_m2=1e-3,
        energy_spec=:quality, initial_pressure_Pa=1.3e5, initial_quality=0.2, time_constant_s=0.1)
    add_component!(network, "chamber", chamber, "n1", "n2", "h")
    resistance = FlowResistance2P(; nominal_pressure_drop_Pa=5e4, nominal_mass_flow_kg_s=0.01, area_m2=1e-3)
    add_component!(network, "resistance", resistance, "n2", "n3")
    add_component!(network, "flow_sensor", FlowRateSensor2P(; volumetric_flow=true), "n3", "n4")
    add_component!(network, "outlet", Reservoir2P(; area_m2=1e-3), "n4")
    add_component!(network, "thermal_resistance", ThermalResistance(; resistance_K_W=0.5), "h", "hm")
    thermal_mass = ThermalMass(; mass_kg=0.5, specific_heat_J_kg_K=500, initial_temperature_K=390)
    add_component!(network, "thermal_mass", thermal_mass, "hm")
    sensor = PressureInternalEnergySensor2P(; temperature=true, internal_energy=true)
    add_component!(network, "sensor", sensor, "n1")
    difference = PressureInternalEnergySensor2P(; reference=:difference, temperature=true, internal_energy=true)
    add_component!(network, "difference_sensor", difference, "n0", "n2")
    add_component!(network, "gauge_sensor", PressureInternalEnergySensor2P(; pressure_spec=:gauge), "n0")
    add_component!(network, "cap", Cap2P(), "n2")
    add_component!(network, "infinite_resistance", InfiniteFlowResistance2P(), "n4", "n0")
    return network
end

# TP2: 응축. 과열 증기 저장조 (3e5 Pa, 과열 20 K) → 고정 국부 조임 → 3포트 체적실 (2.5e5 Pa, 425 K, 열 저항과 온도 원천)
# B → 유동 저항 (v_nom 0.7 m³/kg) → 유량 센서 → 대기 저장조 (엔탈피 2.0e6 J/kg).
# C → 유동 저항 (K₂) → 저장조 (1.5e5 Pa, 기공률 0.95). C 경로의 흐름은 뒤집힌다.
function two_phase_network_tp2()
    network = PhysicalNetwork()
    add_component!(network, "properties", TwoPhaseFluidProperties2P(), "n0")
    inlet = Reservoir2P(; pressure_spec=:specified, reservoir_pressure_Pa=3e5, energy_spec=:superheating,
        reservoir_superheating_K=20.0, area_m2=1e-3)
    add_component!(network, "inlet", inlet, "n0")
    restriction = LocalRestriction2P(; restriction_type=:fixed, restriction_area_m2=2e-5, area_m2=1e-3)
    add_component!(network, "restriction", restriction, "n0", "n1")
    chamber = ConstantVolumeChamber2P(; volume_m3=2e-3, port_count=3, area_A_m2=1e-3, area_B_m2=1e-3, area_C_m2=1e-3,
        energy_spec=:temperature, initial_pressure_Pa=2.5e5, initial_temperature_K=425.0, time_constant_s=0.05)
    add_component!(network, "chamber", chamber, "n1", "n2", "n5", "h")
    add_component!(network, "thermal_resistance", ThermalResistance(; resistance_K_W=0.005), "h", "s")
    add_component!(network, "temperature_source", ControlledTemperatureSource(), "ground", "s")
    resistance_b = FlowResistance2P(; nominal_pressure_drop_Pa=2e4, nominal_mass_flow_kg_s=0.005,
        nominal_specific_volume_m3_kg=0.7, area_m2=1e-3)
    add_component!(network, "resistance_b", resistance_b, "n2", "n3")
    add_component!(network, "flow_sensor", FlowRateSensor2P(; volumetric_flow=true), "n3", "n4")
    outlet = Reservoir2P(; energy_spec=:enthalpy, reservoir_enthalpy_J_kg=2.0e6, area_m2=1e-3)
    add_component!(network, "outlet", outlet, "n4")
    resistance_c = FlowResistance2P(; nominal_pressure_drop_Pa=5e4, nominal_mass_flow_kg_s=0.002, area_m2=1e-3)
    add_component!(network, "resistance_c", resistance_c, "n5", "n6")
    outlet_c = Reservoir2P(; pressure_spec=:specified, reservoir_pressure_Pa=1.5e5, energy_spec=:void_fraction,
        reservoir_void_fraction=0.95, area_m2=1e-3)
    add_component!(network, "outlet_c", outlet_c, "n6")
    sensor = PressureInternalEnergySensor2P(; temperature=true, internal_energy=true)
    add_component!(network, "sensor", sensor, "n2")
    add_component!(network, "gauge_sensor", PressureInternalEnergySensor2P(; pressure_spec=:gauge), "n1")
    return network
end

# TP4 (059g3 끓이개): 액체 저장조 (1e5 Pa, 300 K) → 압력 원천 (입력 Δp, 등엔트로피, S_B 2e-3 m²) → 유동 저항 (K₂)
# → 2포트 체적실 (5e-3 m³, 3e5 Pa, 건도 0.3, 열 저항과 온도 원천) → 부피 유량 원천 (입력 V, 등엔트로피) → 유량 센서
# → 대기 저장조 (300 K). 출력: ṁ, Φ, 절점 n3 (p, T, u), 펌프 출구 절점 n1 (p, T, u).
function two_phase_network_tp4()
    network = PhysicalNetwork()
    add_component!(network, "properties", TwoPhaseFluidProperties2P(), "n0")
    inlet = Reservoir2P(; pressure_spec=:specified, reservoir_pressure_Pa=1e5, energy_spec=:temperature,
        reservoir_temperature_K=300.0, area_m2=1e-3)
    add_component!(network, "inlet", inlet, "n0")
    add_component!(network, "pump", PressureSource2P(; area_A_m2=1e-3, area_B_m2=2e-3), "n0", "n1")
    resistance = FlowResistance2P(; nominal_pressure_drop_Pa=1e5, nominal_mass_flow_kg_s=0.005, area_m2=1e-3)
    add_component!(network, "resistance", resistance, "n1", "n2")
    chamber = ConstantVolumeChamber2P(; volume_m3=5e-3, port_count=2, area_A_m2=1e-3, area_B_m2=1e-3,
        energy_spec=:quality, initial_pressure_Pa=3e5, initial_quality=0.3, time_constant_s=0.1)
    add_component!(network, "chamber", chamber, "n2", "n3", "h")
    add_component!(network, "thermal_resistance", ThermalResistance(; resistance_K_W=0.01), "h", "s")
    add_component!(network, "temperature_source", ControlledTemperatureSource(), "ground", "s")
    flow_source = FlowRateSource2P(; flow_type=:volumetric, area_A_m2=1e-3, area_B_m2=1e-3)
    add_component!(network, "flow_source", flow_source, "n3", "n4")
    add_component!(network, "flow_sensor", FlowRateSensor2P(), "n4", "n5")
    outlet = Reservoir2P(; energy_spec=:temperature, reservoir_temperature_K=300.0, area_m2=1e-3)
    add_component!(network, "outlet", outlet, "n5")
    sensor = PressureInternalEnergySensor2P(; temperature=true, internal_energy=true)
    add_component!(network, "sensor", sensor, "n3")
    pump_sensor = PressureInternalEnergySensor2P(; temperature=true, internal_energy=true)
    add_component!(network, "pump_sensor", pump_sensor, "n1")
    return network
end

# TP5 (059g3 응축과 흐름 뒤집힘): 증기 저장조 (2e5 Pa, 과열 20 K) → 압력 원천 (상수 5e4 Pa, 일률 없음) → 유동 저항 (K₂)
# → 3포트 체적실 (2e-3 m³, 2.5e5 Pa, 420 K, 열 저항과 온도 원천).
# B → 질량 유량 원천 (입력 ṁ, 등엔트로피, S_B 5e-4 m², 흐름이 뒤집힘) → 유량 센서 → 저장조 (2e5 Pa, 건도 0.5).
# C → 부피 유량 원천 (A n5, B n6, 상수 −2e-4 m³/s, 일률 없음) → 저장조 (1.5e5 Pa, 350 K). 체적실 유체를 뺀다.
# 출력: ṁ, Φ, 절점 n3 (p, T, u), 절점 n6 (p, T, u).
function two_phase_network_tp5()
    network = PhysicalNetwork()
    add_component!(network, "properties", TwoPhaseFluidProperties2P(), "n0")
    inlet = Reservoir2P(; pressure_spec=:specified, reservoir_pressure_Pa=2e5, energy_spec=:superheating,
        reservoir_superheating_K=20.0, area_m2=1e-3)
    add_component!(network, "inlet", inlet, "n0")
    pressure_source = PressureSource2P(; source_type=:constant, pressure_differential_Pa=5e4, power_spec=:none,
        area_A_m2=1e-3, area_B_m2=1e-3)
    add_component!(network, "pressure_source", pressure_source, "n0", "n1")
    resistance = FlowResistance2P(; nominal_pressure_drop_Pa=5e4, nominal_mass_flow_kg_s=0.003, area_m2=1e-3)
    add_component!(network, "resistance", resistance, "n1", "n2")
    chamber = ConstantVolumeChamber2P(; volume_m3=2e-3, port_count=3, area_A_m2=1e-3, area_B_m2=1e-3, area_C_m2=1e-3,
        energy_spec=:temperature, initial_pressure_Pa=2.5e5, initial_temperature_K=420.0, time_constant_s=0.1)
    add_component!(network, "chamber", chamber, "n2", "n3", "n6", "h")
    add_component!(network, "thermal_resistance", ThermalResistance(; resistance_K_W=0.02), "h", "s")
    add_component!(network, "temperature_source", ControlledTemperatureSource(), "ground", "s")
    flow_source = FlowRateSource2P(; area_A_m2=1e-3, area_B_m2=5e-4)
    add_component!(network, "flow_source", flow_source, "n3", "n4")
    add_component!(network, "flow_sensor", FlowRateSensor2P(), "n4", "n7")
    outlet = Reservoir2P(; pressure_spec=:specified, reservoir_pressure_Pa=2e5, energy_spec=:quality,
        reservoir_quality=0.5, area_m2=1e-3)
    add_component!(network, "outlet", outlet, "n7")
    vent = FlowRateSource2P(; source_type=:constant, flow_type=:volumetric, volumetric_flow_m3_s=-2e-4,
        power_spec=:none, area_A_m2=1e-3, area_B_m2=1e-3)
    add_component!(network, "vent", vent, "n5", "n6")
    vent_outlet = Reservoir2P(; pressure_spec=:specified, reservoir_pressure_Pa=1.5e5, energy_spec=:temperature,
        reservoir_temperature_K=350.0, area_m2=1e-3)
    add_component!(network, "vent_outlet", vent_outlet, "n5")
    sensor = PressureInternalEnergySensor2P(; temperature=true, internal_energy=true)
    add_component!(network, "sensor", sensor, "n3")
    vent_sensor = PressureInternalEnergySensor2P(; temperature=true, internal_energy=true)
    add_component!(network, "vent_sensor", vent_sensor, "n6")
    return network
end

# P3 가지 (059g3 정적 확인): (저장조 a, 원천, 저항 (Δp_nom [Pa], ṁ_nom [kg/s]) 또는 nothing, 저장조 b).
# 저장조는 (압력 [Pa], 에너지 지정, 생성자 키워드, 값)이다. two_phase_basic_models.m의 P3와 같은 순서다.
const TWO_PHASE_P3_BRANCHES = (
    ((1e5, :temperature, :reservoir_temperature_K, 300.0),
        PressureSource2P(; source_type=:constant, pressure_differential_Pa=2e5, area_A_m2=1e-3, area_B_m2=2e-3),
        (1e5, 0.005), (2e5, :temperature, :reservoir_temperature_K, 300.0)),
    ((2e5, :quality, :reservoir_quality, 0.5),
        PressureSource2P(; source_type=:constant, pressure_differential_Pa=5e4, area_A_m2=1e-3, area_B_m2=1e-3),
        (1e5, 0.005), (4e5, :temperature, :reservoir_temperature_K, 350.0)),
    ((1.5e5, :superheating, :reservoir_superheating_K, 30.0),
        PressureSource2P(; source_type=:constant, pressure_differential_Pa=1e5, power_spec=:none, area_A_m2=1e-3,
            area_B_m2=1e-3),
        (5e4, 0.003), (2e5, :superheating, :reservoir_superheating_K, 10.0)),
    ((2e5, :superheating, :reservoir_superheating_K, 20.0),
        FlowRateSource2P(; source_type=:constant, mass_flow_kg_s=0.01, area_A_m2=1e-3, area_B_m2=5e-4),
        nothing, (5e5, :superheating, :reservoir_superheating_K, 10.0)),
    ((3e5, :quality, :reservoir_quality, 0.3),
        FlowRateSource2P(; source_type=:constant, mass_flow_kg_s=-0.005, area_A_m2=1e-3, area_B_m2=1e-3),
        nothing, (1e5, :quality, :reservoir_quality, 0.8)),
    ((1e5, :temperature, :reservoir_temperature_K, 300.0),
        FlowRateSource2P(; source_type=:constant, flow_type=:volumetric, volumetric_flow_m3_s=1e-5, area_A_m2=1e-3,
            area_B_m2=1e-3),
        nothing, (3e5, :temperature, :reservoir_temperature_K, 320.0)),
    ((2e5, :quality, :reservoir_quality, 0.4),
        FlowRateSource2P(; source_type=:constant, flow_type=:volumetric, volumetric_flow_m3_s=-2e-3, area_A_m2=1e-3,
            area_B_m2=1e-3),
        nothing, (1.5e5, :quality, :reservoir_quality, 0.6)),
    ((3e5, :quality, :reservoir_quality, 0.7),
        FlowRateSource2P(; source_type=:constant, flow_type=:volumetric, volumetric_flow_m3_s=2e-3, power_spec=:none,
            area_A_m2=1e-3, area_B_m2=1e-3),
        nothing, (2e5, :quality, :reservoir_quality, 0.2)),
    ((1e5, :temperature, :reservoir_temperature_K, 350.0),
        FlowRateSource2P(; source_type=:constant, mass_flow_kg_s=0.02, power_spec=:none, area_A_m2=1e-3,
            area_B_m2=1e-3),
        nothing, (4e5, :temperature, :reservoir_temperature_K, 300.0)),
)

# 지정 압력 저장조 하나를 만든다. reservoir = (압력 [Pa], 에너지 지정, 생성자 키워드, 값).
function specified_two_phase_reservoir(reservoir)
    pressure, spec, keyword, value = reservoir
    return Reservoir2P(; pressure_spec=:specified, reservoir_pressure_Pa=pressure, energy_spec=spec, area_m2=1e-3,
        (keyword => value,)...)
end

"""
    two_phase_network_p3()

P3 (059g3 정적 확인): 원천 가지 9개. 가지 k는 저장조 a_k → 유량 센서 (ṁ, Φ) → 원천 → (압력 원천이면 유동 저항 →) 저장조다.
가지끼리는 무한 저항으로 이어 물성 블록 하나를 같이 쓴다. 출력은 가지마다 (ṁ, Φ)다.
"""
function two_phase_network_p3()
    network = PhysicalNetwork()
    add_component!(network, "properties", TwoPhaseFluidProperties2P(), "a1")
    for (k, (reservoir_a, source, resistance, reservoir_b)) in enumerate(TWO_PHASE_P3_BRANCHES)
        add_component!(network, "reservoir_a$k", specified_two_phase_reservoir(reservoir_a), "a$k")
        add_component!(network, "flow_sensor_$k", FlowRateSensor2P(), "a$k", "s$k")
        add_component!(network, "source_$k", source, "s$k", "b$k")
        if resistance === nothing
            add_component!(network, "reservoir_b$k", specified_two_phase_reservoir(reservoir_b), "b$k")
        else
            nominal_pressure_drop_Pa, nominal_mass_flow_kg_s = resistance
            flow_resistance = FlowResistance2P(; nominal_pressure_drop_Pa, nominal_mass_flow_kg_s, area_m2=1e-3)
            add_component!(network, "resistance_$k", flow_resistance, "b$k", "c$k")
            add_component!(network, "reservoir_b$k", specified_two_phase_reservoir(reservoir_b), "c$k")
        end
        if k > 1
            add_component!(network, "branch_link_$k", InfiniteFlowResistance2P(), "a$(k - 1)", "a$k")
        end
    end
    return network
end

# TP6 (059h 관 둘): 저장조 (2e5 Pa, 건도 0.6) → 압력 원천 (입력 Δp, 일률 없음) → 유량 센서 → 관 1 (3 m, 벽 → 열 저항
# → 온도 원천) → 관 2 (2 m, 관성, 열 포트 비움) → 저장조 (2e5 Pa, 건도 0.3). 흐름이 뒤집힌다.
# 출력: ṁ, Φ, 절점 n3 (관 사이) (p, T, u), 절점 n2 (관 1 입구) (p, T, u).
function two_phase_network_tp6()
    area_m2 = 3e-4
    network = PhysicalNetwork()
    add_component!(network, "properties", TwoPhaseFluidProperties2P(), "n0")
    inlet = Reservoir2P(; pressure_spec=:specified, reservoir_pressure_Pa=2e5, energy_spec=:quality,
        reservoir_quality=0.6, area_m2)
    add_component!(network, "inlet", inlet, "n0")
    source = PressureSource2P(; power_spec=:none, area_A_m2=area_m2, area_B_m2=area_m2)
    add_component!(network, "source", source, "n0", "n1")
    add_component!(network, "flow_sensor", FlowRateSensor2P(), "n1", "n2")
    pipe_1 = Pipe2P(; length_m=3.0, area_m2, hydraulic_diameter_m=0.0195, energy_spec=:quality,
        initial_pressure_Pa=2e5, initial_quality=0.5)
    add_component!(network, "pipe_1", pipe_1, "n2", "n3", "h1")
    add_component!(network, "thermal_resistance", ThermalResistance(; resistance_K_W=0.002), "h1", "s")
    add_component!(network, "temperature_source", ControlledTemperatureSource(), "ground", "s")
    pipe_2 = Pipe2P(; length_m=2.0, area_m2, hydraulic_diameter_m=0.0195, fluid_inertia=true, energy_spec=:quality,
        initial_pressure_Pa=2e5, initial_quality=0.5)
    add_component!(network, "pipe_2", pipe_2, "n3", "n4", "h2")
    outlet = Reservoir2P(; pressure_spec=:specified, reservoir_pressure_Pa=2e5, energy_spec=:quality,
        reservoir_quality=0.3, area_m2)
    add_component!(network, "outlet", outlet, "n4")
    sensor = PressureInternalEnergySensor2P(; temperature=true, internal_energy=true)
    add_component!(network, "sensor", sensor, "n3")
    inlet_sensor = PressureInternalEnergySensor2P(; temperature=true, internal_energy=true)
    add_component!(network, "inlet_sensor", inlet_sensor, "n2")
    return network
end

# TP7 (059h 변환기 둘): 저장조 (2e5 Pa, 건도 0.5) → 압력 원천 (입력 Δp, 일률 없음) → 유량 센서 → 유동 저항
# → 병진 변환기 n2 (질량-스프링-감쇠기, 벽 → 열 저항 → 열 질량 400 K) → 유동 저항 → 회전 변환기 n3 (음 방향,
# 각도 입력 sin(πt/2) − 1, θ₀ = −1, 지정 환경 압력 1.5e5 Pa, 열 포트 비움, 관성-감쇠기 축) → 유동 저항
# → 배출 저장조 (1e5 Pa, 건도 0.5).
# 출력: ṁ, Φ, 절점 n2 (p, T, u), 절점 n3 (p, T, u).
function two_phase_network_tp7()
    area_m2 = 1e-4
    network = PhysicalNetwork()
    add_component!(network, "properties", TwoPhaseFluidProperties2P(), "n0")
    inlet = Reservoir2P(; pressure_spec=:specified, reservoir_pressure_Pa=2e5, energy_spec=:quality,
        reservoir_quality=0.5, area_m2)
    add_component!(network, "inlet", inlet, "n0")
    source = PressureSource2P(; power_spec=:none, area_A_m2=area_m2, area_B_m2=area_m2)
    add_component!(network, "source", source, "n0", "n1")
    add_component!(network, "flow_sensor", FlowRateSensor2P(), "n1", "n5")
    resistance = FlowResistance2P(; nominal_pressure_drop_Pa=2e4, nominal_mass_flow_kg_s=2e-3, area_m2)
    add_component!(network, "resistance_1", resistance, "n5", "n2")
    translational = TranslationalMechanicalConverter2P(; interface_area_m2=1e-3, dead_volume_m3=2e-4,
        area_A_m2=area_m2, initial_displacement_m=0.01, energy_spec=:quality, initial_pressure_Pa=2e5,
        initial_quality=0.5)
    add_component!(network, "translational", translational, "n2", "m1", "ground", "h1")
    add_component!(network, "mass", Mass(; mass_kg=1), "m1")
    add_component!(network, "spring", TranslationalSpring(; stiffness_N_m=2e4), "m1", "ground")
    add_component!(network, "damper", TranslationalDamper(; damping_N_s_m=20), "m1", "ground")
    add_component!(network, "thermal_resistance", ThermalResistance(; resistance_K_W=2), "h1", "hm")
    thermal_mass = ThermalMass(; mass_kg=0.2, specific_heat_J_kg_K=500, initial_temperature_K=400)
    add_component!(network, "thermal_mass", thermal_mass, "hm")
    add_component!(network, "resistance_2", resistance, "n2", "n3")
    rotational = RotationalMechanicalConverter2P(; volume_displacement_m3_rad=2e-5, dead_volume_m3=5e-5,
        area_A_m2=area_m2, orientation=:negative, rotation_spec=:input_signal, initial_angle_rad=-1.0,
        environment_spec=:specified, environment_pressure_Pa=1.5e5, energy_spec=:quality, initial_pressure_Pa=2e5,
        initial_quality=0.4)
    add_component!(network, "rotational", rotational, "n3", "sh", "ground", "h2")
    add_component!(network, "resistance_3", resistance, "n3", "n6")
    vent = Reservoir2P(; pressure_spec=:specified, reservoir_pressure_Pa=1e5, energy_spec=:quality, reservoir_quality=0.5,
        area_m2)
    add_component!(network, "vent", vent, "n6")
    add_component!(network, "inertia", Inertia(; inertia_kg_m2=1e-3), "sh")
    add_component!(network, "rotational_damper", RotationalDamper(; damping_N_m_s_rad=0.02), "sh", "ground")
    sensor = PressureInternalEnergySensor2P(; temperature=true, internal_energy=true)
    add_component!(network, "sensor", sensor, "n2")
    rotational_sensor = PressureInternalEnergySensor2P(; temperature=true, internal_energy=true)
    add_component!(network, "rotational_sensor", rotational_sensor, "n3")
    return network
end

"""
    build_two_phase_basic_network(name)

시험 모델 name ("TP1"~"TP7")의 물리 망을 만든다. 출력 순서는 Simscape 기록의 열 순서와 같다.
"""
function build_two_phase_basic_network(name)
    if name == "TP1"
        return two_phase_network_tp1()
    end
    if name == "TP2"
        return two_phase_network_tp2()
    end
    if name == "TP3"
        network = two_phase_network_tp2()
        add_two_phase_property_sensors!(network, "n2", "")
        return network
    end
    if name == "TP4"
        return two_phase_network_tp4()
    end
    if name == "TP5"
        return two_phase_network_tp5()
    end
    if name == "TP6"
        return two_phase_network_tp6()
    end
    if name == "TP7"
        return two_phase_network_tp7()
    end
    throw(ArgumentError("unknown two-phase model $name"))
end

"""
    build_two_phase_basic_system(name; linear_solver=:dense)

입력 사인파 블록과 망 블록 "net"을 이은 시스템을 만든다.
"""
function build_two_phase_basic_system(name; linear_solver=:dense)
    system = BlockSystem()
    inputs = getproperty(TWO_PHASE_BASIC_INPUTS, Symbol(name))
    # 사례 파일과 같은 블록 순서 (입력 원천 먼저, 망 나중)로 만든다.
    for (k, (amplitude, bias, frequency_Hz, phase_rad)) in enumerate(inputs)
        add_block!(system, "u$k", SineWave(; amplitude, bias, frequency_Hz, phase_rad))
    end
    add_block!(system, "net", NetworkBlock(build_two_phase_basic_network(name); linear_solver))
    for k in eachindex(inputs)
        connect!(system, ("u$k", 1), ("net", k))
    end
    return system
end

# P1 저장조: (압력 [Pa] (NaN = 대기), 에너지 지정, 생성자 키워드, 값). two_phase_basic_models.m의 P1과 같은 순서다.
const TWO_PHASE_P1_RESERVOIRS = (
    (1e5, :temperature, :reservoir_temperature_K, 300.0),
    (2e5, :temperature, :reservoir_temperature_K, 450.0),
    (5e5, :quality, :reservoir_quality, 0.3),
    (3e5, :void_fraction, :reservoir_void_fraction, 0.9),
    (1e6, :enthalpy, :reservoir_enthalpy_J_kg, 1.2e6),
    (1e5, :enthalpy, :reservoir_enthalpy_J_kg, 3.0e6),
    (2e5, :internal_energy, :reservoir_internal_energy_J_kg, 5e5),
    (4e5, :subcooling, :reservoir_subcooling_K, 15.0),
    (1.5e5, :superheating, :reservoir_superheating_K, 30.0),
    (NaN, :temperature, :reservoir_temperature_K, 373.0),
)
# P1 체적실: (시작 압력 [Pa], 에너지 지정, 생성자 키워드, 값).
const TWO_PHASE_P1_CHAMBERS = (
    (1e5, :temperature, :initial_temperature_K, 350.0),
    (3e5, :quality, :initial_quality, 0.6),
    (1e5, :void_fraction, :initial_void_fraction, 0.2),
    (2e5, :enthalpy, :initial_enthalpy_J_kg, 2.9e6),
    (1e6, :internal_energy, :initial_internal_energy_J_kg, 1e6),
)

"""
    two_phase_network_p1()

P1 (정적 확인): 유량이 0인 저장조 10개와 막은 체적실 5개를 무한 저항으로 이어 물성 블록 하나를 같이 쓴다.
절점마다 온도와 내부 에너지를 잰다. 출력 순서는 저장조 (T, u) 10쌍, 체적실 (T, u) 5쌍이다.
"""
function two_phase_network_p1()
    network = PhysicalNetwork()
    sensor() = PressureInternalEnergySensor2P(; pressure=false, temperature=true, internal_energy=true)
    for (k, (pressure, spec, keyword, value)) in enumerate(TWO_PHASE_P1_RESERVOIRS)
        node = "r$k"
        if isnan(pressure)
            reservoir = Reservoir2P(; energy_spec=spec, area_m2=1e-3, (keyword => value,)...)
        else
            reservoir = Reservoir2P(; pressure_spec=:specified, reservoir_pressure_Pa=pressure, energy_spec=spec,
                area_m2=1e-3, (keyword => value,)...)
        end
        add_component!(network, "reservoir_$k", reservoir, node)
        add_component!(network, "reservoir_sensor_$k", sensor(), node)
        if k > 1
            add_component!(network, "reservoir_link_$k", InfiniteFlowResistance2P(), "r$(k - 1)", node)
        end
    end
    for (k, (pressure, spec, keyword, value)) in enumerate(TWO_PHASE_P1_CHAMBERS)
        node = "c$k"
        chamber = ConstantVolumeChamber2P(; volume_m3=1e-3, initial_pressure_Pa=pressure, energy_spec=spec,
            area_A_m2=1e-3, (keyword => value,)...)
        add_component!(network, "chamber_$k", chamber, node, "h$k")
        add_component!(network, "cap_$k", Cap2P(), node)
        add_component!(network, "chamber_sensor_$k", sensor(), node)
        if k == 1
            previous = "r$(length(TWO_PHASE_P1_RESERVOIRS))"
        else
            previous = "c$(k - 1)"
        end
        add_component!(network, "chamber_link_$k", InfiniteFlowResistance2P(), previous, node)
    end
    return network
end

"""
    add_two_phase_property_sensors!(network, node, suffix)

절점 node에 059g2 물성 센서 묶음 (출력 23개)을 붙인다. 출력 순서는 two_phase_basic_models.m의
property_sensor_blocks와 같다: 포화 (T_l, T_v, p_l, p_v, h_l, h_v, ρ_l, ρ_v), 포화 (u_l, u_v, v_l, v_v),
열역학 (T, h, ρ, v, s), 수송 (μ, ν, k, Pr), 건도, 기공률.
"""
function add_two_phase_property_sensors!(network, node, suffix)
    saturation_a = SaturationPropertiesSensor2P(; pressure_measure=true, energy_measure=:enthalpy,
        density_measure=:density)
    add_component!(network, "saturation_sensor_a" * suffix, saturation_a, node)
    saturation_b = SaturationPropertiesSensor2P(; temperature_measure=false, energy_measure=:internal_energy,
        density_measure=:specific_volume)
    add_component!(network, "saturation_sensor_b" * suffix, saturation_b, node)
    thermodynamic = ThermodynamicPropertiesSensor2P(; temperature=true, enthalpy=true, density=true,
        specific_volume=true, entropy=true)
    add_component!(network, "thermodynamic_sensor" * suffix, thermodynamic, node)
    transport = TransportPropertiesSensor2P(; kinematic_viscosity_measure=true, thermal_conductivity_measure=true,
        prandtl_number_measure=true)
    add_component!(network, "transport_sensor" * suffix, transport, node)
    add_component!(network, "quality_sensor" * suffix, VaporQualitySensor2P(), node)
    add_component!(network, "void_fraction_sensor" * suffix, VaporQualitySensor2P(; vapor_fraction_spec=:void_fraction),
        node)
    return network
end

# P2 저장조: (압력 [Pa] (NaN = 대기), 에너지 지정, 생성자 키워드, 값). two_phase_basic_models.m의 P2와 같은 순서다.
const TWO_PHASE_P2_RESERVOIRS = (
    (2e6, :temperature, :reservoir_temperature_K, 480.0),
    (5e5, :quality, :reservoir_quality, 0.3),
    (3e5, :void_fraction, :reservoir_void_fraction, 0.9),
    (1e6, :quality, :reservoir_quality, 0.05),
    (1.5e5, :superheating, :reservoir_superheating_K, 30.0),
    (NaN, :temperature, :reservoir_temperature_K, 300.0),
)

"""
    two_phase_network_p2()

P2 (059g2 정적 확인): 유량이 0인 저장조 6개를 무한 저항으로 잇고 저장조마다 물성 센서 묶음 (출력 23개)을 붙인다.
"""
function two_phase_network_p2()
    network = PhysicalNetwork()
    for (k, (pressure, spec, keyword, value)) in enumerate(TWO_PHASE_P2_RESERVOIRS)
        node = "r$k"
        if isnan(pressure)
            reservoir = Reservoir2P(; energy_spec=spec, area_m2=1e-3, (keyword => value,)...)
        else
            reservoir = Reservoir2P(; pressure_spec=:specified, reservoir_pressure_Pa=pressure, energy_spec=spec,
                area_m2=1e-3, (keyword => value,)...)
        end
        add_component!(network, "reservoir_$k", reservoir, node)
        add_two_phase_property_sensors!(network, node, "_$k")
        if k > 1
            add_component!(network, "reservoir_link_$k", InfiniteFlowResistance2P(), "r$(k - 1)", node)
        end
    end
    return network
end

"""
    two_phase_basic_record(name; simscape=true)

기록 CSV (benchmarks/data)의 시각과 출력 (행 = 출력, 열 = 시각)을 읽는다.
`simscape = true`이면 Simscape 기록, false이면 독립 기준해 기록이다.
"""
function two_phase_basic_record(name; simscape=true)
    prefix = simscape ? "simscape_two_phase_basic_" : "reference_two_phase_basic_"
    data = read_csv_numbers(joinpath(@__DIR__, "data", prefix * name * ".csv"))
    return (t=data[:, 1], outputs=permutedims(data[:, 2:end]))
end

"""
    two_phase_basic_relative_error(outputs, reference)

출력마다 max|y − y_ref| / max|y_ref|를 구하고 그 최댓값을 반환한다.
"""
function two_phase_basic_relative_error(outputs, reference)
    worst = 0.0
    for i in axes(reference, 1)
        scale = maximum(abs, reference[i, :])
        error = maximum(abs, outputs[i, :] .- reference[i, :]) / scale
        worst = max(worst, error)
    end
    return worst
end

end
