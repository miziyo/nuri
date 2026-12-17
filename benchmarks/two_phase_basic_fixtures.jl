# 2상 유체 기본 망 시험 모델의 시스템과 비교 기준을 제공한다.
module TwoPhaseBasicFixtures

using NuriNetwork
using NuriSystem: BlockSystem, SineWave, add_block!, connect!

export TWO_PHASE_BASIC_MODELS, TWO_PHASE_BASIC_STEPS, TWO_PHASE_BASIC_END_S, TWO_PHASE_BASIC_INPUTS,
    TWO_PHASE_BASIC_REFERENCE_LIMITS, TWO_PHASE_BASIC_SIMSCAPE_LIMITS, TWO_PHASE_P1_RESERVOIRS, TWO_PHASE_P1_CHAMBERS,
    build_two_phase_basic_network, build_two_phase_basic_system, two_phase_network_p1, two_phase_basic_record,
    TWO_PHASE_P2_RESERVOIRS, two_phase_network_p2, add_two_phase_property_sensors!, TWO_PHASE_SENSORS_REFERENCE_LIMITS,
    TWO_PHASE_SENSORS_SIMSCAPE_LIMIT,
    two_phase_basic_relative_error

const TWO_PHASE_BASIC_MODELS = ("TP1", "TP2")
const TWO_PHASE_BASIC_STEPS = 200
const TWO_PHASE_BASIC_END_S = (TP1=4.0, TP2=4.0, TP3=4.0)

# 입력 u(t) = A sin(2πνt + φ) + b의 (A, b, ν [Hz], φ [rad]). 망 입력 순서와 같다.
# TP1: 조임 면적 [m²]. TP2: 온도 원천 [K].
const TWO_PHASE_BASIC_INPUTS = (
    TP1=((1.5e-7, 3e-7, 0.5, 0.3),),
    TP2=((40.0, 340.0, 0.25, 0.0),),
    TP3=((40.0, 340.0, 0.25, 0.0),),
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

"""
    build_two_phase_basic_network(name)

시험 모델 name ("TP1", "TP2")의 물리 망을 만든다. 출력 순서는 Simscape 기록의 열 순서와 같다.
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
