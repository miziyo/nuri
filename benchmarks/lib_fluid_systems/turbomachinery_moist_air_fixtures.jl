# 작업 506b 습공기 터보 기계의 정상 상태 시험 회로망 (PC Simscape 탐침과 같은 회로).
# 저장조는 모두 상대 습도 0.5, 면적 100 m²다. Simscape 쪽은 Nuri 기본 습공기 표를 넣어 돌렸다.
module TurbomachineryMoistAirFixtures

using NuriNetwork
using NuriSystem: BlockSystem, Constant, add_block!, connect!, simulate
using NuriODE: DormandPrince

export moist_air_flow_source_point, moist_air_pressure_point, moist_air_ejector_point

# 저장조 (p, T, RH 0.5, 면적 100 m²).
moist_air_reservoir(pressure_Pa, temperature_K) = ReservoirMA(; pressure_spec=:specified,
    reservoir_pressure_Pa=pressure_Pa, temperature_spec=:specified, reservoir_temperature_K=temperature_K,
    humidity_spec=:relative_humidity, humidity_value=0.5, area_m2=100.0)

# 축 R을 각속도원과 토크 센서로 돌리고 케이스 C를 접지한다. 회로망 입력 1은 각속도 [rad/s].
function add_moist_air_drive!(network)
    add_component!(network, "speed", ControlledAngularVelocitySource(), "drive", "ground")
    add_component!(network, "torque", TorqueSensor(), "drive", "shaft")
    return nothing
"""
    moist_air_ejector_point(p_A, p_S, p_B; ejector=EjectorMA())

이젝터 탐침 회로: 저장조 A, S, B (모두 293.15 K, RH 0.5)와 A, S 쪽 질량 유량 센서.
반환: (ṁ_A, ṁ_S [kg/s]).
"""
function moist_air_ejector_point(pressure_a_Pa, pressure_s_Pa, pressure_b_Pa; ejector=EjectorMA())
    network = PhysicalNetwork()
    add_component!(network, "reservoir_a", moist_air_reservoir(pressure_a_Pa, 293.15), "supply_a")
    add_component!(network, "flow_a", FlowRateSensorMA(), "supply_a", "a")
    add_component!(network, "reservoir_s", moist_air_reservoir(pressure_s_Pa, 293.15), "supply_s")
    add_component!(network, "flow_s", FlowRateSensorMA(), "supply_s", "s")
    add_component!(network, "reservoir_b", moist_air_reservoir(pressure_b_Pa, 293.15), "b")
    add_component!(network, "ejector", ejector, "a", "b", "s")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    result = simulate(system, DormandPrince(; relative_tolerance=1e-9, absolute_tolerance=1e-12); t_end=1e-3,
        n_steps=1)
    outputs = result.outputs["net"][:, end]
    return (primary_kg_s=outputs[1], secondary_kg_s=outputs[2])
end

end

function moist_air_steady_outputs(network, speed_rpm)
    system = BlockSystem()
    add_block!(system, "speed", Constant(speed_rpm * pi / 30))
    add_block!(system, "net", NetworkBlock(network))
    connect!(system, ("speed", 1), ("net", 1))
    result = simulate(system, DormandPrince(; relative_tolerance=1e-9, absolute_tolerance=1e-12); t_end=1e-3,
        n_steps=1)
    return result.outputs["net"][:, end]
"""
    moist_air_ejector_point(p_A, p_S, p_B; ejector=EjectorMA())

이젝터 탐침 회로: 저장조 A, S, B (모두 293.15 K, RH 0.5)와 A, S 쪽 질량 유량 센서.
반환: (ṁ_A, ṁ_S [kg/s]).
"""
function moist_air_ejector_point(pressure_a_Pa, pressure_s_Pa, pressure_b_Pa; ejector=EjectorMA())
    network = PhysicalNetwork()
    add_component!(network, "reservoir_a", moist_air_reservoir(pressure_a_Pa, 293.15), "supply_a")
    add_component!(network, "flow_a", FlowRateSensorMA(), "supply_a", "a")
    add_component!(network, "reservoir_s", moist_air_reservoir(pressure_s_Pa, 293.15), "supply_s")
    add_component!(network, "flow_s", FlowRateSensorMA(), "supply_s", "s")
    add_component!(network, "reservoir_b", moist_air_reservoir(pressure_b_Pa, 293.15), "b")
    add_component!(network, "ejector", ejector, "a", "b", "s")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    result = simulate(system, DormandPrince(; relative_tolerance=1e-9, absolute_tolerance=1e-12); t_end=1e-3,
        n_steps=1)
    outputs = result.outputs["net"][:, end]
    return (primary_kg_s=outputs[1], secondary_kg_s=outputs[2])
end

end

"""
    moist_air_flow_source_point(machine, speed_rpm, mass_flow_kg_s)

압축기·팬 탐침 회로: 저장조 A (101325 Pa, 288.15 K) → 기계 → 질량 유량원 → 저장조 B (101325 Pa, 288.15 K).
반환: (p_B [Pa], T_B [K], τ [N·m] (토크 센서 값)).
"""
function moist_air_flow_source_point(machine, speed_rpm, mass_flow_kg_s)
    network = PhysicalNetwork()
    add_component!(network, "reservoir_a", moist_air_reservoir(101325.0, 288.15), "a")
    add_component!(network, "machine", machine, "a", "b", "shaft", "ground")
    source = FlowRateSourceMA(; source_type=:constant, mass_flow_kg_s, area_A_m2=100.0, area_B_m2=100.0)
    add_component!(network, "source", source, "b", "c")
    add_component!(network, "reservoir_b", moist_air_reservoir(101325.0, 288.15), "c")
    add_moist_air_drive!(network)
    add_component!(network, "sensor_b", PressureTemperatureSensorMA(; temperature=true), "b")
    outputs = moist_air_steady_outputs(network, speed_rpm)
    return (pressure_b_Pa=outputs[2], temperature_b_K=outputs[3], torque_N_m=outputs[1])
"""
    moist_air_ejector_point(p_A, p_S, p_B; ejector=EjectorMA())

이젝터 탐침 회로: 저장조 A, S, B (모두 293.15 K, RH 0.5)와 A, S 쪽 질량 유량 센서.
반환: (ṁ_A, ṁ_S [kg/s]).
"""
function moist_air_ejector_point(pressure_a_Pa, pressure_s_Pa, pressure_b_Pa; ejector=EjectorMA())
    network = PhysicalNetwork()
    add_component!(network, "reservoir_a", moist_air_reservoir(pressure_a_Pa, 293.15), "supply_a")
    add_component!(network, "flow_a", FlowRateSensorMA(), "supply_a", "a")
    add_component!(network, "reservoir_s", moist_air_reservoir(pressure_s_Pa, 293.15), "supply_s")
    add_component!(network, "flow_s", FlowRateSensorMA(), "supply_s", "s")
    add_component!(network, "reservoir_b", moist_air_reservoir(pressure_b_Pa, 293.15), "b")
    add_component!(network, "ejector", ejector, "a", "b", "s")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    result = simulate(system, DormandPrince(; relative_tolerance=1e-9, absolute_tolerance=1e-12); t_end=1e-3,
        n_steps=1)
    outputs = result.outputs["net"][:, end]
    return (primary_kg_s=outputs[1], secondary_kg_s=outputs[2])
end

end

"""
    moist_air_pressure_point(machine, speed_rpm, p_A, T_A, p_B)

터빈·용적형 탐침 회로: 저장조 A (p_A, T_A) → 질량 유량 센서 → 기계 → 저장조 B (p_B, 288.15 K).
반환: (ṁ [kg/s], τ [N·m] (토크 센서 값), T_B [K]).
"""
function moist_air_pressure_point(machine, speed_rpm, pressure_a_Pa, temperature_a_K, pressure_b_Pa)
    network = PhysicalNetwork()
    add_component!(network, "reservoir_a", moist_air_reservoir(pressure_a_Pa, temperature_a_K), "supply")
    add_component!(network, "flow", FlowRateSensorMA(), "supply", "a")
    add_component!(network, "machine", machine, "a", "b", "shaft", "ground")
    add_component!(network, "reservoir_b", moist_air_reservoir(pressure_b_Pa, 288.15), "b")
    add_moist_air_drive!(network)
    add_component!(network, "sensor_b", PressureTemperatureSensorMA(; pressure=false, temperature=true), "b")
    outputs = moist_air_steady_outputs(network, speed_rpm)
    return (mass_flow_kg_s=outputs[1], torque_N_m=outputs[2], temperature_b_K=outputs[3])
"""
    moist_air_ejector_point(p_A, p_S, p_B; ejector=EjectorMA())

이젝터 탐침 회로: 저장조 A, S, B (모두 293.15 K, RH 0.5)와 A, S 쪽 질량 유량 센서.
반환: (ṁ_A, ṁ_S [kg/s]).
"""
function moist_air_ejector_point(pressure_a_Pa, pressure_s_Pa, pressure_b_Pa; ejector=EjectorMA())
    network = PhysicalNetwork()
    add_component!(network, "reservoir_a", moist_air_reservoir(pressure_a_Pa, 293.15), "supply_a")
    add_component!(network, "flow_a", FlowRateSensorMA(), "supply_a", "a")
    add_component!(network, "reservoir_s", moist_air_reservoir(pressure_s_Pa, 293.15), "supply_s")
    add_component!(network, "flow_s", FlowRateSensorMA(), "supply_s", "s")
    add_component!(network, "reservoir_b", moist_air_reservoir(pressure_b_Pa, 293.15), "b")
    add_component!(network, "ejector", ejector, "a", "b", "s")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    result = simulate(system, DormandPrince(; relative_tolerance=1e-9, absolute_tolerance=1e-12); t_end=1e-3,
        n_steps=1)
    outputs = result.outputs["net"][:, end]
    return (primary_kg_s=outputs[1], secondary_kg_s=outputs[2])
end

end

"""
    moist_air_ejector_point(p_A, p_S, p_B; ejector=EjectorMA())

이젝터 탐침 회로: 저장조 A, S, B (모두 293.15 K, RH 0.5)와 A, S 쪽 질량 유량 센서.
반환: (ṁ_A, ṁ_S [kg/s]).
"""
function moist_air_ejector_point(pressure_a_Pa, pressure_s_Pa, pressure_b_Pa; ejector=EjectorMA())
    network = PhysicalNetwork()
    add_component!(network, "reservoir_a", moist_air_reservoir(pressure_a_Pa, 293.15), "supply_a")
    add_component!(network, "flow_a", FlowRateSensorMA(), "supply_a", "a")
    add_component!(network, "reservoir_s", moist_air_reservoir(pressure_s_Pa, 293.15), "supply_s")
    add_component!(network, "flow_s", FlowRateSensorMA(), "supply_s", "s")
    add_component!(network, "reservoir_b", moist_air_reservoir(pressure_b_Pa, 293.15), "b")
    add_component!(network, "ejector", ejector, "a", "b", "s")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    result = simulate(system, DormandPrince(; relative_tolerance=1e-9, absolute_tolerance=1e-12); t_end=1e-3,
        n_steps=1)
    outputs = result.outputs["net"][:, end]
    return (primary_kg_s=outputs[1], secondary_kg_s=outputs[2])
end

end
