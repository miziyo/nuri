# 작업 506 기체 터보 기계의 정상 상태 시험 회로망과 Simscape 스윕 기록 읽기.
module TurbomachineryGasFixtures

using NuriNetwork
using NuriCore
using NuriSystem: BlockSystem, Constant, add_block!, connect!, simulate
using NuriODE: DormandPrince

export compressor_sweep_point, fan_sweep_point, turbine_sweep_point, ejector_sweep_point, turbomachinery_simscape_rows

"""
    compressor_sweep_point(speed_rpm, mass_flow_kg_s; compressor=CompressorG())

PC Simscape 스윕과 같은 회로: 저장조 A (101325 Pa, 288.15 K, 면적 100 m²) → 압축기 (기본값) →
질량 유량원 (면적 100 m²) → 저장조 B. 축 R은 각속도원과 토크 센서로 돌리고 케이스 C는 접지다.
반환: (p_B [Pa], T_B [K], τ [N·m], 토크 센서 값의 부호 그대로).
"""
function compressor_sweep_point(speed_rpm, mass_flow_kg_s; compressor=CompressorG())
    return flow_source_sweep_point(compressor, speed_rpm, mass_flow_kg_s, 288.15)
end

"""
    fan_sweep_point(speed_rpm, mass_flow_kg_s; fan=FanG())

`compressor_sweep_point`와 같은 회로에 팬 (기본값)을 넣는다. 저장조 A는 101325 Pa, 288.15 K다.
"""
function fan_sweep_point(speed_rpm, mass_flow_kg_s; fan=FanG())
    return flow_source_sweep_point(fan, speed_rpm, mass_flow_kg_s, 288.15)
end

function flow_source_sweep_point(machine, speed_rpm, mass_flow_kg_s, temperature_K)
    network = PhysicalNetwork()
    reservoir = ReservoirG(; pressure_spec=:specified, reservoir_temperature_K=temperature_K, area_m2=100.0)
    add_component!(network, "reservoir_a", reservoir, "a")
    add_component!(network, "machine", machine, "a", "b", "shaft", "ground")
    source = FlowRateSourceG(; source_type=:constant, mass_flow_kg_s, area_A_m2=100.0, area_B_m2=100.0)
    add_component!(network, "source", source, "b", "c")
    add_component!(network, "reservoir_b", reservoir, "c")
    add_component!(network, "speed", ControlledAngularVelocitySource(), "drive", "ground")
    add_component!(network, "torque", TorqueSensor(), "drive", "shaft")
    add_component!(network, "sensor_b", PressureTemperatureSensorG(; temperature=true), "b")
    system = BlockSystem()
    add_block!(system, "speed", Constant(speed_rpm * pi / 30))
    add_block!(system, "net", NetworkBlock(network))
    connect!(system, ("speed", 1), ("net", 1))
    result = simulate(system, DormandPrince(; relative_tolerance=1e-9, absolute_tolerance=1e-12); t_end=1e-3,
        n_steps=1)
    outputs = result.outputs["net"][:, end]
    return (pressure_b_Pa=outputs[2], temperature_b_K=outputs[3], torque_N_m=outputs[1])
end

"""
    turbine_sweep_point(speed_rpm, pressure_ratio, inlet_temperature_K; turbine=TurbineG())

PC Simscape 스윕과 같은 회로: 저장조 A (π 101325 Pa, T_A, 면적 100 m²) → 질량 유량 센서 → 터빈 (기본값) →
저장조 B (101325 Pa, 288.15 K). 축 R은 각속도원과 토크 센서, 케이스 C는 접지다.
반환: (ṁ [kg/s], τ [N·m], 토크 센서 값: 터빈이 축을 돌리면 음수).
"""
function turbine_sweep_point(speed_rpm, pressure_ratio, inlet_temperature_K; turbine=TurbineG())
    network = PhysicalNetwork()
    inlet = ReservoirG(; pressure_spec=:specified, reservoir_pressure_Pa=pressure_ratio * 101325,
        reservoir_temperature_K=inlet_temperature_K, area_m2=100.0)
    outlet = ReservoirG(; pressure_spec=:specified, reservoir_temperature_K=288.15, area_m2=100.0)
    add_component!(network, "reservoir_a", inlet, "supply")
    add_component!(network, "flow", FlowRateSensorG(; energy_flow=false), "supply", "a")
    add_component!(network, "turbine", turbine, "a", "b", "shaft", "ground")
    add_component!(network, "reservoir_b", outlet, "b")
    add_component!(network, "speed", ControlledAngularVelocitySource(), "drive", "ground")
    add_component!(network, "torque", TorqueSensor(), "drive", "shaft")
    system = BlockSystem()
    add_block!(system, "speed", Constant(speed_rpm * pi / 30))
    add_block!(system, "net", NetworkBlock(network))
    connect!(system, ("speed", 1), ("net", 1))
    result = simulate(system, DormandPrince(; relative_tolerance=1e-9, absolute_tolerance=1e-12); t_end=1e-3,
        n_steps=1)
    outputs = result.outputs["net"][:, end]
    return (mass_flow_kg_s=outputs[1], torque_N_m=outputs[2])
end

"""
    ejector_sweep_point(pressure_a, pressure_s, pressure_b; ejector=EjectorG())

PC Simscape 스윕과 같은 회로: 저장조 A, S, B (모두 293.15 K, 면적 100 m²)를 이젝터 (기본값)에 잇는다.
A, S 쪽에 질량 유량 센서를 둔다. 풀이가 실패하면 NaN을 반환한다 (2차 역류 구간).
반환: (1차 ṁ_A, 2차 ṁ_S [kg/s]).
"""
function ejector_sweep_point(pressure_a, pressure_s, pressure_b; ejector=EjectorG())
    network = PhysicalNetwork()
    reservoir(pressure) = ReservoirG(; pressure_spec=:specified, reservoir_pressure_Pa=pressure,
        reservoir_temperature_K=293.15, area_m2=100.0)
    add_component!(network, "reservoir_a", reservoir(pressure_a), "supply_a")
    add_component!(network, "flow_a", FlowRateSensorG(; energy_flow=false), "supply_a", "a")
    add_component!(network, "reservoir_s", reservoir(pressure_s), "supply_s")
    add_component!(network, "flow_s", FlowRateSensorG(; energy_flow=false), "supply_s", "s")
    add_component!(network, "reservoir_b", reservoir(pressure_b), "b")
    add_component!(network, "ejector", ejector, "a", "b", "s")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    outputs = try
        result = simulate(system, DormandPrince(; relative_tolerance=1e-9, absolute_tolerance=1e-12); t_end=1e-3,
            n_steps=1)
        result.outputs["net"][:, end]
    catch error
        if error isa NuriCore.ConvergenceError
            [NaN, NaN]
        else
            rethrow()
        end
    end
    return (primary_kg_s=outputs[1], secondary_kg_s=outputs[2])
end

"""
    turbomachinery_simscape_rows(name)

`benchmarks/data/simscape_lib_fluid_systems_<name>.csv`의 (머리 줄 이름 → 열) 사전 목록이다. 파일이 없으면 nothing.
"""
function turbomachinery_simscape_rows(name)
    path = joinpath(dirname(@__DIR__), "data", "simscape_lib_fluid_systems_$name.csv")
    if !isfile(path)
        return nothing
    end
    header, lines... = readlines(path)
    keys = Symbol.(split(header, ','))
    return [NamedTuple{Tuple(keys)}(Tuple(parse.(Float64, split(line, ',')))) for line in lines if !isempty(line)]
end

end
