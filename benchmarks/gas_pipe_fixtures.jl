# 기체 관과 기계 변환기 시험 모델의 시스템과 비교 기준을 제공한다.
module GasPipeFixtures

using NuriNetwork
using NuriSystem: BlockSystem, SineWave, add_block!, connect!

export GAS_PIPE_MODELS, GAS_PIPE_STEPS, GAS_PIPE_INPUTS, GAS_PIPE_END_S, GAS_PIPE_REFERENCE_LIMITS,
    GAS_PIPE_SIMSCAPE_LIMITS, build_gas_pipe_network, build_gas_pipe_system, gas_pipe_record,
    gas_pipe_relative_error

const GAS_PIPE_MODELS = ("GP1", "GC1")
const GAS_PIPE_STEPS = 200
const GAS_PIPE_END_S = (GP1=2.0, GC1=2.0)

# 입력 u(t) = A sin(2πνt + φ) + b의 (A, b, ν [Hz], φ [rad]). 망 입력 순서와 같다.
# GP1: 입구 저장조 압력 [Pa]. GC1: 입구 저장조 압력 [Pa], 회전 변환기 각도 [rad].
const GAS_PIPE_INPUTS = (
    GP1=((2.7e5, 3.3e5, 1.0, 0.0),),
    GC1=((2e5, 3e5, 2.0, 0.0), (0.2, -0.3, 1.0, 0.0)),
)

# 열은 DOPRI5, BDF, NDF 순이다. 각 열은 rtol 1e-6, 1e-8, 1e-10의 한계다 (atol = 1e-3 rtol).
# 독립 기준해는 gas_pipe_reference.m의 ode89 해다 (RelTol 1e-13).
# 한계는 검수 에이전트 측정값 (2026-12-16)의 4배를 유효 숫자 1개로 올린 값이다.
const GAS_PIPE_REFERENCE_LIMITS = (
    # GP1 측정 (DOPRI5 / BDF / NDF, rtol 1e-6, 1e-8, 1e-10):
    # 1.99e-5, 4.37e-8, 1.37e-9 / 7.43e-6, 7.92e-8, 1.86e-9 / 8.76e-6, 5.82e-8, 1.82e-9.
    # 기준해와 Simscape 기록의 차이는 2.9e-9다. 오차는 rtol과 함께 준다 (DOPRI5 rtol 1e-12에서 6.6e-11).
    # 가장 큰 오차는 출구 Mach 수 (막힘 경계), 관 끝 절점 온도다.
    GP1=((8e-5, 2e-7, 6e-9), (3e-5, 4e-7, 8e-9), (4e-5, 3e-7, 8e-9)),
    # GC1 측정 (DOPRI5 / BDF / NDF, rtol 1e-6, 1e-8, 1e-10):
    # 1.62e-5, 3.56e-7, 4.26e-9 / 1.34e-5, 1.33e-7, 3.65e-9 / 1.67e-5, 1.41e-7, 3.68e-9.
    # 기준해와 Simscape 기록의 차이는 8.2e-9다. 오차는 rtol과 함께 준다 (DOPRI5 rtol 1e-12에서 2.5e-11).
    # 가장 큰 오차는 대개 질량 속도 (출력 v)다.
    GC1=((7e-5, 2e-6, 2e-8), (6e-5, 6e-7, 2e-8), (7e-5, 6e-7, 2e-8)),
)
# rtol 1e-10에서 simscape_gas_pipe.m의 ode15s 결과 (RelTol 1e-10, AbsTol 1e-13)와 비교하는 한계다.
# 측정 최대 GP1 3.9e-9 (BDF), GC1 9.4e-9 (DOPRI5)의 4배를 올림했다.
const GAS_PIPE_SIMSCAPE_LIMITS = (GP1=2e-8, GC1=4e-8)

# 머리 줄 하나가 있는 쉼표 구분 CSV의 숫자를 행렬 (행 = 파일 행)로 읽는다.
function read_csv_numbers(path)
    rows = readlines(path)[2:end]
    values = [parse.(Float64, split(row, ',')) for row in rows if !isempty(row)]
    return permutedims(reduce(hcat, values))
end

# GP1: 기본 공기. 입력 압력 저장조 (320 K) → 관 1 (벽은 열 저항과 열 질량) → 관 2 (관성, 단열)
# → Mach 센서 → 유량 센서 → 대기 저장조. 흐름이 뒤집히고 관 2 출구가 막힌다.
function gas_pipe_network_gp1()
    network = PhysicalNetwork()
    inlet = ReservoirG(; pressure_input=true, reservoir_temperature_K=320, area_m2=1e-3)
    add_component!(network, "inlet", inlet, "n0")
    pipe_1 = PipeG(; length_m=5, area_m2=1e-3, hydraulic_diameter_m=0.0357, added_length_m=0.1, roughness_m=15e-6,
        initial_pressure_Pa=2e5, initial_temperature_K=300)
    add_component!(network, "pipe_1", pipe_1, "n0", "n1", "h1")
    add_component!(network, "thermal_resistance", ThermalResistance(; resistance_K_W=0.05), "h1", "hm")
    thermal_mass = ThermalMass(; mass_kg=2, specific_heat_J_kg_K=500, initial_temperature_K=300)
    add_component!(network, "thermal_mass", thermal_mass, "hm")
    pipe_2 = PipeG(; length_m=0.5, area_m2=1e-4, hydraulic_diameter_m=0.0113, added_length_m=0.2, roughness_m=3e-5,
        fluid_inertia=true, initial_pressure_Pa=1.5e5, initial_temperature_K=300)
    add_component!(network, "pipe_2", pipe_2, "n1", "n2", "h2")
    add_component!(network, "flow_sensor", FlowRateSensorG(; energy_flow=true), "n4", "n3")
    add_component!(network, "outlet", ReservoirG(; area_m2=1e-4), "n3")
    add_component!(network, "sensor_1", PressureTemperatureSensorG(; temperature=true), "n1")
    add_component!(network, "sensor_2", PressureTemperatureSensorG(; temperature=true), "n2")
    # Mach 센서는 n2–n4에 직렬로 있고 출력은 마지막이다.
    add_component!(network, "mach_sensor", MachNumberSensorG(; area_m2=1e-4), "n2", "n4")
    return network
end

# GC1: 입력 압력 저장조 (330 K) → 국부 조임 → n1 = 병진 변환기 (질량-스프링-감쇠기, 벽 → 열 저항 → 열 질량)
# → 국부 조임 → n2 = 회전 변환기 (음 방향, 각도 입력, 지정 환경 압력 1.5e5 Pa, 단열, 관성-감쇠기 축).
function gas_pipe_network_gc1()
    network = PhysicalNetwork()
    add_component!(network, "inlet", ReservoirG(; pressure_input=true, reservoir_temperature_K=330, area_m2=1e-4), "n0")
    restriction_1 = LocalRestrictionG(; restriction_type=:fixed, restriction_area_m2=5e-6, area_m2=1e-4)
    add_component!(network, "restriction_1", restriction_1, "n0", "n1")
    translational = TranslationalMechanicalConverterG(; interface_area_m2=1e-3, dead_volume_m3=2e-5, area_A_m2=1e-4,
        initial_displacement_m=0.01, initial_pressure_Pa=2e5, initial_temperature_K=300)
    add_component!(network, "translational", translational, "n1", "m1", "ground", "h1")
    add_component!(network, "mass", Mass(; mass_kg=1), "m1")
    add_component!(network, "spring", TranslationalSpring(; stiffness_N_m=2e4), "m1", "ground")
    add_component!(network, "damper", TranslationalDamper(; damping_N_s_m=20), "m1", "ground")
    add_component!(network, "thermal_resistance", ThermalResistance(; resistance_K_W=2), "h1", "hm")
    thermal_mass = ThermalMass(; mass_kg=0.2, specific_heat_J_kg_K=500, initial_temperature_K=300)
    add_component!(network, "thermal_mass", thermal_mass, "hm")
    restriction_2 = LocalRestrictionG(; restriction_type=:fixed, restriction_area_m2=2e-6, area_m2=1e-4)
    add_component!(network, "restriction_2", restriction_2, "n1", "n2")
    rotational = RotationalMechanicalConverterG(; volume_displacement_m3_rad=2e-5, dead_volume_m3=5e-5,
        area_A_m2=1e-4, orientation=:negative, rotation_spec=:input_signal, environment_spec=:specified,
        environment_pressure_Pa=1.5e5, initial_pressure_Pa=2e5, initial_temperature_K=310)
    add_component!(network, "rotational", rotational, "n2", "sh", "ground", "h2")
    add_component!(network, "inertia", Inertia(; inertia_kg_m2=1e-3), "sh")
    add_component!(network, "rotational_damper", RotationalDamper(; damping_N_m_s_rad=0.02), "sh", "ground")
    add_component!(network, "sensor_1", PressureTemperatureSensorG(; temperature=true), "n1")
    add_component!(network, "motion_sensor", TranslationalMotionSensor(), "m1", "ground")
    add_component!(network, "sensor_2", PressureTemperatureSensorG(; temperature=true), "n2")
    add_component!(network, "rotation_sensor", RotationalMotionSensor(), "sh", "ground")
    return network
end

"""
    build_gas_pipe_network(name)

시험 모델 name ("GP1", "GC1")의 물리 망을 만든다. 출력 순서는 Simscape 기록의 열 순서와 같다.
"""
function build_gas_pipe_network(name)
    if name == "GP1"
        return gas_pipe_network_gp1()
    end
    if name == "GC1"
        return gas_pipe_network_gc1()
    end
    throw(ArgumentError("unknown gas pipe model $name"))
end

"""
    build_gas_pipe_system(name; linear_solver=:dense)

입력 사인파 블록과 망 블록 "net"을 이은 시스템을 만든다.
"""
function build_gas_pipe_system(name; linear_solver=:dense)
    system = BlockSystem()
    inputs = getproperty(GAS_PIPE_INPUTS, Symbol(name))
    # 사례 파일과 같은 블록 순서 (입력 원천 먼저, 망 나중)로 만든다.
    for (k, (amplitude, bias, frequency_Hz, phase_rad)) in enumerate(inputs)
        add_block!(system, "u$k", SineWave(; amplitude, bias, frequency_Hz, phase_rad))
    end
    add_block!(system, "net", NetworkBlock(build_gas_pipe_network(name); linear_solver))
    for k in eachindex(inputs)
        connect!(system, ("u$k", 1), ("net", k))
    end
    return system
end

"""
    gas_pipe_record(name; simscape=true)

기록 CSV (benchmarks/data)의 시각과 출력 (행 = 출력, 열 = 시각)을 읽는다.
`simscape = true`이면 Simscape 기록, false이면 독립 기준해 기록이다.
"""
function gas_pipe_record(name; simscape=true)
    prefix = simscape ? "simscape_gas_pipe_" : "reference_gas_pipe_"
    data = read_csv_numbers(joinpath(@__DIR__, "data", prefix * name * ".csv"))
    return (t=data[:, 1], outputs=permutedims(data[:, 2:end]))
end

"""
    gas_pipe_relative_error(outputs, reference)

출력마다 max|y − y_ref|/max|y_ref|를 구하고 그 최댓값을 반환한다.
"""
function gas_pipe_relative_error(outputs, reference)
    worst = 0.0
    for row in axes(reference, 1)
        scale = maximum(abs, reference[row, :])
        worst = max(worst, maximum(abs, outputs[row, :] .- reference[row, :]) / scale)
    end
    return worst
end

end
