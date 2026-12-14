# 등온 액체 기계 변환기 시험 모델 C1, C2, C3의 시스템과 비교 기준을 제공한다.
module ILConvertersFixtures

using NuriNetwork
using NuriSystem: BlockSystem, SineWave, add_block!, connect!

export IL_CONVERTERS_MODELS, IL_CONVERTERS_STEPS, IL_CONVERTERS_INPUTS, IL_CONVERTERS_END_S,
    IL_CONVERTERS_REFERENCE_LIMITS, IL_CONVERTERS_SIMSCAPE_LIMITS, IL_CONVERTERS_C2_FLUID, build_il_converters_network,
    build_il_converters_system, il_converters_reference, il_converters_relative_error

const IL_CONVERTERS_MODELS = ("C1", "C2", "C3")
const IL_CONVERTERS_STEPS = 200
const IL_CONVERTERS_END_S = 1.0

# 입력 u(t) = A sin(2πνt + φ) + b의 (A, b, ν [Hz], φ [rad]). 망 입력 순서와 같다.
# C1, C3: 압력 원천 [Pa]. C2: 압력 원천 [Pa], 변환기 a의 접면 각도 [rad].
const IL_CONVERTERS_INPUTS = (
    C1=((2.5e5, 3e5, 2.0, 0.0),),
    C2=((2e5, 1e5, 1.0, 0.0), (0.3, -0.6, 0.5, 0.0)),
    C3=((1.5e5, 2e5, 3.0, 0.0),),
)

# C2 물성: 058a I2와 같다 (선형 탄성 계수와 공기 용해).
const IL_CONVERTERS_C2_FLUID = (density_kg_m3=850, bulk_modulus_model=:linear, bulk_modulus_Pa=1.5e9,
    bulk_modulus_gain=6, kinematic_viscosity_m2_s=4e-5, air_fraction=0.01, polytropic_index=1.4,
    air_density_kg_m3=1.225, air_dissolution=true, critical_pressure_Pa=2e6)

# 열은 DOPRI5, BDF, NDF 순이다. 각 열은 rtol 1e-6, 1e-8, 1e-10의 한계다.
# 독립 기준해는 il_converters_reference.m의 ode89 해다 (RelTol 1e-13).
# 한계는 검수 에이전트 측정값 (2026-12-15)의 4배를 유효 숫자 1개로 올린 값이다.
const IL_CONVERTERS_REFERENCE_LIMITS = (
    C1=((6e-5, 6e-7, 6e-9), (3e-4, 6e-6, 2e-7), (3e-4, 6e-6, 2e-7)),
    C2=((2e-4, 2e-6, 2e-8), (6e-4, 2e-5, 4e-7), (6e-4, 2e-5, 4e-7)),
    C3=((4e-5, 3e-7, 2e-9), (7e-5, 3e-6, 3e-8), (5e-5, 3e-6, 3e-8)),
)
# rtol 1e-10에서 simscape_il_converters.m의 ode15s 결과와 비교하는 한계다.
# Simscape 기록의 속도 열은 독립 기준해와 최대 1.0e-7 다르다 (Simscape 쪽 오차). 한계는 Nuri와 Simscape의 차이로 정했다.
const IL_CONVERTERS_SIMSCAPE_LIMITS = (C1=2e-7, C2=4e-7, C3=2e-7)

function il_converters_network_c1()
    network = PhysicalNetwork()
    add_component!(network, "reservoir", ReservoirIL(), "n0")
    add_component!(network, "pressure_source", PressureSourceIL(), "n0", "n1")
    add_component!(network, "flow_sensor", FlowRateSensorIL(), "n1", "n2")
    restriction = LocalRestrictionIL(; restriction_type=:fixed, restriction_area_m2=2e-6)
    add_component!(network, "restriction", restriction, "n2", "n3")
    converter = TranslationalMechanicalConverterIL(; interface_area_m2=1e-3, dead_volume_m3=2e-5,
        initial_displacement_m=0.01)
    add_component!(network, "converter", converter, "n3", "m1", "ground")
    add_component!(network, "mass", Mass(; mass_kg=1), "m1")
    add_component!(network, "spring", TranslationalSpring(; stiffness_N_m=2e4), "m1", "ground")
    add_component!(network, "damper", TranslationalDamper(; damping_N_s_m=20), "m1", "ground")
    add_component!(network, "pressure_sensor", PressureSensorIL(; pressure_measure=:absolute), "n3")
    add_component!(network, "motion_sensor", TranslationalMotionSensor(), "m1", "ground")
    return network
end

function il_converters_network_c2()
    network = PhysicalNetwork()
    add_component!(network, "properties", IsothermalLiquidPropertiesIL(; IL_CONVERTERS_C2_FLUID...), "n0")
    add_component!(network, "reservoir", ReservoirIL(; pressure_spec=:specified, reservoir_pressure_Pa=2e5), "n0")
    add_component!(network, "pressure_source", PressureSourceIL(), "n0", "n1")
    add_component!(network, "inlet_leakage", LaminarLeakageIL(; diameter_m=1e-3, length_m=0.5), "n1", "n2")
    converter_a = RotationalMechanicalConverterIL(; volume_displacement_m3_rad=2e-5, dead_volume_m3=5e-5,
        orientation=:negative, rotation_spec=:input_signal, environment_spec=:specified, environment_pressure_Pa=1.5e5,
        initial_pressure_Pa=2e5)
    add_component!(network, "converter_a", converter_a, "n2", "sh", "ground")
    converter_b = RotationalMechanicalConverterIL(; volume_displacement_m3_rad=1e-5, dead_volume_m3=1e-5,
        initial_angle_rad=0.3, dynamic_compressibility=false, nominal_pressure_Pa=2e5)
    add_component!(network, "converter_b", converter_b, "n3", "sh", "ground")
    add_component!(network, "chamber", ConstantVolumeChamberIL(; volume_m3=1e-4, initial_pressure_Pa=2e5), "n3")
    add_component!(network, "outlet_leakage", LaminarLeakageIL(; diameter_m=1e-3, length_m=0.5), "n3", "n0")
    add_component!(network, "inertia", Inertia(; inertia_kg_m2=1e-3), "sh")
    add_component!(network, "damper", RotationalDamper(; damping_N_m_s_rad=0.02), "sh", "ground")
    add_component!(network, "pressure_sensor_2", PressureSensorIL(; pressure_measure=:absolute), "n2")
    add_component!(network, "pressure_sensor_3", PressureSensorIL(; pressure_measure=:absolute), "n3")
    add_component!(network, "motion_sensor", RotationalMotionSensor(), "sh", "ground")
    return network
end

function il_converters_network_c3()
    network = PhysicalNetwork()
    add_component!(network, "reservoir", ReservoirIL(), "n0")
    add_component!(network, "pressure_source", PressureSourceIL(), "n0", "n1")
    restriction = LocalRestrictionIL(; restriction_type=:fixed, restriction_area_m2=1e-6)
    add_component!(network, "restriction", restriction, "n1", "n2")
    converter_a = TranslationalMechanicalConverterILPB(; interface_area_m2=5e-4, dead_volume_m3=1e-5)
    add_component!(network, "converter_a", converter_a, "ground", "t1", "n2")
    spring = TranslationalSpringPB(; stiffness_N_m=1e4, rest_length_m=0.05, initial_length_m=0.02)
    add_component!(network, "spring", spring, "ground", "t1")
    add_component!(network, "mass", MassPB(; mass_kg=0.5), "t1")
    add_component!(network, "damper", TranslationalDamperPB(; damping_N_s_m=10), "ground", "t1")
    converter_b = TranslationalMechanicalConverterILPB(; interface_area_m2=2e-4, dead_volume_m3=1e-5,
        environment_spec=:specified, environment_pressure_Pa=3e5, dynamic_compressibility=false,
        nominal_pressure_Pa=3e5)
    add_component!(network, "converter_b", converter_b, "t1", "ground", "n3")
    add_component!(network, "chamber", ConstantVolumeChamberIL(; volume_m3=5e-5, initial_pressure_Pa=3e5), "n3")
    add_component!(network, "leakage", LaminarLeakageIL(; diameter_m=5e-4, length_m=0.2), "n3", "n0")
    add_component!(network, "pressure_sensor_2", PressureSensorIL(; pressure_measure=:absolute), "n2")
    add_component!(network, "pressure_sensor_3", PressureSensorIL(; pressure_measure=:absolute), "n3")
    add_component!(network, "motion_sensor", TranslationalMotionSensorPB(; reference=:absolute), "t1")
    return network
end

"""
    build_il_converters_network(name)

C1, C2, C3의 물리망을 만든다. 망 입력과 출력의 순서는 CSV 열 순서와 같다.
"""
function build_il_converters_network(name)
    if name == "C1"
        return il_converters_network_c1()
    elseif name == "C2"
        return il_converters_network_c2()
    elseif name == "C3"
        return il_converters_network_c3()
    end
    throw(ArgumentError("unknown converter model $name"))
end

"""
    build_il_converters_system(name)

망 입력 k에 u_k(t) = A sin(2πνt + φ) + b를 연결한다.
"""
function build_il_converters_system(name)
    inputs = getproperty(IL_CONVERTERS_INPUTS, Symbol(name))
    system = BlockSystem()
    for (k, (amplitude, bias, frequency_Hz, phase_rad)) in enumerate(inputs)
        add_block!(system, "u$k", SineWave(; amplitude, bias, frequency_Hz, phase_rad))
    end
    add_block!(system, "net", NetworkBlock(build_il_converters_network(name)))
    for k in eachindex(inputs)
        connect!(system, ("u$k", 1), ("net", k))
    end
    return system
end

"""
    il_converters_reference(name; simscape=false)

CSV에서 기록 시각 t [s]와 y(t)를 읽는다. 출력 행렬의 행은 CSV의 센서 열이고, 열은 기록 시각이다.
simscape가 true이면 Simscape 기록을 읽는다.
"""
function il_converters_reference(name; simscape=false)
    prefix = simscape ? "simscape_il_converters" : "il_converters_reference"
    header, rows... = readlines(joinpath(@__DIR__, "data", "$(prefix)_$name.csv"))
    records = Matrix{Float64}(undef, length(split(header, ',')), length(rows))
    for (i, row) in enumerate(rows)
        records[:, i] = parse.(Float64, split(row, ','))
    end
    return (times_s=records[1, :], outputs=records[2:end, :])
end

"""
    il_converters_relative_error(outputs, reference)

센서마다 maxᵢ |yᵢ − y_ref,ᵢ| / maxᵢ |y_ref,ᵢ|를 계산한 뒤 가장 큰 값을 반환한다.
"""
function il_converters_relative_error(outputs, reference)
    worst = 0.0
    for (output, expected) in zip(eachrow(outputs), eachrow(reference))
        scale = maximum(abs, expected)
        error = maximum(abs, output .- expected)
        worst = max(worst, error / scale)
    end
    return worst
end

end
