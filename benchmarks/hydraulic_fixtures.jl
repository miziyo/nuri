# 유압 (Hydraulic) 시험 모델 H1~H5의 시스템과 비교 기준을 제공한다 (058d: H1~H3, 058f: 유압-기계 변환기 H4, H5).
module HydraulicFixtures

using NuriNetwork
using NuriSystem: BlockSystem, SineWave, add_block!, connect!

export HYDRAULIC_MODELS, HYDRAULIC_STEPS, HYDRAULIC_INPUTS, HYDRAULIC_END_S, HYDRAULIC_REFERENCE_LIMITS,
    HYDRAULIC_SIMSCAPE_LIMITS, HYDRAULIC_FLUIDS, build_hydraulic_network, build_hydraulic_system,
    hydraulic_reference, hydraulic_relative_error

const HYDRAULIC_MODELS = ("H1", "H2", "H3", "H4", "H5")
const HYDRAULIC_STEPS = 200
const HYDRAULIC_END_S = 1.0

# 입력 u(t) = A sin(2πνt + φ) + b의 (A, b, ν [Hz], φ [rad]). 망 입력 순서와 같다.
# H1: 압력 원천 [Pa], 가변 조임 넓이 [m²], 피스톤 변위 [m]. H2: 유량 원천 [m³/s], 가변 체적 [m³].
# H3: 질량 유량 원천 [kg/s]. H4: 압력 원천 [Pa]. H5: 압력 원천 [Pa], 변환기 b의 축 각도 [rad].
const HYDRAULIC_INPUTS = (
    H1=((3e6, 5e6, 2.0, 0.0), (8e-7, 1e-6, 1.0, 0.0), (0.02, 0.0, 1.5, 0.0)),
    H2=((3e-4, 2e-4, 1.0, 0.0), (1e-4, 2e-4, 2.0, 0.0)),
    H3=((2e-3, 0.0, 1.0, 0.0),),
    H4=((1.5e6, 2e6, 2.0, 0.0),),
    H5=((1e6, 2e6, 1.0, 0.0), (0.3, 0.5, 0.5, 0.0)),
)

# 모델마다 기본값이 아닌 유체를 써서 모든 블록이 망의 유체를 받는지 확인한다.
const HYDRAULIC_FLUIDS = (
    H1=(density_kg_m3=870, kinematic_viscosity_m2_s=3e-5, bulk_modulus_Pa=1.2e9, air_fraction=0.01),
    H2=(density_kg_m3=880, kinematic_viscosity_m2_s=1.5e-5, bulk_modulus_Pa=1e9, air_fraction=0.008),
    H3=(density_kg_m3=900, kinematic_viscosity_m2_s=2e-5, bulk_modulus_Pa=1.4e9, air_fraction=0.002),
    H4=(density_kg_m3=860, kinematic_viscosity_m2_s=2.5e-5, bulk_modulus_Pa=1.3e9, air_fraction=0.006),
    H5=(density_kg_m3=875, kinematic_viscosity_m2_s=2e-5, bulk_modulus_Pa=1.1e9, air_fraction=0.004),
)

# 열은 DOPRI5, BDF, NDF 순이다. 각 열은 rtol 1e-6, 1e-8, 1e-10의 한계다.
# 독립 기준해는 hydraulic_reference.m의 ode89 해다 (RelTol 1e-13).
# 한계는 검수 에이전트 측정값 (2026-12-15)의 4배를 유효 숫자 1개로 올린 값이다 (H4, H5는 058f에서 측정).
const HYDRAULIC_REFERENCE_LIMITS = (
    H1=((2e-5, 2e-7, 9e-10), (4e-6, 6e-8, 2e-9), (5e-6, 6e-8, 2e-9)),
    H2=((4e-6, 2e-7, 7e-9), (2e-5, 4e-7, 8e-9), (2e-5, 5e-7, 8e-9)),
    H3=((5e-6, 4e-8, 3e-10), (6e-6, 1e-7, 3e-9), (7e-6, 2e-7, 3e-9)),
    H4=((6e-5, 2e-7, 8e-10), (2e-5, 4e-7, 4e-9), (2e-5, 4e-7, 6e-9)),
    H5=((8e-5, 1e-6, 6e-9), (4e-6, 2e-7, 3e-9), (4e-6, 2e-7, 3e-9)),
)
# rtol 1e-10에서 simscape_hydraulic.m의 ode15s 결과와 비교하는 한계다.
const HYDRAULIC_SIMSCAPE_LIMITS = (H1=2e-9, H2=7e-9, H3=3e-9, H4=7e-9, H5=2e-8)

function hydraulic_network_h1()
    network = PhysicalNetwork()
    add_component!(network, "fluid", CustomHydraulicFluid(; HYDRAULIC_FLUIDS.H1...), "n1")
    add_component!(network, "pressure_source", HydraulicPressureSource(), "ground", "n0")
    add_component!(network, "flow_sensor", HydraulicFlowRateSensor(), "n0", "n1")
    orifice = ConstantAreaHydraulicOrifice(; area_m2=2e-6)
    add_component!(network, "orifice", orifice, "n1", "n2")
    add_component!(network, "chamber", ConstantVolumeHydraulicChamber(; volume_m3=1e-4), "n2")
    variable_orifice = VariableAreaHydraulicOrifice(; laminar_spec=:reynolds)
    add_component!(network, "variable_orifice", variable_orifice, "n2", "n3")
    piston_chamber = HydraulicPistonChamber(; piston_area_m2=5e-4, initial_position_m=0.05, dead_volume_m3=1e-5)
    add_component!(network, "piston_chamber", piston_chamber, "n3")
    add_component!(network, "resistance", LinearHydraulicResistance(; resistance_Pa_s_m3=2e10), "n3", "ground")
    add_component!(network, "pressure_sensor_2", HydraulicPressureSensor(), "n2", "ground")
    add_component!(network, "pressure_sensor_3", HydraulicPressureSensor(), "n3", "ground")
    return network
end

function hydraulic_network_h2()
    network = PhysicalNetwork()
    add_component!(network, "fluid", CustomHydraulicFluid(; HYDRAULIC_FLUIDS.H2...), "n1")
    add_component!(network, "flow_source", HydraulicFlowRateSource(), "ground", "n1")
    chamber = ConstantVolumeHydraulicChamber(; chamber_specification=:cylinder, diameter_m=0.02, length_m=0.5,
        wall_type=:compliant, pressure_diameter_coefficient_m_Pa=2e-11, time_constant_s=0.02)
    add_component!(network, "chamber", chamber, "n1")
    add_component!(network, "inertia", FluidInertia(; area_m2=1e-4, length_m=2, initial_flow_rate_m3_s=2e-4), "n1", "n2")
    add_component!(network, "flow_sensor", HydraulicFlowRateSensor(), "n2", "n4")
    tube = HydraulicResistiveTube(; diameter_m=0.008, length_m=3, added_length_m=0.5, roughness_m=2e-5)
    add_component!(network, "tube", tube, "n4", "n3")
    add_component!(network, "variable_chamber", VariableHydraulicChamber(; dead_volume_m3=5e-5), "n3")
    orifice = ConstantAreaHydraulicOrifice(; area_m2=2e-5, laminar_spec=:reynolds)
    add_component!(network, "orifice", orifice, "n3", "ground")
    add_component!(network, "pressure_sensor_1", HydraulicPressureSensor(), "n1", "ground")
    add_component!(network, "pressure_sensor_3", HydraulicPressureSensor(), "n3", "ground")
    return network
end

function hydraulic_network_h3()
    network = PhysicalNetwork()
    add_component!(network, "fluid", CustomHydraulicFluid(; HYDRAULIC_FLUIDS.H3...), "n1")
    add_component!(network, "pressure_source", HydraulicPressureSource(; source_type=:constant, pressure_Pa=2e6), "ground", "n1")
    add_component!(network, "resistance", LinearHydraulicResistance(; resistance_Pa_s_m3=1e10), "n1", "n2")
    chamber = ConstantVolumeHydraulicChamber(; chamber_specification=:cylinder, diameter_m=0.02, length_m=0.3)
    add_component!(network, "chamber", chamber, "n2")
    add_component!(network, "cap", HydraulicCap(), "n2")
    constant_mass_source = HydraulicMassFlowRateSource(; source_type=:constant, mass_flow_kg_s=5e-3)
    add_component!(network, "constant_mass_source", constant_mass_source, "ground", "n2")
    add_component!(network, "mass_source", HydraulicMassFlowRateSource(), "n2", "n3")
    constant_flow_source = HydraulicFlowRateSource(; source_type=:constant, flow_rate_m3_s=1e-5)
    add_component!(network, "constant_flow_source", constant_flow_source, "ground", "n3")
    add_component!(network, "infinite_resistance", InfiniteHydraulicResistance(), "n1", "n3")
    add_component!(network, "interface", InterfaceHIL(), "n3", "m1")
    add_component!(network, "il_chamber", ConstantVolumeChamberIL(; volume_m3=2e-4, initial_pressure_Pa=3e5), "m1")
    add_component!(network, "il_leakage", LaminarLeakageIL(; diameter_m=1e-3, length_m=0.5), "m1", "m0")
    add_component!(network, "il_reservoir", ReservoirIL(), "m0")
    add_component!(network, "pressure_sensor_2", HydraulicPressureSensor(), "n2", "ground")
    add_component!(network, "pressure_sensor_3", HydraulicPressureSensor(), "n3", "ground")
    add_component!(network, "il_pressure_sensor", PressureSensorIL(; pressure_measure=:absolute), "m1")
    return network
end

# 병진 변환기 a (압축성, 위치 계산)와 b (압축성 없음, 음 방향)가 질량 m1을 함께 민다.
function hydraulic_network_h4()
    network = PhysicalNetwork()
    add_component!(network, "fluid", CustomHydraulicFluid(; HYDRAULIC_FLUIDS.H4...), "n1")
    add_component!(network, "pressure_source", HydraulicPressureSource(), "ground", "n0")
    add_component!(network, "flow_sensor", HydraulicFlowRateSensor(), "n0", "n1")
    orifice = ConstantAreaHydraulicOrifice(; area_m2=1e-5, laminar_spec=:reynolds, critical_reynolds=12)
    add_component!(network, "orifice", orifice, "n1", "n2")
    converter_a = TranslationalHydroMechanicalConverter(; piston_area_m2=1e-3, compressibility=true,
        initial_position_m=0.01, dead_volume_m3=2e-5)
    add_component!(network, "converter_a", converter_a, "n2", "m1", "ground")
    converter_b = TranslationalHydroMechanicalConverter(; piston_area_m2=4e-4, orientation=:negative)
    add_component!(network, "converter_b", converter_b, "n3", "m1", "ground")
    add_component!(network, "chamber", ConstantVolumeHydraulicChamber(; volume_m3=1e-4), "n3")
    add_component!(network, "resistance", LinearHydraulicResistance(; resistance_Pa_s_m3=2e9), "n3", "n4")
    supply = HydraulicPressureSource(; source_type=:constant, pressure_Pa=1e6)
    add_component!(network, "supply", supply, "ground", "n4")
    add_component!(network, "mass", Mass(; mass_kg=2), "m1")
    add_component!(network, "spring", TranslationalSpring(; stiffness_N_m=5e4), "m1", "ground")
    add_component!(network, "damper", TranslationalDamper(; damping_N_s_m=400), "m1", "ground")
    add_component!(network, "pressure_sensor_2", HydraulicPressureSensor(), "n2", "ground")
    add_component!(network, "pressure_sensor_3", HydraulicPressureSensor(), "n3", "ground")
    add_component!(network, "motion_sensor", TranslationalMotionSensor(), "m1", "ground")
    return network
end

# 회전 변환기 a (압축성, 각도 계산, 음 방향), b (압축성, 입력 각도), c (압축성 없음)가 축 sh를 함께 돌린다.
function hydraulic_network_h5()
    network = PhysicalNetwork()
    add_component!(network, "fluid", CustomHydraulicFluid(; HYDRAULIC_FLUIDS.H5...), "n1")
    add_component!(network, "pressure_source", HydraulicPressureSource(), "ground", "n0")
    add_component!(network, "flow_sensor", HydraulicFlowRateSensor(), "n0", "n1")
    orifice = ConstantAreaHydraulicOrifice(; area_m2=1e-5, laminar_pressure_ratio=0.999)
    add_component!(network, "orifice", orifice, "n1", "n2")
    converter_a = RotationalHydroMechanicalConverter(; displacement_m3_rad=2e-5, orientation=:negative,
        compressibility=true, initial_angle_rad=2.0, dead_volume_m3=5e-5, initial_pressure_Pa=1e5)
    add_component!(network, "converter_a", converter_a, "n2", "sh", "ground")
    converter_b = RotationalHydroMechanicalConverter(; displacement_m3_rad=1e-5, compressibility=true,
        rotation_spec=:input_signal, dead_volume_m3=2e-5, initial_pressure_Pa=2e6)
    add_component!(network, "converter_b", converter_b, "n3", "sh", "ground")
    add_component!(network, "resistance", LinearHydraulicResistance(; resistance_Pa_s_m3=2e9), "n3", "n4")
    supply = HydraulicPressureSource(; source_type=:constant, pressure_Pa=2e6)
    add_component!(network, "supply", supply, "ground", "n4")
    add_component!(network, "converter_c", RotationalHydroMechanicalConverter(; displacement_m3_rad=5e-6), "n4", "sh", "ground")
    add_component!(network, "inertia", Inertia(; inertia_kg_m2=2e-3), "sh")
    add_component!(network, "spring", RotationalSpring(; stiffness_N_m_rad=50), "sh", "ground")
    add_component!(network, "damper", RotationalDamper(; damping_N_m_s_rad=0.5), "sh", "ground")
    add_component!(network, "pressure_sensor_2", HydraulicPressureSensor(), "n2", "ground")
    add_component!(network, "pressure_sensor_3", HydraulicPressureSensor(), "n3", "ground")
    add_component!(network, "motion_sensor", RotationalMotionSensor(), "sh", "ground")
    return network
end

"""
    build_hydraulic_network(name)

H1~H5의 물리망을 만든다. 망 입력과 출력의 순서는 CSV 열 순서와 같다.
"""
function build_hydraulic_network(name)
    if name == "H1"
        return hydraulic_network_h1()
    elseif name == "H2"
        return hydraulic_network_h2()
    elseif name == "H3"
        return hydraulic_network_h3()
    elseif name == "H4"
        return hydraulic_network_h4()
    elseif name == "H5"
        return hydraulic_network_h5()
    end
    throw(ArgumentError("unknown hydraulic model $name"))
end

"""
    build_hydraulic_system(name)

망 입력 k에 u_k(t) = A sin(2πνt + φ) + b를 연결한다.
"""
function build_hydraulic_system(name)
    inputs = getproperty(HYDRAULIC_INPUTS, Symbol(name))
    system = BlockSystem()
    for (k, (amplitude, bias, frequency_Hz, phase_rad)) in enumerate(inputs)
        add_block!(system, "u$k", SineWave(; amplitude, bias, frequency_Hz, phase_rad))
    end
    add_block!(system, "net", NetworkBlock(build_hydraulic_network(name)))
    for k in eachindex(inputs)
        connect!(system, ("u$k", 1), ("net", k))
    end
    return system
end

"""
    hydraulic_reference(name; simscape=false)

CSV에서 기록 시각 t [s]와 y(t)를 읽는다. 출력 행렬의 행은 CSV의 센서 열이고, 열은 기록 시각이다.
simscape가 true이면 Simscape 기록을 읽는다.
"""
function hydraulic_reference(name; simscape=false)
    prefix = simscape ? "simscape_hydraulic" : "hydraulic_reference"
    header, rows... = readlines(joinpath(@__DIR__, "data", "$(prefix)_$name.csv"))
    records = Matrix{Float64}(undef, length(split(header, ',')), length(rows))
    for (i, row) in enumerate(rows)
        records[:, i] = parse.(Float64, split(row, ','))
    end
    return (times_s=records[1, :], outputs=records[2:end, :])
end

"""
    hydraulic_relative_error(outputs, reference)

센서마다 maxᵢ |yᵢ − y_ref,ᵢ| / maxᵢ |y_ref,ᵢ|를 계산한 뒤 가장 큰 값을 반환한다.
"""
function hydraulic_relative_error(outputs, reference)
    worst = 0.0
    for (output, expected) in zip(eachrow(outputs), eachrow(reference))
        scale = maximum(abs, expected)
        error = maximum(abs, output .- expected)
        worst = max(worst, error / scale)
    end
    return worst
end

end
