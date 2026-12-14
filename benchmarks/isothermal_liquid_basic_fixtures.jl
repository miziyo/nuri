# 등온 액체 기본 망 시험 모델 I1, I2의 시스템과 비교 기준을 제공한다.
module IsothermalLiquidBasicFixtures

using NuriNetwork
using NuriSystem: BlockSystem, SineWave, add_block!, connect!

export ISOTHERMAL_LIQUID_BASIC_MODELS, ISOTHERMAL_LIQUID_BASIC_STEPS, ISOTHERMAL_LIQUID_BASIC_INPUTS,
    ISOTHERMAL_LIQUID_BASIC_END_S, ISOTHERMAL_LIQUID_BASIC_REFERENCE_LIMITS, ISOTHERMAL_LIQUID_BASIC_SIMSCAPE_LIMITS,
    ISOTHERMAL_LIQUID_I2_FLUID, build_isothermal_liquid_basic_network, build_isothermal_liquid_basic_system,
    isothermal_liquid_basic_reference, isothermal_liquid_basic_relative_error

const ISOTHERMAL_LIQUID_BASIC_MODELS = ("I1", "I2")
const ISOTHERMAL_LIQUID_BASIC_STEPS = 200
const ISOTHERMAL_LIQUID_BASIC_END_S = (I1=2.0, I2=3.0)

# 입력 u(t) = A sin(2πνt + φ) + b의 (A, b, ν [Hz], φ [rad]). 망 입력 순서와 같다.
# I1: 압력 원천 p_B − p_A [Pa]. I2: 부피 유량 [m³/s], 조임 면적 [m²], 저장조 압력 [Pa].
const ISOTHERMAL_LIQUID_BASIC_INPUTS = (
    I1=((5e5, 6e5, 1.0, 0.0),),
    I2=((2e-5, 0.0, 0.5, 0.0), (1.5e-6, 2e-6, 1.0, 0.0), (5e4, 1.5e5, 0.5, 0.0)),
)

# I2 물성: 선형 탄성 계수와 공기 용해.
const ISOTHERMAL_LIQUID_I2_FLUID = (density_kg_m3=850, bulk_modulus_model=:linear, bulk_modulus_Pa=1.5e9,
    bulk_modulus_gain=6, kinematic_viscosity_m2_s=4e-5, air_fraction=0.01, polytropic_index=1.4,
    air_density_kg_m3=1.225, air_dissolution=true, critical_pressure_Pa=2e6)

# 열은 DOPRI5, BDF, NDF 순이다. 각 열은 rtol 1e-6, 1e-8, 1e-10의 한계다.
# 독립 기준해는 isothermal_liquid_basic_reference.m의 ode89 해다 (RelTol 1e-13).
# 한계는 검수 에이전트 측정값 (2026-12-14)의 4배를 유효 숫자 1개로 올린 값이다.
const ISOTHERMAL_LIQUID_BASIC_REFERENCE_LIMITS = (
    I1=((6e-5, 7e-7, 6e-9), (1e-5, 3e-7, 6e-9), (9e-6, 1e-7, 5e-9)),
    I2=((3e-4, 5e-6, 2e-8), (2e-5, 3e-7, 7e-9), (2e-5, 3e-7, 7e-9)),
)
# rtol 1e-10에서 simscape_isothermal_liquid_basic.m의 ode15s 결과와 비교하는 한계다.
const ISOTHERMAL_LIQUID_BASIC_SIMSCAPE_LIMITS = (I1=9e-9, I2=2e-8)

function isothermal_liquid_network_i1()
    network = PhysicalNetwork()
    add_component!(network, "reservoir", ReservoirIL(), "n0")
    add_component!(network, "pressure_source", PressureSourceIL(), "n0", "n1")
    add_component!(network, "flow_sensor", FlowRateSensorIL(; sensor_type=:mass_volumetric), "n1", "n2")
    restriction = LocalRestrictionIL(; restriction_type=:fixed, restriction_area_m2=1e-5, discharge_coefficient=0.64,
        critical_reynolds=150)
    add_component!(network, "restriction", restriction, "n2", "n3")
    add_component!(network, "chamber", ConstantVolumeChamberIL(; volume_m3=1e-3, initial_pressure_Pa=101325), "n3")
    resistance = FlowResistanceIL(; nominal_pressure_drop_Pa=1e5, nominal_mass_flow_kg_s=0.05, laminar_fraction=1e-3)
    add_component!(network, "resistance", resistance, "n3", "n0")
    add_component!(network, "leakage", LaminarLeakageIL(; diameter_m=1e-3, length_m=5), "n3", "n0")
    add_component!(network, "infinite", InfiniteFlowResistanceIL(), "n3", "n0")
    add_component!(network, "cap", CapIL(), "n3")
    add_component!(network, "pressure_sensor", PressureSensorIL(; pressure_measure=:absolute), "n3")
    return network
end

function isothermal_liquid_network_i2()
    network = PhysicalNetwork()
    add_component!(network, "properties", IsothermalLiquidPropertiesIL(; ISOTHERMAL_LIQUID_I2_FLUID...), "n0")
    add_component!(network, "reservoir", ReservoirIL(; pressure_spec=:specified, reservoir_pressure_Pa=2e5), "n0")
    add_component!(network, "volume_source", FlowRateSourceIL(; flow_type=:volumetric), "n0", "n1")
    add_component!(network, "flow_sensor", FlowRateSensorIL(; sensor_type=:volumetric), "n1", "n2")
    add_component!(network, "chamber", ConstantVolumeChamberIL(; volume_m3=2e-4, initial_pressure_Pa=3e5), "n2")
    restriction = LocalRestrictionIL(; minimum_area_m2=1e-6, maximum_area_m2=3e-6, port_area_m2=1e-5,
        discharge_coefficient=0.7, critical_reynolds=100, pressure_recovery=true)
    add_component!(network, "restriction", restriction, "n2", "n3")
    add_component!(network, "outlet", ReservoirIL(; pressure_input=true), "n3")
    annular = LaminarLeakageIL(; cross_section_geometry=:annular, inner_diameter_m=1e-3, outer_diameter_m=1.2e-3,
        length_m=0.1)
    add_component!(network, "annular_leakage", annular, "n2", "n0")
    custom = LaminarLeakageIL(; cross_section_geometry=:custom, resistance_Pa_s_m3=5e9)
    add_component!(network, "custom_leakage", custom, "n2", "n3")
    mass_source = FlowRateSourceIL(; source_type=:constant, mass_flow_kg_s=2e-3)
    add_component!(network, "mass_source", mass_source, "n3", "n2")
    add_component!(network, "gauge", PressureSensorIL(; pressure_measure=:gauge), "n2")
    add_component!(network, "difference", PressureSensorIL(), "n2", "n3")
    return network
end

"""
    build_isothermal_liquid_basic_network(name)

I1, I2의 물리망을 만든다. 망 입력과 출력의 순서는 CSV 열 순서와 같다.
"""
function build_isothermal_liquid_basic_network(name)
    if name == "I1"
        return isothermal_liquid_network_i1()
    elseif name == "I2"
        return isothermal_liquid_network_i2()
    end
    throw(ArgumentError("unknown isothermal liquid model $name"))
end

"""
    build_isothermal_liquid_basic_system(name)

망 입력 k에 u_k(t) = A sin(2πνt + φ) + b를 연결한다.
"""
function build_isothermal_liquid_basic_system(name)
    inputs = getproperty(ISOTHERMAL_LIQUID_BASIC_INPUTS, Symbol(name))
    system = BlockSystem()
    for (k, (amplitude, bias, frequency_Hz, phase_rad)) in enumerate(inputs)
        add_block!(system, "u$k", SineWave(; amplitude, bias, frequency_Hz, phase_rad))
    end
    add_block!(system, "net", NetworkBlock(build_isothermal_liquid_basic_network(name)))
    for k in eachindex(inputs)
        connect!(system, ("u$k", 1), ("net", k))
    end
    return system
end

"""
    isothermal_liquid_basic_reference(name; simscape=false)

CSV에서 기록 시각 t [s]와 y(t)를 읽는다. 출력 행렬의 행은 CSV의 센서 열이고, 열은 기록 시각이다.
simscape가 true이면 Simscape 기록을 읽는다.
"""
function isothermal_liquid_basic_reference(name; simscape=false)
    prefix = simscape ? "simscape_isothermal_liquid_basic" : "isothermal_liquid_basic_reference"
    header, rows... = readlines(joinpath(@__DIR__, "data", "$(prefix)_$name.csv"))
    records = Matrix{Float64}(undef, length(split(header, ',')), length(rows))
    for (i, row) in enumerate(rows)
        records[:, i] = parse.(Float64, split(row, ','))
    end
    return (times_s=records[1, :], outputs=records[2:end, :])
end

"""
    isothermal_liquid_basic_relative_error(outputs, reference)

센서마다 maxᵢ |yᵢ − y_ref,ᵢ| / maxᵢ |y_ref,ᵢ|를 계산한 뒤 가장 큰 값을 반환한다.
"""
function isothermal_liquid_basic_relative_error(outputs, reference)
    worst = 0.0
    for (output, expected) in zip(eachrow(outputs), eachrow(reference))
        scale = maximum(abs, expected)
        error = maximum(abs, output .- expected)
        worst = max(worst, error / scale)
    end
    return worst
end

end
