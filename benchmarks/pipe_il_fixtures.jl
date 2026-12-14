# Pipe (IL)와 Liquid Properties Sensor (IL) 시험 모델 P1, P2의 시스템과 비교 기준을 제공한다.
module PipeILFixtures

using NuriNetwork
using NuriSystem: BlockSystem, SineWave, add_block!, connect!

export PIPE_IL_MODELS, PIPE_IL_STEPS, PIPE_IL_INPUTS, PIPE_IL_END_S, PIPE_IL_REFERENCE_LIMITS, PIPE_IL_SIMSCAPE_LIMITS,
    PIPE_IL_P2_FLUID, build_pipe_il_network, build_pipe_il_system, pipe_il_reference, pipe_il_relative_error

const PIPE_IL_MODELS = ("P1", "P2")
const PIPE_IL_STEPS = 200
const PIPE_IL_END_S = (P1=2.0, P2=2.0)

# 입력 u(t) = A sin(2πνt + φ) + b의 (A, b, ν [Hz], φ [rad]). 망 입력 순서와 같다.
# P1: 압력 원천 p_B − p_A [Pa]. P2: 압력 원천 [Pa], 저장조 압력 [Pa].
const PIPE_IL_INPUTS = (
    P1=((3e5, 0.0, 1.0, 0.0),),
    P2=((2.5e5, 1e5, 2.0, 0.0), (5e4, 1.5e5, 0.5, 0.0)),
)

# P2 물성: 058a I2와 같다 (선형 탄성 계수와 공기 용해).
const PIPE_IL_P2_FLUID = (density_kg_m3=850, bulk_modulus_model=:linear, bulk_modulus_Pa=1.5e9,
    bulk_modulus_gain=6, kinematic_viscosity_m2_s=4e-5, air_fraction=0.01, polytropic_index=1.4,
    air_density_kg_m3=1.225, air_dissolution=true, critical_pressure_Pa=2e6)

# 열은 DOPRI5, BDF, NDF 순이다. 각 열은 rtol 1e-6, 1e-8, 1e-10의 한계다.
# 독립 기준해는 pipe_il_reference.m의 ode89 해다 (RelTol 1e-13).
# 한계는 검수 에이전트 측정값 (2026-12-14)의 4배를 유효 숫자 1개로 올린 값이다.
const PIPE_IL_REFERENCE_LIMITS = (
    P1=((2e-4, 7e-7, 9e-10), (3e-5, 2e-7, 4e-9), (3e-4, 2e-7, 3e-8)),
    P2=((2e-5, 2e-7, 9e-10), (3e-5, 5e-7, 2e-8), (3e-5, 5e-7, 2e-8)),
)
# rtol 1e-10에서 simscape_pipe_il.m의 ode15s 결과와 비교하는 한계다.
const PIPE_IL_SIMSCAPE_LIMITS = (P1=3e-8, P2=1e-8)

function pipe_il_network_p1()
    network = PhysicalNetwork()
    add_component!(network, "reservoir", ReservoirIL(; pressure_spec=:specified, reservoir_pressure_Pa=5e5), "n0")
    add_component!(network, "pressure_source", PressureSourceIL(), "n0", "n1")
    add_component!(network, "flow_sensor", FlowRateSensorIL(), "n1", "n2")
    compressible = PipeIL(; length_m=10, area_m2=1e-4, hydraulic_diameter_m=0.0113, added_length_m=1,
        roughness_m=15e-6, initial_pressure_Pa=5e5)
    add_component!(network, "compressible_pipe", compressible, "n2", "n3")
    rigid = PipeIL(; length_m=5, area_m2=2e-4, hydraulic_diameter_m=0.016, added_length_m=0.5, roughness_m=5e-5,
        dynamic_compressibility=false)
    add_component!(network, "rigid_pipe", rigid, "n3", "n4")
    add_component!(network, "outlet", ReservoirIL(; pressure_spec=:specified, reservoir_pressure_Pa=5e5), "n4")
    sensor = LiquidPropertiesSensorIL(; bulk_modulus=true, entrained_air=true, dynamic_viscosity=true,
        kinematic_viscosity=true)
    add_component!(network, "properties_sensor", sensor, "n3")
    return network
end

function pipe_il_network_p2()
    network = PhysicalNetwork()
    add_component!(network, "properties", IsothermalLiquidPropertiesIL(; PIPE_IL_P2_FLUID...), "n0")
    add_component!(network, "reservoir", ReservoirIL(; pressure_spec=:specified, reservoir_pressure_Pa=2e5), "n0")
    add_component!(network, "pressure_source", PressureSourceIL(), "n0", "n1")
    inertia = PipeIL(; length_m=20, area_m2=5e-5, hydraulic_diameter_m=0.008, added_length_m=0, roughness_m=15e-6,
        fluid_inertia=true, initial_pressure_Pa=2e5, initial_mass_flow_kg_s=1e-3)
    add_component!(network, "inertia_pipe", inertia, "n1", "n2")
    add_component!(network, "chamber", ConstantVolumeChamberIL(; volume_m3=5e-4, initial_pressure_Pa=2e5), "n2")
    compressible = PipeIL(; length_m=3, area_m2=2e-5, hydraulic_diameter_m=0.005, added_length_m=0.2,
        roughness_m=15e-6, initial_pressure_Pa=1.8e5)
    add_component!(network, "compressible_pipe", compressible, "n3", "n4")
    add_component!(network, "outlet", ReservoirIL(; pressure_input=true), "n4")
    add_component!(network, "properties_sensor", LiquidPropertiesSensorIL(; bulk_modulus=true, entrained_air=true), "n1")
    add_component!(network, "pressure_sensor", PressureSensorIL(; pressure_measure=:absolute), "n2")
    add_component!(network, "flow_sensor", FlowRateSensorIL(), "n2", "n3")
    return network
end

"""
    build_pipe_il_network(name)

P1, P2의 물리망을 만든다. 망 입력과 출력의 순서는 CSV 열 순서와 같다.
"""
function build_pipe_il_network(name)
    if name == "P1"
        return pipe_il_network_p1()
    elseif name == "P2"
        return pipe_il_network_p2()
    end
    throw(ArgumentError("unknown pipe model $name"))
end

"""
    build_pipe_il_system(name)

망 입력 k에 u_k(t) = A sin(2πνt + φ) + b를 연결한다.
"""
function build_pipe_il_system(name)
    inputs = getproperty(PIPE_IL_INPUTS, Symbol(name))
    system = BlockSystem()
    for (k, (amplitude, bias, frequency_Hz, phase_rad)) in enumerate(inputs)
        add_block!(system, "u$k", SineWave(; amplitude, bias, frequency_Hz, phase_rad))
    end
    add_block!(system, "net", NetworkBlock(build_pipe_il_network(name)))
    for k in eachindex(inputs)
        connect!(system, ("u$k", 1), ("net", k))
    end
    return system
end

"""
    pipe_il_reference(name; simscape=false)

CSV에서 기록 시각 t [s]와 y(t)를 읽는다. 출력 행렬의 행은 CSV의 센서 열이고, 열은 기록 시각이다.
simscape가 true이면 Simscape 기록을 읽는다.
"""
function pipe_il_reference(name; simscape=false)
    prefix = simscape ? "simscape_pipe_il" : "pipe_il_reference"
    header, rows... = readlines(joinpath(@__DIR__, "data", "$(prefix)_$name.csv"))
    records = Matrix{Float64}(undef, length(split(header, ',')), length(rows))
    for (i, row) in enumerate(rows)
        records[:, i] = parse.(Float64, split(row, ','))
    end
    return (times_s=records[1, :], outputs=records[2:end, :])
end

"""
    pipe_il_relative_error(outputs, reference)

센서마다 maxᵢ |yᵢ − y_ref,ᵢ| / maxᵢ |y_ref,ᵢ|를 계산한 뒤 가장 큰 값을 반환한다.
"""
function pipe_il_relative_error(outputs, reference)
    worst = 0.0
    for (output, expected) in zip(eachrow(outputs), eachrow(reference))
        scale = maximum(abs, expected)
        error = maximum(abs, output .- expected)
        worst = max(worst, error / scale)
    end
    return worst
end

end
