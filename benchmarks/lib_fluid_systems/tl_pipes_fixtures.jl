# 작업 501i Fluids Pipe (TL)의 시험 모델 T1 (분할 1), T3 (분할 3)이다.
# 작업 059b 시험 모델 P1에서 관 1만 Fluids Pipe (TL) (사용자 지정 단면 S 1e-4 m², D_h 0.0113 m)로 바꿨다.
# 기준해는 분할마다 Foundation `PipeTL`을 손으로 이어 붙인 회로다. `PipeTL`은 작업 059b에서 독립 기준해와
# Simscape로 검증했으므로, 여기서는 분할 연결 (길이·추가 길이 L/N, 안쪽 마디, 열 포트 공유)을 확인한다.
module TLPipesFixtures

using NuriNetwork
using NuriSystem: BlockSystem, SineWave, add_block!, connect!

include(joinpath(dirname(@__DIR__), "thermal_liquid_pipe_fixtures.jl"))
using .ThermalLiquidPipeFixtures: read_csv_numbers, thermal_liquid_water_table_keywords

export TL_PIPES_MODELS, TL_PIPES_SEGMENTS, TL_PIPES_STEPS, TL_PIPES_END_S, build_tl_pipes_system, tl_pipes_simscape,
    tl_pipes_relative_error

const TL_PIPES_MODELS = ("T1", "T3")
const TL_PIPES_SEGMENTS = (T1=1, T3=3)
const TL_PIPES_STEPS = 200
const TL_PIPES_END_S = 2.0
# 관 1: L 10 m, S 1e-4 m², D_h 0.0113 m, 추가 길이 0.5 m, ε 50 µm, 시작 2e5 Pa, 320 K.
const PIPE_1 = (length_m=10.0, area_m2=1e-4, hydraulic_diameter_m=0.0113, added_length_m=0.5, roughness_m=5e-5,
    initial_pressure_Pa=2e5, initial_temperature_K=320.0)

# 관 1을 넣는다. manual = true이면 분할마다 `PipeTL`을 손으로 잇는다 (기준해).
function add_pipe_1!(network, segments, manual)
    if manual
        for i in 1:segments
            left = i == 1 ? "n0" : "m$(i - 1)"
            right = i == segments ? "n1" : "m$i"
            segment = PipeTL(; length_m=PIPE_1.length_m / segments, area_m2=PIPE_1.area_m2,
                hydraulic_diameter_m=PIPE_1.hydraulic_diameter_m, added_length_m=PIPE_1.added_length_m / segments,
                roughness_m=PIPE_1.roughness_m, initial_pressure_Pa=PIPE_1.initial_pressure_Pa,
                initial_temperature_K=PIPE_1.initial_temperature_K)
            add_component!(network, "pipe_1_$i", segment, left, right, "h1")
        end
        return nothing
    end
    pipe = FluidsPipeTL(; segments, geometry=:custom, length_m=PIPE_1.length_m, area_m2=PIPE_1.area_m2,
        hydraulic_diameter_m=PIPE_1.hydraulic_diameter_m, added_length_m=PIPE_1.added_length_m,
        roughness_m=PIPE_1.roughness_m, initial_pressure_Pa=PIPE_1.initial_pressure_Pa,
        initial_temperature_K=PIPE_1.initial_temperature_K)
    add_component!(network, "pipe_1", pipe, "n0", "n1", "h1")
    return nothing
end

# 저장조 n0 (3e5 Pa, 340 K) → 관 1 (벽 h1은 열 질량) → n1 → 관 2 (관성, 단열) → n2 → 유량 센서 → 입력 압력 저장조 n3 (300 K).
# 출력: ṁ, Φ (센서), p1, T1, p2, T2.
function build_tl_pipes_network(name; manual=false)
    segments = getproperty(TL_PIPES_SEGMENTS, Symbol(name))
    network = PhysicalNetwork()
    add_component!(network, "settings", ThermalLiquidSettingsTL(; thermal_liquid_water_table_keywords()...), "n0")
    inlet = ReservoirTL(; pressure_spec=:specified, reservoir_pressure_Pa=3e5, reservoir_temperature_K=340, area_m2=1e-4)
    add_component!(network, "inlet", inlet, "n0")
    add_pipe_1!(network, segments, manual)
    thermal_mass = ThermalMass(; mass_kg=0.5, specific_heat_J_kg_K=500, initial_temperature_K=300)
    add_component!(network, "thermal_mass", thermal_mass, "h1")
    pipe_2 = PipeTL(; length_m=0.1, area_m2=2e-4, hydraulic_diameter_m=0.016, added_length_m=2,
        fluid_inertia=true, initial_pressure_Pa=2e5, initial_temperature_K=310)
    add_component!(network, "pipe_2", pipe_2, "n1", "n2", "h2")
    add_component!(network, "flow_sensor", FlowRateSensorTL(; energy_flow=true), "n2", "n3")
    outlet = ReservoirTL(; pressure_input=true, reservoir_temperature_K=300, area_m2=2e-4)
    add_component!(network, "outlet", outlet, "n3")
    add_component!(network, "sensor_1", PressureTemperatureSensorTL(; temperature=true), "n1")
    add_component!(network, "sensor_2", PressureTemperatureSensorTL(; temperature=true), "n2")
    return network
end

"""
    build_tl_pipes_system(name; manual=false)

출구 압력 u(t) = 2.5e5 sin(2πt) + 3e5 [Pa]를 연결한 시스템이다. 망 블록 이름은 "net"이다.
"""
function build_tl_pipes_system(name; manual=false)
    system = BlockSystem()
    add_block!(system, "u1", SineWave(; amplitude=2.5e5, bias=3e5, frequency_Hz=1.0, phase_rad=0.0))
    add_block!(system, "net", NetworkBlock(build_tl_pipes_network(name; manual)))
    connect!(system, ("u1", 1), ("net", 1))
    return system
end

"""
    tl_pipes_simscape(name)

Simscape 기록 `benchmarks/data/simscape_lib_fluid_systems_tl_pipe_probe_N<분할>.csv`가 있으면 읽고, 없으면 nothing이다.
"""
function tl_pipes_simscape(name)
    segments = getproperty(TL_PIPES_SEGMENTS, Symbol(name))
    path = joinpath(dirname(@__DIR__), "data", "simscape_lib_fluid_systems_tl_pipe_probe_N$segments.csv")
    if !isfile(path)
        return nothing
    end
    data = read_csv_numbers(path)
    return (times_s=data[:, 1], outputs=permutedims(data[:, 2:end]))
end

"""
    tl_pipes_relative_error(outputs, reference)

행마다 최대 절대 오차를 그 행 기준값의 최대 크기로 나눈 값 가운데 최댓값이다.
"""
function tl_pipes_relative_error(outputs, reference)
    worst = 0.0
    for row in axes(reference, 1)
        worst = max(worst, maximum(abs, outputs[row, :] .- reference[row, :]) / maximum(abs, reference[row, :]))
    end
    return worst
end

end
