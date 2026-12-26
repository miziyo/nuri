# 작업 509 접합부 (T-Junction (IL))의 시험 회로, 독립 기준해, Simscape 탐침 기록 읽기다.
# 회로: 저장조 → 유량원 → A, 저장조 → 유량원 → B, C는 대기압 저장조다. 출력은 p_A − p_C, p_B − p_C [Pa]다.
# 기준해는 블록 코드를 쓰지 않고 문서 식 (p_X − p_I = K_X/(2ρ̄S_X²) ṁ_X √(ṁ_X² + ṁ_th²))을 이 파일에서 다시 푼다.
# Simscape 기록은 PC 탐침 (benchmarks/matlab/probe_509_junctions.m, R2026a)이다. 압력 열은 MPa다.
module FluidJunctionsFixtures

using NuriNetwork
using NuriSystem: BlockSystem, Constant, Step, add_block!, connect!

export JUNCTION_AREA_MAIN_M2, JUNCTION_AREA_BRANCH_M2, JUNCTION_CUSTOM_LOSSES, JUNCTION_CONSTANT_LOSSES,
    junction_probe_component, build_junction_network, build_junction_system, junction_step_system,
    junction_reference_drops, read_junction_probe, junction_water, build_junction_network_tl, build_junction_system_tl,
    build_junction_system_ma, CROSS_JUNCTION_PROBE_KEYWORDS, build_cross_junction_system

# 탐침 회로의 면적 [m²]: 주관 0.01, 옆관 0.004 (지름 비가 1이 아니게).
const JUNCTION_AREA_MAIN_M2 = 0.01
const JUNCTION_AREA_BRANCH_M2 = 0.004
# 탐침의 사용자 계수와 상수 계수.
const JUNCTION_CUSTOM_LOSSES = (main_converging_loss=0.5, main_diverging_loss=0.7, branch_converging_loss=1.3,
    branch_diverging_loss=1.9)
const JUNCTION_CONSTANT_LOSSES = (loss_coefficient_a=0.4, loss_coefficient_b=0.8, loss_coefficient_c=1.6)

"""
    junction_probe_component(model)

탐침과 같은 매개변수의 `TJunctionIL`이다. model은 `:crane`, `:custom`, `:constant`다.
"""
function junction_probe_component(model)
    keywords = (;)
    if model === :custom
        keywords = JUNCTION_CUSTOM_LOSSES
    elseif model === :constant
        keywords = JUNCTION_CONSTANT_LOSSES
    end
    return TJunctionIL(; area_main_m2=JUNCTION_AREA_MAIN_M2, area_branch_m2=JUNCTION_AREA_BRANCH_M2,
        loss_model=model, keywords...)
end

"""
    build_junction_network(junction)

입력 (1) A로 들어가는 ṁ, (2) B로 들어가는 ṁ [kg/s]를 받는 회로다. 출력은 (p_A − p_C, p_B − p_C) [Pa]다.
"""
function build_junction_network(junction)
    network = PhysicalNetwork()
    add_component!(network, "reservoir_a", ReservoirIL(), "a0")
    add_component!(network, "source_a", FlowRateSourceIL(), "a0", "a")
    add_component!(network, "reservoir_b", ReservoirIL(), "b0")
    add_component!(network, "source_b", FlowRateSourceIL(), "b0", "b")
    add_component!(network, "junction", junction, "a", "b", "c")
    add_component!(network, "reservoir_c", ReservoirIL(), "c")
    add_component!(network, "sensor_a", PressureSensorIL(), "a", "c")
    add_component!(network, "sensor_b", PressureSensorIL(), "b", "c")
    return network
end

# 일정한 두 유량 입력의 시스템.
function build_junction_system(junction, flow_a_kg_s, flow_b_kg_s)
    system = BlockSystem()
    add_block!(system, "u1", Constant(flow_a_kg_s))
    add_block!(system, "u2", Constant(flow_b_kg_s))
    add_block!(system, "net", NetworkBlock(build_junction_network(junction)))
    connect!(system, ("u1", 1), ("net", 1))
    connect!(system, ("u2", 1), ("net", 2))
    return system
end

"""
    junction_step_system(junction)

탐침 3: B로 −0.25 kg/s, A로 0.5 kg/s를 t = 0.5 s에 −0.5 kg/s로 바꾼다 (A에서 나뉨 → C에서 나뉨).
"""
function junction_step_system(junction)
    system = BlockSystem()
    add_block!(system, "u1", Step(0.5, 0.5, -0.5; zero_crossing=true))
    add_block!(system, "u2", Constant(-0.25))
    add_block!(system, "net", NetworkBlock(build_junction_network(junction)))
    connect!(system, ("u1", 1), ("net", 1))
    connect!(system, ("u2", 1), ("net", 2))
    return system
end

# 모드 이름별 (K_A, K_B, K_C) (문서 표). main, branch는 (모임, 나뉨) 계수다.
function reference_losses(mode, main, branch)
    main_conv, main_div = main
    branch_conv, branch_div = branch
    table = Dict(
        "DivergingFromA" => (0.0, main_div, branch_div),
        "DivergingFromB" => (main_div, 0.0, branch_div),
        "ConvergingToA" => (0.0, main_conv, branch_conv),
        "ConvergingToB" => (main_conv, 0.0, branch_conv),
        "ConvergingToC" => ((main_conv + branch_conv) / 2, (main_conv + branch_conv) / 2, 0.0),
        "DivergingFromC" => ((main_div + branch_div) / 2, (main_div + branch_div) / 2, 0.0))
    return table[mode]
end

"""
    junction_reference_drops(model, mode, flows)

독립 기준해 (p_A − p_C, p_B − p_C) [Pa]다. flows는 (ṁ_A, ṁ_B, ṁ_C) (들어가는 쪽 양), mode는 탐침의 모드 이름이다.
p_C = p_atm에서 시작해 p_X = p_I + K_X/(2ρ̄S_X²) ṁ_X √(ṁ_X² + ṁ_th²)를 고정점 반복으로 푼다
(ρ̄는 세 포트 밀도 평균, ṁ_th = Re_c ν ρ̄ √(π S_min/4), Re_c = 150). Crane 계수는 20 f_T, 60 f_T다.
"""
function junction_reference_drops(model, mode, flows)
    fluid = NuriNetwork.DEFAULT_ISOTHERMAL_LIQUID
    if model === :custom
        main = (JUNCTION_CUSTOM_LOSSES.main_converging_loss, JUNCTION_CUSTOM_LOSSES.main_diverging_loss)
        branch = (JUNCTION_CUSTOM_LOSSES.branch_converging_loss, JUNCTION_CUSTOM_LOSSES.branch_diverging_loss)
    else
        main_loss = 20 * NuriNetwork.crane_friction_factor(sqrt(4 * JUNCTION_AREA_MAIN_M2 / π))
        branch_loss = 60 * NuriNetwork.crane_friction_factor(sqrt(4 * JUNCTION_AREA_BRANCH_M2 / π))
        main = (main_loss, main_loss)
        branch = (branch_loss, branch_loss)
    end
    losses = reference_losses(mode, main, branch)
    areas = (JUNCTION_AREA_MAIN_M2, JUNCTION_AREA_MAIN_M2, JUNCTION_AREA_BRANCH_M2)
    pressure_c = fluid.atmospheric_pressure_Pa
    pressures = [pressure_c, pressure_c, pressure_c]
    for _ in 1:100
        mean_density = sum(p -> NuriNetwork.liquid_density(fluid, p), pressures) / 3
        threshold = 150 * fluid.kinematic_viscosity_m2_s * mean_density * sqrt(π * JUNCTION_AREA_BRANCH_M2 / 4)
        loss_pressure = [losses[k] / (2 * mean_density * areas[k]^2) * flows[k] * sqrt(flows[k]^2 + threshold^2)
            for k in 1:3]
        center = pressure_c - loss_pressure[3]
        pressures = [center + loss_pressure[1], center + loss_pressure[2], pressure_c]
    end
    return (pressures[1] - pressure_c, pressures[2] - pressure_c)
end

"""
    read_junction_probe(name)

benchmarks/data/probe_509_<name>.csv를 읽어 (머리글, 행 벡터)를 반환한다. 없으면 nothing이다.
"""
function read_junction_probe(name; task="509")
    path = joinpath(@__DIR__, "..", "data", "probe_$(task)_$(name).csv")
    if !isfile(path)
        return nothing
    end
    lines = readlines(path)
    header = split(lines[1], ',')
    rows = [split(line, ',') for line in lines[2:end]]
    return header, rows
end

# 509b Simscape 탐침 (TL)에 쓴 물 표: water_thermal_liquid()의 액체 표와 같고 공기 비율만 0이다.
function junction_water()
    temperatures_K = collect(273.16:10:373.16)
    pressures_Pa = [0.01e6; 0.1e6; collect(5e6:5e6:50e6)]
    shape = (length(temperatures_K), length(pressures_Pa))
    density = zeros(shape)
    bulk_modulus = zeros(shape)
    expansion = zeros(shape)
    internal_energy = zeros(shape)
    specific_heat = zeros(shape)
    kinematic_viscosity = zeros(shape)
    conductivity = zeros(shape)
    for j in eachindex(pressures_Pa)
        for i in eachindex(temperatures_K)
            state = NuriNetwork.if97_region1(temperatures_K[i], pressures_Pa[j])
            density[i, j] = state.density_kg_m3
            bulk_modulus[i, j] = 1 / state.compressibility_1_Pa
            expansion[i, j] = state.expansion_1_K
            internal_energy[i, j] = state.internal_energy_J_kg
            specific_heat[i, j] = state.specific_heat_J_kgK
            kinematic_viscosity[i, j] = NuriNetwork.water_viscosity(temperatures_K[i], state.density_kg_m3) /
                state.density_kg_m3
            conductivity[i, j] = NuriNetwork.water_conductivity(temperatures_K[i], pressures_Pa[j])
        end
    end
    return ThermalLiquidFluid(; temperatures_K, pressures_Pa, density_kg_m3=density, bulk_modulus_Pa=bulk_modulus,
        expansion_1_K=expansion, internal_energy_J_kg=internal_energy, specific_heat_J_kgK=specific_heat,
        kinematic_viscosity_m2_s=kinematic_viscosity, conductivity_W_mK=conductivity, air_fraction=0)
end

# 탐침 회로 (TL): 저장조 A (320 K)·B (300 K) → 유량 원천 → 접합부 A·B, C는 저장조 (310 K). 저장조 압력 0.2 MPa.
# 출력: (p_A, T_A, p_B, T_B, p_C, T_C).
function build_junction_network_tl(junction, water)
    network = PhysicalNetwork()
    reservoir = (pressure_spec=:specified, reservoir_pressure_Pa=2e5, area_m2=100.0)
    add_component!(network, "reservoir_a", ReservoirTL(; reservoir..., reservoir_temperature_K=320.0), "a0")
    add_component!(network, "source_a", FlowRateSourceTL(; area_m2=0.01), "a0", "a")
    add_component!(network, "reservoir_b", ReservoirTL(; reservoir..., reservoir_temperature_K=300.0), "b0")
    add_component!(network, "source_b", FlowRateSourceTL(; area_m2=0.01), "b0", "b")
    add_component!(network, "junction", junction, "a", "b", "c")
    add_component!(network, "reservoir_c", ReservoirTL(; reservoir..., reservoir_temperature_K=310.0), "c")
    add_component!(network, "water", ThermalLiquidSettingsTL(water), "c")
    for port in ("a", "b", "c")
        add_component!(network, "sensor_" * port, PressureTemperatureSensorTL(; temperature=true), port)
    end
    return network
end

function build_junction_system_tl(junction, water, flow_a, flow_b)
    system = BlockSystem()
    add_block!(system, "flow_a", Constant(flow_a))
    add_block!(system, "flow_b", Constant(flow_b))
    add_block!(system, "net", NetworkBlock(build_junction_network_tl(junction, water)))
    connect!(system, ("flow_a", 1), ("net", 1))
    connect!(system, ("flow_b", 1), ("net", 2))
    return system
end

# 탐침 회로 (MA): 저장조 A·B → 유량 원천 → 접합부 A·B, C는 저장조. 저장조 압력 0.2 MPa, 상태 (T, x_w)는 인수.
# 출력: (p_A, T_A, p_B, T_B, p_C, T_C).
function build_junction_system_ma(junction, temperatures_K, humidities, flow_a, flow_b)
    network = PhysicalNetwork()
    reservoir(k) = ReservoirMA(; pressure_spec=:specified, reservoir_pressure_Pa=2e5, temperature_spec=:specified,
        reservoir_temperature_K=temperatures_K[k], humidity_spec=:specific_humidity, humidity_value=humidities[k],
        area_m2=100.0)
    add_component!(network, "reservoir_a", reservoir(1), "a0")
    # probe_509b_junctions.m의 유량원은 저장조 쪽이 100 m², 접합부 쪽이 0.01 m²다.
    source() = FlowRateSourceMA(; area_A_m2=100.0, area_B_m2=0.01)
    add_component!(network, "source_a", source(), "a0", "a")
    add_component!(network, "reservoir_b", reservoir(2), "b0")
    add_component!(network, "source_b", source(), "b0", "b")
    add_component!(network, "junction", junction, "a", "b", "c")
    add_component!(network, "reservoir_c", reservoir(3), "c")
    for port in ("a", "b", "c")
        add_component!(network, "sensor_" * port, PressureTemperatureSensorMA(; temperature=true), port)
    end
    system = BlockSystem()
    add_block!(system, "flow_a", Constant(flow_a))
    add_block!(system, "flow_b", Constant(flow_b))
    add_block!(system, "net", NetworkBlock(network))
    connect!(system, ("flow_a", 1), ("net", 1))
    connect!(system, ("flow_b", 1), ("net", 2))
    return system
end

# 509c Cross-Junction (IL) Custom 탐침 (probe_509c_cross_il_custom.csv)의 매개변수: 모드마다 다른 계수.
const CROSS_JUNCTION_PROBE_KEYWORDS = (area_main_m2=0.01, area_side_m2=0.004, enable_perpendicular=true,
    enable_colliding=true, diverging_straight_loss=[0.11, 0.12], diverging_turning_loss=[0.21, 0.22],
    converging_straight_loss=[0.31, 0.32], converging_turning_loss=[0.41, 0.42],
    perpendicular_straight_loss=[0.51, 0.52], perpendicular_turning_in_loss=[0.61, 0.62],
    perpendicular_turning_out_loss=[0.71, 0.72], colliding_straight_loss=[0.81, 0.82],
    colliding_turning_loss=[0.91, 0.92])

"""
    build_cross_junction_system(junction, flows; reservoir_port=4)

십자 접합부 회로다. 대기압 저장조 포트 (기본 D) 밖의 세 포트로 들어가는 ṁ (flows, 포트 순서)을 유량원이 정한다.
출력은 그 세 포트의 p_X − p_저장조 [Pa]다.
"""
function build_cross_junction_system(junction, flows; reservoir_port=4)
    names = ("a", "b", "c", "d")
    driven = [names[port] for port in 1:4 if port != reservoir_port]
    common = names[reservoir_port]
    network = PhysicalNetwork()
    add_component!(network, "reservoir", ReservoirIL(), "z")
    for name in driven
        add_component!(network, "source_$name", FlowRateSourceIL(), "z", name)
    end
    add_component!(network, "junction", junction, names...)
    add_component!(network, "reservoir_$common", ReservoirIL(), common)
    for name in driven
        add_component!(network, "sensor_$name", PressureSensorIL(), name, common)
    end
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    for (index, flow) in enumerate(flows)
        add_block!(system, "u$index", Constant(flow))
        connect!(system, ("u$index", 1), ("net", index))
    end
    return system
end

end
