# 작업 509 접합부 (T-Junction (IL))의 시험 회로, 독립 기준해, Simscape 탐침 기록 읽기다.
# 회로: 저장조 → 유량원 → A, 저장조 → 유량원 → B, C는 대기압 저장조다. 출력은 p_A − p_C, p_B − p_C [Pa]다.
# 기준해는 블록 코드를 쓰지 않고 문서 식 (p_X − p_I = K_X/(2ρ̄S_X²) ṁ_X √(ṁ_X² + ṁ_th²))을 이 파일에서 다시 푼다.
# Simscape 기록은 PC 탐침 (benchmarks/matlab/probe_509_junctions.m, R2026a)이다. 압력 열은 MPa다.
module FluidJunctionsFixtures

using NuriNetwork
using NuriSystem: BlockSystem, Constant, Step, add_block!, connect!

export JUNCTION_AREA_MAIN_M2, JUNCTION_AREA_BRANCH_M2, JUNCTION_CUSTOM_LOSSES, JUNCTION_CONSTANT_LOSSES,
    junction_probe_component, build_junction_network, build_junction_system, junction_step_system,
    junction_reference_drops, read_junction_probe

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
function read_junction_probe(name)
    path = joinpath(@__DIR__, "..", "data", "probe_509_$(name).csv")
    if !isfile(path)
        return nothing
    end
    lines = readlines(path)
    header = split(lines[1], ',')
    rows = [split(line, ',') for line in lines[2:end]]
    return header, rows
end

end
