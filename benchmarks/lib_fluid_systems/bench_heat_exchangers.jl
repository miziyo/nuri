# 작업 508a 열교환기 (G-G, TL-TL, G-TL, G, TL)와 비소산 열교환기 (같은 5종)를 PC Simscape 탐침 (R2026a, 2026-12-23)과 비교한다.
# 원본은 보호된 .sscp라 블랙박스 탐침으로 구조를 맞췄다 (docs/tasks/508-heat-exchangers.md).
# 기록: benchmarks/data/simscape_lib_fluid_systems_508_*.csv. 정상 상태 값이다 (ode15s, rtol 1e-9, 정지 시간 ≥ 500 s).
# Simscape 회로 (쪽마다): 저장조 A (p_A, T_A) → 유량원 (ṁ, 저장조 쪽에서 블록 A로 밀어냄) → 블록 A … B → 저장조 B (p_B, T_B).
# 저장조·유량원 면적 100 m². 열액체는 Nuri 물 표 (IF97, 공기 0)를 쪽마다 넣었다. 벽 열용량 없음.
# Nuri: 같은 회로를 노드 상태 (p_I, T_I)를 기록값에 두고 시작 시각의 대수 해로 푼다.
module HeatExchangerBenchmark

using NuriNetwork
using NuriSystem
using Printf
using Test

include(joinpath(@__DIR__, "heat_exchanger_fixtures.jl"))
const WATER = air_free_water()

# 한계: 측정 최대의 약 4배. Q 상대 오차 (한 유체는 분모 max(|Q|, 1 W)).
# 측정 (2026-12-23): HX G-G 6.2e-14, TL-TL 3.1e-7 (ṁ₁ 1e-4), G-TL 7.0e-9, SD G-G 8.4e-15, TL-TL 2.0e-15,
# G-TL 6.9e-6 (TL 쪽 ṁ₂ 1e-3, 정상 상태 오차), HX (G) 7.9e-15, HX (TL) 2.9e-8, SD (G) 9.7e-15, SD (TL) 2.3e-15.
const HEAT_LIMIT = 3e-5

const HEX_TYPES = (:parallel_counter, :shell_tube, :cross, :generic)
const CROSS_TYPES = (:mixed_mixed, :unmixed_unmixed, :mixed_unmixed, :unmixed_mixed)
const LOSS_SPECS = (:loss_coefficient, :haaland, :tabulated_darcy, :tabulated_euler)
const HEAT_SPECS = (:constant, :gnielinski, :tabulated_colburn, :tabulated_nusselt)

# CSV 한 줄을 이름 → 값 사전으로 읽는다 (문자열 열 tag는 그대로).
function csv_records(name)
    path = joinpath(dirname(@__DIR__), "data", "simscape_lib_fluid_systems_508_$name.csv")
    header, lines... = readlines(path)
    keys = split(header, ',')
    records = Dict{String, Any}[]
    for line in lines
        if isempty(line)
            continue
        end
        values = split(line, ',')
        record = Dict{String, Any}()
        for (key, value) in zip(keys, values)
            number = tryparse(Float64, value)
            record[key] = number === nothing ? String(value) : number
        end
        push!(records, record)
    end
    return records
end

# 쪽 i 회로: 저장조 A → 유량원 → 블록 A (절점 a_i), 블록 B (절점 b_i) → 저장조 B.
function add_probe_side!(network, side, gas, record)
    pressure_A = 1e6 * record["in_pA$side"]
    pressure_B = 1e6 * record["in_pB$side"]
    if gas
        add_component!(network, "ra$side", ReservoirG(; pressure_spec=:specified, reservoir_pressure_Pa=pressure_A,
            reservoir_temperature_K=record["in_TA$side"], area_m2=100), "s$side")
        add_component!(network, "src$side", FlowRateSourceG(; source_type=:constant, mass_flow_kg_s=record["in_m$side"],
            area_A_m2=100, area_B_m2=100), "s$side", "a$side")
        add_component!(network, "rb$side", ReservoirG(; pressure_spec=:specified, reservoir_pressure_Pa=pressure_B,
            reservoir_temperature_K=record["in_TB$side"], area_m2=100), "b$side")
        return nothing
    end
    add_component!(network, "water$side", ThermalLiquidSettingsTL(WATER), "s$side")
    add_component!(network, "ra$side", ReservoirTL(; pressure_spec=:specified, reservoir_pressure_Pa=pressure_A,
        reservoir_temperature_K=record["in_TA$side"], area_m2=100), "s$side")
    add_component!(network, "src$side", FlowRateSourceTL(; source_type=:constant, mass_flow_kg_s=record["in_m$side"],
        area_m2=100), "s$side", "a$side")
    add_component!(network, "rb$side", ReservoirTL(; pressure_spec=:specified, reservoir_pressure_Pa=pressure_B,
        reservoir_temperature_K=record["in_TB$side"], area_m2=100), "b$side")
    return nothing
end

side_state(record, side) = (; initial_pressure_Pa=1e6 * record["p_I_$side"], initial_temperature_K=record["T_I_$side"])

function side_flow_keywords(record, side)
    if haskey(record, "par_pl$side")
        return (; loss_spec=LOSS_SPECS[Int(record["par_pl$side"])], heat_spec=HEAT_SPECS[Int(record["par_ht$side"])])
    end
    return (;)
end

function entu_keywords(record)
    return (; flow_arrangement=HEX_TYPES[Int(record["par_hex"])],
        cross_flow_arrangement=CROSS_TYPES[Int(record["par_cross"])], shell_passes=Int(record["par_shell"]),
        wall_resistance_K_W=record["par_Rwall"], fouling_1_m2K_W=record["par_foul"],
        fouling_2_m2K_W=record["par_foul"])
end

function two_fluid_heat(constructor, gases, record, transfer_keywords)
    component = constructor(; side_1=(; side_state(record, 1)..., side_flow_keywords(record, 1)...),
        side_2=(; side_state(record, 2)..., side_flow_keywords(record, 2)...), transfer_keywords...)
    network = PhysicalNetwork()
    add_probe_side!(network, 1, gases[1], record)
    add_probe_side!(network, 2, gases[2], record)
    add_component!(network, "hx", component, "a1", "b1", "a2", "b2")
    block = NetworkBlock(network)
    outputs = zeros(NuriSystem.n_outputs(block))
    NuriSystem.outputs!(outputs, block, NuriSystem.initial_state(block), Float64[], 0.0)
    return outputs
end

# 한 유체 블록: 쪽 1 회로 + H2 온도원 (in_TH2), 입력 (C2, HC2) 또는 (CP2, M2) = (in_S2, in_S3).
function single_fluid_heat(constructor, gas, record, transfer_keywords)
    component = constructor(; side_1=(; side_state(record, 1)..., side_flow_keywords(record, 1)...),
        transfer_keywords...)
    network = PhysicalNetwork()
    add_probe_side!(network, 1, gas, record)
    add_component!(network, "hx", component, "a1", "b1", "h2")
    add_component!(network, "t2", TemperatureSource(; temperature_K=record["in_TH2"]), "h2")
    block = NetworkBlock(network)
    outputs = zeros(NuriSystem.n_outputs(block))
    NuriSystem.outputs!(outputs, block, NuriSystem.initial_state(block), [record["in_S2"], record["in_S3"]], 0.0)
    return outputs
end

relative_error(value, reference) = abs(value - reference) / max(abs(reference), 1e-300)

function compare_two_fluid(name, constructor, gases, keywords_of)
    worst = 0.0
    worst_tag = ""
    for record in csv_records(name)
        heat = two_fluid_heat(constructor, gases, record, keywords_of(record))
        error = max(relative_error(heat[1], record["Q1_W"]), relative_error(heat[2], record["Q2_W"]))
        if error > worst
            worst = error
            worst_tag = record["tag"]
        end
        @test error <= HEAT_LIMIT
    end
    @printf("HX %s Q=%.3e (%s)\n", name, worst, worst_tag)
    return nothing
end

function compare_single_fluid(name, constructor, gas, keywords_of)
    worst = 0.0
    worst_tag = ""
    for record in csv_records(name)
        heat = single_fluid_heat(constructor, gas, record, keywords_of(record))
        # C2 = 0 행은 Q = 0이라 절대 오차를 본다.
        error = abs(heat[1] - record["Q1_W"]) / max(abs(record["Q1_W"]), 1.0)
        if error > worst
            worst = error
            worst_tag = record["tag"]
        end
        @test error <= HEAT_LIMIT
    end
    @printf("HX %s Q=%.3e (%s)\n", name, worst, worst_tag)
    return nothing
end

@testset "508a. 열교환기 Simscape 탐침" begin
    @testset "Heat Exchanger (G-G)" begin
        compare_two_fluid("hx_gg", HeatExchangerGG, (true, true), entu_keywords)
    end
    @testset "Heat Exchanger (TL-TL)" begin
        compare_two_fluid("hx_tltl", HeatExchangerTLTL, (false, false), entu_keywords)
    end
    @testset "Heat Exchanger (G-TL)" begin
        compare_two_fluid("hx_gtl", HeatExchangerGTL, (true, false), entu_keywords)
    end
    # 비소산: 표 안·밖, SD_max 상한, 역류, 아주 작은 유량 (ṁ_th 확인). TL-TL의 ṁ ≤ 1e-3 행은 Simscape가
    # 끝나지 않아 없다 (√(ṁ² + ṁ_th²) 때문에 흐르지 않는 쪽에서도 열이 빠져 물 표 범위 아래로 식음).
    @testset "Specific Dissipation Heat Exchanger (G-G)" begin
        compare_two_fluid("sd_gg", SpecificDissipationHeatExchangerGG, (true, true), record -> (;))
    end
    @testset "Specific Dissipation Heat Exchanger (TL-TL)" begin
        compare_two_fluid("sd_tltl", SpecificDissipationHeatExchangerTLTL, (false, false), record -> (;))
    end
    @testset "Specific Dissipation Heat Exchanger (G-TL)" begin
        compare_two_fluid("sd_gtl", SpecificDissipationHeatExchangerGTL, (true, false), record -> (;))
    end
    # 한 유체: 쪽 2 신호 C2 0·작음·큼·음수, HC2 0·작음·큼 (HC는 h_min = 1 아래로 안 감), 비소산 CP2·M2 표 안·밖·0·음수.
    # CP2 = 0은 Simscape가 받지 않는다 (0으로 나눔). SD (TL)의 ṁ₁ ≤ 1e-3 행은 TL-TL과 같은 까닭으로 없다.
    @testset "Heat Exchanger (G)" begin
        compare_single_fluid("hx_g", HeatExchangerG, true, entu_keywords)
    end
    @testset "Heat Exchanger (TL)" begin
        compare_single_fluid("hx_tl", HeatExchangerTL, false, entu_keywords)
    end
    @testset "Specific Dissipation Heat Exchanger (G)" begin
        compare_single_fluid("sd_g", SpecificDissipationHeatExchangerG, true, record -> (;))
    end
    @testset "Specific Dissipation Heat Exchanger (TL)" begin
        compare_single_fluid("sd_tl", SpecificDissipationHeatExchangerTL, false, record -> (;))
    end
end

end
