# 작업 508b System-Level Heat Exchanger (G-G, TL-TL)를 PC Simscape 탐침 (R2026a, 2026-12-23)과 비교한다.
# 2026-12-28 TL-G는 별도 12조건에서 같은 한계로 비교한다. 원본 기록은 508b_off_tlg.csv에 있다.
# 원본은 보호된 .sscp라 블랙박스 탐침으로 식을 맞췄다 (docs/tasks/508b-system-level-heat-exchangers.md).
# 기록: benchmarks/data/simscape_lib_fluid_systems_508b_{off,off2,off3,off3b}_{gg,tltl}.csv (정상 상태, 정지 시간 ≥ 300 s).
# Simscape 회로 (쪽마다): 저장조 (p_in, T_in) → 유량원 (ṁ) → 블록 → 저장조 (p_in − Δp, T_in). ṁ < 0이면 B가 입구다.
# 저장조·유량원 면적 100 m². 열액체는 Nuri 물 표 (공기 0)를 쪽마다 넣었다.
# Nuri: 같은 회로를 BDF로 정지 시간의 2배까지 돌린다.
module SystemLevelHeatExchangerBenchmark

using NuriNetwork
using NuriSystem
using NuriODE: BDF
using Printf
using Test

include(joinpath(@__DIR__, "heat_exchanger_fixtures.jl"))
const WATER = air_free_water()

# Q 상대 오차 한계 (측정 최대의 약 1.3~2배). 층류 바닥 Nu = (3.66^2.5 + (a Re^b Pr^c)^2.5)^(1/2.5)과 D = √(4 S / π)는
# 문서에 없어 기록으로 정했다 (docs/reports/255-system-level-two-phase-accuracy.md). 측정 (2026-12-25):
# - 두 쪽 모두 명목 유량·입구 온도: G-G 9.1e-5 (포트 면적 4배), TL-TL 1.1e-5.
# - 명목의 15% 이상 유량: G-G 5.1e-3, TL-TL 2.4e-3 (둘 다 b = 0.6), b = 0.8이면 모두 7.2e-4 이하.
# - 명목의 5~15% 유량: G-G 1.5e-3, TL-TL 1.3e-2.
# - 명목의 5% 아래: G-G 1.2e-1, TL-TL 6.4e-2 (명목의 1%).
const NOMINAL_LIMIT = 1.5e-4
const OFF_NOMINAL_LIMIT = 8e-3
const LOW_FLOW_LIMIT = 2e-2
const LAMINAR_LIMIT = 0.15

# CSV 한 줄을 이름 → 값 사전으로 읽는다 (문자열 열 tag, params는 그대로).
function csv_records(name)
    path = joinpath(dirname(@__DIR__), "data", "simscape_lib_fluid_systems_508b_$name.csv")
    header, lines... = readlines(path)
    keys = split(header, ',')
    records = Dict{String, Any}[]
    for line in lines
        if isempty(line)
            continue
        end
        record = Dict{String, Any}()
        for (key, value) in zip(keys, split(line, ','))
            number = tryparse(Float64, value)
            record[key] = number === nothing ? String(value) : number
        end
        push!(records, record)
    end
    return records
end

# Simscape 매개변수 (이름 값 …, 압력 MPa)를 Nuri 키워드로 바꾼다. 이름 끝 숫자가 쪽 번호다.
function block_keywords(record)
    keywords = Dict{Symbol, Any}()
    tokens = split(record["params"])
    for index in 1:2:(length(tokens) - 1)
        key = tokens[index]
        value = tokens[index + 1]
        side = key[end:end]
        if key == "flow_arrangement"
            keywords[:flow_arrangement] = Symbol(lowercase(split(value, '.')[end]))
        elseif occursin(r"^[abc]_(G|TL)\d$", key)
            keywords[Symbol(key[1:1] * "_" * side)] = parse(Float64, value)
        elseif startswith(key, "area_")
            keywords[Symbol(key * "_m2")] = parse(Float64, value)
        elseif startswith(key, "mdot_nominal_")
            keywords[Symbol("mdot_nominal_" * side * "_kg_s")] = parse(Float64, value)
        elseif startswith(key, "delta_p_nominal_")
            keywords[Symbol("delta_p_nominal_" * side * "_Pa")] = 1e6 * parse(Float64, value)
        elseif startswith(key, "T_out_nominal_")
            keywords[:T_out_nominal_1_K] = parse(Float64, value)
        elseif startswith(key, "T_in_nominal_")
            keywords[Symbol("T_in_nominal_" * side * "_K")] = parse(Float64, value)
        elseif startswith(key, "p_init_")
            keywords[Symbol("p_init_" * side * "_Pa")] = 1e6 * parse(Float64, value)
        end
    end
    return keywords
end

# 쪽 i 회로: 입구 저장조 (p_in) → 유량원 → 블록 A (절점 a_i), 블록 B (절점 b_i) → 저장조. ṁ < 0이면 압력을 바꾼다.
function add_probe_side!(network, side, gas, record)
    mass_flow = record["in_m$side"]
    inlet_pressure = 1e6 * record["in_pin$(side)_MPa"]
    drop = 1e6 * record["in_dp$(side)_MPa"]
    temperature = record["in_T$(side)_K"]
    pressure_A = mass_flow > 0 ? inlet_pressure : inlet_pressure - drop
    pressure_B = mass_flow > 0 ? inlet_pressure - drop : inlet_pressure
    if gas
        add_component!(network, "ra$side", ReservoirG(; pressure_spec=:specified, reservoir_pressure_Pa=pressure_A,
            reservoir_temperature_K=temperature, area_m2=100), "s$side")
        add_component!(network, "src$side", FlowRateSourceG(; source_type=:constant, mass_flow_kg_s=mass_flow,
            area_A_m2=100, area_B_m2=100), "s$side", "a$side")
        add_component!(network, "rb$side", ReservoirG(; pressure_spec=:specified, reservoir_pressure_Pa=pressure_B,
            reservoir_temperature_K=temperature, area_m2=100), "b$side")
        return nothing
    end
    add_component!(network, "water$side", ThermalLiquidSettingsTL(WATER), "s$side")
    add_component!(network, "ra$side", ReservoirTL(; pressure_spec=:specified, reservoir_pressure_Pa=pressure_A,
        reservoir_temperature_K=temperature, area_m2=100), "s$side")
    add_component!(network, "src$side", FlowRateSourceTL(; source_type=:constant, mass_flow_kg_s=mass_flow,
        area_m2=100), "s$side", "a$side")
    add_component!(network, "rb$side", ReservoirTL(; pressure_spec=:specified, reservoir_pressure_Pa=pressure_B,
        reservoir_temperature_K=temperature, area_m2=100), "b$side")
    return nothing
end

# 블록 출력 (Q₁, Q₂) [W]를 정상 상태에서 읽는다.
function steady_heat(record, gas; second_gas=gas)
    keywords = block_keywords(record)
    if gas && !second_gas
        throw(ArgumentError("열액체와 기체 조합에서는 1번이 열액체다"))
    elseif gas
        component = SystemLevelHeatExchangerGG(; keywords...)
    elseif second_gas
        component = SystemLevelHeatExchangerTLG(; fluid=WATER, keywords...)
    else
        component = SystemLevelHeatExchangerTLTL(; fluid=WATER, keywords...)
    end
    network = PhysicalNetwork()
    add_probe_side!(network, 1, gas, record)
    add_probe_side!(network, 2, second_gas, record)
    add_component!(network, "hx", component, "a1", "b1", "a2", "b2")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    result = simulate(system, BDF(; relative_tolerance=1e-9, absolute_tolerance=1e-10);
        t_end=2 * record["stop_time"], n_steps=4)
    values = result.outputs["net"]
    if !gas && second_gas
        @test size(values) == (2, 5)
        @test all(isfinite, values)
        # 마지막 두 시각에 각 쪽의 변화와 양쪽 합이 1 μW 안에 있다.
        @test maximum(abs, values[:, end] - values[:, end-1]) < 1e-6
        @test abs(sum(values[:, end])) < 1e-6
    end
    return values[:, end]
end

# 행의 오차 한계: 두 쪽 유량과 입구 온도가 명목이면 NOMINAL_LIMIT, 명목의 5% 아래 유량이 있으면 LAMINAR_LIMIT,
# 15% 아래면 LOW_FLOW_LIMIT.
function heat_limit(record)
    keywords = block_keywords(record)
    ratios = [abs(record["in_m$side"]) / get(keywords, Symbol("mdot_nominal_$(side)_kg_s"), 0.1) for side in 1:2]
    nominal_inlets = (get(keywords, :T_in_nominal_1_K, 333.15), get(keywords, :T_in_nominal_2_K, 293.15))
    at_nominal_inlets = all(side -> abs(record["in_T$(side)_K"] - nominal_inlets[side]) < 1e-6, 1:2)
    if at_nominal_inlets && all(ratio -> abs(ratio - 1) < 1e-9, ratios)
        return NOMINAL_LIMIT
    end
    if minimum(ratios) < 0.05
        return LAMINAR_LIMIT
    elseif minimum(ratios) < 0.15
        return LOW_FLOW_LIMIT
    end
    return OFF_NOMINAL_LIMIT
end

function compare(names, gas, label; second_gas=gas)
    worst = Dict(limit => (0.0, "") for limit in (NOMINAL_LIMIT, OFF_NOMINAL_LIMIT, LOW_FLOW_LIMIT, LAMINAR_LIMIT))
    for name in names
        rows = csv_records(name)
        if !gas && second_gas
            @test length(rows) == 12
            @test allunique([row["tag"] for row in rows])
            @test all(row -> isempty(row["params"]), rows)
        end
        for record in rows
            # 교차 흐름 배치는 아직 없다 (docs/tasks/508b 미룬 것).
            if occursin("Cross", record["params"])
                continue
            end
            if !gas && second_gas
                @test record["stop_event"] == "ReachedStopTime"
                @test record["Q1_W"] < 0 < record["Q2_W"]
                @test abs(record["Q1_W"] + record["Q2_W"]) < 1e-6
                @test max(abs(record["drift1_W"]), abs(record["drift2_W"])) < 1e-6
            end
            heat = steady_heat(record, gas; second_gas)
            error = max(abs(heat[1] / record["Q1_W"] - 1), abs(heat[2] / record["Q2_W"] - 1))
            limit = heat_limit(record)
            # 0.005 / 0.1은 이진 부동소수점에서 0.05보다 한 단계 작다.
            # TL-G의 정확히 5% 유량은 5~15%에 적용하는 더 엄격한 2%로 검사한다.
            if !gas && second_gas && minimum(abs, (record["in_m1"], record["in_m2"])) == 0.005
                limit = min(limit, LOW_FLOW_LIMIT)
            end
            if error > worst[limit][1]
                worst[limit] = (error, record["tag"])
            end
            @test error <= limit
        end
    end
    for limit in (NOMINAL_LIMIT, OFF_NOMINAL_LIMIT, LOW_FLOW_LIMIT, LAMINAR_LIMIT)
        @printf("System-Level %s (한계 %.2g) Q=%.3e (%s)\n", label, limit, worst[limit]...)
    end
    return nothing
end

@testset "508b. System-Level 열교환기 Simscape 탐침" begin
    @testset "System-Level Heat Exchanger (G-G)" begin
        compare(("off_gg", "off2_gg", "off3_gg", "off3b_gg"), true, "G-G")
    end
    @testset "System-Level Heat Exchanger (TL-TL)" begin
        compare(("off_tltl", "off2_tltl", "off3_tltl", "off3b_tltl"), false, "TL-TL")
    end
    @testset "System-Level Heat Exchanger (TL-G)" begin
        compare(("off_tlg",), false, "TL-G"; second_gas=true)
    end
end

end
