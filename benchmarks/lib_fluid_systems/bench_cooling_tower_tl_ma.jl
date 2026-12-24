# 작업 508d Cooling Tower (TL-MA)를 PC Simscape 기록 (R2026a, 2026-12-23)과 비교한다.
# 원본은 보호된 .sscp라 문서 식과 블랙박스 기록으로 식을 맞췄다 (docs/tasks/508d-cooling-tower.md).
# 기록: benchmarks/data/simscape_lib_fluid_systems_508d_cooling_tower.csv (입력 신호 방식 행).
# 스크립트: benchmarks/matlab/simscape_lib_fluid_systems_508d_{probe,batch,rows}.m.
# Simscape 회로: 저장조 (101325 Pa, T_in) → 유량원 (ṁ) → A1, B1 → 유량원 (ṁ) → 저장조. 수조가 없으면 B1 → 저장조.
# 열액체는 Nuri 물 표 (공기 0). 입력 신호 방식의 공기 쪽은 Simscape 내장 기본 습공기 표를 쓴다
# (benchmarks/data/simscape_lib_fluid_systems_simscape_default_moist_air.txt, PC가 대화 상자 기본값을 받아 적음).
# 습공기 포트 방식 행 (MA_ports_*)은 Nuri에 그 방식이 없어 뺀다.
module CoolingTowerTLMABenchmark

using NuriNetwork
using NuriSystem
using NuriODE: BDF
using Printf
using Test

include(joinpath(@__DIR__, "heat_exchanger_fixtures.jl"))
const WATER = air_free_water()
const DATA = joinpath(dirname(@__DIR__), "data")

# 상대 오차 한계 (측정 최대의 약 2배). 측정 (2026-12-23): Q·E 명목 4.1e-5, 대부분 행 1.3e-4 안, RH 0.9 입력 5.1e-4.
# 알려진 차이 (docs/tasks/508d-cooling-tower.md): 냉각탑·냉각기 열량 지정 4.0e-3 (명목 유량 정의 미확인),
# 포화 RH 0.9 2.2e-3, 팬 일률 3.5e-4 (q_N 1.2e-4 작음).
const HEAT_LIMIT = 1.2e-3
const KNOWN_HEAT_LIMITS = Dict("capacity_CoolingTower" => 8e-3, "capacity_CoolingEvaporator" => 8e-3,
    "RH_ws=0.9" => 5e-3)
const FAN_POWER_LIMIT = 7e-4
const LEVEL_LIMIT_M = 1e-3

"""
    simscape_default_moist_air(path)

PC가 받아 적은 Simscape Moist Air Properties (MA) 대화 상자 기본값 (`이름 = [수] 단위`)으로 습공기 물성을 만든다.
단위: T °C, h kJ/kg, μ μPa·s, k mW/(m·K), p_ws MPa. h_w_vap은 증발 잠열, h_w는 수증기 엔탈피다.
"""
function simscape_default_moist_air(path=joinpath(DATA, "simscape_lib_fluid_systems_simscape_default_moist_air.txt"))
    tables = Dict{String, Vector{Float64}}()
    for line in readlines(path)
        found = match(r"^(\w+) = \[([^\]]*)\]", line)
        if found === nothing
            continue
        end
        tables[found[1]] = parse.(Float64, split(strip(found[2])))
    end
    temperatures_K = tables["T_TLU"] .+ 273.15
    return MoistAirProperties(; temperatures_K=temperatures_K,
        saturation_pressure_Pa=tables["p_ws_TLU"] .* 1e6,
        phase_change_enthalpy_J_kg=tables["h_w_vap_TLU"] .* 1e3,
        air_enthalpy_J_kg=tables["h_a_TLU"] .* 1e3,
        vapor_enthalpy_J_kg=tables["h_w_TLU"] .* 1e3,
        air_viscosity_Pa_s=tables["mu_a_TLU"] .* 1e-6,
        vapor_viscosity_Pa_s=tables["mu_w_TLU"] .* 1e-6,
        air_conductivity_W_mK=tables["k_a_TLU"] .* 1e-3,
        vapor_conductivity_W_mK=tables["k_w_TLU"] .* 1e-3,
        dry_air_gas_constant_J_kgK=tables["R_a"][1],
        vapor_gas_constant_J_kgK=tables["R_w"][1],
        minimum_temperature_K=temperatures_K[1],
        maximum_temperature_K=temperatures_K[end])
end

const AIR = simscape_default_moist_air()

function csv_records()
    path = joinpath(DATA, "simscape_lib_fluid_systems_508d_cooling_tower.csv")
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
        if record["in_sig1"] isa Float64
            push!(records, record)
        end
    end
    return records
end

enum_name(value) = split(value, '.')[end]

# Simscape 매개변수 (이름 값 …)를 Nuri 키워드로 바꾼다.
function block_keywords(record)
    keywords = Dict{Symbol, Any}(:air => AIR)
    tokens = split(record["params"])
    for index in 1:2:(length(tokens) - 1)
        key = tokens[index]
        value = tokens[index + 1]
        if key == "flow_arrangement"
            keywords[:flow_arrangement] = Symbol(lowercase(enum_name(value)))
        elseif key == "capacity_spec_nominal_TL"
            names = Dict("MassFlow" => :mass_flow, "CoolingTower" => :cooling_tower,
                "CoolingEvaporator" => :cooling_evaporator)
            keywords[:capacity_spec] = names[enum_name(value)]
        elseif key == "q_nominal_TL"
            keywords[:nominal_volumetric_flow_m3_h] = parse(Float64, value)
        elseif key == "T_out_nominal_TL"
            keywords[:nominal_outlet_temperature_K] = parse(Float64, value) + 273.15
        elseif key == "flow_rate_spec_MA"
            keywords[:air_flow_spec] = enum_name(value) == "MassFlow" ? :mass_flow : :fan_power
        elseif key == "full_nominal_condition_MA"
            keywords[:full_nominal_condition] = value == "true"
        elseif key == "RH_ws_MA"
            keywords[:saturation_humidity] = parse(Float64, value)
        elseif key == "basin_model_TL"
            keywords[:basin] = value == "true"
        elseif key == "T_makeup_TL"
            keywords[:makeup_temperature_K] = parse(Float64, value) + 273.15
        elseif key == "drift_rate_TL"
            keywords[:drift_fraction] = parse(Float64, value)
        elseif key == "auto_replenish_TL"
            keywords[:auto_replenish] = value == "true"
        elseif key == "humidity_spec_MA"
            keywords[:humidity_spec] = :relative_humidity
        elseif key == "output_power_MA"
            continue
        else
            error("unknown Simscape parameter $key")
        end
    end
    return (; keywords...)
end

# 입력 신호 (SI). 팬 일률은 kW로 기록돼 있다. 자동 보충을 끄면 보충수 (부피 유량, 온도)를 붙인다.
function block_inputs(record, keywords)
    flow = record["in_sig1"]
    if record["in_sig1_unit"] == "kW"
        flow *= 1000
    end
    values = [flow, record["in_sig2"], record["in_sig3"], record["in_sig4"]]
    if !get(keywords, :auto_replenish, true)
        makeup = occursin("makeup1L", record["tag"]) ? 1e-3 : 0.0
        append!(values, (makeup, 288.15))
    end
    return values
end

# 정상 (또는 기록 끝 시각) 출력 (Q, E, 팬 일률, 수위)과 B1 온도.
function simulate_record(record)
    keywords = block_keywords(record)
    mass_flow = record["in_m1"]
    temperature = record["in_T1_K"]
    network = PhysicalNetwork()
    add_component!(network, "water", ThermalLiquidSettingsTL(WATER), "s")
    add_component!(network, "ra", ReservoirTL(; pressure_spec=:specified, reservoir_pressure_Pa=101325.0,
        reservoir_temperature_K=temperature, area_m2=100), "s")
    add_component!(network, "src", FlowRateSourceTL(; source_type=:constant, mass_flow_kg_s=mass_flow, area_m2=100),
        "s", "a")
    add_component!(network, "tower", CoolingTowerTLMA(; keywords...), "a", "b")
    if get(keywords, :basin, true)
        add_component!(network, "drain", FlowRateSourceTL(; source_type=:constant, mass_flow_kg_s=mass_flow,
            area_m2=100), "b", "c")
        add_component!(network, "rb", ReservoirTL(; pressure_spec=:specified, reservoir_pressure_Pa=101325.0,
            reservoir_temperature_K=temperature, area_m2=100), "c")
    else
        add_component!(network, "rb", ReservoirTL(; pressure_spec=:specified, reservoir_pressure_Pa=101325.0,
            reservoir_temperature_K=temperature, area_m2=100), "b")
    end
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    for (index, value) in enumerate(block_inputs(record, keywords))
        add_block!(system, "u$index", Constant(value))
        connect!(system, ("u$index", 1), ("net", index))
    end
    result = simulate(system, BDF(; relative_tolerance=1e-9, absolute_tolerance=1e-10); t_end=record["stop_time"],
        n_steps=4)
    return result.outputs["net"][:, end], result
end

function compare()
    worst = Dict(:heat => (0.0, ""))
    for record in csv_records()
        outputs, result = simulate_record(record)
        tag = record["tag"]
        heat_error = abs(outputs[1] - record["PS3"]) / max(abs(record["PS3"]), 1e3)
        # 비산 증발 E는 따로 잰다 (Q 척도로 나누면 E가 0이어도 통과한다). 바닥 1e-3 kg/s.
        evaporation_error = abs(outputs[2] - record["PS4"]) / max(abs(record["PS4"]), 1e-3)
        @printf("  %-34s Q %.4e  E %.4e  rel Q %.2e  E %.2e\n", tag, outputs[1], outputs[2], heat_error,
            evaporation_error)
        if heat_error > worst[:heat][1]
            worst[:heat] = (heat_error, tag)
        end
        @test heat_error <= get(KNOWN_HEAT_LIMITS, tag, HEAT_LIMIT)
        @test evaporation_error <= get(KNOWN_HEAT_LIMITS, tag, HEAT_LIMIT)
        if tag == "output_power"
            @test abs(outputs[3] / record["RPS5"] - 1) <= FAN_POWER_LIMIT
        end
        if record["RPS7"] isa Float64
            @test abs(outputs[4] - record["RPS7"]) <= LEVEL_LIMIT_M
        end
    end
    @printf("Cooling Tower (TL-MA) 최대 오차: Q·E %.2e (%s)\n", worst[:heat]...)
    return worst
end

@testset "508d Cooling Tower (TL-MA) vs Simscape" begin
    compare()
end

end
