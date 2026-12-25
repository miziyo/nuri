# 작업 508e System-Level Heat Exchanger (2P-2P)와 System-Level Condenser Evaporator (2P-TL, 2P-G, 2P-MA)를
# PC Simscape 기록 (R2026a, 2026-12-24)과 비교한다.
# 원본은 보호된 .sscp라 문서 식과 블랙박스 기록으로 식을 맞췄다 (docs/reports/508e-two-phase-system-level.md).
# 기록: benchmarks/data/simscape_lib_fluid_systems_508e_sl_{2p2p,2ptl}.csv (포트 면적 0.01 m², 기본),
#       benchmarks/data/simscape_lib_fluid_systems_508e_sl_{2p2p,2ptl}_smallport.csv (블록·저장조·유량원 2P 면적 1e-5 m²),
#       benchmarks/data/simscape_lib_fluid_systems_508e_sl_{2pg,2pma}.csv (기본 포트만). 기체는 Simscape 기본 공기, 습공기는 Nuri 표.
# 열액체는 Nuri 물 표 (공기 0)를 Simscape에 넣었다.
# 스크립트: benchmarks/matlab/simscape_lib_fluid_systems_508e_{probe,sl_rows}.m.
# Simscape 회로 (쪽마다): 저장조 (p_in, 상태) → 유량원 (ṁ, 일 없음) → 유량 센서 → 블록 → 센서 → 저장조 (p_in − Δp).
# ṁ < 0이면 B가 입구다. R-134a는 Nuri 표 (two_phase_predefined_fluid(:r134a))를 Simscape에 넣었다.
# 뺀 행: 교차 흐름 (cross, 아직 없음), 벽 열용량 (wall_thermal_mass, 아직 없음), 응결수 날림 (fraction_entrained, 아직 없음),
# Simscape 내장 습공기 표 행 (simscape_default_table_nominal).
# Simscape 자체가 정상에 이르지 않은 행 (PS_L3_mean_last10pct가 있거나, 끝 10 % 동안 Q가 10 % 넘게 변한 행)은
# 넓은 한계로 본다. 평균이 있으면 평균과, 없으면 끝 값과 비교한다.
module SystemLevelTwoPhaseBenchmark

using NuriNetwork
using NuriSystem
using NuriODE: BDF
using Printf
using Test

include(joinpath(@__DIR__, "heat_exchanger_fixtures.jl"))
const R134A = two_phase_predefined_fluid(:r134a)
const WATER = air_free_water()

# 상대 오차 한계 (측정 최대의 약 1.2~2.5배). 측정 (2026-12-25, docs/reports/255-system-level-two-phase-accuracy.md):
# - 명목 행: 작은 포트 3.9e-4, 기본 포트 7.7e-3 (2P-TL).
# - 명목 밖: 작은 포트 4.4e-2 (2P-2P m2x0.1, Simscape 기록도 끝 10 % 동안 6 % 변함), 기본 포트 3.3e-2 (2P-TL 출구 지정).
# - Simscape가 정상에 이르지 않은 행: 0.43 (2P-2P 작은 포트, Q_N 0.2 kW).
const SMALL_PORT_NOMINAL_LIMIT = 1e-3
const SMALL_PORT_LIMIT = 0.06
const DEFAULT_PORT_NOMINAL_LIMIT = 1e-2
const DEFAULT_PORT_LIMIT = 0.04
const OSCILLATING_LIMIT = 0.5

function csv_records(name)
    path = joinpath(dirname(@__DIR__), "data", "simscape_lib_fluid_systems_508e_$name.csv")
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

# Simscape 매개변수 이름의 쪽 번호: 2P-2P는 끝 2P1/2P2, 2P-TL은 2P (쪽 1)와 TL (쪽 2).
side_number(key) = any(suffix -> endswith(key, suffix), ("2P2", "_TL", "_G", "_MA")) ? "2" : "1"

# Simscape 매개변수 (이름 값 …)를 Nuri 키워드로 바꾼다. 쓰지 않는 행이면 nothing.
function block_keywords(record)
    keywords = Dict{Symbol, Any}()
    tokens = split(record["params"])
    for index in 1:2:(length(tokens) - 1)
        key = tokens[index]
        # 열거 값 (fluids....Parallel)은 마지막 이름만, 숫자는 그대로.
        text = tokens[index + 1]
        value = tryparse(Float64, text) === nothing ? String(split(text, '.')[end]) : String(text)
        side = side_number(key)
        if key in ("area_A1", "area_B1", "area_A2", "area_B2")
            keywords[Symbol(key * "_m2")] = parse(Float64, value)
        elseif key == "Q_nominal"
            keywords[:heat_nominal_W] = 1000 * parse(Float64, value)
        elseif key == "flow_arrangement"
            if value == "Cross"
                return nothing
            end
            keywords[:flow_arrangement] = Symbol(lowercase(value))
        elseif key == "wall_thermal_mass" || startswith(key, "fraction_entrained_")
            # 벽 열용량과 응결수 일부 날림 (2P-MA)은 아직 없다.
            return nothing
        elseif startswith(key, "RH_ws_")
            keywords[:RH_ws_2] = parse(Float64, value)
        elseif startswith(key, "capacity_spec_")
            keywords[:outlet_spec_1] = get(keywords, :outlet_spec_1, :enthalpy)
        elseif startswith(key, "outlet_spec_")
            keywords[:outlet_spec_1] = Symbol(lowercase(value))
        elseif startswith(key, "p_in_nominal_")
            keywords[Symbol("p_in_nominal_$(side)_Pa")] = 1e6 * parse(Float64, value)
        elseif startswith(key, "h_in_nominal_")
            keywords[Symbol("h_in_nominal_$(side)_J_kg")] = 1e3 * parse(Float64, value)
        elseif startswith(key, "pressure_spec_")
            keywords[Symbol("pressure_spec_$side")] = :saturation_temperature
            # 2P-TL 증발 쪽 기본 포화 온도는 243.15 K (응축 기본 313.15 K는 Nuri 기본과 같다).
            if occursin("evap", key)
                keywords[Symbol("T_sat_nominal_$(side)_K")] = get(keywords, Symbol("T_sat_nominal_$(side)_K"), 243.15)
            end
        elseif startswith(key, "T_evap_nominal_") || startswith(key, "T_cond_nominal_")
            keywords[Symbol("T_sat_nominal_$(side)_K")] = parse(Float64, value)
        elseif startswith(key, "inlet_spec_")
            keywords[Symbol("inlet_spec_$side")] = Symbol(lowercase(value))
        end
    end
    return keywords
end

# 저장조 상태 지정 ("Enthalpy 440" 등)을 Reservoir2P 키워드로 바꾼다.
function reservoir_energy(spec)
    kind, text = split(spec)
    value = parse(Float64, text)
    if kind == "Enthalpy"
        return (energy_spec=:enthalpy, reservoir_enthalpy_J_kg=1e3 * value)
    elseif kind == "Quality"
        return (energy_spec=:quality, reservoir_quality=value)
    elseif kind == "Subcooling"
        return (energy_spec=:subcooling, reservoir_subcooling_K=value)
    end
    return (energy_spec=:superheating, reservoir_superheating_K=value)
end

# 쪽 i 회로 (Simscape 탐침과 같은 순서): 저장조 A → 유량원 (ṁ, A 쪽이 양) → 블록 A, 블록 B → 저장조 B.
# ṁ < 0이면 저장조 압력을 바꾸어 B가 입구가 된다.
function add_probe_side!(network, side, record, area)
    mass_flow = record["in_m$side"]
    inlet_pressure = 1e6 * record["in_pin$(side)_MPa"]
    drop = 1e6 * record["in_dp$(side)_MPa"]
    energy = reservoir_energy(record["in_e2p$side"])
    pressure_A = mass_flow > 0 ? inlet_pressure : inlet_pressure - drop
    pressure_B = mass_flow > 0 ? inlet_pressure - drop : inlet_pressure
    add_component!(network, "fluid$side", TwoPhaseFluidProperties2P(R134A), "s$side")
    add_component!(network, "ra$side", Reservoir2P(; pressure_spec=:specified, reservoir_pressure_Pa=pressure_A,
        area_m2=area, energy...), "s$side")
    add_component!(network, "src$side", FlowRateSource2P(; source_type=:constant, mass_flow_kg_s=mass_flow,
        power_spec=:none, area_A_m2=area, area_B_m2=area), "s$side", "a$side")
    add_component!(network, "rb$side", Reservoir2P(; pressure_spec=:specified, reservoir_pressure_Pa=pressure_B,
        area_m2=area, energy...), "b$side")
    return nothing
end

# 쪽 2 회로 (열액체, 기체, 습공기; 저장조·유량원 면적 100 m²). 쪽 1과 같은 순서다.
function add_other_side!(network, record, kind)
    mass_flow = record["in_m2"]
    inlet_pressure = 1e6 * record["in_pin2_MPa"]
    drop = 1e6 * record["in_dp2_MPa"]
    temperature = record["in_T2_K"]
    pressure_A = mass_flow > 0 ? inlet_pressure : inlet_pressure - drop
    pressure_B = mass_flow > 0 ? inlet_pressure - drop : inlet_pressure
    if kind == "2PG"
        add_component!(network, "ra2", ReservoirG(; pressure_spec=:specified, reservoir_pressure_Pa=pressure_A,
            reservoir_temperature_K=temperature, area_m2=100), "s2")
        add_component!(network, "src2", FlowRateSourceG(; source_type=:constant, mass_flow_kg_s=mass_flow,
            power_spec=:none, area_A_m2=100, area_B_m2=100), "s2", "a2")
        add_component!(network, "rb2", ReservoirG(; pressure_spec=:specified, reservoir_pressure_Pa=pressure_B,
            reservoir_temperature_K=temperature, area_m2=100), "b2")
        return nothing
    elseif kind == "2PMA"
        reservoir(pressure) = ReservoirMA(; pressure_spec=:specified, reservoir_pressure_Pa=pressure,
            temperature_spec=:specified, reservoir_temperature_K=temperature, humidity_spec=:relative_humidity,
            humidity_value=record["in_RH2"], area_m2=100)
        add_component!(network, "air2", MoistAirPropertiesMA(), "s2")
        add_component!(network, "ra2", reservoir(pressure_A), "s2")
        add_component!(network, "src2", FlowRateSourceMA(; source_type=:constant, mass_flow_kg_s=mass_flow,
            area_A_m2=100, area_B_m2=100), "s2", "a2")
        add_component!(network, "rb2", reservoir(pressure_B), "b2")
        return nothing
    end
    add_component!(network, "water2", ThermalLiquidSettingsTL(WATER), "s2")
    add_component!(network, "ra2", ReservoirTL(; pressure_spec=:specified, reservoir_pressure_Pa=pressure_A,
        reservoir_temperature_K=temperature, area_m2=100), "s2")
    add_component!(network, "src2", FlowRateSourceTL(; source_type=:constant, mass_flow_kg_s=mass_flow,
        area_m2=100), "s2", "a2")
    add_component!(network, "rb2", ReservoirTL(; pressure_spec=:specified, reservoir_pressure_Pa=pressure_B,
        reservoir_temperature_K=temperature, area_m2=100), "b2")
    return nothing
end

# 블록 출력 Q₁ [W]의 끝 값과 끝 10 % 평균.
function steady_heat(record, keywords, kind)
    # 저장조·유량원 면적: 작은 포트 기록은 블록과 같은 면적, 기본 기록은 100 m² (Simscape 탐침 회로).
    area = get(keywords, :area_A1_m2, 100.0)
    network = PhysicalNetwork()
    add_probe_side!(network, 1, record, area)
    if kind == "2P2P"
        component = SystemLevelHeatExchanger2P2P(; fluid=R134A, keywords...)
        add_probe_side!(network, 2, record, area)
    else
        # 작은 포트 기록도 쪽 2 (열액체) 면적은 바꾸지 않았다.
        delete!(keywords, :area_A2_m2)
        delete!(keywords, :area_B2_m2)
        if kind == "2PTL"
            component = SystemLevelCondenserEvaporator2PTL(; fluid=R134A, liquid=WATER, keywords...)
        elseif kind == "2PG"
            component = SystemLevelCondenserEvaporator2PG(; fluid=R134A, keywords...)
        else
            # 명목 입구 상대 습도는 대화 상자 기본 0.5 (기록 행의 입구 습도와 다를 수 있다).
            component = SystemLevelCondenserEvaporator2PMA(; fluid=R134A, keywords...)
        end
        add_other_side!(network, record, kind)
    end
    add_component!(network, "hx", component, "a1", "b1", "a2", "b2")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    # 끝 시간은 Simscape 정지 시간과 같다 (작은 유량 행은 150000 s까지).
    result = simulate(system, BDF(; relative_tolerance=1e-7, absolute_tolerance=1e-8);
        t_end=record["stop_time"], n_steps=50)
    heats = result.outputs["net"][1, :]
    return heats[end], sum(heats[(end - 5):end]) / 6
end

# Simscape가 정상에 이르지 않은 행 (머리말).
has_mean(record) = get(record, "PS_L3_mean_last10pct", "") isa Float64
oscillating(record) = has_mean(record) ||
    abs(get(record, "PS_L3_drift_last10pct", 0.0) / record["Q1_W"]) > 0.1

# simscape_default_table_nominal: Simscape 내장 습공기 표 행 (Nuri 표와 다르다).
const SKIPPED_TAGS = ("simscape_default_table_nominal",)

function compare(name, nominal_limit, limit)
    kind = occursin("2ptl", name) ? "2PTL" : occursin("2pg", name) ? "2PG" : occursin("2pma", name) ? "2PMA" : "2P2P"
    worst = Dict(:nominal => (0.0, ""), :steady => (0.0, ""), :oscillating => (0.0, ""))
    for record in csv_records(name)
        keywords = block_keywords(record)
        if keywords === nothing || record["tag"] in SKIPPED_TAGS
            continue
        end
        # 진단용: BENCH_TAGS="a,b"이면 그 행만 돈다.
        if haskey(ENV, "BENCH_TAGS") && !(record["tag"] in split(ENV["BENCH_TAGS"], ','))
            continue
        end
        final, mean = steady_heat(record, keywords, kind)
        group = record["tag"] == "nominal" ? :nominal : oscillating(record) ? :oscillating : :steady
        reference = record["Q1_W"]
        computed = final
        if group === :oscillating
            reference = has_mean(record) ? record["PS_L3_mean_last10pct"] : reference
            computed = mean
        end
        error = abs(computed / reference - 1)
        if get(ENV, "BENCH_PRINT_ROWS", "") == "1"
            @printf("%-24s Nuri %9.3f  Simscape %9.3f  %.3e  끝 %9.3f\n", record["tag"], computed, reference, error,
                final)
            flush(stdout)
        end
        if error > worst[group][1]
            worst[group] = (error, record["tag"])
        end
        group_limit = group === :nominal ? nominal_limit : group === :oscillating ? OSCILLATING_LIMIT : limit
        @test error <= group_limit
    end
    for group in (:nominal, :steady, :oscillating)
        @printf("System-Level %s %s Q=%.3e (%s)\n", name, group, worst[group]...)
    end
    return nothing
end

# BENCH_ROWS_ONLY=1이면 시험 묶음 없이 함수만 읽는다 (행별 진단용).
if get(ENV, "BENCH_ROWS_ONLY", "") != "1"
@testset "508e. System-Level 2상 열교환기 Simscape 기록" begin
    for kind in ("2p2p", "2ptl")
        @testset "$kind 포트 면적 1e-5 m²" begin
            compare("sl_$(kind)_smallport", SMALL_PORT_NOMINAL_LIMIT, SMALL_PORT_LIMIT)
        end
        @testset "$kind 포트 면적 0.01 m² (기본)" begin
            compare("sl_$kind", DEFAULT_PORT_NOMINAL_LIMIT, DEFAULT_PORT_LIMIT)
        end
    end
    # Condenser Evaporator 2P-G, 2P-MA는 기본 포트 기록만 있다.
    for kind in ("2pg", "2pma")
        @testset "$kind 포트 면적 0.01 m² (기본)" begin
            compare("sl_$kind", DEFAULT_PORT_NOMINAL_LIMIT, DEFAULT_PORT_LIMIT)
        end
    end
end
end

end
