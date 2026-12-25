# 작업 508c System-Level Heat Exchanger (MA-MA, TL-MA)를 PC Simscape 기록 (R2026a, 2026-12-23)과 비교한다.
# 원본은 보호된 .sscp라 문서 식과 블랙박스 기록으로 식을 맞췄다 (docs/tasks/508c-system-level-moist-air.md).
# 기록: benchmarks/data/simscape_lib_fluid_systems_508c_sl_{MAMA,TLMA}.csv (정상 상태, 정지 시간 600 s).
# 스크립트: benchmarks/matlab/simscape_lib_fluid_systems_508c_sl_rows.m.
# Simscape 회로 (쪽마다): 저장조 (p_in, T_in, RH_in) → 유량원 (ṁ) → 블록 → 저장조 (p_in − Δp). ṁ < 0이면 B가 입구다.
# 습공기 표는 Nuri 표를 Simscape에 넣었다 (행 ma_table = "nuri"). "simscape_default" 행은 Simscape 내장 표라
# 넓은 한계로 비교한다. 열액체는 Nuri 물 표 (공기 0).
# 뺀 행: 교차 흐름 (Cross, 아직 없음). 무시한 매개변수: operating_condition (명목 입구 온도로 대신),
# fraction_entrained (정상 상태에 영향 없음), MA-MA의 capacity_spec·T_out_nominal (Simscape 결과가 명목 행과 같음).
module SystemLevelMoistAirBenchmark

using NuriNetwork
using NuriSystem
using NuriODE: BDF
using Printf
using Test

include(joinpath(@__DIR__, "heat_exchanger_fixtures.jl"))
const WATER = air_free_water()

# 상대 오차 한계 (측정 최대의 약 1.3~3배). 측정 (2026-12-25, docs/reports/255-system-level-two-phase-accuracy.md):
# - 명목 행 (nominal_counter, nominal_parallel): Q MA-MA 5e-5, TL-MA 4e-5.
# - 그 밖의 행: Q MA-MA 4.4e-3 (Q_nominal = 3 kW), TL-MA 2.1e-3 (b = 0.6). 나머지 행은 1.5e-3, 4.2e-4 이하.
# - 응결 유량 W (Simscape 값이 1e-5 kg/s 넘는 행): 1.04e-2 (Simscape 내장 표 행), 나머지 2.8e-3 이하.
const NOMINAL_LIMIT = 1.5e-4
const HEAT_LIMITS = Dict("MAMA" => 6e-3, "TLMA" => 3e-3)
const CONDENSATION_LIMIT = 1.5e-2

function csv_records(name)
    path = joinpath(dirname(@__DIR__), "data", "simscape_lib_fluid_systems_508c_$name.csv")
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

# Simscape 매개변수 이름 끝 (MA1, MA2, TL, MA)을 쪽 번호로 바꾼다.
function side_number(key, kind)
    if endswith(key, "MA1") || endswith(key, "TL")
        return "1"
    end
    if endswith(key, "MA2")
        return "2"
    end
    return kind == "TLMA" ? "2" : "1"
end

# Simscape 매개변수 (이름 값 …)를 Nuri 키워드로 바꾼다.
function block_keywords(record, kind)
    keywords = Dict{Symbol, Any}()
    tokens = split(record["params"])
    for index in 1:2:(length(tokens) - 1)
        key = tokens[index]
        value = tokens[index + 1]
        side = side_number(key, kind)
        if key == "flow_arrangement"
            keywords[:flow_arrangement] = Symbol(lowercase(split(value, '.')[end]))
        elseif occursin(r"^[abc]_", key)
            keywords[Symbol(key[1:1] * "_" * side)] = parse(Float64, value)
        elseif startswith(key, "T_in_nominal_")
            keywords[Symbol("T_in_nominal_" * side * "_K")] = parse(Float64, value)
        elseif key == "Q_nominal"
            keywords[:heat_nominal_W] = 1000 * parse(Float64, value)
        elseif startswith(key, "RH_ws_")
            keywords[Symbol("RH_ws_" * side)] = parse(Float64, value)
        elseif startswith(key, "T_out_nominal_") && kind == "TLMA"
            keywords[:T_out_nominal_1_K] = parse(Float64, value)
        end
    end
    return keywords
end

# 쪽 i 회로: 입구 저장조 → 유량원 → 블록 A (절점 a_i), 블록 B (절점 b_i) → 저장조. ṁ < 0이면 압력을 바꾼다.
function add_probe_side!(network, side, moist, record)
    mass_flow = record["in_m$side"]
    inlet_pressure = 1e6 * record["in_pin$(side)_MPa"]
    drop = 1e6 * record["in_dp$(side)_MPa"]
    temperature = record["in_T$(side)_K"]
    pressure_A = mass_flow > 0 ? inlet_pressure : inlet_pressure - drop
    pressure_B = mass_flow > 0 ? inlet_pressure - drop : inlet_pressure
    if moist
        humidity = record["in_RH$side"]
        reservoir(pressure) = ReservoirMA(; pressure_spec=:specified, reservoir_pressure_Pa=pressure,
            temperature_spec=:specified, reservoir_temperature_K=temperature, humidity_spec=:relative_humidity,
            humidity_value=humidity, area_m2=100)
        add_component!(network, "air$side", MoistAirPropertiesMA(), "s$side")
        add_component!(network, "ra$side", reservoir(pressure_A), "s$side")
        add_component!(network, "src$side", FlowRateSourceMA(; source_type=:constant, mass_flow_kg_s=mass_flow,
            area_A_m2=100, area_B_m2=100), "s$side", "a$side")
        add_component!(network, "rb$side", reservoir(pressure_B), "b$side")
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

# 블록 출력 (Q₁, Q₂, 응결 …)을 정상 상태에서 읽는다.
function steady_outputs(record, kind)
    keywords = block_keywords(record, kind)
    component = kind == "MAMA" ? SystemLevelHeatExchangerMAMA(; keywords...) :
                SystemLevelHeatExchangerTLMA(; fluid=WATER, keywords...)
    network = PhysicalNetwork()
    add_probe_side!(network, 1, kind == "MAMA", record)
    add_probe_side!(network, 2, true, record)
    add_component!(network, "hx", component, "a1", "b1", "a2", "b2")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    result = simulate(system, BDF(; relative_tolerance=1e-9, absolute_tolerance=1e-10);
        t_end=2 * record["stop_time"], n_steps=4)
    return result.outputs["net"][:, end]
end

is_nominal(record) = isempty(record["params"]) || startswith(record["tag"], "nominal")

function compare(kind)
    worst = Dict(:nominal => (0.0, ""), :heat => (0.0, ""), :condensation => (0.0, ""))
    for record in csv_records("sl_$kind")
        if occursin("Cross", record["params"])
            continue
        end
        outputs = steady_outputs(record, kind)
        heat_error = max(abs(outputs[1] / record["Q1_W"] - 1), abs(outputs[2] / record["Q2_W"] - 1))
        nominal = is_nominal(record) && record["tag"] in ("nominal_counter", "nominal_parallel")
        group = nominal ? :nominal : :heat
        if heat_error > worst[group][1]
            worst[group] = (heat_error, record["tag"])
        end
        @test heat_error <= (nominal ? NOMINAL_LIMIT : HEAT_LIMITS[kind])
        # 응결 유량: MA-MA는 (W₁, W₂), TL-MA는 W₂ (기록 열 W_kg_s).
        references = kind == "MAMA" ? (record["W1_kg_s"], record["W2_kg_s"]) : (record["W_kg_s"],)
        for (k, reference) in enumerate(references)
            computed = outputs[2 + k]
            if reference > 1e-5
                error = abs(computed / reference - 1)
                if error > worst[:condensation][1]
                    worst[:condensation] = (error, record["tag"])
                end
                @test error <= CONDENSATION_LIMIT
            else
                @test computed <= 1e-5
            end
        end
    end
    @printf("System-Level %s 명목 Q=%.3e (%s)\n", kind, worst[:nominal]...)
    @printf("System-Level %s Q=%.3e (%s)\n", kind, worst[:heat]...)
    @printf("System-Level %s 응결 W=%.3e (%s)\n", kind, worst[:condensation]...)
    return nothing
end

# BENCH_ROWS_ONLY=1이면 시험 묶음 없이 함수만 읽는다 (행별 진단용).
if get(ENV, "BENCH_ROWS_ONLY", "") != "1"
@testset "508c. System-Level 열교환기 (MA-MA, TL-MA) Simscape 기록" begin
    @testset "System-Level Heat Exchanger (MA-MA)" begin
        compare("MAMA")
    end
    @testset "System-Level Heat Exchanger (TL-MA)" begin
        compare("TLMA")
    end
end
end

end
