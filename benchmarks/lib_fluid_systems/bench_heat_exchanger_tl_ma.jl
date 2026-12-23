# 작업 508d Heat Exchanger (TL-MA)를 PC Simscape 기록 (R2026a, 2026-12-23)과 비교한다.
# 원본은 보호된 .sscp라 문서 식과 블랙박스 기록으로 식을 맞췄다 (docs/tasks/508d-heat-exchanger-tl-ma.md).
# 기록: benchmarks/data/simscape_lib_fluid_systems_508d_hx_tlma.csv (정상 상태).
# 스크립트: benchmarks/matlab/simscape_lib_fluid_systems_508d_{probe,batch,rows}.m.
# Simscape 회로 (쪽마다): 저장조 (p_in, T_in, RH_in) → 유량원 (ṁ) → 블록 → 저장조 (p_in − Δp). ṁ < 0이면 B가 입구다.
# 습공기 표는 Nuri 표를 Simscape에 넣었다 (행 ma_table = "nuri"). 다른 행은 뺀다. 열액체는 Nuri 물 표 (공기 0).
# 무시한 매개변수: wall_thermal_mass, fraction_entrained_MA (정상 상태에 영향 없음).
module HeatExchangerTLMABenchmark

using NuriNetwork
using NuriSystem
using NuriODE: BDF
using Printf
using Test

include(joinpath(@__DIR__, "heat_exchanger_fixtures.jl"))
const WATER = air_free_water()
const AIR = NuriNetwork.DEFAULT_MOIST_AIR

# 상대 오차 한계 (측정 최대의 약 2배). 측정 (2026-12-23):
# - 마른 행 Q: 2.8e-3 (m2x0.3). 명목 1.2e-3. 원인: E-NTU 분모의 작은 열용량 바닥값 c0 (Simscape 맞춤값 0.45 W/K,
#   식 미확인, Nuri 0.20 W/K)과 교차류 ε 차이 (4.6e-4~9.5e-4, 원인 미확인).
# - 젖은 행 Q: 2.8e-2 (cond_RH2=0.9_m2x0.3), 응결 W: 3.2e-2. 원인: 등가 열용량 c_eq 정의 미확인.
# - 압력 손실 (기록 입구·출구 평균 물성으로 블록 함수를 부름): 관·일반 형상 1.2e-4, 관 손실 계수 방식 1.2e-2,
#   관군 Euler 1.8e-3, 관군 Martin 5.4e-2 (Simscape는 VDI 꼴의 2배에 Re에 따라 4~6% 더 큼, 원인 미확인).
const DRY_LIMIT = 6e-3
const WET_HEAT_LIMIT = 6e-2
const CONDENSATION_LIMIT = 6e-2
const PRESSURE_LIMITS = Dict(:exact => 1e-3, :loss_coefficient => 2.5e-2, :euler => 4e-3, :martin => 1e-1)

function csv_records()
    path = joinpath(dirname(@__DIR__), "data", "simscape_lib_fluid_systems_508d_hx_tlma.csv")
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
        if record["ma_table"] == "nuri"
            push!(records, record)
        end
    end
    return records
end

enum_name(value) = split(value, '.')[end]
snake(name) = Symbol(lowercase(replace(name, r"([a-z])([A-Z])" => s"\1_\2")))

# Simscape 매개변수 (이름 값 …)를 Nuri 키워드로 바꾼다. 이름 끝 _TL은 열액체 쪽, _MA는 습공기 쪽.
function block_keywords(record)
    liquid = Dict{Symbol, Any}(:flow_geometry => :tubes)
    air = Dict{Symbol, Any}()
    top = Dict{Symbol, Any}()
    tokens = split(record["params"])
    for index in 1:2:(length(tokens) - 1)
        key = tokens[index]
        value = tokens[index + 1]
        side = endswith(key, "_TL") ? liquid : air
        if key == "flow_arrangement"
            top[:flow_arrangement] = snake(enum_name(value))
        elseif key == "cross_flow_arrangement"
            top[:cross_flow_arrangement] = snake(enum_name(value))
        elseif startswith(key, "tube_heat_coeff_spec")
            side[:heat_spec] = snake(enum_name(value))
        elseif startswith(key, "tube_pressure_loss_spec")
            side[:pressure_loss_spec] = enum_name(value) == "LossCoeff" ? :loss_coefficient : :haaland
        elseif startswith(key, "tube_local_pressure_loss_spec")
            side[:local_loss_spec] = enum_name(value) == "LossCoefficient" ? :loss_coefficient : :aggregate_length
        elseif startswith(key, "bank_arrangement")
            side[:bank_arrangement] = snake(enum_name(value))
        elseif startswith(key, "bank_heat_coeff_spec")
            side[:bank_heat_spec] = snake(enum_name(value))
        elseif startswith(key, "bank_pressure_loss_spec")
            side[:bank_loss_spec] = snake(enum_name(value))
        elseif startswith(key, "flow_geometry")
            name = enum_name(value)
            side[:flow_geometry] = name == "InsideTubes" ? :tubes : name == "AcrossTubeBank" ? :bank : :generic
        elseif startswith(key, "fouling_factor")
            side[:fouling_m2K_W] = parse(Float64, value) / 1000
        elseif startswith(key, "fin_area")
            side[:fin_area_m2] = parse(Float64, value)
        elseif startswith(key, "fin_efficiency")
            side[:fin_efficiency] = parse(Float64, value)
        elseif key == "R_wall"
            top[:wall_resistance_K_W] = parse(Float64, value) / 1000
        elseif key == "RH_ws_MA"
            top[:saturation_humidity] = parse(Float64, value)
        elseif key in ("wall_thermal_mass", "fraction_entrained_MA")
            continue
        else
            error("unknown Simscape parameter $key")
        end
    end
    return (; top..., liquid=(; liquid...), air=(; air...))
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

# 블록 출력 (Q₁, Q₂, 응결 W)을 정상 상태에서 읽는다.
function steady_outputs(record)
    network = PhysicalNetwork()
    add_probe_side!(network, 1, false, record)
    add_probe_side!(network, 2, true, record)
    add_component!(network, "hx", HeatExchangerTLMA(; block_keywords(record)...), "a1", "b1", "a2", "b2")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    result = simulate(system, BDF(; relative_tolerance=1e-9, absolute_tolerance=1e-10);
        t_end=2 * record["stop_time"], n_steps=4)
    return result.outputs["net"][:, end]
end

# 쪽 압력 손실을 기록 입구·출구 평균 물성으로 블록 함수에서 계산한다 (A → B 방향 Δp = p_A − p_B).
function liquid_pressure_drop(record, geometry)
    pressure = 1e6 * record["thermal_liquid_1__p_MPa"]
    temperatures = (record["thermal_liquid_1__T_in_K"], record["thermal_liquid_1__T_out_K"])
    density = sum(NuriNetwork.tl_density(WATER, T, pressure).value for T in temperatures) / 2
    viscosity = sum(NuriNetwork.tl_dynamic_viscosity(WATER, T, pressure).value for T in temperatures) / 2
    return heat_exchanger_pressure_loss(geometry, record["in_m1"], density, viscosity)
end

function air_pressure_drop(record, geometry)
    pressure = 1e6 * record["moist_air_2__p_MPa"]
    states = ((record["moist_air_2__T_in_K"], record["moist_air_2__x_w_in_1"]),
        (record["moist_air_2__T_out_K"], record["moist_air_2__x_w_out_1"]))
    density = sum(pressure / (NuriNetwork.moist_air_gas_constant(AIR, x) * T) for (T, x) in states) / 2
    viscosity = sum(NuriNetwork.moist_air_transport_mixture(AIR, AIR.air_viscosity_Pa_s, AIR.vapor_viscosity_Pa_s,
        T, x) for (T, x) in states) / 2
    # 기록 dp_side2는 입구 − 출구 압력 (유량원이 B → A로 보내는 꼴이라 부호가 반대다).
    return -heat_exchanger_pressure_loss(geometry, -record["in_m2"], density, viscosity)
end

function pressure_kind(geometry)
    if geometry.kind === :bank
        return geometry.loss_spec === :martin ? :martin : :euler
    end
    return geometry.kind === :tubes && geometry.loss_spec === :loss_coefficient ? :loss_coefficient : :exact
end

function compare()
    worst = Dict(:dry => (0.0, ""), :wet => (0.0, ""), :condensation => (0.0, ""))
    pressure_worst = Dict(kind => (0.0, "") for kind in keys(PRESSURE_LIMITS))
    for record in csv_records()
        outputs = steady_outputs(record)
        heat_error = max(abs(outputs[1] / record["Q1_W"] - 1), abs(outputs[2] / record["Q2_W"] - 1))
        wet = record["W_kg_s"] > 1e-6
        group = wet ? :wet : :dry
        if heat_error > worst[group][1]
            worst[group] = (heat_error, record["tag"])
        end
        @test heat_error <= (wet ? WET_HEAT_LIMIT : DRY_LIMIT)
        if wet
            error = abs(outputs[3] / record["W_kg_s"] - 1)
            if error > worst[:condensation][1]
                worst[:condensation] = (error, record["tag"])
            end
            @test error <= CONDENSATION_LIMIT
        else
            @test outputs[3] <= 1e-7
        end
        component = HeatExchangerTLMA(; block_keywords(record)...)
        sides = ((component.liquid.flow, liquid_pressure_drop, "dp_side1_MPa"),
            (component.air_geometry, air_pressure_drop, "dp_side2_MPa"))
        for (geometry, drop, column) in sides
            kind = pressure_kind(geometry)
            error = abs(drop(record, geometry) / (1e6 * record[column]) - 1)
            if error > pressure_worst[kind][1]
                pressure_worst[kind] = (error, record["tag"])
            end
            @test error <= PRESSURE_LIMITS[kind]
        end
    end
    @printf("HX (TL-MA) 마른 Q=%.3e (%s)\n", worst[:dry]...)
    @printf("HX (TL-MA) 젖은 Q=%.3e (%s)\n", worst[:wet]...)
    @printf("HX (TL-MA) 응결 W=%.3e (%s)\n", worst[:condensation]...)
    for kind in sort(collect(keys(pressure_worst)))
        @printf("HX (TL-MA) Δp %s=%.3e (%s)\n", kind, pressure_worst[kind]...)
    end
    return nothing
end

# BENCH_ROWS_ONLY=1이면 시험 묶음 없이 함수만 읽는다 (행별 진단용).
if get(ENV, "BENCH_ROWS_ONLY", "") != "1"
@testset "508d. Heat Exchanger (TL-MA) Simscape 기록" begin
    compare()
end
end

end
