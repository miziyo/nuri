# 작업 508c Plate Heat Exchanger (TL-TL)를 PC Simscape 탐침 (R2026a, 2026-12-23)과 비교한다.
# 원본은 보호된 .sscp라 공개 문서 + 블랙박스 탐침으로 식을 맞췄다 (docs/tasks/508c-plate-heat-exchanger.md).
# 기록: benchmarks/data/simscape_lib_fluid_systems_508c_plate_{TLTL,lowflow}.csv (정상 상태, 70행).
# Simscape 회로 (쪽마다): 저장조 (p_in, T_in) → 유량원 (ṁ) → 블록 → 저장조 (p_in − Δp, T_in). ṁ < 0이면 B가 입구다.
# 저장조·유량원 면적 100 m². 열액체는 Nuri 물 표 (공기 0)를 쪽마다 넣었다.
# Nuri: 같은 회로를 BDF로 정지 시간의 2배까지 돌리고 Q₁, Q₂와 쪽마다 p_A − p_B를 비교한다.
module PlateHeatExchangerBenchmark

using NuriNetwork
using NuriSystem
using NuriODE: BDF
using Printf
using Test

include(joinpath(@__DIR__, "heat_exchanger_fixtures.jl"))
const WATER = air_free_water()

# 상대 오차 한계 (측정 최대의 약 3배). 측정 (2026-12-23, 70행): Q 최대 1.8e-5 (판 10장),
# 압력 손실 p_A − p_B 최대 5.1e-6 (판 10장).
const HEAT_LIMIT = 5e-5
const PRESSURE_LIMIT = 2e-5

# CSV 한 줄을 이름 → 값 사전으로 읽는다 (문자열 열 tag, params는 그대로).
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

# Simscape 매개변수 (이름 값 …)를 Nuri 키워드로 바꾼다. 이름 끝 _TL1/_TL2가 쪽 번호다.
function block_keywords(record)
    keywords = Dict{Symbol, Any}()
    tokens = split(record["params"])
    for index in 1:2:(length(tokens) - 1)
        key = tokens[index]
        value = tokens[index + 1]
        prefix = endswith(key, "_TL1") ? "side_1_" : endswith(key, "_TL2") ? "side_2_" : ""
        base = replace(key, "_TL1" => "", "_TL2" => "")
        if base == "plate_heat_coeff_spec"
            keywords[Symbol(prefix * "heat_spec")] = occursin("Colburn", value) ? :colburn : :martin
        elseif base == "plate_pressure_loss_spec"
            keywords[Symbol(prefix * "loss_spec")] = occursin("Friction", value) ? :friction_factor : :martin
        elseif base == "flow_arrangement"
            keywords[:flow_arrangement] = occursin("Parallel", value) ? :parallel : :counter
        elseif base == "plate_thermal_resistance"
            keywords[:plate_resistance] = value == "true"
        elseif base == "fouling_factor"
            # Simscape 단위 K·m²/kW.
            keywords[Symbol(prefix * "fouling_m2K_W")] = 1e-3 * parse(Float64, value)
        elseif base == "plate_num"
            keywords[:plate_count] = parse(Int, value)
        elseif base == "plate_corrugation_spec"
            keywords[:corrugation] = :chevron_geometry
        elseif base == "plate_chevron_angle"
            keywords[:chevron_angle_deg] = parse(Float64, value)
        else
            throw(ArgumentError("unknown Simscape parameter $key"))
        end
    end
    return keywords
end

# 쪽 i 회로: 입구 저장조 → 유량원 → 블록 A (절점 a_i), 블록 B (절점 b_i) → 저장조. ṁ < 0이면 압력을 바꾼다.
function add_probe_side!(network, side, record)
    mass_flow = record["in_m$side"]
    inlet_pressure = 1e6 * record["in_pin$(side)_MPa"]
    drop = 1e6 * record["in_dp$(side)_MPa"]
    temperature = record["in_T$(side)_K"]
    pressure_A = mass_flow > 0 ? inlet_pressure : inlet_pressure - drop
    pressure_B = mass_flow > 0 ? inlet_pressure - drop : inlet_pressure
    add_component!(network, "water$side", ThermalLiquidSettingsTL(WATER), "s$side")
    add_component!(network, "ra$side", ReservoirTL(; pressure_spec=:specified, reservoir_pressure_Pa=pressure_A,
        reservoir_temperature_K=temperature, area_m2=100), "s$side")
    add_component!(network, "src$side", FlowRateSourceTL(; source_type=:constant, mass_flow_kg_s=mass_flow,
        area_m2=100), "s$side", "a$side")
    add_component!(network, "rb$side", ReservoirTL(; pressure_spec=:specified, reservoir_pressure_Pa=pressure_B,
        reservoir_temperature_K=temperature, area_m2=100), "b$side")
    return nothing
end

# 정상 상태의 (Q₁, Q₂, p_A1 − p_B1, p_A2 − p_B2)를 돌려준다.
function steady_values(record)
    network = PhysicalNetwork()
    add_probe_side!(network, 1, record)
    add_probe_side!(network, 2, record)
    add_component!(network, "hx", PlateHeatExchangerTLTL(; block_keywords(record)...), "a1", "b1", "a2", "b2")
    for node in ("a1", "b1", "a2", "b2")
        add_component!(network, "p_$node", PressureTemperatureSensorTL(), node)
    end
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    result = simulate(system, BDF(; relative_tolerance=1e-9, absolute_tolerance=1e-10);
        t_end=2 * record["stop_time"], n_steps=4)
    y = result.outputs["net"][:, end]
    return (y[1], y[2], y[3] - y[4], y[5] - y[6])
end

@testset "508c. Plate Heat Exchanger (TL-TL) Simscape 탐침" begin
    worst_heat = (0.0, "")
    worst_pressure = (0.0, "")
    for name in ("plate_TLTL", "plate_lowflow")
        for record in csv_records(name)
            heat_1, heat_2, drop_1, drop_2 = steady_values(record)
            heat_error = max(abs(heat_1 / record["Q1_W"] - 1), abs(heat_2 / record["Q2_W"] - 1))
            pressure_error = max(abs(drop_1 / (1e6 * record["dp_side1_MPa"]) - 1),
                abs(drop_2 / (1e6 * record["dp_side2_MPa"]) - 1))
            if heat_error > worst_heat[1]
                worst_heat = (heat_error, record["tag"])
            end
            if pressure_error > worst_pressure[1]
                worst_pressure = (pressure_error, record["tag"])
            end
            @test heat_error <= HEAT_LIMIT
            @test pressure_error <= PRESSURE_LIMIT
        end
    end
    @printf("Plate HX (TL-TL) Q=%.3e (%s), Δp=%.3e (%s)\n", worst_heat..., worst_pressure...)
end

end
