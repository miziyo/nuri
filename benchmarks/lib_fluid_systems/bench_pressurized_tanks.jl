# 504d Simscape Fluids R2026a의 가압 탱크. 액체량과 두 상의 압력·온도·유량을 대조한다.
module PressurizedTankBenchmark

using Test
using NuriCore: load_case, run_case
using NuriNetwork
using NuriSystem

function second_signal!(case, amplitude, bias)
    second = deepcopy(case.params["block"][1])
    second["name"] = "auxiliary"
    second["amplitude"] = amplitude
    second["bias"] = bias
    push!(case.params["block"], second)
    push!(case.params["connection"], Dict("from" => "auxiliary:1", "to" => "net:2"))
    return nothing
end

function tank_case(name, id)
    tl = name == "TL"
    file = tl ? "tank_g_tl.toml" : "tank_g_il.toml"
    case = load_case(joinpath(@__DIR__, "..", "..", "examples", "lib_fluid_systems", file))
    blocks = Dict(block["name"] => block for block in case.params["block"])
    components = blocks["net"]["component"]
    parts = Dict(part["name"] => part for part in components)
    flow = blocks["flow"]
    storage = parts["storage"]
    if id == 2
        flow["amplitude"] = -0.44
        flow["bias"] = 0.10
        storage["inlet_areas"] = [0.0003]
        storage["p_gas"] = 600000.0
        storage["T_gas"] = 342.0
        parts["gas_heat"]["heat_flow"] = -18.0
        if tl
            parts["heat"]["heat_flow"] = -900.0
            parts["inlet"]["reservoir_temperature"] = 285.0
            parts["inlet"]["area"] = 0.0003
            parts["source"]["area"] = 0.0003
        else
            parts["oil"]["air_fraction"] = 0.005
        end
    elseif id == 3
        flow["amplitude"] = 0.0
        parts["gas_heat"]["heat_flow"] = 35.0
        if tl
            parts["heat"]["heat_flow"] = 1500.0
        end
    elseif id in (4, 5)
        pressure = id == 4 ? 265000.0 : 220000.0
        if id == 5
            flow["amplitude"] = -0.28
            parts["gas_heat"]["heat_flow"] = 16.0
            if tl
                parts["heat"]["heat_flow"] = 840.0
            end
        end
        filter!(part -> part["name"] != "cap", components)
        push!(components, Dict{String, Any}("name" => "gas_inlet", "type" => "reservoir_g",
            "nodes" => ["other"], "pressure_spec" => "specified", "reservoir_pressure" => pressure,
            "reservoir_temperature" => 315.0, "area_A" => 0.001))
        push!(components, Dict{String, Any}("name" => "gas_meter", "type" => "flow_rate_sensor_g",
            "nodes" => ["other", "return"]))
        push!(components, Dict{String, Any}("name" => "gas_loss", "type" => "flow_resistance_g",
            "nodes" => ["return", "g2"], "delta_p_nominal" => 1e4, "mdot_nominal" => 0.002,
            "area" => 0.001, "laminar_fraction" => 0.2))
    elseif id == 6
        flow["amplitude"] = 36000.0
        flow["bias"] = 265000.0
        parts["inlet"]["pressure_input"] = true
        parts["source"]["type"] = tl ? "flow_resistance_tl" : "flow_resistance_il"
        parts["source"]["delta_p_nominal"] = 45000.0
        parts["source"]["mdot_nominal"] = 0.25
        parts["source"]["laminar_fraction"] = 0.2
    elseif id == 7
        storage["level"] = 0.77
        storage["level_TLU"] = [0.0, 0.55, 0.8, 2.0]
        storage["volume_TLU"] = [0.0, 0.0012, 0.002, 0.008]
        storage["g"] = 3.72
    elseif id == 8
        storage["volume_total"] = 0.0034
        parts["gas_heat"]["heat_flow"] = 4.0
        flow["amplitude"] = 0.20
    elseif id == 9
        insert!(storage["nodes"], 5, "second")
        storage["inlet_heights"] = [0.1, 0.5]
        storage["inlet_areas"] = [1e-4, 2e-4]
        other = deepcopy(parts["source"])
        other["name"] = "other"
        other["nodes"] = ["supply", "second"]
        if tl
            other["area"] = 2e-4
        end
        sensor = deepcopy(parts["pressure"])
        sensor["name"] = "second_pressure"
        sensor["nodes"] = ["second"]
        push!(components, other, sensor)
        second_signal!(case, -0.25, 0.11)
    elseif id == 10
        storage["level"] = 0.0015
        storage["inlet_heights"] = [0.0]
        flow["amplitude"] = 0.0009
        parts["gas_heat"]["heat_flow"] = -12.0
        if tl
            parts["heat"]["heat_flow"] = 45.0
            storage["T_liquid"] = 292.0
        end
    end
    return case
end

@testset "504d 기체 가압 탱크" begin
    for name in ("IL", "TL"), id in 1:10
        @testset "$name $id" begin
            result = run_case(tank_case(name, id))
            outputs = result.outputs["net"]
            file = "simscape_lib_fluid_systems_pressurized_tanks_$(name)_$id.csv"
            rows = readlines(joinpath(dirname(@__DIR__), "data", file))
            signals = split(rows[1], ',')[2:end]
            reference = reduce(hcat, (parse.(Float64, split(row, ',')) for row in rows[2:end]))
            count = name == "IL" ? 7 : 10
            if id in (4, 5)
                count += 2
            elseif id == 9
                count += name == "IL" ? 1 : 2
            end
            @test size(reference) == (count + 1, 101)
            @test size(outputs) == (count, 101)
            @test maximum(abs, result.t - reference[1, :]) <= 1e-12
            # 신호별 최대 절대 오차를 각 기준 신호의 최대 절댓값으로 나눈다.
            for (i, signal) in enumerate(signals)
                expected = reference[i+1, :]
                error = maximum(abs, outputs[i, :] - expected)
                if i == 1 && id == 3
                    @test maximum(abs, expected) < 1e-12
                    @test error < 1e-12
                    continue
                end
                ratio = error / maximum(abs, expected)
                println("PRESSURIZED_TANK $name $id $signal simscape=$ratio")
                @test ratio < 1e-7
            end
            level = outputs[name == "IL" ? 3 : 4, :]
            gas_pressure = outputs[name == "IL" ? 5 : 8, :]
            @test minimum(gas_pressure) > 0
            @test minimum(level) > 0
            if id == 3
                @test gas_pressure[end] > gas_pressure[1]
                @test outputs[name == "IL" ? 7 : 10, end] > 300
            elseif id == 4
                @test maximum(gas_pressure) > 265000
            elseif id == 5
                @test gas_pressure[end] < gas_pressure[1]
            elseif id == 6
                @test minimum(outputs[1, :]) < 0 < maximum(outputs[1, :])
            elseif id == 7
                @test minimum(level) < 0.8 < maximum(level)
            elseif id == 8
                @test maximum(gas_pressure) > 3e5
            elseif id == 9
                @test level[end] > level[1]
            elseif id == 10
                @test maximum(level) < 0.002
            end
        end
        flush(stdout)
    end
end

end
