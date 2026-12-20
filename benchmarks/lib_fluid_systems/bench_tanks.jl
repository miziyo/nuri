# 504c Simscape Fluids R2026a 탱크. 입력과 포트 압력, 저장량, 온도, 에너지 유량을 각각 비교한다.
module TankBenchmark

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
    file = tl ? "tank_tl.toml" : "tank_il.toml"
    case = load_case(joinpath(@__DIR__, "..", "..", "examples", "lib_fluid_systems", file))
    blocks = Dict(block["name"] => block for block in case.params["block"])
    components = blocks["net"]["component"]
    parts = Dict(part["name"] => part for part in components)
    flow = blocks["flow"]
    storage = parts["storage"]
    if id == 2
        flow["amplitude"] = -0.45
        flow["bias"] = -0.08
        storage["level"] = 1.4
        storage["pressure_spec"] = "specified"
        storage["tank_pressure"] = 255000.0
        storage["inlet_areas"] = [0.0003]
        if tl
            parts["heat"]["heat_flow"] = -350.0
            parts["inlet"]["reservoir_temperature"] = 290.0
            parts["inlet"]["area"] = 0.0003
            parts["source"]["area"] = 0.0003
        end
    elseif id == 3
        storage["level"] = 0.77
        storage["level_TLU"] = [0.0, 0.55, 0.8, 2.0]
        storage["volume_TLU"] = [0.0, 0.0012, 0.002, 0.008]
        storage["g"] = 3.72
    elseif id == 4
        flow["amplitude"] = 0.0
        if tl
            parts["heat"]["heat_flow"] = 2500.0
        end
    elseif id == 5
        storage["nodes"] = tl ? ["chamber", "second", "wall"] : ["chamber", "second"]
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
    elseif id == 6
        flow["amplitude"] = 20000.0
        flow["bias"] = 110000.0
        parts["inlet"]["pressure_input"] = true
        parts["source"]["type"] = tl ? "flow_resistance_tl" : "flow_resistance_il"
        parts["source"]["delta_p_nominal"] = 45000.0
        parts["source"]["mdot_nominal"] = 0.25
        parts["source"]["laminar_fraction"] = 0.2
    elseif id == 7
        storage["pressure_spec"] = "variable"
        storage["tank_pressure"] = 225000.0
        second_signal!(case, 18000.0, 225000.0)
    elseif id == 8
        flow["amplitude"] = 0.42
        flow["bias"] = -0.08
        storage["pressure_spec"] = "specified"
        storage["tank_pressure"] = 900000.0
        if tl
            parts["heat"]["heat_flow"] = -3000.0
        else
            parts["oil"]["air_fraction"] = 0.005
        end
    elseif id in (9, 13, 14)
        if id == 9
            flow["bias"] = 0.42
        elseif id == 13
            flow["amplitude"] = 0.0
            flow["bias"] = -0.08
        else
            flow["amplitude"] = 0.30
        end
        storage["inlet_heights"] = [0.96]
        storage["level_check"] = "none"
    elseif id == 10
        storage["level"] = 0.0005
        storage["inlet_heights"] = [0.0]
        storage["pressure_spec"] = "specified"
        storage["tank_pressure"] = 420000.0
        flow["amplitude"] = 0.0003
        if tl
            parts["heat"]["heat_flow"] = 60.0
        end
    elseif id == 11
        storage["level"] = 0.6
        storage["level_TLU"] = [0.0, 0.55, 0.8, 2.0]
        storage["volume_TLU"] = [0.0, 0.0012, 0.002, 0.008]
        storage["pressure_spec"] = "specified"
        storage["tank_pressure"] = 850000.0
        flow["amplitude"] = 0.6
        flow["bias"] = 0.15
        if tl
            storage["T_I"] = 312.7
            parts["inlet"]["reservoir_temperature"] = 355.0
            parts["heat"]["heat_flow"] = 1000.0
        end
    elseif id == 12
        nodes = ["chamber", "node2", "node3", "node4", "node5", "node6"]
        storage["nodes"] = tl ? [nodes..., "wall"] : nodes
        storage["inlet_heights"] = [0.1, 0.2, 0.3, 0.4, 0.5, 0.6]
        storage["inlet_areas"] = [1e-4, 2e-4, 3e-4, 4e-4, 5e-4, 6e-4]
        for i in 2:6
            sensor = deepcopy(parts["pressure"])
            sensor["name"] = "pressure_$i"
            sensor["nodes"] = [nodes[i]]
            push!(components, sensor)
        end
    end
    return case
end

@testset "504c 등온 액체·열액체 탱크" begin
    for name in ("IL", "TL"), id in 1:14
        @testset "$name $id" begin
            result = run_case(tank_case(name, id))
            outputs = result.outputs["net"]
            file = "simscape_lib_fluid_systems_tanks_$(name)_$id.csv"
            rows = readlines(joinpath(dirname(@__DIR__), "data", file))
            signals = split(rows[1], ',')[2:end]
            reference = reduce(hcat, (parse.(Float64, split(row, ',')) for row in rows[2:end]))
            count = name == "IL" ? 4 : 8
            if id == 5
                count += name == "IL" ? 1 : 2
            elseif id == 12
                count += name == "IL" ? 5 : 10
            end
            @test size(reference) == (count + 1, 101)
            @test size(outputs) == (count, 101)
            @test maximum(abs, result.t - reference[1, :]) <= 1e-12
            # 신호별 최대 절대 오차를 각 기준 신호의 최대 절댓값으로 나눈다.
            for (i, signal) in enumerate(signals)
                expected = reference[i+1, :]
                error = maximum(abs, outputs[i, :] - expected)
                if i == 1 && id == 4
                    @test maximum(abs, expected) < 1e-12
                    @test error < 1e-12
                    continue
                end
                ratio = error / maximum(abs, expected)
                println("TANK $name $id $signal simscape=$ratio")
                @test ratio < 1e-7
            end
            pressure = outputs[name == "IL" ? 4 : 6, :]
            level = outputs[name == "IL" ? 3 : 4, :]
            @test minimum(pressure) > 0
            @test minimum(level) > 0
            if id == 3
                @test minimum(level) < 0.8 < maximum(level)
            elseif id == 4 && name == "TL"
                @test outputs[5, end] > outputs[5, 1] + 0.1
                @test level[end] > level[1]
            elseif id == 5
                @test level[end] > level[1]
            elseif id == 6
                @test minimum(outputs[1, :]) < 0 < maximum(outputs[1, :])
            elseif id == 9
                @test maximum(level) < 0.96
                @test maximum(abs, pressure .- 101325.0) < 1e-6
            elseif id == 10
                @test maximum(level) < 0.001
            elseif id == 11 && name == "TL"
                @test minimum(outputs[5, :]) < 313.16 < maximum(outputs[5, :])
            elseif id == 12
                port_pressures = name == "IL" ? outputs[5:9, :] : outputs[9:2:17, :]
                @test maximum(diff(port_pressures; dims=1)) < 0
            elseif id == 13
                @test maximum(pressure) < 101325
                @test maximum(abs, level .- level[1]) < 1e-12
            elseif id == 14
                @test level[51] > level[1]
                @test maximum(abs, level[51:end] .- level[51]) < 1e-8
            end
        end
        flush(stdout)
    end
end

end
