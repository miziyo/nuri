# 502k 압력·온도·힘·위치와 유동의 역전을 Simscape와 같은 101개 시점에서 대조한다.
module PneumaticActuatorBenchmark

using Test
using NuriCore: load_case, run_case
using NuriNetwork
using NuriSystem

function pneumatic_case(medium, name, id)
    stem = lowercase(name * "_acting_actuator_" * medium)
    file = joinpath(@__DIR__, "..", "..", "examples", "lib_fluid_systems", stem * ".toml")
    case = load_case(file)
    blocks = Dict(block["name"] => block for block in case.params["block"])
    components = Dict(part["name"] => part for part in blocks["net"]["component"])
    actuator = components["actuator"]
    pair = name == "Double"
    suffix = pair ? "_A" : ""
    if id == 2
        blocks["speed"]["amplitude"] = -0.02
        actuator["mech_orientation"] = "negative"
        actuator["x0"] = -0.02
    elseif id == 3
        actuator["x0"] = 0.093834
    elseif id == 4
        components["supply_a"]["reservoir_temperature"] = 345.0
        actuator["dead_volume" * suffix] = 0.0005
        actuator["area_A"] = 0.001
        if pair
            components["supply_b"]["reservoir_temperature"] = 335.0
            actuator["dead_volume_B"] = 0.0002
            actuator["area_B"] = 0.002
        end
    elseif id == 5
        actuator["environment_spec"] = "specified"
        actuator["environment_pressure"] = 150000.0
        if pair
            actuator["single_fluid"] = false
        end
        if medium == "MA"
            actuator["humidity_init" * suffix] = 0.3
            if pair
                actuator["humidity_init_B"] = 0.7
            end
        end
    end
    return case
end

# Simscape 표의 수증기 유량 두 열은 맨 뒤에 있다. Julia는 유량 센서별로 신호가 모인다.
function pneumatic_outputs(raw, medium, name)
    if medium == "G"
        return raw
    elseif name == "Single"
        return raw[[1, 2, 4, 5, 6, 7, 3], :]
    end
    return raw[[1, 2, 4, 5, 6, 7, 8, 9, 11, 12, 3, 10], :]
end

function pneumatic_limit(signal, id)
    if id == 3 && signal == "force_N"
        return 1e-6
    elseif startswith(signal, "mdot") || startswith(signal, "vapor") || startswith(signal, "power")
        return 3e-7
    end
    return 5e-8
end

@testset "502k 기체·습공기 직선 작동기" begin
    for medium in ("G", "MA"), name in ("Single", "Double"), id in 1:5
        @testset "$medium $name $id" begin
            result = run_case(pneumatic_case(medium, name, id))
            outputs = pneumatic_outputs(result.outputs["net"], medium, name)
            file = "simscape_lib_fluid_systems_pneumatic_actuator_$(medium)_$(name)_$id.csv"
            rows = readlines(joinpath(dirname(@__DIR__), "data", file))
            signals = split(rows[1], ',')[2:end]
            expected = reduce(hcat, (parse.(Float64, split(row, ',')) for row in rows[2:end]))
            @test size(expected) == (length(signals) + 1, 101)
            @test size(outputs) == (length(signals), 101)
            @test maximum(abs, result.t - expected[1, :]) <= 1e-12
            for (i, signal) in enumerate(signals)
                reference = expected[i+1, :]
                ratio = maximum(abs, outputs[i, :] - reference) / maximum(abs, reference)
                println("PNEUMATIC $medium $name $id $signal simscape=$ratio")
                flush(stdout)
                @test ratio <= pneumatic_limit(signal, id)
            end
            # 정확한 변위는 주어진 사인 속도의 적분이다.
            direction = id == 2 ? -1 : 1
            start = id == 3 ? 0.093834 : 0.02
            position = direction .* (start .+ 0.02 / (2π) .* (1 .- cospi.(2 .* result.t)))
            @test maximum(abs, position - outputs[6, :]) < 1e-9
            @test minimum(outputs[1, :]) < 0 < maximum(outputs[1, :])
            if id != 3
                ambient = id == 5 ? 150000 : 101325
                force = -0.01 .* (outputs[3, :] .- ambient)
                if name == "Double"
                    force .+= 0.007 .* (outputs[9, :] .- ambient)
                end
                @test maximum(abs, direction .* force - outputs[5, :]) < 1e-6
            else
                @test maximum(outputs[6, :]) > 0.10019
            end
        end
    end
end

end
