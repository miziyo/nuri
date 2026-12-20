# 502l 탄성 편조, 주변 압력, 양 끝의 접촉·이탈을 포함한 공압 인공근육 회로다.
module AirMuscleBenchmark

using Test
using NuriCore: load_case, run_case
using NuriNetwork
using NuriSystem

function muscle_case(id)
    file = joinpath(@__DIR__, "..", "..", "examples", "lib_fluid_systems", "air_muscle_actuator_g.toml")
    case = load_case(file)
    blocks = Dict(block["name"] => block for block in case.params["block"])
    components = Dict(part["name"] => part for part in blocks["net"]["component"])
    actuator = components["actuator"]
    if id == 2
        blocks["speed"]["amplitude"] = -0.06
    elseif id == 3
        actuator["actuator_length_init"] = 0.41
        actuator["braid_length_nom"] = 0.5
        actuator["turn_count"] = 3.5
        actuator["t_k"] = 0.0004
        actuator["area_A"] = 0.002
    elseif id in (4, 10)
        actuator["pressure_spec"] = "specified"
        actuator["environment_pressure"] = id == 4 ? 150000.0 : 500000.0
    elseif id in (5, 6)
        actuator["model_stretch"] = "elastic"
        if id == 6
            actuator["E"] = 6e9
            actuator["num_braids"] = 50
            actuator["braid_strands"] = 4
        end
    elseif id in (7, 11)
        blocks["speed"]["amplitude"] = -0.03
        actuator["actuator_length_init"] = id == 7 ? 0.37 : 0.382
    elseif id == 8
        blocks["speed"]["amplitude"] = 0.0028
        actuator["actuator_length_init"] = 0.632
    elseif id == 9
        blocks["speed"]["amplitude"] = 0.008
        actuator["actuator_length_init"] = 0.609
    end
    return case
end

@testset "502l 공압 인공근육 (G)" begin
    for id in 1:11
        @testset "회로 $id" begin
            result = run_case(muscle_case(id))
            outputs = result.outputs["net"]
            file = "simscape_lib_fluid_systems_air_muscle_$id.csv"
            rows = readlines(joinpath(dirname(@__DIR__), "data", file))
            signals = split(rows[1], ',')[2:end]
            expected = reduce(hcat, (parse.(Float64, split(row, ',')) for row in rows[2:end]))
            @test size(expected) == (6, 101)
            @test size(outputs) == (5, 101)
            @test maximum(abs, result.t - expected[1, :]) <= 1e-12
            for (i, signal) in enumerate(signals)
                reference = expected[i+1, :]
                error = maximum(abs, outputs[i, :] - reference)
                if id == 10 && i == 5
                    @test all(iszero, reference)
                    @test error < 1e-9
                    continue
                end
                ratio = error / maximum(abs, reference)
                println("MUSCLE $id $signal simscape=$ratio")
                flush(stdout)
                limit = i <= 2 ? 3e-7 : 5e-8
                if id in (7, 8, 9, 11) && i == 5
                    limit = 1e-6
                end
                @test ratio <= limit
            end
            @test minimum(outputs[1, :]) < 0 < maximum(outputs[1, :])
            if id == 11
                @test minimum(outputs[5, :]) < -2800 < 0 < maximum(outputs[5, :])
            end
        end
    end
end

end
