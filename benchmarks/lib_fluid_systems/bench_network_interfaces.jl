# 505a 경계 양쪽의 에너지 기준이 달라도 질량과 압력은 일치해야 한다.
module NetworkInterfacesBenchmark

using Test
using NuriCore: load_case, run_case
using NuriNetwork
using NuriSystem

function interface_case(pair, id)
    name = "interface_" * lowercase(pair) * ".toml"
    case = load_case(joinpath(@__DIR__, "..", "..", "examples", "lib_fluid_systems", name))
    blocks = Dict(block["name"] => block for block in case.params["block"])
    if id < 3
        blocks["pressure"]["amplitude"] = 5000.0
        blocks["pressure"]["bias"] = id == 1 ? 190000.0 : 210000.0
    elseif id > 3
        parts = Dict(part["name"] => part for part in blocks["net"]["component"])
        interface = parts["interface"]
        if pair == "TL_IL" || id == 8
            liquid = pair == "TL_IL"
            if liquid
                interface["temperature_spec"] = "controlled"
            else
                interface["humidity_input"] = true
            end
            setting = deepcopy(blocks["pressure"])
            setting["name"] = "setting"
            setting["amplitude"] = liquid ? 4.0 : 0.002
            setting["bias"] = liquid ? 310.0 : 0.006
            setting["frequency_SI"] = 2.0
            push!(case.params["block"], setting)
            case.params["connection"][1]["to"] = "net:2"
            push!(case.params["connection"], Dict("from" => "setting:1", "to" => "net:1"))
        else
            relative = pair == "G_MA" ? 0.25 : 0.005
            wet_bulb = pair == "G_MA" ? 305.0 : 360.0
            specs = ("relative_humidity", "mole_fraction", "humidity_ratio", "wet_bulb_temperature")
            values = (relative, 0.008, 0.006, wet_bulb)
            interface["humidity_spec"] = specs[id-3]
            interface["humidity"] = values[id-3]
        end
    end
    return case
end

function interface_count(pair)
    if endswith(pair, "_MA")
        return 8
    end
    return pair == "TL_IL" ? 4 : 3
end

# Simscape R2026a의 신호별 최댓값 기준 상대 오차는 1e-7 미만이어야 한다.
@testset "505a 유체 계통 인터페이스" begin
    for pair in ("TL_IL", "G_MA", "2P_TL", "2P_G", "2P_MA"), id in 1:interface_count(pair)
        @testset "$pair $id" begin
            result = run_case(interface_case(pair, id))
            outputs = result.outputs["net"]
            file = "simscape_lib_fluid_systems_network_interfaces_$(pair)_$id.csv"
            rows = readlines(joinpath(dirname(@__DIR__), "data", file))
            signals = split(rows[1], ',')[2:end]
            expected = reduce(hcat, (parse.(Float64, split(row, ',')) for row in rows[2:end]))
            @test size(expected) == (length(signals) + 1, 101)
            @test size(outputs) == (length(signals), 101)
            @test maximum(abs, result.t - expected[1, :]) <= 1e-12
            for (i, signal) in enumerate(signals)
                reference = expected[i+1, :]
                ratio = maximum(abs, outputs[i, :] - reference) / maximum(abs, reference)
                println("INTERFACE $pair $id $signal simscape=$ratio")
                @test ratio < 1e-7
            end
            mass = outputs[1, :]
            @test maximum(abs, mass - outputs[5, :]) < 1e-12
            @test maximum(abs, outputs[3, :] .- 2e5) < 1e-6
            if id == 1
                @test minimum(mass) > 0
            elseif id == 2
                @test maximum(mass) < 0
            else
                @test minimum(mass) < 0 < maximum(mass)
                still = [1, 51, 101]
                @test maximum(abs, mass[still]) < 1e-10
                if pair != "TL_IL"
                    @test maximum(abs, outputs[2, still] - outputs[6, still]) < 1e-5
                end
                if endswith(pair, "_MA") && id == 3
                    @test all(outputs[7, still] .< 0)
                end
            end
        end
        flush(stdout)
    end
end

end
