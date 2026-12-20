# 502g 단일 각속도 신호의 부호와 회전 방향, 압축성, 끝단 반력을 함께 검증한다.
module RotatingSingleBenchmark

using Test
using NuriCore: load_case, run_case
using NuriNetwork
using NuriSystem

function rotating_single_case(id)
    file = "rotating_single_acting_actuator_il.toml"
    case = load_case(joinpath(@__DIR__, "..", "..", "examples", "lib_fluid_systems", file))
    if id == 4
        return case
    end
    blocks = Dict(block["name"] => block for block in case.params["block"])
    actuator = only(component for component in blocks["net"]["component"] if component["name"] == "actuator")
    actuator["dynamic_compressibility"] = false
    actuator["area_fluid"] = 1e-3
    actuator["r_fluid"] = 0.06
    if id == 2
        blocks["speed"]["amplitude"] = -0.008
        actuator["mech_orientation"] = "negative"
        actuator["x0"] = -0.02
    elseif id == 3
        blocks["omega"]["amplitude"] = -400.0
    elseif id == 5
        blocks["omega"]["amplitude"] = 0.0
    elseif id == 6
        actuator["x0"] = 0.09765
    end
    return case
end

@testset "502g 회전 단동 실린더 (IL)" begin
    results = Matrix{Float64}[]
    for id in 1:6
        @testset "회로 $id" begin
            result = run_case(rotating_single_case(id))
            outputs = result.outputs["net"]
            push!(results, outputs)
            file = "simscape_lib_fluid_systems_rotating_single_$id.csv"
            rows = readlines(joinpath(dirname(@__DIR__), "data", file))[2:end]
            expected = reduce(hcat, (parse.(Float64, split(row, ',')) for row in rows))
            @test size(expected) == (4, 101)
            @test size(outputs) == (3, 101)
            @test maximum(abs, result.t - expected[1, :]) <= 1e-12
            for (i, signal) in enumerate(("mdot", "force", "position"))
                reference = expected[1 + i, :]
                error_ratio = maximum(abs, outputs[i, :] - reference) / maximum(abs, reference)
                println("ROTATING_SINGLE $id $signal simscape=$error_ratio")
                flush(stdout)
                tolerance = id == 6 && i == 2 ? 1e-6 : 1e-8
                @test error_ratio <= tolerance
            end
            if id != 4
                area = π * (0.1^2 - 0.05^2)
                flow = 870 * area * 0.008 .* sinpi.(2 .* result.t)
                @test maximum(abs, outputs[1, :] - flow) <= 1e-12
                @test outputs[2, 1] ≈ (id == 2 ? 1 : -1) * area * (3e6 - 101325) rtol=1e-10
            end
        end
    end
    # 2번은 병진 방향만 반대이고 3번은 각속도 부호만 바뀐다.
    @test results[1][1, :] ≈ results[2][1, :] rtol=1e-10
    @test results[1][2:3, :] ≈ -results[2][2:3, :] rtol=1e-10
    @test results[1] ≈ results[3] rtol=1e-10
    @test results[1][2, 26] < results[5][2, 26] - 1e4
    @test maximum(results[6][3, :]) > 0.10019
end

end
