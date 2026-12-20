# 회전 통로의 역류와 회전 실린더의 힘을 Simscape 기록과 대조한다.
module RotatingILBenchmark

using Test
using NuriCore: load_case, run_case
using NuriNetwork
using NuriSystem

# Simscape R2026a. 압력차와 회전 수두가 상쇄되는 유량 영점도 포함해 신호별 최댓값으로 정규화한다.
@testset "502a 회전 통로와 실린더 힘 (IL)" begin
    example = joinpath(@__DIR__, "..", "..", "examples", "lib_fluid_systems", "rotating_il.toml")
    result = run_case(load_case(example))
    path = joinpath(dirname(@__DIR__), "data", "simscape_lib_fluid_systems_rotating_il.csv")
    rows = readlines(path)[2:end]
    @test length(rows) == 101
    @test size(result.outputs["net"]) == (2, length(rows))
    reference = zeros(2, length(rows))
    for (i, row) in enumerate(rows)
        t, flow, force = parse.(Float64, split(row, ','))
        @test result.t[i] ≈ t
        reference[:, i] .= (flow, force)
    end
    @test minimum(reference[1, :]) < 0 < maximum(reference[1, :])
    for (k, signal) in enumerate(("mdot_A", "force"))
        difference = result.outputs["net"][k, :] - reference[k, :]
        error_ratio = maximum(abs, difference) / maximum(abs, reference[k, :])
        println("ROTATING_IL $signal simscape=$error_ratio")
        @test error_ratio <= 1e-8
    end
end

end
