# 502c MATLAB R2026a에서 뽑은 101시점과 대조한다. 최대 신호 크기로 나눈 오차 한계는 1e-8이다.
module CylinderCushionBenchmark

using Test
using NuriCore: load_case, run_case
using NuriNetwork
using NuriSystem

function run_cushion(name, drop, amplitude)
    suffix = replace(lowercase(name), "-" => "_")
    file = "cylinder_cushion_$suffix.toml"
    example = joinpath(@__DIR__, "..", "..", "examples", "lib_fluid_systems", file)
    case = load_case(example)
    blocks = Dict(block["name"] => block for block in case.params["block"])
    blocks["speed"]["amplitude"] = amplitude
    outlet = only(part for part in blocks["net"]["component"] if part["name"] == "outlet")
    outlet["reservoir_pressure"] = 3e6 - drop
    return run_case(case)
end

@testset "502c 실린더 쿠션 (IL, IL-PB, TL)" begin
    # 역류, 완전·부분 개방과 체크 밸브의 두 끝단 평활 구간을 포함한다.
    pressure_drops = (-200000, 200000, 35000, 10225, 99775, -200, 200, 1000, 100, 10)
    amplitudes = (0.02, 0.02, 0.014, 0.014, 0.02, 0.02, 0.02, 0.014, 0.014, 0.02)
    for (name, count) in (("IL", 5), ("IL-PB", 5), ("TL", 10)), i in 1:count
        @testset "$name $i" begin
            result = run_cushion(name, pressure_drops[i], amplitudes[i])
            file = "simscape_lib_fluid_systems_cylinder_cushion_$(name)_$i.csv"
            rows = readlines(joinpath(dirname(@__DIR__), "data", file))[2:end]
            expected = reduce(hcat, (parse.(Float64, split(row, ',')) for row in rows))
            signals = name == "TL" ? ("mdot_A", "energy_A") : ("mdot_A",)
            @test size(expected) == (1 + length(signals), 101)
            @test size(result.outputs["net"]) == (length(signals), 101)
            @test maximum(abs, result.t - expected[1, :]) <= 1e-12
            @test all(sign.(expected[2, :]) .== sign(pressure_drops[i]))
            @test maximum(abs, expected[2, :]) > 1.5 * minimum(abs, expected[2, :])
            for (k, signal) in enumerate(signals)
                reference = expected[1 + k, :]
                difference = result.outputs["net"][k, :] - reference
                error_ratio = maximum(abs, difference) / maximum(abs, reference)
                println("CYLINDER_CUSHION $name $i $signal simscape=$error_ratio")
                flush(stdout)
                @test error_ratio <= 1e-8
            end
        end
    end
end

end
