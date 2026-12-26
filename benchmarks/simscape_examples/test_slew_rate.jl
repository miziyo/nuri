# 연산 증폭기와 아날로그 곱셈기의 전압 변화율 한계 [V/s]를 확인한다.
module SlewRateImportTests

using Test
include("SimscapeExamples.jl")
const Examples = SimscapeExamples

function example(root, rate)
    model = "Synthetic"
    file = joinpath(root, model * ".netlist.txt")
    open(file, "w") do io
        println(io, "## 블록")
        println(io, "### amplifier")
        println(io, "  Vdotmax: ", rate)
    end
    return Examples.read_netlist(root)
end

@testset "출력 전압의 변화율 한계" begin
    mktempdir() do root
        folder = joinpath(root, "Synthetic")
        mkdir(folder)
        for type in ("band_limited_op_amp", "multiplier_electrical")
            for rate in ("7e5 [V/s]", "0.7 [V/us]")
                model = example(folder, rate)
                block = model.blocks["amplifier"]
                warnings = String[]
                params = Examples.component_parameters(model, block, type, warnings)
                @test isempty(warnings)
                @test params["Vdot"] ≈ 7e5
                @test !haskey(params, "Vdotmax")
                block.parameters["Vdot"] = "5e4 [V/s]"
                direct = Examples.component_parameters(model, block, type, warnings)
                @test direct["Vdot"] == 5e4
            end
        end
    end
end

end
