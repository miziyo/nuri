# 계단 신호 변환에서 같은 높이를 묶어도 원래 표본 간격과 주기를 지키는지 확인한다.
module RepeatingStairTests

using Test
using NuriCore
using TOML
include("SimscapeExamples.jl")
const Examples = SimscapeExamples

function build(folder, levels, period)
    file = joinpath(folder, "Stair.netlist.txt")
    open(file, "w") do io
        println(io, "## 블록")
        println(io, "### Stair/source")
        println(io, "library: simulink/Sources/Repeating Sequence Stair")
        println(io, "  OutValues: [", join(levels, ";"), "]")
        println(io, "  tsamp: ", period)
    end
    builder = Examples.CaseBuilder(Examples.read_netlist(folder))
    output = only(Examples.simulink_signal(builder, "Stair/source", 1))
    return builder, first(rsplit(output, ':'; limit=2))
end

@testset "길게 이어지는 계단 신호의 두 주기" begin
    mktempdir() do root
        folder = joinpath(root, "Stair")
        mkdir(folder)
        for levels in ([fill(1, 12); -2; 3; fill(1, 100)], fill(5, 125), [isodd(i) ? 1 : -1 for i in 1:100])
            builder, name = build(folder, levels, 0.125)
            @test isempty(builder.warnings)
            steps = 4 * length(levels)
            data = Examples.case_dictionary(builder; t_end=steps / 16, n_steps=steps, relative_tolerance=1e-8,
                absolute_tolerance=1e-8, maximum_step=0.125)
            file = joinpath(folder, "case.toml")
            open(io -> TOML.print(io, data), file, "w")
            result = NuriCore.run_case(NuriCore.load_case(file))
            # 표본 시각과 두 표본 사이의 가운데에서 원래 배열과 비교한다.
            expected = [levels[mod1(1 + div(i, 2), length(levels))] for i in 0:steps]
            @test vec(result.outputs[name]) == expected
        end
        @test_throws Examples.UnsupportedBlock build(folder, [isodd(i) ? 1 : 0 for i in 1:101], 0.1)
        @test_throws Examples.UnsupportedBlock build(folder, [1, 2], 0.0)
    end
end

end
