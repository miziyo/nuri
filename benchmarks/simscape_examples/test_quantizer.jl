# 양자화 경계의 양쪽과 정확히 절반인 입력을 음수·양수에서 확인한다.
module SignalQuantizationTests

using Test
using TOML
using NuriCore
include("SimscapeExamples.jl")
const Examples = SimscapeExamples

function build_quantizer(folder, values, step)
    file = joinpath(folder, "Quantization.netlist.txt")
    open(file, "w") do io
        println(io, "## 블록")
        println(io, "### Quantization/source")
        println(io, "type: Constant")
        println(io, "  Value: [", join(values, " "), "]")
        println(io, "### Quantization/result")
        println(io, "type: Quantizer")
        println(io, "  QuantizationInterval: ", step)
        println(io, "## 신호")
        println(io, "Quantization/source:1 -> Quantization/result:1")
    end
    builder = Examples.CaseBuilder(Examples.read_netlist(folder))
    outputs = Examples.simulink_signal(builder, "Quantization/result", 1)
    return builder, outputs
end

function check_outputs(folder, step)
    samples = [-2.51, -2.5, -1.5, -0.501, -0.5, -0.499, 0, 0.499, 0.5, 0.501, 1.5, 2.5, 2.51]
    levels = [-3, -3, -2, -1, -1, 0, 0, 0, 1, 1, 2, 3, 3]
    builder, outputs = build_quantizer(folder, samples .* step, step)
    @test isempty(builder.warnings)
    @test length(outputs) == length(samples)
    data = Examples.case_dictionary(builder; t_end=0.01, n_steps=1, relative_tolerance=1e-8,
        absolute_tolerance=1e-8, maximum_step=Inf)
    file = joinpath(folder, "quantizer.toml")
    open(io -> TOML.print(io, data), file, "w")
    result = NuriCore.run_case(NuriCore.load_case(file))
    for (output, level) in zip(outputs, levels)
        name = first(rsplit(output, ':'; limit=2))
        @test all(value -> value ≈ level * step, result.outputs[name])
    end
end

@testset "양자화 상수 간격과 벡터 입력" begin
    mktempdir() do root
        folder = joinpath(root, "Quantization")
        mkdir(folder)
        check_outputs(folder, 1.0)
        check_outputs(folder, 0.125)
        check_outputs(folder, 0.1)
        for step in ("0", "-1", "[1 2]")
            @test_throws Examples.UnsupportedBlock build_quantizer(folder, [1, 2], step)
        end
    end
end

@testset "표본 사이에서는 양자화 결과를 유지한다" begin
    mktempdir() do root
        folder = joinpath(root, "Sampled")
        mkdir(folder)
        write(joinpath(folder, "Sampled.netlist.txt"), """
            ## 블록
            ### Sampled/input
            library: simulink/Sources/Ramp
              slope: 10
              start: 0
              InitialOutput: -1.25
            ### Sampled/level
            type: Quantizer
              QuantizationInterval: 1
              SampleTime: -1
            ### Sampled/out
            type: ZeroOrderHold
              SampleTime: 0.1
            ## 신호
            Sampled/input:1 -> Sampled/level:1
            Sampled/level:1 -> Sampled/out:1
            """)
        builder = Examples.CaseBuilder(Examples.read_netlist(folder))
        output = only(Examples.simulink_signal(builder, "Sampled/out", 1))
        @test !haskey(builder.outputs, ("Sampled/level", 1))
        @test isempty(builder.warnings)
        data = Examples.case_dictionary(builder; t_end=0.39, n_steps=39, relative_tolerance=1e-8,
            absolute_tolerance=1e-8, maximum_step=0.01)
        file = joinpath(folder, "sampled.toml")
        open(io -> TOML.print(io, data), file, "w")
        result = NuriCore.run_case(NuriCore.load_case(file))
        name = first(rsplit(output, ':'; limit=2))
        @test vec(result.outputs[name])[10:10:40] == [-1, 0, 1, 2]
        @test vec(result.outputs[name])[1:10:31] == [-1, 0, 1, 2]
        # 다른 출력이 연속 양자화기를 직접 쓰면 표본 경로와 별도로 만든다.
        direct = only(Examples.simulink_signal(builder, "Sampled/level", 1))
        @test direct != output
        @test count(item -> item["type"] == "round", builder.blocks) == 2
    end
end

@testset "자체 표본 간격이 있는 양자화기" begin
    mktempdir() do root
        folder = joinpath(root, "Timed")
        mkdir(folder)
        file = joinpath(folder, "Timed.netlist.txt")
        function timed(period)
            write(file, """
                ## 블록
                ### Timed/input
                library: simulink/Sources/Ramp
                  slope: 10
                  start: 0
                  InitialOutput: 0
                ### Timed/level
                type: Quantizer
                  QuantizationInterval: 0.5
                  SampleTime: $period
                ## 신호
                Timed/input:1 -> Timed/level:1
                """)
            builder = Examples.CaseBuilder(Examples.read_netlist(folder))
            output = only(Examples.simulink_signal(builder, "Timed/level", 1))
            return builder, output
        end
        builder, output = timed("0.1")
        data = Examples.case_dictionary(builder; t_end=0.25, n_steps=25, relative_tolerance=1e-8,
            absolute_tolerance=1e-8, maximum_step=0.01)
        path = joinpath(folder, "timed.toml")
        open(io -> TOML.print(io, data), path, "w")
        result = NuriCore.run_case(NuriCore.load_case(path))
        name = first(rsplit(output, ':'; limit=2))
        @test vec(result.outputs[name]) == [zeros(10); ones(10); fill(2.0, 6)]
        @test_throws Examples.UnsupportedBlock timed("-0.1")
        @test_throws Examples.UnsupportedBlock timed("[0.1 0.02]")
    end
end

end
