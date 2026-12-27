# 세 상을 따로 제곱한 뒤 더한 결과가 그래프에 하나의 값으로 이어지는지 확인한다.
module VectorSumTests

using NuriCore
using Test
using TOML
include("SimscapeExamples.jl")
const Examples = SimscapeExamples

function sum_fixture(folder)
    model = basename(folder)
    open(joinpath(folder, "$model.netlist.txt"), "w") do io
        println(io, "## 블록")
        for (phase, value) in (("a", 3.0), ("b", -4.0), ("c", 1.0))
            println(io, "### $model/$phase")
            println(io, "type: Constant")
            println(io, "  Value: $value")
        end
        println(io, "### $model/Mux")
        println(io, "type: Mux")
        println(io, "  Inputs: 3")
        println(io, "### $model/Square")
        println(io, "type: Math")
        println(io, "  Operator: square")
        println(io, "### $model/Sum")
        println(io, "type: Sum")
        println(io, "  Inputs: +")
        println(io, "  CollapseMode: All dimensions")
        println(io, "### $model/Plots/ Result")
        println(io, "type: Scope")
        println(io, "## 신호")
        for (i, phase) in enumerate(("a", "b", "c"))
            println(io, "$model/$phase:1 -> $model/Mux:$i")
        end
        println(io, "$model/Mux:1 -> $model/Square:1")
        println(io, "$model/Square:1 -> $model/Sum:1")
        println(io, "$model/Sum:1 -> $model/Plots/ Result:1")
    end
    return Examples.read_netlist(folder)
end

@testset "한 입력의 벡터 합과 그래프 이름 끝 공백" begin
    mktempdir() do folder
        model = basename(folder)
        netlist = sum_fixture(folder)
        graph = "$model/Plots/ Result"
        total = netlist.blocks["$model/Sum"]
        for (operation, expected) in (("+", 26.0), ("1", 26.0), ("|-", -26.0))
            total.parameters["Inputs"] = operation
            builder = Examples.CaseBuilder(netlist)
            @test Examples.signal_width(builder, graph, 1) == 1
            @test Examples.signal_width(builder, total.path, 1) == 3
            column = "Plots/ Result :1|square_sum|signal"
            Examples.probe_scopes!(builder, [column])
            @test builder.probes[column] == ["Sum 1:1"]
            @test isempty(builder.warnings)
            @test count(c -> startswith(c["to"], "Sum 1:"), builder.connections) == 3
            data = Examples.case_dictionary(builder; t_end=0.01, n_steps=2, relative_tolerance=1e-8,
                absolute_tolerance=1e-8, maximum_step=Inf)
            path = joinpath(folder, "total.toml")
            open(io -> TOML.print(io, data), path, "w")
            result = run_case(load_case(path))
            @test all(==(expected), result.outputs["Sum 1"])
        end
        total.parameters["Inputs"] = "++"
        @test !Examples.single_input_sum(total)
        @test Examples.signal_width(Examples.CaseBuilder(netlist), graph, 1) == 3
        total.parameters["Inputs"] = "+"
        total.parameters["CollapseMode"] = "Specified dimension"
        @test !Examples.single_input_sum(total)
        total.parameters["CollapseMode"] = "All dimensions"
        netlist.sources[(total.path, 2)] = ("$model/a", 1)
        @test_throws Examples.UnsupportedBlock Examples.simulink_signal(Examples.CaseBuilder(netlist), total.path, 1)
        delete!(netlist.sources, (total.path, 2))
        @test Examples.scope_input_path(netlist, "Plots/ Result", 1) == graph
        @test Examples.scope_input_path(netlist, "Plots/ Result ", 1) == graph
        @test Examples.scope_input_path(netlist, "Plots/Result ", 1) == "$model/Plots/Result "
        @test Examples.scope_input_path(netlist, "Sum ", 1) == "$model/Sum "
        @test Examples.scope_input_path(netlist, "Plots/ Result ", 2) == graph * " "
        push!(netlist.duplicates, graph)
        @test_throws Examples.UnsupportedBlock Examples.scope_input_path(netlist, "Plots/ Result ", 1)
        netlist.sources[(graph * " ", 1)] = ("$model/a", 1)
        @test Examples.scope_input_path(netlist, "Plots/ Result ", 1) == graph * " "
    end
end

end
