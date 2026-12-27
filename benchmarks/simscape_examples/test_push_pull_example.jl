# 선형 출력단의 포트와 논리 연산을 Julia에서 만든 회로와 파일 경로로 확인한다.
module PushPullExampleTests

using Test
using TOML
using NuriCore
include("SimscapeExamples.jl")
const Examples = SimscapeExamples

function synthetic_output()
    path = "Logic/Out"
    params = Dict("output_type" => "1 [1]", "k" => "-9 [V]", "c" => "-1 [1]",
        "R_OUT" => "32 [Ohm]", "Delay" => "0.5 [ns]", "Ron" => "4 [Ohm]",
        "Vf" => "0.7 [V]", "V_neg" => "0 [V]", "V_pos" => "9 [V]", "V0" => "0 [V]")
    block = Examples.NetlistBlock(path, Examples.PUSH_PULL_LIBRARY, "", params, ["L1" => "X", "R1" => "out"], [])
    netlist = Examples.Netlist("Logic", @__DIR__, Dict(), Dict(path => block), [path], Dict(), Dict(), Set())
    return netlist, block
end

@testset "푸시풀 출력단의 신호 단자와 전기 단자" begin
    netlist, block = synthetic_output()
    params = Examples.component_parameters(netlist, block, "push_pull_output", String[])
    @test params["input_scaling_V"] == -9
    @test params["input_offset"] == -1
    @test params["output_resistance_Ohm"] == 32
    @test params["propagation_delay_s"] ≈ 5e-10
    @test params["positive_rail_V"] == 9
    @test params["negative_rail_V"] == 0
    @test params["diode_forward_voltage_V"] == 0.7
    @test params["diode_on_resistance_Ohm"] == 4
    fitted, shape = Examples.fit_component(params)
    @test Examples.port_roles("push_pull_output", shape, 2, block, fitted) == [(:input, 1), (:node, 1)]
    for (key, value) in ("output_type" => "2 [1]", "V_pos" => "0 [V]", "R_OUT" => "0 [Ohm]", "Delay" => "-1 [ns]")
        bad, device = synthetic_output()
        device.parameters[key] = value
        @test_throws Examples.UnsupportedBlock Examples.push_pull_parameters(bad, device)
    end
end

@testset "NOR의 진리표와 음수, 세 입력" begin
    netlist, block = synthetic_output()
    builder = Examples.CaseBuilder(netlist)
    logic = Examples.NetlistBlock("Logic/Logic", "", "Logic", Dict("Operator" => "NOR"), [], [])
    @test_throws Examples.UnsupportedBlock Examples.nor_signal!(builder, "empty", String[])
    signals = String[]
    targets = Float64[]
    patterns = ([0, 0], [1, 0], [0, 1], [1, 1], [0, -3], [0.2, 0, -7], [0, 0, 0])
    for (index, levels) in enumerate(patterns)
        sources = [Examples.constant_signal!(builder, Float64(x)) for x in levels]
        push!(signals, Examples.logic_block!(builder, logic, "NOR $index", sources, nothing))
        push!(targets, all(iszero, levels) ? 1.0 : 0.0)
    end
    test_case = Examples.case_dictionary(builder; t_end=1.0, n_steps=4,
        relative_tolerance=1e-8, absolute_tolerance=1e-8, maximum_step=Inf)
    mktempdir() do folder
        path = joinpath(folder, "logic.toml")
        open(io -> TOML.print(io, test_case), path, "w")
        result = NuriCore.run_case(NuriCore.load_case(path))
        for (name, target) in zip(signals, targets)
            block_name, port = Examples.signal_end(name)
            @test port == 1
            @test size(result.outputs[block_name]) == (1, 5)
            @test all(==(target), result.outputs[block_name])
        end
    end
end

end
