# 합성 초퍼와 독립된 표본 제어기. 제품 예제나 참조 파형을 사용하지 않는다.
module ChopperControllerTests

using Test
using TOML
using NuriCore
using NuriNetwork
include("SimscapeExamples.jl")
const Examples = SimscapeExamples

function model_in(folder)
    open(joinpath(folder, basename(folder) * ".netlist.txt"), "w") do io
        println(io, "StartTime: 0")
        println(io, "StopTime: 1")
        println(io, "## 블록")
    end
    return Examples.read_netlist(folder)
end

function add_signal!(netlist, label, type, params; library="", ports=Pair{String, String}[])
    path = "$(netlist.model)/$label"
    block = Examples.NetlistBlock(path, library, type, params, ports, Pair{String, String}[])
    netlist.blocks[path] = block
    push!(netlist.order, path)
    return block
end

function wire!(netlist, target, port, source)
    netlist.sources[(target.path, port)] = (source.path, 1)
    return nothing
end

function solve(builder, steps, interval_s)
    data = Examples.case_dictionary(builder; t_end=steps * interval_s, n_steps=steps,
        relative_tolerance=1e-9, absolute_tolerance=1e-10, maximum_step=Inf)
    path = joinpath(builder.netlist.folder, "model.toml")
    open(io -> TOML.print(io, data), path, "w")
    result = NuriCore.run_case(NuriCore.load_case(path))
    @test result.t ≈ (0:steps) .* interval_s
    return result
end

function staircase!(netlist, name, values, step_s)
    array = "[" * join(values, " ") * "]"
    return add_signal!(netlist, name, "", Dict("OutValues" => array, "tsamp" => string(step_s));
        library="simulink/Sources/Repeating Sequence Stair")
end

@testset "평균값 초퍼의 다섯 유형과 두 음극, 외부 듀티비" begin
    for (index, label) in enumerate(("class_a", "class_b", "class_c", "class_d", "class_e"))
        mktempdir() do folder
            netlist = model_in(folder)
            settings = Dict("chopper_type" => "$index [1]", "efficiency_option" => "1 [1]",
                "efficiency_fixed" => "99 [1]", "i_vec" => "[0 2 5] [A]", "efficiency_vec" => "[90 95 98] [1]")
            ports = ["R2" => "return", "L3" => "common", "L1" => "duty", "R1" => "out", "L2" => "in"]
            block = add_signal!(netlist, "power", "", settings; library=Examples.CHOPPER_LIBRARY, ports)
            params = Examples.chopper_parameters(netlist, block)
            @test params["chopper_class"] == label
            @test params["efficiency"] == "constant"
            @test params["efficiency_percent"] == 99
            _, shape = Examples.fit_component(params)
            roles = Examples.port_roles("average_value_chopper", shape, length(ports), block, params)
            @test roles == [(:node, 4), (:node, 2), (:input, 1), (:node, 3), (:node, 1)]
            builder = Examples.CaseBuilder(netlist)
            groups = Examples.NodeGroups(Dict{String, String}())
            placed = Examples.place_components(builder, groups, String[])
            @test only(placed).nodes == ["in", "common", "out", "return"]
            @test Examples.group_root(groups, "return") == Examples.group_root(groups, "common")
            @test Examples.group_root(groups, "in") != Examples.group_root(groups, "out")
            settings["efficiency_option"] = "2 [1]"
            table = Examples.chopper_parameters(netlist, block)
            @test table["efficiency"] == "tabulated"
            @test table["output_currents_A"] == [0, 2, 5]
            @test table["efficiencies_percent"] == [90, 95, 98]
            @test !isnothing(Examples.fit_component(table))
            settings["efficiency_option"] = "3 [1]"
            @test_throws Examples.UnsupportedBlock Examples.chopper_parameters(netlist, block)
            settings["chopper_type"] = "6 [1]"
            settings["efficiency_option"] = "1 [1]"
            @test_throws Examples.UnsupportedBlock Examples.chopper_parameters(netlist, block)
            ports[1] = "R1" => "return"
            @test_throws Examples.UnsupportedBlock Examples.control_power_roles(block, shape)
        end
    end
end

@testset "PI 제어기의 같은 표본 적분, 포화, 연속 리셋과 해제" begin
    errors = [0, 1, 2, 1, 0, -1, -1, 0, 5, 5, 5, 1, 0, 0, -8, -8, -8, -1, 0, 0, 1, 1, 0]
    period_s = 0.01
    for reset_on in (true, false)
        mktempdir() do folder
            netlist = model_in(folder)
            reset = zeros(Int, length(errors))
            if reset_on
                reset[[10, 11, 18]] .= 1
            end
            data = Dict("Kp" => "0.2", "Ki" => "17", "Ts" => "0.01", "x0" => "0.06",
                "A" => "-0.45", "B" => "0.85")
            block = add_signal!(netlist, "PI", "", data; library=Examples.DISCRETE_PI_LIBRARY)
            wire!(netlist, block, 1, staircase!(netlist, "input", errors, period_s))
            wire!(netlist, block, 2, staircase!(netlist, "reset", reset, period_s))
            builder = Examples.CaseBuilder(netlist)
            signal = only(Examples.simulink_signal(builder, block.path, 1))
            @test signal == "PI:1"
            @test isempty(builder.warnings)
            result = solve(builder, 2 * (length(errors) - 1), period_s / 2)
            state = 0.06
            for i in eachindex(errors)
                if reset[i] == 1
                    state = 0.06
                end
                state = clamp(state + 17 * period_s * errors[i], -0.45, 0.85)
                expected = clamp(0.2 * errors[i] + state, -0.45, 0.85)
                @test result.outputs["PI"][1, 2i - 1] ≈ expected atol=1e-12
                if i < length(errors)
                    @test result.outputs["PI"][1, 2i] ≈ expected atol=1e-12
                end
            end
            for (key, invalid) in (("Ts", "0"), ("A", "1"), ("x0", "4"))
                saved = data[key]
                data[key] = invalid
                @test_throws Examples.UnsupportedBlock Examples.simulink_signal(Examples.CaseBuilder(netlist), block.path, 1)
                data[key] = saved
            end
        end
    end
end

@testset "Goto를 지나는 같은 번호의 버스에서 원소 이름을 기준으로 선택" begin
    mktempdir() do folder
        netlist = model_in(folder)
        dispatch = add_signal!(netlist, "send", "Goto", Dict("GotoTag" => "vis"))
        fetch = add_signal!(netlist, "read", "From", Dict("GotoTag" => "vis"))
        netlist.sources[(dispatch.path, 1)] = ("$(netlist.model)/source", 1)
        netlist.sources[("$(netlist.model)/sink", 1)] = (fetch.path, 1)
        graph = add_signal!(netlist, "Scope", "Scope", Dict{String, String}())
        builder = Examples.CaseBuilder(netlist)
        for (i, element) in enumerate(("request", "duty", "actual"))
            source = add_signal!(netlist, "c$i", "Constant", Dict("Value" => string(3i)))
            port = Dict("Port" => "1", "IsBusElementPort" => "on", "Element" => element)
            output = add_signal!(netlist, "source/out$i", "Outport", copy(port))
            input = add_signal!(netlist, "sink/in$i", "Inport", copy(port))
            wire!(netlist, output, 1, source)
            wire!(netlist, graph, i, input)
            @test Examples.source_signal(builder, graph.path, i) == Examples.simulink_signal(builder, source.path, 1)
        end
        @test_throws Examples.UnsupportedBlock Examples.named_bus_input(builder, "$(netlist.model)/sink", 1, "unknown")
        netlist.sources[(dispatch.path, 1)] = (fetch.path, 1)
        @test_throws Examples.UnsupportedBlock Examples.named_bus_input(builder, "$(netlist.model)/sink", 1, "request")
    end
end

@testset "지정 출력 시각과 이산 신호 표본이 겹치는 시각에만 기록" begin
    grid = collect(0:0.0025:0.05)
    @test Examples.common_recording_period(grid, 0.001) ≈ 0.005
    @test Examples.common_recording_period(grid, 0.003) ≈ 0.015
    @test isnothing(Examples.common_recording_period(grid, 0.0005))
    @test isnothing(Examples.common_recording_period([0.0, 0.001, 0.003], 0.001))
    @test isnothing(Examples.common_recording_period(grid, 0.0))
    @test isnothing(Examples.common_recording_period(grid, NaN))
    @test isnothing(Examples.common_recording_period(grid, Inf))
    @test isnothing(Examples.common_recording_period(grid .+ 0.5, 0.001))
    @test isnothing(Examples.common_recording_period(Float64[], 0.001))
    mktempdir() do folder
        netlist = model_in(folder)
        clock = add_signal!(netlist, "elapsed", "Clock", Dict{String, String}())
        transition = add_signal!(netlist, "transition", "RateTransition",
            Dict("OutPortSampleTimeOpt" => "Specify", "OutPortSampleTime" => "0.001"))
        graph = add_signal!(netlist, "Scope", "Scope", Dict{String, String}())
        wire!(netlist, transition, 1, clock)
        wire!(netlist, graph, 1, transition)
        builder = Examples.CaseBuilder(netlist)
        label = "Scope:1|time|signal"
        Examples.probe_scopes!(builder, [label]; scope_times=grid)
        @test isempty(builder.warnings)
        @test Examples.scope_input_periods(builder, graph.path, 1) == [0.001]
        measured = first(split(only(builder.probes[label]), ':'))
        raw = first(split(only(Examples.simulink_signal(builder, clock.path, 1)), ':'))
        @test measured != raw
        result = solve(builder, 20, 0.0025)
        @test vec(result.outputs[raw]) ≈ grid
        @test vec(result.outputs[measured]) ≈ [0.005 * fld(i, 2) for i in 0:20]
    end
end

function pwm_block!(netlist, step_s)
    params = Dict("Ts" => string(step_s), "Tper" => "0.001", "Tdelay" => "0", "CarrCount" => "Up")
    return add_signal!(netlist, "gate", "", params; library=Examples.PWM_LIBRARY)
end

@testset "상승 PWM의 동률과 포화, 듀티비 갱신" begin
    for count in (10, 16, 20)
        mktempdir() do folder
            netlist = model_in(folder)
            step_s = 0.001 / count
            # 한 주기 동안 듀티비를 고정하지 않고 매 표본 바꾼다.
            values = [mod(0.13057 * i, 1.0) for i in 0:4count]
            values[1] = 0.0
            values[count] = 1.0
            values[count + 1] = 0.001
            values[2count] = 0.99
            values[3count+1:4count] .= (0:count-1) ./ (count - 1)
            source = staircase!(netlist, "ratio", values, step_s)
            pulse = pwm_block!(netlist, step_s)
            wire!(netlist, pulse, 1, source)
            builder = Examples.CaseBuilder(netlist)
            @test only(Examples.simulink_signal(builder, pulse.path, 1)) == "gate:1"
            result = solve(builder, 4count, step_s)
            @test isempty(builder.warnings)
            for i in 0:4count
                phase = mod(i, count) / (count - 1)
                duty = values[i + 1]
                @test result.outputs["gate"][1, i + 1] == Float64(duty > phase || duty >= 1)
            end
            for (key, bad) in (("Tdelay", "0.002"), ("Ts", "0"), ("Ts", "2.5e-5"), ("CarrCount", "Down"))
                saved = pulse.parameters[key]
                pulse.parameters[key] = bad
                @test_throws Examples.UnsupportedBlock Examples.simulink_signal(Examples.CaseBuilder(netlist), pulse.path, 1)
                pulse.parameters[key] = saved
            end
        end
    end
end

@testset "1 ms 제어기에서 50 μs PWM으로의 결정적인 속도 전환" begin
    mktempdir() do folder
        netlist = model_in(folder)
        # 비례 계수 1, 적분 계수 0으로 정해 표본 전달 시각만 본다.
        values = [0.99, 0.55, 0.2, 0.0, 1.0, 0.75, 0.1]
        settings = Dict("Ts" => "0.001", "Kp" => "1", "Ki" => "0", "A" => "0", "B" => "1", "x0" => "0")
        controller = add_signal!(netlist, "pi", "", settings; library=Examples.DISCRETE_PI_LIBRARY)
        wire!(netlist, controller, 1, staircase!(netlist, "values", values, 0.001))
        wire!(netlist, controller, 2, add_signal!(netlist, "reset", "Constant", Dict("Value" => "0")))
        transition = add_signal!(netlist, "fast", "RateTransition", Dict("Integrity" => "on",
            "Deterministic" => "on", "InitialCondition" => "0", "OutPortSampleTimeOpt" => "Specify",
            "OutPortSampleTime" => "5e-5"))
        wire!(netlist, transition, 1, controller)
        pulse = pwm_block!(netlist, 5e-5)
        wire!(netlist, pulse, 1, transition)
        builder = Examples.CaseBuilder(netlist)
        @test only(Examples.simulink_signal(builder, pulse.path, 1)) == "gate:1"
        @test isempty(builder.warnings)
        result = solve(builder, 120, 5e-5)
        for i in 0:120
            duty = i < 20 ? 0.0 : values[div(i, 20)]
            phase = mod(i, 20) / 19
            @test result.outputs["gate previous"][1, i + 1] == duty
            @test result.outputs["gate"][1, i + 1] == Float64(duty > phase || duty >= 1)
        end
        transition.parameters["Deterministic"] = "off"
        @test_throws Examples.UnsupportedBlock Examples.simulink_signal(Examples.CaseBuilder(netlist), pulse.path, 1)
    end
end

@testset "한 사분면 초퍼의 MOSFET, 환류 다이오드와 구동기 적분기" begin
    mktempdir() do folder
        netlist = model_in(folder)
        settings = Dict("port_option" => "sel.ps = ps (sel) [1]", "chopper_type" => "1 [1]",
            "device_type" => "4 [1]", "diode_param" => "2 [1]", "snubber_type" => "0 [1]",
            "Rds" => "4 [mOhm]", "Ron" => "5 [mOhm]", "Goff" => "1e-5 [1/Ohm]", "Vth" => "0.5 [V]",
            "diode_Vf" => "0.3 [V]", "diode_Ron" => "1e-3 [Ohm]", "diode_Goff" => "1e-5 [1/Ohm]")
        ports = ["R2" => "outminus", "L3" => "inminus", "L1" => "gate", "R1" => "out", "L2" => "in"]
        block = add_signal!(netlist, "power", "", settings; library=Examples.ONE_CHOPPER_LIBRARY, ports)
        params = Examples.one_chopper_parameters(netlist, block)
        @test params["chopper_type"] == "class_a"
        @test params["switching_device"] == "mosfet"
        @test params["on_resistance_Ohm"] ≈ 0.004
        @test params["threshold_V"] ≈ 0.5
        @test params["diode_forward_voltage_V"] ≈ 0.3
        _, shape = Examples.fit_component(params)
        @test Examples.port_roles("one_quadrant_chopper", shape, length(ports), block, params) ==
            [(:node, 4), (:node, 2), (:input, 1), (:node, 3), (:node, 1)]
        settings["device_type"] = "2 [1]"
        settings["chopper_type"] = "2 [1]"
        ideal = Examples.one_chopper_parameters(netlist, block)
        @test ideal["chopper_type"] == "class_b"
        @test ideal["switching_device"] == "ideal"
        @test ideal["on_resistance_Ohm"] ≈ 0.005
        for (key, bad) in (("snubber_type", "1 [1]"), ("device_type", "6 [1]"),
                ("diode_param", "3 [1]"), ("chopper_type", "7 [1]"))
            saved = settings[key]
            settings[key] = bad
            @test_throws Examples.UnsupportedBlock Examples.one_chopper_parameters(netlist, block)
            settings[key] = saved
        end
        builder = Examples.CaseBuilder(netlist)
        parts = Dict{String, Any}[params, Dict("type" => "inductor")]
        networks = [Dict("component" => parts)]
        @test Examples.drive_integration_method(builder, networks) == "bdf"
        pwm_block!(netlist, 5e-5)
        @test Examples.drive_integration_method(builder, networks) == "dopri5"
        @test Examples.drive_integration_method(builder, [networks; networks]) == "bdf"
        push!(parts, Dict("type" => "capacitor"))
        @test Examples.drive_integration_method(builder, networks) == "bdf"
    end
end

end
