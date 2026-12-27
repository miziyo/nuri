# 표 기반 전지와 표본별 보호 신호를 외부 자료 없이 검사한다.
module TableBatteryExampleTests

using Test
using TOML
using NuriCore
using NuriNetwork

include("SimscapeExamples.jl")
const Examples = SimscapeExamples

choice(value) = "option.$value = $value (option) [1]"

function table_cell(folder, count, show_charge)
    model = basename(folder)
    path = "$model/unit"
    open(joinpath(folder, model * ".netlist.txt"), "w") do io
        println(io, "## 블록")
        println(io, "### $path")
        println(io, "library: batteryecm_lib/Battery (Table-Based)")
        println(io, "  L1: n1")
        if show_charge
            println(io, "  L2: n4")
        end
        println(io, "  R1: n2")
        println(io, "  R2: n3")
    end
    netlist = Examples.read_netlist(folder)
    block = netlist.blocks[path]
    data = block.parameters
    data["T_dependence"] = choice("yes")
    data["thermal_port"] = choice("model")
    data["prm_dir"] = choice("noCurrentDirectionality")
    for key in ("prm_leak", "prm_fade", "prm_age_resistance", "prm_age_capacity")
        data[key] = choice("disabled")
    end
    data["SOC_port"] = choice(show_charge ? "yes" : "no")
    data["extrapolation_option"] = choice("linear")
    data["prm_dyn"] = choice("rc$count")
    data["AH"] = "2 [A*hr]"
    data["thermal_mass"] = "300 [J/K]"
    data["temperature"] = "298 [K]"
    data["i"] = "0 [A] (specify off, None)"
    data["v"] = "0 [V] (specify off, None)"
    data["num_cycles"] = "0 [1] (specify off, High)"
    data["stateOfCharge"] = "0.25 [1] (specify on, High)"
    data["cell_temperature"] = "301 [K] (specify off, High)"
    data["SOC_vec"] = "[0 0.5 1] [1]"
    data["T_vec"] = "[280 320] [K]"
    data["V0_mat"] = "[3000 3100; 3500 3600; 4000 4100] [mV]"
    data["R0_mat"] = "[0.1 0.2; 0.3 0.4; 0.5 0.6] [Ohm]"
    for i in 1:count
        data["R$(i)_mat"] = "[0.01 0.02; 0.03 0.04; 0.05 0.06] [Ohm]"
        data["tau$(i)_mat"] = "[$i $i; $i $i; $i $i] [s]"
    end
    return netlist, block
end

function read_cell(netlist, block, show_charge)
    builder = Examples.CaseBuilder(netlist)
    placed = only(Examples.place_component(builder, block, Set{String}()))
    @test placed.nodes == ["n1", "n2", "n3"]
    if show_charge
        @test placed.outputs == ["L2" => (1:1)]
        @test builder.drivers["n4"] == (block.path, "L2")
    else
        @test isempty(placed.outputs)
    end
    params = copy(placed.params)
    params["name"] = "cell"
    params["nodes"] = placed.nodes
    io = IOBuffer()
    TOML.print(io, params)
    return NuriNetwork.network_component_from_params(TOML.parse(String(take!(io))))
end

@testset "표 기반 전지의 전하와 측정 신호" begin
    mktempdir() do folder
        for count in 1:3, show_charge in (false, true)
            netlist, block = table_cell(folder, count, show_charge)
            data = block.parameters
            cell = read_cell(netlist, block, show_charge)
            @test cell isa BatteryEquivalentCircuit
            @test cell.expose_measurements
            @test cell.rc_pairs == count
            @test !cell.entropic_heat
            @test NuriNetwork.initial_states(cell) ≈ [1800; zeros(count); 298]
            @test battery_capacity_C(cell, 300.0) ≈ 7200.0
            @test battery_open_circuit_voltage(cell, 0.5, 300.0, 0.0, 0.0) ≈ 3.55
            @test battery_resistance(cell, 0, 0.5, 300.0, -1.0) ≈ 0.35
            for i in 1:count
                @test collect(battery_resistance(cell, i, 0.5, 300.0, 2.0)) ≈ [0.035, i]
            end
            data["cell_temperature"] = "301 [K] (specify on, High)"
            @test last(NuriNetwork.initial_states(read_cell(netlist, block, show_charge))) == 301
            for (key, bad) in ("thermal_port" => choice("off"), "prm_fade" => choice("on"),
                    "prm_leak" => choice("enabled"), "prm_dir" => choice("other"),
                    "prm_dyn" => choice("rc4"), "SOC_port" => choice(show_charge ? "no" : "yes"),
                    "i" => "1 [A] (specify on, High)", "stateOfCharge" => "0.5 [1] (specify on, Low)",
                    "cell_temperature" => "300 [K] (specify on, Low)", "V0_mat" => "[3 4; 3 4] [V]")
                saved = data[key]
                data[key] = bad
                @test_throws Examples.UnsupportedBlock Examples.table_battery_parameters(netlist, block)
                data[key] = saved
            end
        end
        @test Examples.table_battery_variable("batteryTemperature|K") == "cell_temperature|K"
        @test Examples.table_battery_variable("batteryVoltage|V") == "v|V"
        @test Examples.table_battery_variable("batteryCurrent|A") == "i|A"
        @test Examples.table_battery_variable("voltageDropRC3|V") == "vrc3|V"
        @test Examples.table_battery_variable("charge|C") == "charge|C"
    end
end

function signal_model(folder, stop)
    model = basename(folder)
    open(joinpath(folder, "$model.netlist.txt"), "w") do io
        println(io, "StartTime: 0")
        println(io, "StopTime: $stop")
        println(io, "## 블록")
    end
    return Examples.read_netlist(folder)
end

function add_signal!(netlist, label, type, params; library="")
    path = "$(netlist.model)/$label"
    block = Examples.NetlistBlock(path, library, type, params, Pair{String, String}[], Pair{String, String}[])
    netlist.blocks[path] = block
    push!(netlist.order, path)
    return block
end

function connect_input!(netlist, block, port, source)
    netlist.sources[(block.path, port)] = (source.path, 1)
end

function read_signals(builder, steps, period)
    data = Examples.case_dictionary(builder; t_end=steps * period, n_steps=steps,
        relative_tolerance=1e-9, absolute_tolerance=1e-10, maximum_step=Inf)
    path = joinpath(builder.netlist.folder, "signal.toml")
    open(io -> TOML.print(io, data), path, "w")
    result = NuriCore.run_case(NuriCore.load_case(path))
    @test result.t ≈ (0:steps) .* period
    return result
end

function make_monitors(netlist, current, temperature, interval, activation, recovery)
    # 제한과 같은 입력과 제한을 넘는 입력을 모두 포함한다.
    function sequence(label, values)
        list = "[" * join(values, " ") * "]"
        return add_signal!(netlist, label, "", Dict("OutValues" => list, "tsamp" => string(interval));
            library="simulink/Sources/Repeating Sequence Stair")
    end
    high = add_signal!(netlist, "upper", "Constant", Dict("Value" => "9"))
    low = add_signal!(netlist, "lower", "Constant", Dict("Value" => "-9"))
    current_settings = Dict("ErrorLimit" => "0", "Ts" => string(interval), "DataType" => "Inherit: auto",
        "QualTime" => string(activation), "DisqualTime" => string(recovery))
    current_alarm = add_signal!(netlist, "limits", "", current_settings;
        library="BatteryProtection/Battery Current Monitoring")
    connect_input!(netlist, current_alarm, 1, sequence("amperes", current))
    connect_input!(netlist, current_alarm, 2, high)
    connect_input!(netlist, current_alarm, 3, low)
    thermal_settings = Dict("MinMaxFlag" => "off", "Ts" => string(interval), "DataType" => "Inherit: auto",
        "UndertemperatureLimit" => "270", "OvertemperatureLimit" => "320",
        "QualTimeUndertemp" => string(activation), "DisqualTimeUndertemp" => string(recovery),
        "QualTimeOvertemp" => string(activation), "DisqualTimeOvertemp" => string(recovery))
    thermal_alarm = add_signal!(netlist, "thermal", "", thermal_settings;
        library="BatteryProtection/Battery Temperature Monitoring")
    connect_input!(netlist, thermal_alarm, 1, sequence("kelvin", temperature))
    return current_alarm, thermal_alarm
end

function monitor_signals(netlist, current_alarm, thermal_alarm, steps, period)
    builder = Examples.CaseBuilder(netlist)
    sources = String[]
    for (block, port) in ((current_alarm, 1), (thermal_alarm, 1), (thermal_alarm, 2))
        wire = only(Examples.simulink_signal(builder, block.path, port))
        @test wire == only(Examples.simulink_signal(builder, block.path, port))
        push!(sources, first(rsplit(wire, ':'; limit=2)))
    end
    @test isempty(builder.warnings)
    result = read_signals(builder, steps, period)
    return [vec(result.outputs[key]) for key in sources]
end

@testset "전류와 온도 보호의 표본별 출력" begin
    # 임의 입력을 별도 Simscape 회로에 준 결과다. 번호는 0부터 시작한다.
    pattern = [0, 1, 1, 1, 1, 1, 0, 0, 0, -1, -1, -1, -1, -1, -1, 0, 0, 0,
        2, 2, 2, 0, 2, 2, 2, 2, 2, 2, 2, 2, 0, 2, 0, 0, 0, 0, -2, -2, -2, -2, -2, -2,
        -1, -1, -1, 0, 0, 2, 2, 2, 2, -2, -2, -2, -2, -2, 0, 0, 0, 0, 0]
    current = sign.(pattern) .* (8 .+ abs.(pattern))
    temperature = 295 .+ sign.(pattern) .* (24 .+ abs.(pattern))
    steps = length(pattern) - 1
    mktempdir() do folder
        netlist = signal_model(folder, steps)
        electric, thermal = make_monitors(netlist, current, temperature, 1.0, 4, 2)
        alarms = monitor_signals(netlist, electric, thermal, steps, 1.0)
        @test all(output -> all(value -> value in (0.0, 1.0), output), alarms)
        @test findall(!iszero, alarms[1]) .- 1 == [5:7; 13:16; 25:33; 40:46; 51:57]
        @test findall(!iszero, alarms[2]) .- 1 == [13:16; 40:46; 55:57]
        @test findall(!iszero, alarms[3]) .- 1 == [5:7; 25:33; 51:52]
        for (block, key, bad) in ((electric, "ErrorLimit", "0.5"), (thermal, "MinMaxFlag", "on"),
                (electric, "QualTime", "1.5"), (thermal, "DisqualTimeUndertemp", "-1"),
                (thermal, "Ts", "-1"), (thermal, "OvertemperatureLimit", "269"))
            saved = block.parameters[key]
            block.parameters[key] = bad
            @test_throws Examples.UnsupportedBlock Examples.simulink_signal(Examples.CaseBuilder(netlist), block.path, 1)
            block.parameters[key] = saved
        end
        delete!(netlist.sources, (electric.path, 2))
        @test_throws Examples.UnsupportedBlock Examples.simulink_signal(Examples.CaseBuilder(netlist), electric.path, 1)
    end
    mktempdir() do folder
        netlist = signal_model(folder, steps)
        electric, thermal = make_monitors(netlist, current, temperature, 1.0, 2, 0)
        alarms = monitor_signals(netlist, electric, thermal, steps, 1.0)
        @test findall(!iszero, alarms[1]) .- 1 == collect(3:steps)
        @test findall(!iszero, alarms[2]) .- 1 == collect(11:steps)
        @test findall(!iszero, alarms[3]) .- 1 == collect(3:steps)
    end
end

@testset "속도 전환 직전 난수와 한 주기의 지연" begin
    mktempdir() do folder
        for seed in (0, 17, 32767)
            netlist = signal_model(folder, 120)
            random = add_signal!(netlist, "random", "UniformRandomNumber", Dict("Seed" => string(seed),
                "Minimum" => "-1.5", "Maximum" => "2", "SampleTime" => "1", "VectorParams1D" => "on"))
            transition = add_signal!(netlist, "delay", "RateTransition", Dict("Integrity" => "on",
                "Deterministic" => "on", "InitialCondition" => "3", "OutPortSampleTimeOpt" => "Specify",
                "OutPortSampleTime" => "-1", "OutPortSampleTimeMultiple" => "1"))
            connect_input!(netlist, transition, 1, random)
            sink = add_signal!(netlist, "target", "Integrator", Dict{String, String}())
            connect_input!(netlist, sink, 1, transition)
            builder = Examples.CaseBuilder(netlist)
            name = only(Examples.simulink_signal(builder, transition.path, 1))
            result = read_signals(builder, 120, 1.0)
            values = vec(result.outputs[first(rsplit(name, ':'; limit=2))])
            @test values[1] == 3.0
            @test values[2:end] ≈ Examples.uniform_samples(seed, -1.5, 2.0, 120)
            @test_throws Examples.UnsupportedBlock Examples.simulink_signal(Examples.CaseBuilder(netlist), random.path, 1)
            receiver = add_signal!(netlist, "sink", "UnitDelay", Dict("InitialCondition" => "0", "SampleTime" => "0.5"))
            delete!(netlist.sources, (sink.path, 1))
            connect_input!(netlist, receiver, 1, transition)
            # 같은 간격이면 그대로 보낸다. 두 배 간격이면 해당 시각만 읽어서 보관한다.
            samples = Examples.uniform_samples(seed, -1.5, 2.0, 121)
            for interval in (0.5, 1.0, 2.0)
                receiver.parameters["SampleTime"] = string(interval)
                alternate = Examples.CaseBuilder(netlist)
                output = only(Examples.simulink_signal(alternate, transition.path, 1))
                trace = read_signals(alternate, 120, 1.0)
                actual = vec(trace.outputs[first(rsplit(output, ':'; limit=2))])
                if interval < 1.0
                    @test actual ≈ [3.0; samples[1:end-1]]
                elseif interval == 1.0
                    @test actual ≈ samples
                else
                    @test actual ≈ [samples[1 + 2 * (i ÷ 2)] for i in 0:120]
                end
            end
            receiver.parameters["SampleTime"] = "1.5"
            @test_throws Examples.UnsupportedBlock Examples.simulink_signal(Examples.CaseBuilder(netlist), transition.path, 1)
            receiver.parameters["SampleTime"] = "1.0"
            random.parameters["Seed"] = "32768"
            @test_throws Examples.UnsupportedBlock Examples.simulink_signal(Examples.CaseBuilder(netlist), transition.path, 1)
            transition.parameters["Deterministic"] = "off"
            @test isnothing(Examples.delayed_uniform_source(netlist, transition))
        end
    end
end

end
