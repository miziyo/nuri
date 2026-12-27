# 외부 모델과 무관하게 합성한 SI 값으로 변환 결과와 부호를 검사한다.
module JunctionExampleTests

using Test
include("SimscapeExamples.jl")
const Examples = SimscapeExamples

function source_block(library, data; name="part")
    path = "Test/" * name
    block = Examples.NetlistBlock(path, library, "", copy(data), ["L1" => "p", "R1" => "n"], [])
    netlist = Examples.Netlist("Test", @__DIR__, Dict(), Dict(path => block), [path], Dict(), Dict(), Set())
    return netlist, block
end

function converted_parts(library, data)
    netlist, block = source_block(library, data)
    for name in ("part R", "part C", "part (junction)", "part Gmin")
        path = "Test/" * name
        netlist.blocks[path] = Examples.NetlistBlock(path, "other", "", Dict(), [], [])
    end
    warnings = String[]
    params = Examples.component_parameters(netlist, block, Examples.component_name(last(split(library, '/'))), warnings)
    entry = merge(params, Dict("name" => "part", "nodes" => ["p", "n"]))
    parts = [entry]
    builder = (; netlist, components=Dict("net" => parts))
    component = (; path=block.path)
    if library == Examples.PWL_CURRENT_LIBRARY
        Examples.add_source_leakage!(builder, "net", component, entry)
    else
        Examples.add_junction_parasitics!(builder, "net", component, entry)
    end
    return parts, warnings
end

function junction_table()
    return Dict("prmExp" => "2 [1]", "C_param" => "1 [1]", "T_param" => "1 [1]",
        "IS" => "2e-12 [A]", "ec" => "1.3 [1]", "CJ" => "7 [pF]", "RS" => "0.7 [Ohm]",
        "Tmeas" => "25 [degC]", "Tdevice" => "25 [degC]",
        "v_capacitor" => "0.23 [V] (specify on, High)")
end

function junction_diode()
    return merge(junction_table(), Dict("N_series" => "1 [1]", "N_parallel" => "1 [1]",
        "ModelType" => "a.b.exponential = exponential (a.b) [1]", "ZenerEnable" => "0 [1]",
        "Q_param" => "a.b.off = off (a.b) [1]",
        "fidelity_level" => "a.b.includeChargeDyn = includeChargeDyn (a.b) [1]",
        "#ssc" => "ee.semiconductors.diode"))
end

@testset "일정한 접합 용량과 직렬 저항" begin
    for library in (Examples.EMITTER_LIBRARY, Examples.EE_DIODE_LIBRARY)
        emitter = library == Examples.EMITTER_LIBRARY
        data = emitter ? merge(junction_table(), Dict("Gain" => "0.43 [W/A]")) : junction_diode()
        parts, warnings = converted_parts(library, data)
        @test isempty(warnings)
        @test length(parts) == 3
        diode, resistor, capacitor = parts
        @test diode["IS"] == 2e-12
        @test diode["N"] == 1.3
        @test resistor["R"] == 0.7
        @test resistor["name"] == "part R 2"
        @test resistor["nodes"] == ["p", "part (junction) 2"]
        @test diode["nodes"] == ["part (junction) 2", "n"]
        @test capacitor["nodes"] == diode["nodes"]
        @test capacitor["name"] == "part C 2"
        @test capacitor["r"] == 0.0
        @test capacitor["c"] ≈ 7e-12
        @test capacitor["vc"] == 0.23
        fitted, shape = Examples.fit_component(diode)
        @test length(shape.ports) == 2
        if emitter
            @test diode["type"] == "light_emitting_diode"
            @test diode["RS"] == 0.0
            @test diode["Tm"] ≈ 298.15
            @test diode["optical_power_per_current"] == 0.43
            roles = Examples.port_roles(diode["type"], shape, 3, (; library), fitted)
            @test roles == [(:output, 1:1), (:node, 1), (:node, 2)]
        else
            @test diode["T"] ≈ 298.15
            @test diode["model"] == "exponential"
        end
        off = merge(data, Dict("RS" => "0 [Ohm]", "v_capacitor" => "1 [V] (specify off, High)"))
        no_series, warnings = converted_parts(library, off)
        @test length(no_series) == 2
        @test no_series[2]["nodes"] == ["p", "n"]
        @test no_series[2]["vc"] == 0.0
        bare, warnings = converted_parts(library, merge(off, Dict("CJ" => "0 [F]")))
        @test length(bare) == 1
        @test bare[1]["nodes"] == ["p", "n"]
        _, warnings = converted_parts(library, merge(data, Dict("v" => "1 [V] (specify on, High)")))
        @test length(warnings) == 1
        for (key, value) in ("CJ" => "-1 [F]", "RS" => "-1 [Ohm]", "ec" => "0 [1]",
                                "IS" => "0 [A]", "CJ" => "0 [F]", "ec" => "unresolved")
            @test_throws Examples.UnsupportedBlock converted_parts(library, merge(data, Dict(key => value)))
        end
        for (key, value) in ("C_param" => "3 [1]", "Tdevice" => "27 [degC]", "prmExp" => "1 [1]")
            other = merge(data, Dict(key => value))
            @test !Examples.fixed_junction(source_block(library, other)...)
            if emitter
                @test_throws Examples.UnsupportedBlock converted_parts(library, other)
            end
        end
    end
    for (key, value) in ("N_series" => "2 [1]", "N_parallel" => "2 [1]", "ZenerEnable" => "1 [1]",
                            "Q_param" => "a.b.on = on (a.b) [1]")
        other = merge(junction_diode(), Dict(key => value))
        @test !Examples.fixed_junction(source_block(Examples.EE_DIODE_LIBRARY, other)...)
    end
end

@testset "구간 선형 파형의 단위, 방향과 누설" begin
    input = Dict("TIMElist" => "[0 20 80] [ms]", "INTERP" => "1 [1]", "EXTRAP" => "1 [1]")
    voltage = merge(input, Dict("VOLTlist" => "[-3 1 5] [V]"))
    params = Examples.pwl_source(source_block(Examples.PWL_VOLTAGE_LIBRARY, voltage)...)
    @test params["t"] ≈ [0, 0.02, 0.08]
    @test params["v"] == [-3, 1, 5]
    @test params["type"] == "piecewise_linear_voltage_source"
    wave = Examples.NuriNetwork.PiecewiseLinearWaveform(params["t"], params["v"])
    @test Examples.NuriNetwork.waveform_value(wave, 0.05) ≈ 3
    @test Examples.NuriNetwork.waveform_value(wave, 0.1) == 5
    for mode in ("yes", "no")
        current = merge(input, Dict("CURRlist" => "[-2;0;4] [mA]",
            "Gmin_param" => "a.b.$mode = $mode (a.b) [1]"))
        parts, warnings = converted_parts(Examples.PWL_CURRENT_LIBRARY, current)
        @test isempty(warnings)
        @test parts[1]["i"] ≈ [0.002, 0, -0.004]
        @test parts[1]["t"] ≈ [0, 0.02, 0.08]
        if mode == "yes"
            @test length(parts) == 2
            @test parts[2]["nodes"] == ["p", "n"]
            @test parts[2]["R"] == 1e12
            @test parts[2]["name"] == "part Gmin 2"
        else
            @test length(parts) == 1
        end
    end
    for (key, value) in ("INTERP" => "2 [1]", "EXTRAP" => "2 [1]", "TIMElist" => "[0 0 1] [s]",
            "TIMElist" => "[0 2 1] [s]", "VOLTlist" => "[1 3] [V]", "VOLTlist" => "5 [V]",
            "TIMElist" => "[0 1;2 3] [s]", "VOLTlist" => "missingValue")
        bad = merge(voltage, Dict(key => value))
        @test_throws Examples.UnsupportedBlock Examples.pwl_source(source_block(Examples.PWL_VOLTAGE_LIBRARY, bad)...)
    end
end

@testset "세 권선의 결합계수와 초기 전류" begin
    library = Examples.THREE_WINDING_LIBRARY
    table = Dict("L1" => "1 [mH]", "L2" => "2 [mH]", "L3" => "3 [mH]",
        "K12" => "0.7 [1]", "K13" => "0.5 [1]", "K23" => "0.4 [1]",
        "perfectCoupling" => "false = 0 [1]", "i1" => "1 [mA] (specify on, High)",
        "i2" => "3 [mA] (specify off, None)", "i3" => "-4 [mA] (specify on, Low)")
    params = Examples.three_winding_parameters(source_block(library, table)...)
    @test params["L"] ≈ [0.001, 0.002, 0.003]
    @test params["K"] == [0.7, 0.5, 0.4]
    @test params["i0"] ≈ [0.001, 0, -0.004]
    _, shape = Examples.fit_component(params)
    @test length(shape.ports) == 6
    for (key, value) in ("perfectCoupling" => "true = 1 [1]", "L2" => "0 [H]",
            "K12" => "1 [1]", "K13" => "1.1 [1]", "K23" => "-0.95 [1]")
        bad = merge(table, Dict(key => value))
        @test_throws Examples.UnsupportedBlock Examples.three_winding_parameters(source_block(library, bad)...)
    end
end

end
