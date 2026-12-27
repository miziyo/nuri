# 세 단자 MOSFET의 데이터시트, 식 계수, 게이트 저항을 확인한다.
module FixedMosfetExampleTests

using Test
include("SimscapeExamples.jl")
const Examples = SimscapeExamples

function example_source(polarity, method; resistance="1e-3 [Ohm]")
    values = Dict(
        "paramTerminal" => "a.b.three = three (a.b) [1]",
        "Di_param" => "a.b.exponential = exponential (a.b) [1]",
        "Tmeas" => "25 [degC]", "TdeviceDatasheet" => "25 [degC]", "TdeviceEquCoeff" => "25 [degC]",
        "prmDatasheet" => "1 [1]", "prmEquCoeff" => "1 [1]", "C_param" => "1 [1]",
        "C_iss" => "880 [pF]", "C_rss" => "60 [pF]", "C_oss" => "95 [pF]",
        "Cj0Diode" => "0 [pF]", "IsDiode" => "0 [A]", "Beta" => "4.2 [A/V^2]",
        "lam" => "0.006 [1/V]", "Vth" => "$(polarity * 2) [V]",
        "parameterization" => "$method [1]", "Rds" => "0.55 [Ohm]",
        "Vgs" => "$(polarity * 10) [V]", "Id" => "$(polarity * 3) [A]",
        "RD" => "0.02 [Ohm]", "RS" => "0.03 [Ohm]", "LeadRg" => resistance,
        "LeadRs" => "0 [Ohm]", "LeadRd" => "0 [Ohm]", "LD" => "0 [H]", "LG" => "0 [H]", "LS" => "0 [H]")
    path = "Test/M1"
    library = Examples.FIXED_MOSFET_LIBRARIES[polarity > 0 ? 1 : 2]
    block = Examples.NetlistBlock(path, library, "", values, ["L1" => "g", "R1" => "d", "R2" => "s"], [])
    netlist = Examples.Netlist("Test", @__DIR__, Dict(), Dict(path => block), [path], Dict(), Dict(), Set())
    return netlist, block
end

function convert_mosfet(netlist, block)
    type = Examples.component_name(last(split(block.library, '/')))
    warnings = String[]
    params = Examples.component_parameters(netlist, block, type, warnings)
    entry = merge(params, Dict("name" => "M1", "nodes" => ["g", "d", "s"]))
    parts = [entry]
    builder = (; netlist, components=Dict("net" => parts))
    Examples.add_mosfet_terminals!(builder, "net", (; path=block.path), entry)
    return parts, warnings
end

@testset "MOSFET 단자와 게이트 저항, 고정 용량의 단위 환산" begin
    for polarity in (-1, 1)
        for method in (1, 2)
            netlist, block = example_source(polarity, method)
            parts, warnings = convert_mosfet(netlist, block)
            @test isempty(warnings)
            @test length(parts) == 7
            transistor, gate, drain, source, cgs, cgd, cds = parts
            @test drain["nodes"] == ["d", "M1 (drain)"]
            @test drain["R"] == 0.02
            @test source["nodes"] == ["s", "M1 (source)"]
            @test source["R"] == 0.03
            @test cgs["nodes"] == ["M1 (gate)", "M1 (source)"]
            @test cgd["nodes"] == ["M1 (gate)", "M1 (drain)"]
            @test cds["nodes"] == ["M1 (drain)", "M1 (source)"]
            @test cgs["c"] ≈ 820e-12
            @test cgd["c"] ≈ 60e-12
            @test cds["c"] ≈ 35e-12
            @test cgs["r"] == 1e-6
            @test cgd["r"] == 0.0
            @test cds["r"] == 0.0
            @test gate["type"] == "resistor"
            @test gate["nodes"] == ["g", "M1 (gate)"]
            @test gate["R"] == 0.001
            @test transistor["nodes"] == ["M1 (gate)", "M1 (drain)", "M1 (source)"]
            @test transistor["Vth"] == polarity * 2
            @test transistor["Ciss"] == 0.0
            @test transistor["Crss"] == 0.0
            @test transistor["Coss"] == 0.0
            @test transistor["RS"] == 0.0
            @test transistor["RD"] == 0.0
            if method == 1
                @test transistor["parameterization"] == "datasheet"
                @test transistor["Rds_on"] ≈ 0.50
                @test transistor["Id"] == polarity * 3
                @test transistor["Vgs"] ≈ polarity * (10 - 3 * 0.03)
            else
                @test transistor["parameterization"] == "equation"
                @test transistor["K"] == 4.2
                @test transistor["lambda"] ≈ 0.006
            end
            _, shape = Examples.fit_component(transistor)
            @test length(shape.ports) == 3
            roles = Examples.port_roles(transistor["type"], shape, 3, block, transistor)
            if polarity > 0
                @test roles == [(:node, 1), (:node, 2), (:node, 3)]
            else
                @test roles == [(:node, 1), (:node, 3), (:node, 2)]
            end
            no_gate, warnings = convert_mosfet(example_source(polarity, method; resistance="0 [Ohm]")...)
            @test length(no_gate) == 6
            @test no_gate[1]["nodes"] == ["g", "M1 (drain)", "M1 (source)"]
        end
    end
    for (key, value) in ("C_param" => "3 [1]", "IsDiode" => "1e-9 [A]", "Cj0Diode" => "1 [pF]",
            "LeadRs" => "1 [Ohm]", "LS" => "1 [nH]", "TdeviceDatasheet" => "45 [degC]",
            "paramTerminal" => "a.b.four = four (a.b) [1]", "parameterization" => "3 [1]")
        netlist, block = example_source(1, 1)
        block.parameters[key] = value
        @test isnothing(Examples.fixed_mosfet_model(netlist, block))
    end
    for (key, value) in ("C_iss" => "20 [pF]", "LeadRg" => "-1 [Ohm]",
            "Rds" => "0.04 [Ohm]", "C_oss" => "-1 [pF]")
        netlist, block = example_source(1, 1)
        block.parameters[key] = value
        @test_throws Examples.UnsupportedBlock convert_mosfet(netlist, block)
    end
end

end
