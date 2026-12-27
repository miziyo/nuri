# 단자 기준값·극성·직류 회로 변환을 외부 도구 없이 검사한다.
module BipolarExampleTests

using Test
include("compare_bipolar_dc.jl")
const Examples = SimscapeExamples

function terminal_data(polarity)
    kind = polarity > 0 ? "npn_bipolar_transistor" : "pnp_bipolar_transistor"
    return Dict{String, Any}(
        "type" => kind, "parameterization" => 1, "hfe" => 100.0, "hoe" => 50e-6,
        "Ic" => polarity * 1e-3, "Vce" => polarity * 5.0,
        "Vbe" => polarity * 0.55, "Ib" => polarity * 0.5e-3, "Tm" => 298.15,
        "RB" => 0.1, "RC" => 0.1, "RE" => 0.1, "CBE" => 0.0, "CBC" => 0.0)
end

@testset "트랜지스터의 단자와 접합" begin
    for polarity in (1, -1)
        params = terminal_data(polarity)
        reference = copy(params)
        Examples.bipolar_equation!(params)
        @test params["parameterization"] == "equation"
        @test params["BF"] ≈ 77.32188722 rtol=1e-5
        @test params["VAF"] ≈ 15.44435643 rtol=1e-5
        for key in ("Vbe", "Ib", "Ic", "Vce", "RB", "RC", "RE", "Tm")
            @test reference[key] == params[key]
        end
        @test Examples.static_bipolar(params)
        for key in ("CBE", "CBC")
            @test !Examples.static_bipolar(merge(params, Dict(key => 5e-12)))
            @test !Examples.static_bipolar(delete!(copy(params), key))
        end
        copy_before = copy(params)
        Examples.bipolar_equation!(params)
        @test copy_before == params
        # Simscape Electrical에서 별개의 직류 전원, 전류원, 트랜지스터로 생성했다.
        # simscape_bipolar_dc.m의 첫째·셋째 조건을 양쪽 극성에서 재현한다.
        for (voltage_V, current_A, base_V) in ((5.0, 0.0994370402845754, 0.572852461880475),
                                                (0.0, -0.000983570242361467, 0.450864858708567))
            input = [polarity, 100, 0.1, 0.1, 0.1, voltage_V, 0.001, 50e-6, 0.001, 5, 0.55, 0.0005, 298.15]
            measured = dc_solution(input)
            @test measured[1] ≈ polarity * current_A rtol=1e-5
            @test measured[2] ≈ polarity * base_V rtol=1e-5
        end
        fitted, shape = Examples.fit_component(params)
        library = Examples.BIPOLAR_LIBRARIES[polarity > 0 ? 1 : 2]
        roles = Examples.port_roles(params["type"], shape, 3, (; library), params)
        ports = polarity > 0 ? (1, 2, 3) : (1, 3, 2)
        @test roles == [(:node, index) for index in ports]
        groups = Examples.NodeGroups(Dict{String, String}())
        part = Examples.PlacedComponent("Circuit/Q", fitted, ["base","collector","emitter"],
            Pair{Int, String}[], Pair{String, UnitRange{Int}}[], shape)
        probes = Examples.probe_nodes(groups, [part], ["Q|B.v|V", "Q|C.v|V", "Q|E.v|V"])
        @test only(probes[("base", "voltage_sensor")][3]) == (1, "Q|B.v|V")
        collector_label = polarity > 0 ? "Q|C.v|V" : "Q|E.v|V"
        emitter_label = polarity > 0 ? "Q|E.v|V" : "Q|C.v|V"
        @test only(probes[("collector", "voltage_sensor")][3]) == (1, collector_label)
        @test only(probes[("emitter", "voltage_sensor")][3]) == (1, emitter_label)
    end
    @test !Examples.static_bipolar(Dict("type" => "resistor"))
    for (key, value) in (("Vbe", -0.5), ("Ib", 0), ("Tm", Inf), ("RE", -1), ("hfe", NaN),
                         ("RB", 1500.0), ("RC", 20000.0), ("Vce", 30.0), ("hoe", 0.0))
        bad = terminal_data(1)
        bad[key] = value
        @test_throws ArgumentError Examples.bipolar_equation!(bad)
    end
    @test_throws ArgumentError Examples.bipolar_equation!(delete!(terminal_data(1), "Ic"))
end

end
