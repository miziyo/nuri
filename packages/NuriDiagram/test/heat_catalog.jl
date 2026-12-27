# NuriHeat와 NuriDiagram을 함께 불러오는 CLI 환경에서 검사한다.
# 두 가지 순서를 별도 Julia 프로세스에서 확인하려고 이 파일을 따로 둔다.
module HeatCatalogTests

using Test

if ARGS == ["heat-first"]
    import NuriHeat
    import NuriDiagram
elseif ARGS == ["diagram-first"]
    import NuriDiagram
    @test isnothing(NuriDiagram.catalog_entry("heat_rod"))
    import NuriHeat
else
    error("heat_catalog.jl heat-first 또는 diagram-first")
end
import NuriOperations
import NuriSystem

@testset "막대 열전도 블록의 등록 시점과 도면" begin
    frozen = NuriOperations.json_text(NuriDiagram.BLOCK_CATALOG)
    catalog = NuriDiagram.block_catalog()
    listed = [item for group in catalog for item in group["blocks"] if item["type"] == "heat_rod"]
    @test length(listed) == 1
    rod = only(listed)
    # JsonRecord에는 구조 비교가 없으므로 키 순서도 보존한 JSON 전체를 비교한다.
    rod_json = NuriOperations.json_text(rod)
    @test NuriOperations.json_text(NuriDiagram.catalog_entry("heat_rod")) == rod_json
    @test NuriOperations.json_text(NuriDiagram.catalog_entry("heat_rod"; kind="block")) == rod_json
    @test isnothing(NuriDiagram.catalog_entry("heat_rod"; kind="component"))
    @test isnothing(NuriDiagram.catalog_entry("heat_rod", "missing"))
    @test NuriOperations.json_text(NuriDiagram.block_catalog()) == NuriOperations.json_text(catalog)
    @test NuriOperations.json_text(NuriDiagram.BLOCK_CATALOG) == frozen
    @test rod["label"] == "열전도 막대"
    @test [input["unit"] for input in rod["inputs"]] == ["K", "K"]
    @test [output["unit"] for output in rod["outputs"]] == ["W", "W", fill("K", 10)...]
    @test length(unique(output["name"] for output in rod["outputs"])) == 12
    defaults = NuriDiagram.initial_table("heat_rod", "", rod["values"])
    required = Set(["L", "N", "k", "rho_c", "area", "T0", "scheme", "substeps"])
    @test Set(keys(defaults)) == union(required, ["name", "type"])
    params = NuriOperations.block_reading(NuriSystem.BLOCK_TYPES["heat_rod"])
    key_map = Dict(params.keys)
    for key in required
        @test first(key_map[key]) == "always"
    end
    @test key_map["q"] == ("no", "0.0")
    for query in ("열전도 막대", "heat_rod")
        result = NuriDiagram.block_catalog_operation(nothing, Dict("search" => query))
        @test result["count"] == 1
        @test NuriOperations.json_text(only(only(result["groups"])["blocks"])) == rod_json
    end
    for count in (3, 7, 12)
        for scheme in ("crank_nicolson", "implicit_euler", "explicit_euler")
            values = merge(defaults, Dict{String,Any}("N" => count, "scheme" => scheme))
            shape = NuriDiagram.block_shape(values; kind="block")
            @test length(shape.inputs) == 2
            @test length(shape.outputs) == count + 2
            @test shape.outputs[end].name == "셀 $(count) 온도"
            @test shape.outputs[end].unit == "K"
        end
    end
    @test_throws ArgumentError NuriDiagram.block_shape(merge(defaults, Dict("N" => 0)); kind="block")
    @test_throws ArgumentError NuriDiagram.block_shape(merge(defaults, Dict("scheme" => "invalid")); kind="block")
    println("CATALOG ", length(catalog), " GROUPS ", sum(group -> length(group["blocks"]), catalog), " BLOCKS")
end

end
