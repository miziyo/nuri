# 블록 목록을 처음 묻는 조작이 느리지 않게, 한 번 돌려 번역한 코드를 패키지 캐시에 넣는다.
# 건너뛰는 조건은 packages/NuriHeat3D/src/precompile_workload.jl과 같다.
if ccall(:jl_generating_output, Cint, ()) == 1 && Base.JLOptions().use_pkgimages == 1
    for text in ("{}", "{\"search\": \"저항\"}")
        json_text(block_catalog_operation(nothing, NuriOperations.parse_json(text)))
    end
    block_shape(Dict{String, Any}("type" => "resistor", "R" => 2.0))
    block_shape(Dict{String, Any}("type" => "gain", "k" => 2.0))
    catalog_entry("resistor")
end
