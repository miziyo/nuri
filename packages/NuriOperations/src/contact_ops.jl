# 조작 contact_find: 조립품에서 맞닿거나 겹치거나 가까운 부품의 쌍을 찾는다. 접촉 해석의 [[contact]]를 적기 전에 본다.

function contact_find(project::Project, input)
    full = existing_file(project, input["path"])
    extension = lowercase(splitext(full)[2])
    params = extension in (".step", ".stp") ? Dict{String, Any}("geometry" => Dict{String, Any}("step" => shown_path(project, full))) :
             extension == ".toml" ? TOML.tryparse(read_case_text(full)) :
             throw(OperationError("invalid_path", "STEP이나 케이스 파일 (.toml)만 볼 수 있습니다"; where=input["path"]))
    if isa(params, TOML.ParserError)
        throw(OperationError("invalid_toml", "케이스 파일의 문법이 틀렸습니다"; where=input["path"], hint="case_check로 틀린 줄을 보십시오."))
    end
    foreach(file -> existing_file(project, file), input_files(params))
    names, face_counts, pairs = try
        NuriSolid3D.touching_parts(with_full_paths(project, params))
    catch exception
        exception isa ArgumentError ? throw(OperationError("no_parts", "부품을 나누지 못했습니다: $(exception.msg)"; where=input["path"], hint="입체가 둘 이상인 STEP (assembly_build가 만든 것)이 필요합니다.")) : rethrow()
    end
    # 조립품의 면 번호는 부품의 차례대로 이어진다. 자기 형상이 있는 부품은 번호가 따로 1부터다.
    own_count = count(part -> haskey(part, "geometry"), get(params, "part", Any[]))
    solid_count = length(names) - own_count
    first_face(part) = part <= solid_count ? sum(face_counts[1:(part - 1)]; init=0) : 0
    return record("path" => shown_path(project, full), "parts" => names,
                  "contacts" => [record("parts" => [names[pair.part_a], names[pair.part_b]], "state" => string(pair.state),
                                        "faces" => [pair.faces_a .+ first_face(pair.part_a), pair.faces_b .+ first_face(pair.part_b)],
                                        "lowest_gap_m" => pair.lowest_gap_m, "highest_gap_m" => pair.highest_gap_m,
                                        "area_m2" => pair.area_m2, "touching_area_m2" => pair.touching_area_m2,
                                        "search_distance_m" => pair.search_distance_m,
                                        "automatic" => pair.touching_area_m2 > 0 ? "bonded" : "none") for pair in pairs])
end

# 형상 파일의 경로를 프로젝트 폴더에서 시작하는 전체 경로로 바꾼 표.
with_full_paths(project::Project, value) = value
with_full_paths(project::Project, values::AbstractVector) = Any[with_full_paths(project, value) for value in values]
with_full_paths(project::Project, table::AbstractDict) =
    Dict{String, Any}(name => name in INPUT_FILE_KEYS && value isa AbstractString ? project_path(project, value) : with_full_paths(project, value) for (name, value) in table)
