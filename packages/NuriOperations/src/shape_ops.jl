# 형상 파일을 살펴본다: 크기, 부피, 솔리드, 면 번호와 면 이름.

function shape_inspect(project::Project, input)
    full = existing_file(project, input["path"])
    extension = lowercase(splitext(full)[2])
    limit = get(input, "max_faces", 100)
    if extension in (".step", ".stp")
        return shape_record("", NuriGeometry.read_step(full), limit)
    elseif extension == ".stl"
        return shape_record("", NuriGeometry.read_stl(full; scale=get(input, "stl_scale", 1.0)), limit)
    elseif extension == ".toml"
        return case_shapes_record(project, full, limit)
    end
    throw(OperationError("invalid_path", ".step, .stp, .stl, .toml 파일만 볼 수 있습니다"; where=input["path"]))
end

# 케이스 파일이면 [geometry]와 [[part]]의 형상을 모두 본다.
function case_shapes_record(project::Project, full, limit)
    return record("shapes" => [shape_record(name, NuriGeometry.shape_from_table(table; base_directory=project.root), limit)
                               for (name, table) in case_shape_tables(project, full)])
end

"""
    case_shape_tables(project, full) -> Vector{Pair{String, Any}}

케이스 파일에 적힌 형상 표를 이름과 함께 돌려준다: `[geometry]`는 `"geometry"`, `[[part]]`는 `"part 이름"`. 형상 파일이 없으면 오류를 던진다.
"""
function case_shape_tables(project::Project, full::AbstractString)
    params = TOML.tryparse(read_case_text(full))
    if !isa(params, AbstractDict)
        throw(OperationError("invalid_toml", "케이스 파일의 문법이 틀렸습니다"; where=shown_path(project, full), hint="case_check로 틀린 줄을 보십시오."))
    end
    tables = Pair{String, Any}[]
    if haskey(params, "geometry")
        push!(tables, "geometry" => params["geometry"])
    end
    for (index, part) in enumerate(get(params, "part", Any[]))
        if haskey(part, "geometry")
            push!(tables, "part $(get(part, "name", index))" => part["geometry"])
        end
    end
    if isempty(tables)
        throw(OperationError("not_found", "이 케이스에는 형상이 없습니다"; where=shown_path(project, full)))
    end
    foreach(entry -> check_shape_files(project, entry.second), tables)
    return tables
end

check_shape_files(project::Project, table) = foreach(file -> existing_file(project, file), input_files(table))

function shape_record(name, shape, limit)
    box = NuriGeometry.bounding_box(shape)
    object = record("name" => name, "lower_m" => box.lo, "upper_m" => box.hi, "size_m" => box.hi .- box.lo)
    catalog = try
        NuriGeometry.boundary_faces(shape)
    catch exception
        exception isa ArgumentError ? nothing : rethrow()
    end
    if catalog === nothing
        push!(object, "faces_note" => "기본 도형에는 면 번호가 없습니다. 면은 face = \"x_min\"이나 region으로 고르십시오.")
        return object
    end
    push!(object, "surface_area_m2" => sum(face -> face.area_m2, catalog.faces))
    if applicable(NuriGeometry.enclosed_volume, shape)
        push!(object, "volume_m3" => abs(NuriGeometry.enclosed_volume(shape)))
    end
    push!(object, "solids" => unique([face.solid for face in catalog.faces]), "face_count" => length(catalog.faces),
          "faces" => [face_record(face) for face in first(catalog.faces, limit)])
    if length(catalog.faces) > limit
        push!(object, "faces_note" => "면이 많아 처음 $(limit)개만 보입니다. max_faces를 늘리면 더 보입니다.")
    end
    return object
end

Base.push!(object::JsonRecord, first::Pair, second::Pair, others::Pair...) = foldl(push!, (second, others...); init=push!(object, first))

function face_record(face::NuriGeometry.BoundaryFace)
    object = record("number" => face.number, "name" => face.name, "solid" => face.solid, "kind" => face.kind, "area_m2" => face.area_m2, "center_m" => face.center)
    if face.direction !== nothing
        push!(object, (face.kind == "plane" ? "normal" : "axis") => face.direction)
    end
    if face.kind == "plane" && face.direction !== nothing
        # CAD 모델에서 이 면에 구멍을 뚫거나 그릴 때 쓰는 좌표
        directions = NuriCAD.face_axes(face.direction)
        push!(object, "sketch_center_mm" => [1e3 * sum(face.center .* direction) for direction in directions])
    end
    if face.radius_m !== nothing
        push!(object, "radius_m" => face.radius_m)
    end
    if face.is_hole
        push!(object, "is_hole" => true)
    end
    return object
end
