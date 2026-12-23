# 조작 shape_mesh: 형상을 화면용 표면으로 바꿔 .nuri/view/에 저장한다. 내용이 같으면 저장한 것을 다시 쓴다.

const MESH_FORMAT = 1 # 저장하는 배열의 꼴이 바뀌면 올린다.
const LONGEST_MESH_CACHE = 60

# 링크를 따라가면 프로젝트 밖인 폴더에는 쓰거나 지우지 않는다.
mesh_folder(project::Project) = NuriOperations.project_path(project, ".nuri/view")

function shape_mesh(project::Project, input)
    path = input["path"]
    full = NuriOperations.existing_file(project, path)
    extension = lowercase(splitext(full)[2])
    shown = NuriOperations.shown_path(project, full)
    tables = if extension in (".step", ".stp")
        ["" => Dict{String, Any}("step" => shown)]
    elseif extension == ".stl"
        ["" => Dict{String, Any}("stl" => shown, "stl_scale" => get(input, "stl_scale", 1.0))]
    elseif extension == ".toml" && NuriOperations.is_model_text(file_text(full))
        return built_mesh(project, full, "is_model")
    elseif extension == ".toml" && NuriOperations.is_assembly_text(file_text(full))
        return built_mesh(project, full, "is_assembly")
    elseif extension == ".toml"
        NuriOperations.case_shape_tables(project, full)
    else
        throw(OperationError("invalid_path", ".step, .stp, .stl, .toml 파일만 볼 수 있습니다"; where=path))
    end
    return record("path" => shown, "shapes" => [stored_mesh(project, name, table) for (name, table) in tables])
end

# CAD 모델과 조립품 파일은 옆에 만든 STEP으로 보인다. 아직 만들지 않았거나 입체가 없으면 형상이 없다.
# mark는 파일의 종류를 알리는 키 (is_model, is_assembly)다.
function built_mesh(project::Project, full, mark)
    step = splitext(NuriOperations.shown_path(project, full))[1] * ".step"
    # 스케치만 있는 모델 옆에 앞의 STEP이 남아 있어도 보이지 않는다.
    is_built = isfile(NuriOperations.project_path(project, step)) && NuriOperations.makes_shape(file_text(full))
    shapes = is_built ? [stored_mesh(project, "", Dict{String, Any}("step" => step))] : JsonRecord[]
    return record("path" => NuriOperations.shown_path(project, full), mark => true, "step" => step,
                  "imports" => NuriOperations.imported_paths(project, file_text(full)), "shapes" => shapes)
end

function stored_mesh(project::Project, name, table)
    contents = [NuriOperations.revision_of(read(NuriOperations.existing_file(project, file))) for file in NuriOperations.input_files(table)]
    key = NuriOperations.revision_of(join(["mesh $(MESH_FORMAT)", NuriOperations.json_text(table), contents...], "\n"))
    folder = mesh_folder(project)
    description = joinpath(folder, "$(key).json")
    if !isfile(description) || !isfile(joinpath(folder, "$(key).bin"))
        shape = NuriGeometry.shape_from_table(table; base_directory=project.root)
        NuriOperations.ignore_own_folder(NuriOperations.project_path(project, ".nuri"))
        drop_old_views(folder, ".json")
        write_mesh(folder, key, shape)
    end
    object = NuriOperations.parse_json(read(description, String))
    return record("name" => name, "files" => NuriOperations.input_files(table), (entry => object[entry] for entry in MESH_KEYS if haskey(object, entry))...)
end

const MESH_KEYS = ("lower_m", "upper_m", "size_m", "faces_note", "data_file", "revision", "origin_m", "arrays", "triangle_count", "faces")

function write_mesh(folder, key, shape)
    # 기본 도형에는 면 번호가 없다. 경계 상자만 알린다.
    catalog = try
        NuriGeometry.boundary_faces(shape)
    catch exception
        exception isa ArgumentError ? nothing : rethrow()
    end
    box = NuriGeometry.bounding_box(shape)
    object = record("lower_m" => box.lo, "upper_m" => box.hi, "size_m" => box.hi .- box.lo)
    bytes = UInt8[]
    if catalog === nothing
        push!(object, "faces_note" => "기본 도형 (상자, 원기둥 등)만 있는 형상은 아직 화면에 그리지 못합니다.")
    else
        mesh = surface_mesh(catalog)
        bytes, arrays = mesh_bytes(mesh)
        if !isempty(catalog.other_shapes)
            push!(object, "faces_note" => "STEP·STL에 더하거나 뺀 기본 도형 $(length(catalog.other_shapes))개는 그리지 않았습니다.")
        end
        push!(object, "data_file" => ".nuri/view/$(key).bin", "revision" => key, "origin_m" => mesh.origin_m, "arrays" => arrays,
              "triangle_count" => length(mesh.triangles) ÷ 3, "faces" => [NuriOperations.face_record(face) for face in catalog.faces])
    end
    NuriOperations.write_whole(joinpath(folder, "$(key).bin"), bytes)
    NuriOperations.write_whole(joinpath(folder, "$(key).json"), NuriOperations.json_text(object))
end

# 저장한 것이 많으면 오래된 것부터 지운다. extension은 세는 파일의 끝 (.json 또는 .png)이다.
function drop_old_views(folder, extension)
    if !isdir(folder)
        return
    end
    descriptions = filter!(name -> endswith(name, extension), readdir(folder))
    sort!(descriptions; by=name -> mtime(joinpath(folder, name)))
    for name in descriptions[1:max(0, length(descriptions) + 1 - LONGEST_MESH_CACHE)]
        rm(joinpath(folder, name); force=true)
        rm(joinpath(folder, "$(splitext(name)[1]).bin"); force=true)
    end
end
