# 케이스가 가리키는 파일과 면이 정말 있는지 검사한다.

# 읽는 파일의 키: 형상 표의 step과 stl, 온도를 풀 열전도 케이스 (heat_case), 흔들리는 수조의 운동 표 (motion_csv).
const INPUT_FILE_KEYS = ("step", "stl", "heat_case", "motion_csv")

function check_files!(errors, project::Project, spec::KeySpec, table::AbstractDict, path::CasePath)
    for inner in spec.keys
        value = get(table, inner.name, nothing)
        inner_path = CasePath([path; inner.name])
        if inner.kind == :string && inner.name in INPUT_FILE_KEYS && value isa AbstractString
            check_input_file!(errors, project, value, inner_path)
            if inner.name == "heat_case" && isempty(errors)
                check_heat_case!(errors, project, value, inner_path)
            end
        elseif inner.kind in (:table, :text_or_table) && value isa AbstractDict
            check_files!(errors, project, inner, value, inner_path)
        elseif inner.kind == :tables && value isa AbstractVector
            for (position, item) in enumerate(value)
                if item isa AbstractDict
                    check_files!(errors, project, inner, item, CasePath([inner_path; position]))
                end
            end
        end
    end
end

# 열전도 케이스가 읽는 파일도 프로젝트 안에 있어야 한다.
function check_heat_case!(errors, project::Project, file::AbstractString, path::CasePath)
    params = TOML.tryparsefile(existing_file(project, file))
    solver = params isa AbstractDict ? get(get(params, "case", Dict{String, Any}()), "solver", nothing) : nothing
    if solver ∉ NuriSolid3D.HEAT_CASE_SOLVERS
        push!(errors, CaseIssue("bad_value", "heat_case는 $(join(NuriSolid3D.HEAT_CASE_SOLVERS, "나 ")) 케이스여야 합니다: $(file)", path))
        return nothing
    end
    foreach(inner -> check_input_file!(errors, project, inner, path), input_files(params))
    return nothing
end

function check_input_file!(errors, project::Project, file::AbstractString, path::CasePath)
    try
        existing_file(project, file)
    catch exception
        if !isa(exception, OperationError)
            rethrow()
        end
        push!(errors, CaseIssue(exception.code, "$(exception.message): $(file)", path; hint=exception.hint))
    end
end

"""
    input_files(params) -> Vector{String}

케이스가 읽는 형상 파일의 경로 (적힌 그대로).
"""
function input_files(params)
    found = String[]
    collect_input_files!(found, params)
    return unique!(found)
end

function collect_input_files!(found, value)
    if value isa AbstractDict
        for (name, inner) in value
            if name in INPUT_FILE_KEYS && inner isa AbstractString
                push!(found, inner)
            end
            collect_input_files!(found, inner)
        end
    elseif value isa AbstractVector
        foreach(inner -> collect_input_files!(found, inner), value)
    end
end

# ---- 면 번호와 이름 ----

function check_faces!(errors, project::Project, params)
    uses = face_uses(params, CasePath())
    if isempty(uses)
        return
    end
    parts = [part for part in get(params, "part", Any[]) if haskey(part, "geometry") && haskey(part, "name")]
    catalogs = Dict{Any, Any}()
    for (path, selection, part_name) in uses
        position = findfirst(part -> part["name"] == part_name, parts)
        geometry = position === nothing ? get(params, "geometry", nothing) : parts[position]["geometry"]
        if geometry === nothing
            push!(errors, CaseIssue("no_faces", "면 번호를 쓸 형상이 없습니다", path; hint="[geometry]의 step이나 [[part]]의 geometry가 필요합니다."))
            continue
        end
        catalog = get!(() -> try_face_catalog(project, geometry), catalogs, geometry)
        if catalog isa AbstractString
            push!(errors, CaseIssue("no_faces", "면 목록을 만들 수 없습니다: $(catalog)", path))
            continue
        end
        for entry in selection
            check_face!(errors, catalog, entry, path)
        end
    end
end

function check_face!(errors, catalog::NuriGeometry.FaceCatalog, entry, path)
    try
        NuriGeometry.face_numbers(catalog, [entry])
    catch exception
        if !isa(exception, ArgumentError)
            rethrow()
        end
        names = unique!(filter!(!isempty, [face.name for face in catalog.faces]))
        hint = entry isa AbstractString && !isempty(names) ? name_hint(entry, names) :
               "면 번호는 1부터 $(length(catalog.faces))까지입니다. shape_inspect로 보십시오."
        push!(errors, CaseIssue("unknown_face", "$(entry isa AbstractString ? "이름이 $(repr(entry))인 면" : "면 $(entry)번")이 없습니다", path; hint=hint))
    end
end

function try_face_catalog(project::Project, geometry)
    try
        return NuriGeometry.boundary_faces(NuriGeometry.shape_from_table(geometry; base_directory=project.root))
    catch exception
        if !isa(exception, Union{ArgumentError, ErrorException})
            rethrow()
        end
        return sprint(showerror, exception)
    end
end

# 케이스 안의 모든 `faces`: (자리, 고른 면, 부품 이름 또는 nothing).
function face_uses(value, path::CasePath)
    uses = Tuple{CasePath, Vector{Any}, Any}[]
    if value isa AbstractDict
        for name in sort!(collect(keys(value)))
            if name == "faces" && value[name] isa AbstractVector
                push!(uses, (CasePath([path; name]), value[name], get(value, "part", nothing)))
            else
                append!(uses, face_uses(value[name], CasePath([path; name])))
            end
        end
    elseif value isa AbstractVector
        for (position, item) in enumerate(value)
            append!(uses, face_uses(item, CasePath([path; position])))
        end
    end
    return uses
end
