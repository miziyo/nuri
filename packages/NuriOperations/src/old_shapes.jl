# 케이스가 쓰는 STEP이 그것을 만든 CAD 모델보다 오래되었는지 본다. 가져온 STEP을 만든 모델까지 거슬러 올라간다.

"""
    old_shapes(project, params) -> (builds, sources)

`builds`는 다시 만들 모델이다. 앞의 것부터 차례로 만든다 (`path`, 부를 조작 `operation`). `sources`는 이 판단에 쓴 파일이다.
고친 시각만 보므로, 복사하거나 내려받은 폴더에서는 같은 형상도 오래된 것으로 나올 수 있다.
"""
function old_shapes(project::Project, params)
    builds, sources = JsonRecord[], String[]
    seen = Dict{String, Bool}()
    for file in input_files(params)
        full = inside_path(project, file)
        if full !== nothing
            is_old_shape!(builds, sources, seen, project, full)
        end
    end
    return builds, sources
end

# `file`은 STEP이나 그 모델이다. 옆에 모델이 없는 STEP은 다른 프로그램이 만든 것이므로 오래되지 않았다. 모델은 늘 `<이름>.step`을 만들므로 `.stp`도 그렇다.
function is_old_shape!(builds, sources, seen, project::Project, file)
    stem, ending = splitext(file)
    # 옆의 모델이 프로젝트 밖을 가리키는 링크일 수 있다.
    model = ending in (".step", ".toml") ? inside_path(project, relpath(stem * ".toml", project.root)) : nothing
    if model === nothing
        return false
    end
    if haskey(seen, model)
        return seen[model]
    end
    seen[model] = false # 서로를 가져오는 모델에서 끝없이 돌지 않게 한다.
    text = isfile(model) ? read(model, String) : ""
    is_assembly = is_assembly_text(text)
    if isa(TOML.tryparse(text), TOML.ParserError) || !(is_assembly || is_model_text(text))
        return false
    end
    imported = imported_paths(project, text)
    append!(sources, [shown_path(project, model); imported])
    # 부품인 조립품의 STEP은 쓰지 않는다. 그 안의 부품은 imported에 이미 있다.
    is_group(path) = is_assembly && lowercase(splitext(path)[2]) == ".toml" && isfile(project_path(project, path)) &&
                     is_assembly_text(read(project_path(project, path), String))
    used = filter(path -> !is_group(path), imported)
    # 모두 본다. 하나를 찾고 멈추면 다시 만들 모델이 빠진다.
    has_old_import = any([is_old_shape!(builds, sources, seen, project, project_path(project, path)) for path in used])
    seen[model] = has_old_import || step_record(project, model)["state"] != "current"
    if seen[model]
        push!(builds, record("path" => shown_path(project, model), "operation" => is_assembly ? "assembly_build" : "model_build"))
    end
    return seen[model]
end

function old_shape_issue(params, builds)
    names = join([build["path"] for build in builds], ", ")
    calls = join(["$(build["operation"]) $(build["path"])" for build in builds], ", ")
    return CaseIssue("old_shape", "형상이 CAD 모델보다 오래되었습니다. 지금 풀면 고치기 전의 형상을 풉니다 ($(names))", [haskey(params, "geometry") ? "geometry" : "part"];
                     hint="차례로 부르십시오: $(calls).")
end
