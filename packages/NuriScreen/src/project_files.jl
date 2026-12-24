# 프로젝트 폴더에서 열 수 있는 파일을 찾고, 파일이 바뀔 때까지 기다린다.

const FILE_KINDS = Dict(".step" => "shape", ".stp" => "shape", ".stl" => "shape", ".toml" => "case")
const SKIPPED_FOLDERS = ("runs", "ui", "node_modules")
const MANY_FILES = 500

function file_list(project::Project, input)
    kind = get(input, "kind", "")
    search = lowercase(get(input, "search", ""))
    limit = get(input, "limit", MANY_FILES)
    found = JsonRecord[]
    total = 0
    for (folder, folders, names) in walkdir(project.root; onerror=_ -> nothing)
        filter!(name -> !startswith(name, '.') && name ∉ SKIPPED_FOLDERS, folders)
        for name in names
            path = NuriOperations.shown_path(project, joinpath(folder, name))
            file_kind = get(FILE_KINDS, lowercase(splitext(name)[2]), "")
            if isempty(file_kind) || !occursin(search, lowercase(path))
                continue
            end
            text = file_kind == "case" ? short_text(joinpath(folder, name)) : ""
            if file_kind == "case" && !occursin(r"^\s*\[case\]"m, text)
                # [case], [model], [assembly]가 모두 없으면 Project.toml 같은 다른 TOML이다.
                file_kind = NuriOperations.is_model_text(text) ? "model" : NuriOperations.is_assembly_text(text) ? "assembly" : ""
            end
            if isempty(file_kind) || (!isempty(kind) && file_kind != kind)
                continue
            end
            total += 1
            if total <= limit
                push!(found, record("path" => path, "kind" => file_kind, "has_shape" => file_kind in ("shape", "model", "assembly") || occursin(r"^\s*\[+(geometry|part)\b"m, text),
                                    "is_diagram" => file_kind == "case" && occursin(r"^\s*solver\s*=\s*[\"']system[\"']"m, text),
                                    "shape_file" => file_kind == "case" ? shape_file(text) : "",
                                    "solver" => file_kind == "case" ? case_solver(text) : "",
                                    "size_bytes" => filesize(joinpath(folder, name))))
            end
        end
    end
    return record("project" => basename(project.root), "files" => found, "total" => total)
end

# [case]의 솔버 이름. 없으면 빈 글이다.
function case_solver(text)
    found = match(r"^\s*solver\s*=\s*([\"'])(.+?)\1"m, text)
    return found === nothing ? "" : String(found.captures[2])
end

# 케이스가 쓰는 형상 파일 하나. 없으면 빈 글이다.
function shape_file(text)
    found = match(r"^\s*(?:step|stl)\s*=\s*([\"'])(.+?)\1"m, text)
    return found === nothing ? "" : String(found.captures[2])
end

short_text(path) = isfile(path) && filesize(path) < 2^20 ? file_text(path) : ""

function file_watch(project::Project, input)
    paths = [NuriOperations.project_path(project, path) for path in input["paths"]]
    deadline = time() + clamp(get(input, "wait_s", 20), 0, NuriOperations.LONGEST_WAIT_S)
    known = get(input, "token", nothing)
    marks = map(file_mark, paths)
    while known !== nothing && marks_token(marks) == known && time() < deadline
        sleep(NuriOperations.WATCH_INTERVAL_S)
        marks = map(file_mark, paths)
    end
    token = marks_token(marks)
    return record("changed" => known !== nothing && token != known, "token" => token,
                  "files" => [record("path" => path, "mark" => mark) for (path, mark) in zip(input["paths"], marks)])
end

# 큰 형상 파일을 거듭 읽지 않게, 내용 대신 크기와 고친 시각을 본다.
function file_mark(path)
    status = stat(path)
    return isfile(status) ? "$(status.size)-$(string(round(Int, 1e6 * status.mtime); base=36))" : "missing"
end

marks_token(marks) = NuriOperations.revision_of(join(marks, "\n"))
