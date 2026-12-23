# 케이스 파일을 만들고, 읽고, 고친다. 파일이 원본이고, 내용의 지문 (revision)으로 서로 덮어쓰는 일을 막는다.

"""
    revision_of(content) -> String

내용의 지문. 한 글자라도 바뀌면 달라진다 (SHA-256의 앞 16자리).
"""
revision_of(content) = bytes2hex(sha256(content))[1:16]

case_file(project::Project, path::AbstractString) = require_toml(path, existing_file(project, path))

function require_toml(path::AbstractString, full::AbstractString)
    if lowercase(splitext(full)[2]) != ".toml"
        throw(OperationError("invalid_path", "케이스 파일의 이름은 .toml로 끝납니다"; where=String(path)))
    end
    return full
end

function read_case_text(full::AbstractString)
    text = read(full, String)
    if !isvalid(text)
        throw(OperationError("invalid_toml", "UTF-8로 쓴 파일이 아닙니다"; where=basename(full)))
    end
    return text
end

function case_check(project::Project, input)
    return check_file_text(project, read_case_text(case_file(project, input["path"])))
end

function case_read(project::Project, input)
    full = case_file(project, input["path"])
    text = read_case_text(full)
    params = TOML.tryparse(text)
    return record("path" => shown_path(project, full), "revision" => revision_of(text), "text" => text,
                  "data" => isa(params, AbstractDict) ? params : nothing)
end

function case_create(project::Project, input)
    if haskey(input, "text") == haskey(input, "data")
        throw(OperationError("invalid_input", "text (TOML 글)와 data (객체) 가운데 하나를 적습니다"; where="text"))
    end
    full = require_toml(input["path"], project_path(project, input["path"]))
    text = haskey(input, "text") ? input["text"] : sprint(TOML.print, toml_value(input["data"], "data"))
    parsed = TOML.tryparse(text)
    if isa(parsed, TOML.ParserError)
        throw(OperationError("invalid_toml", sprint(showerror, parsed); where="text"))
    end
    return change_files(() -> write_case(project, input, full, text), project)
end

function write_case(project::Project, input, full, text)
    author = get(input, "author", "")
    if ispath(full)
        if !get(input, "overwrite", false)
            throw(OperationError("already_exists", "파일이 이미 있습니다"; where=input["path"], hint="고치려면 case_edit를, 통째로 바꾸려면 overwrite를 쓰십시오."))
        end
        before = read_case_text(full)
        replace_case(project, full, before, text, author, "파일 전체를 다시 씀")
    else
        write_whole(full, text)
    end
    return changed_case_record(project, full, text)
end

function case_edit(project::Project, input)
    full = case_file(project, input["path"])
    before = read_case_text(full)
    check_revision(before, input["revision"], input["path"])
    if isa(TOML.tryparse(before), TOML.ParserError)
        throw(OperationError("invalid_toml", "지금 파일의 문법이 틀려서 고칠 수 없습니다"; where=input["path"],
                             hint="case_check로 틀린 줄을 보고, case_create의 overwrite로 다시 쓰십시오."))
    end
    after = edit_toml(before, input["edits"])
    if after != before
        replace_case(project, full, before, after, get(input, "author", ""), edits_text(input["edits"]))
    end
    return changed_case_record(project, full, after)
end

function check_revision(text, revision, path)
    current = revision_of(text)
    if current != revision
        throw(OperationError("conflict", "읽은 뒤에 파일이 바뀌었습니다. 지금 revision은 $(current)입니다"; where=String(path),
                             hint="case_read로 다시 읽고, 그 내용에 맞춰 고치십시오."))
    end
end

function changed_case_record(project::Project, full, text)
    return record("path" => shown_path(project, full), "revision" => revision_of(text), "check" => check_file_text(project, text))
end

# 케이스, CAD 모델, 조립품 파일은 되돌리기와 기록을 함께 쓴다. 검사만 파일의 종류에 맞춘다.
function check_file_text(project::Project, text)
    if is_model_text(text)
        return check_model_text(project, text)
    elseif is_assembly_text(text)
        return check_assembly_text(project, text)
    end
    return check_case_text(project, text)
end

edits_text(edits) = join([join(["$(name) $(edit[name])" for name in ("set", "append", "remove") if haskey(edit, name)]) for edit in edits], ", ")

# ---- 바뀜 기다리기 ----

const LONGEST_WAIT_S = 40
const WATCH_INTERVAL_S = 0.25

# 케이스와 그 케이스가 읽는 형상 파일의 지문. 없는 파일의 지문은 "missing"이다.
function watched_files(project::Project, full)
    text = isfile(full) ? read(full, String) : ""
    files = Pair{String, String}[shown_path(project, full) => isfile(full) ? revision_of(text) : "missing"]
    params = TOML.tryparse(text)
    if isa(params, AbstractDict)
        for file in input_files(params)
            geometry_path = try
                project_path(project, file)
            catch exception
                exception isa OperationError ? nothing : rethrow()
            end
            if geometry_path !== nothing
                push!(files, shown_path(project, geometry_path) => isfile(geometry_path) ? revision_of(read(geometry_path)) : "missing")
            end
        end
    end
    return files
end

function case_watch(project::Project, input)
    full = require_toml(input["path"], project_path(project, input["path"]))
    deadline = time() + clamp(get(input, "wait_s", 20), 0, LONGEST_WAIT_S)
    known = get(input, "token", nothing)
    files = watched_files(project, full)
    while known !== nothing && watch_token(files) == known && time() < deadline
        sleep(WATCH_INTERVAL_S)
        files = watched_files(project, full)
    end
    token = watch_token(files)
    last_change = last_history_entry(project, full)
    author = last_change !== nothing && last_change["after"] == files[1].second ? last_change["author"] : ""
    return record("changed" => known !== nothing && token != known, "token" => token, "revision" => files[1].second, "author" => author,
                  "files" => [record("path" => path, "revision" => revision) for (path, revision) in files])
end

watch_token(files) = revision_of(join(["$(path) $(revision)" for (path, revision) in files], "\n"))
