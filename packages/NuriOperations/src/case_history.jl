# 조작이 케이스를 고칠 때마다 고치기 전의 내용을 남겨, 되돌릴 수 있게 한다.
# 자리: 프로젝트 폴더의 .nuri/history/<케이스 경로의 지문>/<차례>.json

const LONGEST_HISTORY = 200

history_folder(project::Project, full) = joinpath(project.root, ".nuri", "history", revision_of(shown_path(project, full)))

function history_files(project::Project, full)
    folder = history_folder(project, full)
    return isdir(folder) ? sort!(filter!(name -> occursin(r"^[0-9]{8}\.json$", name), readdir(folder))) : String[]
end

function last_history_entry(project::Project, full)
    files = history_files(project, full)
    return isempty(files) ? nothing : parse_json(read(joinpath(history_folder(project, full), files[end]), String))
end

function replace_case(project::Project, full, before, after, author, summary)
    files = history_files(project, full)
    folder = history_folder(project, full)
    number = isempty(files) ? 1 : parse(Int, splitext(files[end])[1]) + 1
    entry = record("path" => shown_path(project, full), "time" => string(now(UTC)) * "Z", "author" => author, "change" => summary,
                   "before" => revision_of(before), "after" => revision_of(after), "text" => before)
    ignore_own_folder(joinpath(project.root, ".nuri"))
    write_whole(joinpath(folder, lpad(number, 8, '0') * ".json"), json_text(entry; indent=1))
    write_whole(full, after)
    for old in files[1:max(0, length(files) + 1 - LONGEST_HISTORY)]
        rm(joinpath(folder, old))
    end
end

# 되돌리기 기록과 풀이 결과는 git에 넣지 않는다.
function ignore_own_folder(folder::AbstractString)
    path = joinpath(folder, ".gitignore")
    if !isfile(path)
        write_whole(path, "# Nuri가 쓰는 폴더라서 git에 넣지 않는다.\n*\n")
    end
end

function case_undo(project::Project, input)
    full = case_file(project, input["path"])
    current = read_case_text(full)
    check_revision(current, input["revision"], input["path"])
    entry = last_history_entry(project, full)
    if entry === nothing
        throw(OperationError("nothing_to_undo", "되돌릴 고치기가 없습니다"; where=input["path"]))
    elseif entry["after"] != revision_of(current)
        throw(OperationError("conflict", "마지막 고치기 뒤에 다른 프로그램이 파일을 바꿔서 되돌릴 수 없습니다"; where=input["path"]))
    end
    write_whole(full, entry["text"])
    rm(joinpath(history_folder(project, full), history_files(project, full)[end]))
    result = changed_case_record(project, full, entry["text"])
    push!(result, "undone" => record("change" => entry["change"], "author" => entry["author"], "time" => entry["time"]))
    return result
end
