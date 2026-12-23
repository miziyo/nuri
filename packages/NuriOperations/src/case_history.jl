# 조작이 케이스를 고칠 때마다 고치기 전의 내용을 남겨, 되돌릴 수 있게 한다.
# 자리: 프로젝트 폴더의 .nuri/history/<케이스 경로의 지문>/<차례>.json

const LONGEST_HISTORY = 200

history_folder(project::Project, full) = own_path(project, ".nuri", "history", revision_of(shown_path(project, full)))

# 되돌린 고치기를 두는 자리. 다시 하기가 읽는다.
undone_folder(project::Project, full) = joinpath(history_folder(project, full), "undone")

function history_files(project::Project, full)
    folder = history_folder(project, full)
    return isdir(folder) ? sort!(filter!(name -> occursin(r"^[0-9]{8}\.json$", name), readdir(folder))) : String[]
end

function last_history_entry(project::Project, full)
    files = history_files(project, full)
    return isempty(files) ? nothing : parse_json(read(joinpath(history_folder(project, full), files[end]), String))
end

# 새로 고치면 되돌린 것을 다시 할 수 없다. 다시 하는 중 (keeps_undone)에는 남겨 둔다.
function replace_case(project::Project, full, before, after, author, summary; keeps_undone::Bool=false)
    if !keeps_undone
        rm(undone_folder(project, full); recursive=true, force=true)
    end
    files = history_files(project, full)
    folder = history_folder(project, full)
    number = isempty(files) ? 1 : parse(Int, splitext(files[end])[1]) + 1
    entry = record("path" => shown_path(project, full), "time" => string(now(UTC)) * "Z", "author" => author, "change" => summary,
                   "before" => revision_of(before), "after" => revision_of(after), "text" => before)
    write_whole(joinpath(folder, lpad(number, 8, '0') * ".json"), json_text(entry; indent=1))
    write_whole(full, after)
    for old in files[1:max(0, length(files) + 1 - LONGEST_HISTORY)]
        rm(joinpath(folder, old))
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
    undone = undone_files(project, full)
    number = isempty(undone) ? 1 : parse(Int, splitext(undone[end])[1]) + 1
    kept = record("author" => entry["author"], "change" => entry["change"], "before" => entry["before"], "text" => current)
    write_whole(joinpath(undone_folder(project, full), lpad(number, 8, '0') * ".json"), json_text(kept; indent=1))
    write_whole(full, entry["text"])
    rm(joinpath(history_folder(project, full), history_files(project, full)[end]))
    result = changed_case_record(project, full, entry["text"])
    push!(result, "undone" => record("change" => entry["change"], "author" => entry["author"], "time" => entry["time"]))
    return result
end

function undone_files(project::Project, full)
    folder = undone_folder(project, full)
    return isdir(folder) ? sort!(filter!(endswith(".json"), readdir(folder))) : String[]
end

# 다시 할 고치기. 되돌린 뒤에 파일이 바뀌었으면 없다.
function next_redo(project::Project, full, current)
    files = undone_files(project, full)
    if isempty(files)
        return nothing
    end
    path = joinpath(undone_folder(project, full), files[end])
    entry = parse_json(read(path, String))
    return entry["before"] == revision_of(current) ? (path=path, entry=entry) : nothing
end

function case_redo(project::Project, input)
    full = case_file(project, input["path"])
    current = read_case_text(full)
    check_revision(current, input["revision"], input["path"])
    found = next_redo(project, full, current)
    if found === nothing
        throw(OperationError("nothing_to_redo", "다시 할 고치기가 없습니다"; where=input["path"]))
    end
    replace_case(project, full, current, found.entry["text"], found.entry["author"], found.entry["change"]; keeps_undone=true)
    rm(found.path)
    return changed_case_record(project, full, found.entry["text"])
end

function can_undo(project::Project, full, current)
    entry = last_history_entry(project, full)
    return entry !== nothing && entry["after"] == revision_of(current)
end

# ---- 기록 보기 ----

const LONGEST_CHANGE = 40

# 앞뒤의 같은 줄을 뺀 가운데. 바뀐 자리가 하나면 바뀐 줄만 남는다.
function changed_lines(before::AbstractString, after::AbstractString)
    old_lines, new_lines = split(before, '\n'), split(after, '\n')
    first_change = something(findfirst(((old, new),) -> old != new, collect(zip(old_lines, new_lines))), min(length(old_lines), length(new_lines)) + 1)
    same_end = 0
    while same_end < min(length(old_lines), length(new_lines)) - first_change + 1 && old_lines[end - same_end] == new_lines[end - same_end]
        same_end += 1
    end
    kept(lines) = [String(rstrip(line)) for line in lines[first_change:(end - same_end)] if !isempty(strip(line))]
    return first(kept(old_lines), LONGEST_CHANGE), first(kept(new_lines), LONGEST_CHANGE)
end

function case_history(project::Project, input)
    full = case_file(project, input["path"])
    current = read_case_text(full)
    files = history_files(project, full)
    changes = JsonRecord[]
    entries = [parse_json(read(joinpath(history_folder(project, full), name), String)) for name in last(files, get(input, "limit", 20))]
    for (position, entry) in enumerate(entries)
        # 고친 뒤의 글은 다음 기록이나 지금 파일에 있다. 다른 프로그램이 사이에 고쳤으면 모른다.
        after = position == length(entries) ? current : entries[position + 1]["text"]
        change = record("time" => entry["time"], "author" => entry["author"], "change" => entry["change"], "revision" => entry["after"])
        if revision_of(after) == entry["after"]
            removed, added = changed_lines(entry["text"], after)
            push!(change, "removed" => removed, "added" => added)
        end
        pushfirst!(changes, change)
    end
    return record("path" => shown_path(project, full), "revision" => revision_of(current), "count" => length(files), "changes" => changes,
                  "can_undo" => can_undo(project, full, current), "can_redo" => next_redo(project, full, current) !== nothing)
end
