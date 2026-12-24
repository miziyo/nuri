# 풀이를 따로 켠 프로세스에서 돌리고, 그 상태와 결과를 실행 폴더로 주고받는다.
# 자리: 프로젝트 폴더의 runs/<실행 번호>/ (case.toml, status.json, result.json, log.txt, fields/)
# 긴 풀이가 도는 동안에도 조작은 바로 답한다. 조작을 부른 프로그램이 꺼져도 풀이는 계속 돈다.

const RUN_STATES = ("starting", "running", "done", "failed", "stopped")
# 풀이 프로세스가 살아 있다고 알리는 간격과, 소식이 없으면 죽었다고 보는 시간 (s).
const HEARTBEAT_INTERVAL_S = 1.0
const SILENT_LIMIT_S = 30.0
# 첫 실행은 패키지를 미리 컴파일하느라 오래 걸릴 수 있다.
const START_LIMIT_S = 900.0

runs_folder(project::Project) = own_path(project, "runs")

function run_folder(project::Project, run_id::AbstractString)
    if !occursin(r"^[A-Za-z0-9_-]+$", run_id) || !isfile(joinpath(runs_folder(project), run_id, "status.json")) || islink(joinpath(runs_folder(project), run_id))
        throw(OperationError("not_found", "그 실행이 없습니다"; where="run_id", hint="run_list로 실행 번호를 보십시오."))
    end
    return joinpath(runs_folder(project), run_id)
end

"""
    read_record_file(path) -> Dict 또는 nothing

다른 프로세스가 쓰는 JSON 파일을 읽는다. Windows에서 바꿔 쓰는 순간과 겹치면 잠깐 뒤에 다시 읽는다.
"""
function read_record_file(path::AbstractString)
    for attempt in 1:5
        if !isfile(path) && attempt == 5
            return nothing
        end
        try
            return parse_json(read(path, String))
        catch exception
            if !isa(exception, Union{SystemError, Base.IOError, OperationError}) || attempt == 5
                rethrow()
            end
            sleep(0.02)
        end
    end
end

"""
    solved_content(project, params) -> String

답을 바꾸는 내용의 지문: 이름과 판정 기준을 뺀 케이스와, 형상 파일의 내용. 이것이 같으면 다시 풀 필요가 없다.
"""
function solved_content(project::Project, params::AbstractDict)
    solved = deepcopy(params)
    for (group, name) in (("case", "name"), ("material", "name"), ("material", "yield_strength"), ("material", "tensile_strength"), ("material", "fatigue_group"),
                          ("material", "surface_roughness"), ("material", "fatigue_strength"), ("fluid", "name"))
        if get(solved, group, nothing) isa AbstractDict
            delete!(solved[group], name)
        end
    end
    delete!(solved, "criteria")
    shapes = [try_revision(project, file) for file in input_files(params)]
    return revision_of(join([sprint(io -> TOML.print(io, solved; sorted=true)); shapes], "\n"))
end

try_revision(project::Project, file) = try
    revision_of(read(existing_file(project, file)))
catch exception
    exception isa OperationError ? "missing" : rethrow()
end

# 케이스 파일의 지금 내용. 없거나 문법이 틀렸으면 nothing.
function current_params(project::Project, case_path)
    params = try
        TOML.tryparse(read_case_text(case_file(project, case_path)))
    catch exception
        exception isa OperationError ? nothing : rethrow()
    end
    return params isa AbstractDict ? params : nothing
end

# 이 실행이 케이스 파일의 지금 내용을 푼 것인지.
function is_current(project::Project, status, params=current_params(project, status["case"]))
    return params !== nothing && haskey(status, "solved_content") && status["solved_content"] == solved_content(project, params)
end

utc_text() = string(floor(now(UTC), Second)) * "Z"

# status.json의 몇 칸을 바꿔 다시 쓴다.
function update_status(folder::AbstractString, changes::Pair...)
    status = read_record_file(joinpath(folder, "status.json"))
    for (name, value) in changes
        status[name] = value
    end
    write_whole(joinpath(folder, "status.json"), json_text(status; indent=1))
    return status
end

function new_run_id(case_name::AbstractString)
    plain = first(replace(case_name, r"[^A-Za-z0-9_-]+" => "_"), 40)
    return "$(Dates.format(now(UTC), "yyyymmdd-HHMMSS"))-$(isempty(strip(plain, '_')) ? "case" : plain)-$(randstring('a':'z', 4))"
end

function run_start(project::Project, input)
    full = case_file(project, input["path"])
    text = read_case_text(full)
    if haskey(input, "revision")
        check_revision(text, input["revision"], input["path"])
    end
    check = check_case_text(project, text)
    if !check["ok"]
        first_error = check["errors"][1]
        throw(OperationError("check_failed", "케이스에 문제가 $(length(check["errors"]))개 있어 풀지 않았습니다. 첫 문제: $(first_error["message"])";
                             where=first_error["where"], hint="case_check로 모두 보고 고치십시오. $(first_error["hint"])"))
    end
    threads = get(input, "threads", min(4, Sys.CPU_THREADS))
    if threads < 1 || threads > Sys.CPU_THREADS
        throw(OperationError("invalid_input", "threads는 1부터 $(Sys.CPU_THREADS)까지입니다"; where="threads"))
    end
    active = [entry["run_id"] for entry in run_records(project) if entry["state"] in ("starting", "running")]
    case_name = TOML.parse(text)["case"]["name"]
    run_id = new_run_id(string(case_name))
    folder = joinpath(runs_folder(project), run_id)
    ignore_own_folder(runs_folder(project))
    mkpath(joinpath(folder, "fields"))
    write(joinpath(folder, "case.toml"), text)
    status = record("run_id" => run_id, "state" => "starting", "case" => shown_path(project, full), "case_revision" => revision_of(text), "solved_content" => solved_content(project, TOML.parse(text)),
                    "solver" => check["solver"], "threads" => threads, "created_at" => utc_text(), "message" => "")
    write_whole(joinpath(folder, "status.json"), json_text(status; indent=1))
    start_worker(project, folder, threads)
    result = record("run_id" => run_id, "state" => "starting", "folder" => shown_path(project, folder), "threads" => threads, "warnings" => check["warnings"])
    if !isempty(active)
        push!(result, "note" => "다른 풀이도 돌고 있습니다 ($(join(active, ", "))). 함께 돌면 서로 느려집니다.")
    end
    return result
end

function start_worker(project::Project, folder::AbstractString, threads::Integer)
    root = code_root()
    # 뒤의 `,1`은 풀이 중에도 멈춤 요청을 보는 스레드다.
    program = `$(Base.julia_cmd()) --startup-file=no --threads=$(threads),1 --project=$(root) $(joinpath(root, "bin", "nuri.jl")) worker $(folder)`
    log = open(joinpath(folder, "log.txt"), "w")
    try
        run(pipeline(detach(Cmd(program; dir=project.root)); stdin=devnull, stdout=log, stderr=log); wait=false)
    finally
        close(log)
    end
end

# ---- 상태 ----

silence_s(folder) = time() - mtime(isfile(joinpath(folder, "heartbeat")) ? joinpath(folder, "heartbeat") : joinpath(folder, "status.json"))

# 살아 있다는 소식이 끊긴 실행은 실패로 적는다.
function current_status(folder::AbstractString)
    status = read_record_file(joinpath(folder, "status.json"))
    limit_s = status["state"] == "starting" ? START_LIMIT_S : SILENT_LIMIT_S
    if status["state"] in ("starting", "running") && silence_s(folder) > limit_s
        # 그사이에 끝났을 수 있으므로 다시 읽는다.
        status = read_record_file(joinpath(folder, "status.json"))
        if status["state"] in ("starting", "running")
            return update_status(folder, "state" => "failed", "message" => "풀이 프로세스가 답하지 않고 꺼졌습니다. log.txt를 보십시오.", "ended_at" => utc_text())
        end
    end
    return status
end

function elapsed_s(status)
    started = get(status, "started_at", nothing)
    if started === nothing
        return 0.0
    end
    ended = get(status, "ended_at", nothing)
    last = ended === nothing ? now(UTC) : DateTime(chop(ended))
    return max(0.0, Dates.value(last - DateTime(chop(started))) / 1000)
end

function status_record(status)
    object = record((name => get(status, name, nothing) for name in ("run_id", "state", "solver", "case", "case_revision", "created_at"))...)
    push!(object, "elapsed_s" => elapsed_s(status))
    if !isempty(get(status, "message", ""))
        push!(object, "message" => status["message"])
    end
    return object
end

function log_tail(folder, line_count)
    path = joinpath(folder, "log.txt")
    if !isfile(path)
        return ""
    end
    lines = split(replace(String(read(path)), r"\e\[[0-9;?]*[A-Za-z]" => "", '\r' => '\n'), '\n'; keepempty=false)
    return join(last(lines, line_count), "\n")
end

function run_status(project::Project, input)
    folder = run_folder(project, input["run_id"])
    deadline = time() + clamp(get(input, "wait_s", 0), 0, LONGEST_WAIT_S)
    status = current_status(folder)
    while status["state"] in ("starting", "running") && time() < deadline
        sleep(WATCH_INTERVAL_S)
        status = current_status(folder)
    end
    object = status_record(status)
    push!(object, "log_tail" => log_tail(folder, get(input, "log_lines", 20)))
    if status["state"] == "done"
        push!(object, "next" => "result_read로 결과를 보십시오.")
    elseif status["state"] in ("starting", "running")
        push!(object, "next" => "wait_s를 주고 run_status를 다시 부르십시오.")
    end
    return object
end

function run_stop(project::Project, input)
    folder = run_folder(project, input["run_id"])
    status = current_status(folder)
    if status["state"] ∉ ("starting", "running")
        return status_record(status)
    end
    write(joinpath(folder, "stop"), "")
    deadline = time() + LONGEST_WAIT_S
    while status["state"] in ("starting", "running") && time() < deadline
        sleep(WATCH_INTERVAL_S)
        status = current_status(folder)
    end
    return status_record(status)
end

function run_records(project::Project)
    folder = runs_folder(project)
    names = isdir(folder) ? sort!(readdir(folder); rev=true) : String[]
    return [status_record(current_status(joinpath(folder, name))) for name in names if isfile(joinpath(folder, name, "status.json")) && !islink(joinpath(folder, name))]
end

function run_list(project::Project, input)
    records = run_records(project)
    if haskey(input, "path")
        shown = shown_path(project, case_file(project, input["path"]))
        params = current_params(project, shown)
        content = params === nothing ? nothing : solved_content(project, params)
        filter!(entry -> entry["case"] == shown, records)
        for entry in records
            status = read_record_file(joinpath(run_folder(project, entry["run_id"]), "status.json"))
            push!(entry, "is_current" => content !== nothing && get(status, "solved_content", nothing) == content)
        end
    end
    limit = get(input, "limit", 20)
    return record("count" => length(records), "runs" => first(records, limit))
end

# ---- 결과 ----

function result_read(project::Project, input)
    folder = run_folder(project, input["run_id"])
    status = current_status(folder)
    if status["state"] != "done"
        throw(OperationError("no_result", "이 실행에는 결과가 없습니다 (상태: $(status["state"])). $(get(status, "message", ""))"; where="run_id",
                             hint=status["state"] in ("starting", "running") ? "run_status의 wait_s로 끝나기를 기다리십시오." : "run_status의 log_tail을 보십시오."))
    end
    stored = read_record_file(joinpath(folder, "result.json"))
    quantities = stored["quantities"]
    if haskey(input, "names")
        known = [entry["name"] for entry in quantities]
        unknown = setdiff(input["names"], known)
        if !isempty(unknown)
            throw(OperationError("not_found", "그런 이름의 값이 없습니다: $(join(unknown, ", "))"; where="names", hint="있는 이름: $(join(known, ", "))"))
        end
        quantities = [entry for entry in quantities if entry["name"] in input["names"]]
    end
    wanted_series = get(input, "series", String[])
    series_names = [entry["name"] for entry in stored["series"]]
    unknown = setdiff(wanted_series, series_names)
    if !isempty(unknown)
        throw(OperationError("not_found", "그런 이름의 목록이 없습니다: $(join(unknown, ", "))"; where="series", hint="있는 이름: $(join(series_names, ", "))"))
    end
    object = status_record(status)
    # 지금 케이스와 답이 같으면 판정 기준은 지금 파일의 것을 쓴다 (다시 풀지 않고 기준만 바꿀 수 있게).
    params = current_params(project, status["case"])
    matches_now = is_current(project, status, params)
    judgement = judge(matches_now ? params : TOML.parsefile(joinpath(folder, "case.toml")), stored)
    push!(object, "is_current" => matches_now, "judgement" => judgement, "checks" => get(stored, "checks", Any[]), "features" => get(stored, "features", Any[]))
    push!(object, "quantities" => [ordered_quantity(entry) for entry in quantities], "warnings" => stored["warnings"], "method" => stored["method"],
          "series_names" => series_names, "files" => stored["files"])
    if !isempty(wanted_series)
        push!(object, "series" => [entry for entry in stored["series"] if entry["name"] in wanted_series])
    end
    if get(input, "decisions", true)
        push!(object, "decisions" => [ordered_decision(entry) for entry in stored["decisions"]])
    end
    if get(input, "summary", false)
        push!(object, "summary" => stored["summary"])
    end
    return object
end

ordered(entry, names) = record((name => entry[name] for name in names if haskey(entry, name))...)
ordered_quantity(entry) = ordered(entry, ("name", "value", "unit", "location_m", "note"))
ordered_decision(entry) = ordered(entry, ("name", "value", "mode", "reason", "estimate"))
