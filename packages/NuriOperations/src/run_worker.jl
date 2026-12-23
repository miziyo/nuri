# 따로 켠 풀이 프로세스가 하는 일: 케이스 사본을 풀고 결과를 실행 폴더에 쓴다.

"""
    run_worker(folder) -> Int

실행 폴더의 `case.toml`을 풀어 `result.json`과 `status.json`을 쓴다. 현재 폴더는 프로젝트 폴더여야 한다 (형상 파일의 경로가 그 기준이다).
풀이 중에 `stop` 파일이 생기면 프로세스를 끝낸다. 성공이면 0, 실패면 1을 돌려준다.
"""
function run_worker(folder::AbstractString)
    update_status(folder, "state" => "running", "pid" => getpid(), "started_at" => utc_text())
    is_finished = Threads.Atomic{Bool}(false)
    watcher = Threads.@spawn :interactive watch_stop_request(folder, is_finished)
    try
        # 처음 작업은 interactive 스레드에서 돈다. 풀이를 다른 스레드로 보내야 멈춤 요청을 볼 수 있다.
        fetch(Threads.@spawn :default solve_run(folder))
        Threads.atomic_xchg!(is_finished, true)
        wait(watcher)
        update_status(folder, "state" => "done", "ended_at" => utc_text())
        return 0
    catch failure
        exception = failure isa TaskFailedException ? failure.task.exception : failure
        Threads.atomic_xchg!(is_finished, true)
        wait(watcher)
        showerror(stderr, failure)
        println(stderr)
        update_status(folder, "state" => "failed", "message" => first(sprint(showerror, exception), 2000), "ended_at" => utc_text())
        return 1
    end
end

# 살아 있다고 알리고, 멈춤 요청이 있으면 풀이를 기다리지 않고 바로 끝낸다.
function watch_stop_request(folder, is_finished)
    while !is_finished[]
        touch(joinpath(folder, "heartbeat"))
        if isfile(joinpath(folder, "stop"))
            update_status(folder, "state" => "stopped", "message" => "요청을 받아 멈췄습니다", "ended_at" => utc_text())
            ccall(:_exit, Cvoid, (Cint,), 0)
        end
        sleep(HEARTBEAT_INTERVAL_S)
    end
end

function solve_run(folder::AbstractString)
    case = NuriCore.load_case(joinpath(folder, "case.toml"))
    fields = joinpath(abspath(folder), "fields")
    redirect_output!(case.params, fields)
    println("Case: ", case.name, " (", case.solver, ")")
    flush(stdout)
    result = NuriCore.run_case(case)
    object = result_record(case, result)
    println(object["summary"])
    flush(stdout)
    push!(object, "method" => record("name" => "default", "solver" => case.solver, "nuri_version" => string(pkgversion(NuriCore))),
          "files" => ["fields/$(name)" for name in sort!(readdir(fields))])
    try
        write_result_view(folder, case, result, object)
    catch exception
        # 숫자는 나왔으므로 그림이 없어도 풀이는 성공이다.
        println("화면에 그릴 값을 쓰지 못했습니다: ", sprint(showerror, exception))
    end
    write_whole(joinpath(folder, "result.json"), json_text(object; indent=1))
end

# `[output]`과 `[export]` 표가 적은 결과 파일을 실행 폴더로 옮긴다 (실행마다 따로 남고, 프로젝트의 다른 파일을 덮어쓰지 않는다).
function redirect_output!(params, fields::AbstractString)
    for (name, value) in params
        if name in ("output", "export") && value isa AbstractDict
            for (kind, path) in value
                if path isa AbstractString
                    value[kind] = joinpath(fields, basename(replace(path, '\\' => '/')))
                end
            end
        elseif value isa AbstractDict
            redirect_output!(value, fields)
        elseif value isa AbstractVector
            foreach(item -> item isa AbstractDict ? redirect_output!(item, fields) : nothing, value)
        end
    end
end
