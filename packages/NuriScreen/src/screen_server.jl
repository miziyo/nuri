# 화면을 여는 로컬 서버. 화면의 파일을 보내고, 등록된 조작을 `POST /api/<조작>`으로 부른다.
# 127.0.0.1에만 연다. 다른 웹 페이지가 부르지 못하게 Host와 Origin을 본다.

const CONTENT_TYPES = Dict(".html" => "text/html; charset=utf-8", ".js" => "text/javascript; charset=utf-8", ".css" => "text/css; charset=utf-8",
                           ".json" => "application/json; charset=utf-8", ".svg" => "image/svg+xml", ".bin" => "application/octet-stream")

"""
    ScreenServer

돌고 있는 화면 서버. `start_screen`이 만들고 `stop_screen`이 끈다.
"""
struct ScreenServer
    project::Project
    port::Int
    listener::Sockets.TCPServer
    changes::ReentrantLock # 파일을 바꾸는 조작은 하나씩 한다.
end

"""
    screen_url(server) -> String

브라우저에 넣을 주소.
"""
screen_url(server::ScreenServer) = "http://127.0.0.1:$(server.port)/"

"""
    start_screen(project; port=8610) -> ScreenServer

서버를 켜고 바로 돌아온다. 포트를 다른 프로그램이 쓰고 있으면 그다음 빈 포트를 쓴다. `port=0`이면 아무 빈 포트나 쓴다.
"""
function start_screen(project::Project; port::Integer=8610)
    chosen, listener = port == 0 ? listenany(Sockets.localhost, 20000) : listenany(Sockets.localhost, port)
    server = ScreenServer(project, chosen, listener, ReentrantLock())
    Threads.@spawn :interactive accept_requests(server)
    return server
end

"""
    stop_screen(server)

서버를 끈다.
"""
stop_screen(server::ScreenServer) = close(server.listener)

function accept_requests(server::ScreenServer)
    while isopen(server.listener)
        client = try
            accept(server.listener)
        catch exception
            isopen(server.listener) ? rethrow() : return
        end
        Threads.@spawn :interactive answer_client(server, client)
    end
end

function answer_client(server::ScreenServer, client)
    try
        request = try
            read_request(client)
        catch exception
            if !isa(exception, HttpProblem)
                rethrow()
            end
            write_response(client, exception.status, "text/plain; charset=utf-8", exception.message)
            return
        end
        if request !== nothing
            status, type, body = answer(server, request)
            write_response(client, status, type, body; send_body=request.method != "HEAD")
        end
    catch exception
        # 사용자가 창을 닫으면 연결이 끊긴다. 오류가 아니다.
        if !isa(exception, Union{Base.IOError, EOFError})
            @error "화면 서버가 요청에 답하지 못했습니다" exception=(exception, catch_backtrace())
        end
    finally
        close(client)
    end
end

"""
    answer(server, request) -> (status, type, body)

요청 하나의 답을 만든다.
"""
function answer(server::ScreenServer, request::HttpRequest)
    own_hosts = ("127.0.0.1:$(server.port)", "localhost:$(server.port)")
    origin = get(request.headers, "origin", "")
    if get(request.headers, "host", "") ∉ own_hosts || !(isempty(origin) || origin in ("http://$(host)" for host in own_hosts))
        return plain(403, "이 주소에서는 쓸 수 없습니다")
    elseif startswith(request.path, "/api/")
        return answer_operation(server, request)
    elseif request.method ∉ ("GET", "HEAD")
        return plain(405, "GET만 받습니다")
    elseif request.path == "/ui/theme.css"
        return 200, CONTENT_TYPES[".css"], read_look(server.project).theme
    elseif startswith(request.path, "/data/")
        name = request.path[7:end]
        path = joinpath(mesh_folder(server.project), name)
        return occursin(r"^[0-9a-f]{16}\.bin$", name) && isfile(path) ? (200, CONTENT_TYPES[".bin"], read(path)) : plain(404, "없는 파일입니다")
    elseif startswith(request.path, "/runs/")
        # 실행 하나의 표면 값: /runs/<실행 번호>.bin
        run_id = replace(request.path[7:end], r"\.bin$" => "")
        path = occursin(r"^[A-Za-z0-9_-]+$", run_id) ? NuriOperations.project_path(server.project, "runs/$(run_id)/view/surface.bin") : ""
        return isfile(path) ? (200, CONTENT_TYPES[".bin"], read(path)) : plain(404, "없는 파일입니다")
    end
    return answer_web_file(request.path == "/" ? "/index.html" : request.path)
end

plain(status, text) = (status, "text/plain; charset=utf-8", text)

function answer_web_file(path)
    root = realpath(web_folder())
    full = normpath(joinpath(root, lstrip(path, '/')))
    if !startswith(full, joinpath(root, "")) || !isfile(full) || !haskey(CONTENT_TYPES, splitext(full)[2])
        return plain(404, "없는 파일입니다")
    end
    return 200, CONTENT_TYPES[splitext(full)[2]], read(full)
end

function answer_operation(server::ScreenServer, request::HttpRequest)
    if request.method != "POST"
        return plain(405, "POST만 받습니다")
    elseif !startswith(get(request.headers, "content-type", ""), "application/json")
        # 다른 웹 페이지의 단순 요청 (form)은 이 종류를 쓰지 못한다.
        return plain(415, "Content-Type은 application/json입니다")
    end
    status, value = try
        200, run_operation(server, request.path[6:end], NuriOperations.parse_json(String(copy(request.body))))
    catch exception
        cause = exception isa TaskFailedException ? exception.task.exception : exception
        if !isa(cause, OperationError)
            @error "조작이 실패했습니다" exception=(cause, catch_backtrace())
        end
        problem_status(cause), record("error" => NuriOperations.error_record(cause))
    end
    return status, CONTENT_TYPES[".json"], NuriOperations.json_text(value)
end

problem_status(exception) = 500
problem_status(exception::OperationError) = exception.code == "conflict" ? 409 : exception.code in ("not_found", "unknown_operation") ? 404 : 400

function run_operation(server::ScreenServer, name, input)
    if !isa(input, AbstractDict)
        throw(OperationError("invalid_input", "JSON 객체가 필요합니다"))
    end
    call() = NuriOperations.call_operation(server.project, name, input)
    # 오래 걸리는 계산은 따로 돌려, 그동안에도 다른 요청에 답한다.
    return fetch(Threads.@spawn :default NuriOperations.find_operation(name).read_only ? call() : lock(call, server.changes))
end
