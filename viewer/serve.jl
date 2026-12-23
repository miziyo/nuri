# 결과 뷰어를 PC에서 여는 작은 정적 파일 서버다. 표준 라이브러리 Sockets만 쓴다.
# 실행: julia viewer/serve.jl [포트] (저장소 루트에서). 브라우저로 http://127.0.0.1:8000/viewer/ 를 연다.
# 브라우저는 file:// 로 연 페이지에서 CSV를 읽지 못하므로 이 서버가 필요하다.
# 127.0.0.1에만 열고, 저장소 폴더 밖의 파일은 주지 않는다. 끄려면 Ctrl+C.

using Sockets

const REPOSITORY_ROOT = rstrip(normpath(joinpath(@__DIR__, "..")), ['/', '\\'])

const CONTENT_TYPES = Dict(
    ".html" => "text/html; charset=utf-8",
    ".js" => "text/javascript; charset=utf-8",
    ".css" => "text/css; charset=utf-8",
    ".json" => "application/json; charset=utf-8",
    ".csv" => "text/csv; charset=utf-8",
    ".txt" => "text/plain; charset=utf-8",
    ".png" => "image/png",
    ".svg" => "image/svg+xml",
)

"""
    resolve_request_path(target)

요청 경로를 저장소 안의 파일 경로로 바꾼다. 저장소 밖이면 nothing을 돌려준다.
"/"와 "/viewer"는 "/viewer/index.html"로 보낸다.
"""
function resolve_request_path(target)
    path = split(target, '?'; limit=2)[1]
    path = replace(path, "%20" => " ")
    if path == "/" || path == "/viewer"
        path = "/viewer/index.html"
    elseif endswith(path, "/")
        path = path * "index.html"
    end
    full = normpath(joinpath(REPOSITORY_ROOT, lstrip(path, '/')))
    if !startswith(full, joinpath(REPOSITORY_ROOT, ""))
        return nothing
    end
    return full
end

function respond(client, status, content_type, body)
    header = "HTTP/1.1 $status\r\nContent-Type: $content_type\r\nContent-Length: $(sizeof(body))\r\n" *
        "Cache-Control: no-cache\r\nConnection: close\r\n\r\n"
    write(client, header)
    write(client, body)
    return nothing
end

"""
    handle_client(client)

요청 한 개를 읽고 파일을 보낸다. GET만 받는다.
"""
function handle_client(client)
    try
        request_line = readline(client)
        # 머리줄의 나머지를 빈 줄까지 읽어 버린다.
        while true
            line = readline(client)
            if isempty(line)
                break
            end
        end
        parts = split(request_line)
        if length(parts) < 2 || parts[1] != "GET"
            respond(client, "405 Method Not Allowed", "text/plain", "GET only")
            return nothing
        end
        if parts[2] == "/"
            write(client, "HTTP/1.1 302 Found\r\nLocation: /viewer/\r\nContent-Length: 0\r\nConnection: close\r\n\r\n")
            return nothing
        end
        full = resolve_request_path(parts[2])
        if full === nothing || !isfile(full)
            respond(client, "404 Not Found", "text/plain", "not found")
            return nothing
        end
        extension = lowercase(splitext(full)[2])
        content_type = get(CONTENT_TYPES, extension, "application/octet-stream")
        respond(client, "200 OK", content_type, read(full))
    catch error
        disconnected = error isa Base.IOError || error isa EOFError
        if !disconnected
            @warn "요청 처리 실패" exception = error
        end
    finally
        close(client)
    end
    return nothing
end

"""
    serve_viewer(port=8000)

127.0.0.1:port에서 저장소 폴더를 보낸다. 요청마다 작업 (Task)을 하나 띄운다.
"""
function serve_viewer(port=8000)
    server = listen(Sockets.localhost, port)
    println("Nuri 결과 뷰어: http://127.0.0.1:$port/viewer/  (끄려면 Ctrl+C)")
    while true
        client = accept(server)
        @async handle_client(client)
    end
end

if abspath(PROGRAM_FILE) == @__FILE__
    port = isempty(ARGS) ? 8000 : parse(Int, ARGS[1])
    serve_viewer(port)
end
