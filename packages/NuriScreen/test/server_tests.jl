# 로컬 서버: 화면의 파일, 조작 부르기, 다른 웹 페이지와 프로젝트 밖의 파일 막기.

function ask(server, text)
    client = connect(Sockets.localhost, server.port)
    write(client, text)
    answer = read(client, String)
    close(client)
    head, body = split(answer, "\r\n\r\n"; limit=2)
    return parse(Int, split(head, ' ')[2]), String(head), String(body)
end

request(server, method, path; host="127.0.0.1:$(server.port)", headers="", body="") =
    ask(server, "$(method) $(path) HTTP/1.1\r\nHost: $(host)\r\n$(headers)Content-Length: $(sizeof(body))\r\n\r\n$(body)")
post(server, name, body; headers="Content-Type: application/json\r\n") = request(server, "POST", "/api/$(name)"; headers=headers, body=body)

@testset "로컬 서버" begin
    with_project() do project, folder
        server = start_screen(project; port=0)
        try
            status, head, body = request(server, "GET", "/")
            @test status == 200 && occursin("text/html", head) && occursin("default-src 'self'", head) && occursin("app.js", body)
            @test request(server, "GET", "/panels/files.js")[1] == 200
            @test request(server, "GET", "/look/presets/%EC%96%B4%EB%91%A1%EA%B2%8C.json")[1] == 200
            @test request(server, "HEAD", "/")[3] == ""
            @test request(server, "GET", "/ui/theme.css")[3] == ""
            @testset "화면이 부르는 조작" begin
                status, _, body = post(server, "shape_mesh", "{\"path\": \"parts/lap_joint.step\"}")
                mesh = parse_json(body)["shapes"][1]
                @test status == 200
                status, head, _ = request(server, "GET", "/data/$(basename(mesh["data_file"]))")
                @test status == 200 && occursin("Content-Length: $(filesize(joinpath(folder, mesh["data_file"])))", head)
                mkpath(joinpath(folder, "runs", "a-1", "view"))
                write(joinpath(folder, "runs", "a-1", "view", "surface.bin"), "12345678")
                @test request(server, "GET", "/runs/a-1.bin")[[1, 3]] == (200, "12345678")
                @test post(server, "ui_edit", "{\"theme\": {\"accent\": \"#010203\"}}")[1] == 200
                @test occursin("#010203", request(server, "GET", "/ui/theme.css")[3])
                status, _, body = post(server, "shape_mesh", "{\"path\": \"none.step\"}")
                @test status == 404 && parse_json(body)["error"]["code"] == "not_found"
                @test post(server, "none_such", "{}")[1] == 404
                @test post(server, "ui_read", "[]")[1] == 400
                @test post(server, "ui_read", "{")[1] == 400
            end
            @testset "기다리는 조작이 다른 요청을 막지 않는다" begin
                token = parse_json(post(server, "file_watch", "{\"paths\": [\"a.step\"]}")[3])["token"]
                waiting = [@async post(server, "file_watch", "{\"paths\": [\"a.step\"], \"token\": \"$(token)\", \"wait_s\": 3}") for _ in 1:8]
                sleep(0.2)
                @test (@elapsed post(server, "ui_read", "{}")) < 2
                @test all(task -> fetch(task)[1] == 200, waiting)
            end
            @testset "막는 요청" begin
                @test request(server, "GET", "/"; host="evil.example:$(server.port)")[1] == 403
                @test post(server, "ui_read", "{}"; headers="Content-Type: application/json\r\nOrigin: http://evil.example\r\n")[1] == 403
                @test post(server, "ui_read", "{}"; headers="Content-Type: application/json\r\nOrigin: http://127.0.0.1:$(server.port)\r\n")[1] == 200
                @test post(server, "ui_read", "{}"; headers="Content-Type: text/plain\r\n")[1] == 415
                @test request(server, "GET", "/api/ui_read")[1] == 405
                @test request(server, "PUT", "/")[1] == 405
                for path in ("/../Project.toml", "/%2e%2e/Project.toml", "/..%2FProject.toml", "/data/../../parts/lap_joint.step", "/data/x.bin", "/runs/a-2.bin", "/runs/../runs/a-1.bin", "/runs/a%2F1.bin", "/look", "//etc/passwd")
                    @test request(server, "GET", path)[1] == 404
                end
                @test request(server, "GET", "/%00")[1] == 400
                @test ask(server, "hello\r\n\r\n")[1] == 400
                @test ask(server, "GET / HTTP/1.1\r\nHost: 127.0.0.1:$(server.port)\r\nContent-Length: 99999999999\r\n\r\n")[1] == 413
                @test ask(server, "GET /$("a"^40000) HTTP/1.1\r\n\r\n")[1] == 431
            end
            second = start_screen(project; port=server.port)
            @test second.port != server.port
            stop_screen(second)
        finally
            stop_screen(server)
        end
        @test_throws Base.IOError connect(Sockets.localhost, server.port)
    end
end
