# MCP 서버와 에이전트 설정 파일 시험.

const MODERN_META = Dict("io.modelcontextprotocol/protocolVersion" => "2026-07-28", "io.modelcontextprotocol/clientCapabilities" => Dict())

mcp_line(id, method, params=Dict()) = json_text(record("jsonrpc" => "2.0", "id" => id, "method" => method, "params" => params))
modern_line(id, method, params=Dict()) = mcp_line(id, method, merge(params, Dict("_meta" => MODERN_META)))

# 글을 서버에 한꺼번에 보내고, 답을 번호로 찾게 모은다.
function mcp_answers(project, lines...)
    output = IOBuffer()
    serve_mcp(project, IOBuffer(join(lines, "\n") * "\n"), output)
    messages = parse_json.(split(String(take!(output)), '\n'; keepempty=false))
    @test all(message -> message["jsonrpc"] == "2.0", messages)
    return Dict(get(message, "id", nothing) => message for message in messages)
end

# 쓰기가 느린 출력. 쓰기 시작하면 `started`로 알린다.
struct SlowOutput <: IO
    buffer::IOBuffer
    started::Base.Event
end

function Base.unsafe_write(output::SlowOutput, bytes::Ptr{UInt8}, count::UInt)
    notify(output.started)
    sleep(0.2)
    return unsafe_write(output.buffer, bytes, count)
end
Base.write(output::SlowOutput, byte::UInt8) = write(output.buffer, byte)

@testset "MCP: 답을 쓰는 동안 입력이 닫혀도 끝까지 보낸다" begin
    mktempdir() do folder
        input, output = Base.BufferStream(), SlowOutput(IOBuffer(), Base.Event())
        println(input, mcp_line(1, "tools/call", Dict("name" => "fluid_list")))
        closing = @async (wait(output.started); close(input))
        serve_mcp(Project(folder), input, output)
        wait(closing)
        @test parse_json(String(take!(output.buffer)))["id"] == 1
    end
end

@testset "MCP: initialize로 시작하는 규격" begin
    mktempdir() do folder
        project = Project(folder)
        hello(version) = Dict("protocolVersion" => version, "capabilities" => Dict(), "clientInfo" => Dict("name" => "test", "version" => "1"))
        answers = mcp_answers(project, mcp_line(0, "initialize", hello("2025-06-18")), """{"jsonrpc":"2.0","method":"notifications/initialized"}""",
                              mcp_line("a", "tools/list"), mcp_line(2, "ping"), mcp_line(3, "initialize", hello("2099-01-01")), mcp_line(4, "resources/list"),
                              mcp_line(5, "tools/call", Dict("name" => "solver_list")))
        @test length(answers) == 6
        @test answers[0]["result"]["protocolVersion"] == "2025-06-18"
        @test haskey(answers[0]["result"]["capabilities"], "tools")
        @test occursin("run_start", answers[0]["result"]["instructions"])
        @test answers[3]["result"]["protocolVersion"] == "2025-11-25"
        @test isempty(answers[2]["result"])
        @test answers[4]["error"]["code"] == -32601
        @test !haskey(answers["a"]["result"], "resultType")
        @test parse_json(answers[5]["result"]["content"][1]["text"]) == answers[5]["result"]["structuredContent"]
    end
end

@testset "MCP: 2026-07-28 규격" begin
    mktempdir() do folder
        project = Project(folder)
        unknown = Dict("_meta" => merge(MODERN_META, Dict("io.modelcontextprotocol/protocolVersion" => "1900-01-01")))
        no_capabilities = Dict("_meta" => Dict("io.modelcontextprotocol/protocolVersion" => "2026-07-28"))
        answers = mcp_answers(project, modern_line(1, "server/discover"), modern_line(2, "tools/list"), mcp_line(3, "server/discover", unknown),
                              mcp_line(4, "tools/list", no_capabilities), modern_line(5, "tools/call", Dict("name" => "solver_list", "arguments" => Dict())),
                              mcp_line(6, "tools/call", merge(unknown, Dict("name" => "solver_list"))), mcp_line(7, "server/discover"))
        @test answers[1]["result"]["supportedVersions"] == ["2026-07-28"]
        for id in (1, 2)
            @test answers[id]["result"]["ttlMs"] isa Integer
            @test answers[id]["result"]["cacheScope"] == "private"
        end
        for id in (1, 2, 5)
            @test answers[id]["result"]["resultType"] == "complete"
            @test answers[id]["result"]["_meta"]["io.modelcontextprotocol/serverInfo"]["name"] == "nuri"
        end
        @test answers[3]["error"]["code"] == answers[6]["error"]["code"] == -32022
        @test answers[3]["error"]["data"] == Dict("supported" => ["2026-07-28"], "requested" => "1900-01-01")
        @test answers[4]["error"]["code"] == answers[7]["error"]["code"] == -32602
    end
end

@testset "MCP: 도구 목록이 조작 목록과 같다" begin
    tools = parse_json(json_text([mcp_tool(operation) for operation in available_operations()]))
    @test [tool["name"] for tool in tools] == [operation.name for operation in available_operations()]
    for (tool, operation) in zip(tools, available_operations())
        schema = tool["inputSchema"]
        @test schema["type"] == "object"
        @test Set(keys(schema["properties"])) == Set(field.name for field in operation.fields)
        @test get(schema, "required", []) == [field.name for field in operation.fields if field.required]
        @test tool["annotations"]["readOnlyHint"] == operation.read_only
        @test all(property -> property["type"] != "array" || haskey(property, "items"), values(schema["properties"]))
    end
end

@testset "MCP: 틀린 글과 조작의 오류" begin
    mktempdir() do folder
        project = Project(folder)
        broken = mcp_answers(project, "{oops")
        @test broken[nothing]["error"]["code"] == -32700
        for line in ("[]", "3", """{"jsonrpc":"2.0","id":null,"method":"ping"}""", """{"jsonrpc":"2.0","id":1.5,"method":"ping"}""")
            @test mcp_answers(project, line)[nothing]["error"]["code"] == -32600
        end
        answers = mcp_answers(project, """{"id":1,"method":"ping"}""", """{"jsonrpc":"2.0","id":2,"method":"ping","params":[1]}""",
                              mcp_line(3, "tools/call", Dict("name" => "no_such_tool")), mcp_line(4, "tools/call", Dict("name" => "case_read", "arguments" => [1])),
                              mcp_line(5, "tools/call", Dict("name" => "case_read", "arguments" => Dict("path" => "../x.toml"))),
                              mcp_line(6, "tools/call", Dict("name" => "case_read", "arguments" => Dict("file" => "x.toml"))), "", mcp_line(7, "ping"))
        @test [answers[id]["error"]["code"] for id in 1:4] == [-32600, -32602, -32602, -32602]
        @test answers[5]["result"]["isError"] && answers[6]["result"]["isError"]
        @test answers[5]["result"]["structuredContent"]["error"]["code"] == "outside_project"
        @test answers[6]["result"]["structuredContent"]["error"]["code"] == "invalid_input"
        @test haskey(answers[7], "result")
    end
end

# 진짜 프로세스로 켠다: 기다리는 조작이 다른 답을 막지 않고, 취소한 조작에는 답하지 않고, 입력을 닫으면 꺼진다.
@testset "MCP: 프로세스로 켠 서버" begin
    mktempdir() do folder
        write(joinpath(folder, "a.toml"), example_text(joinpath("heat3d", "chip_plate_defeaturing.toml")))
        # 조작이 표준 출력에 찍는 글이 섞이지 않는지, 조작이 켠 프로그램이 표준 입력을 가로채지 않는지 보려고 조작을 하나 더한다.
        script = """
            using NuriOperations
            noisy(project, input) = (println("noise"); ccall(:puts, Cint, (Cstring,), "noise from C"); Libc.flush_cstdio(); run(`\$(Base.julia_cmd()) --startup-file=no -e "read(stdin)"`); record("ok" => true))
            register_operation!(Operation("noise_make", "찍는다", InputField[], noisy; read_only=true))
            exit(mcp_cli(["--project", ARGS[1]]))
            """
        errors = joinpath(folder, "errors.txt")
        server = open(pipeline(`$(Base.julia_cmd()) --startup-file=no --threads=1 --project=$(Base.active_project()) -e $(script) $(folder)`; stderr=errors), "r+")
        send(line) = (println(server, line); flush(server))
        watch(token, wait_s) = Dict("name" => "case_watch", "arguments" => Dict("path" => "a.toml", "token" => token, "wait_s" => wait_s))
        send(mcp_line(1, "tools/call", Dict("name" => "case_watch", "arguments" => Dict("path" => "a.toml"))))
        token = parse_json(readline(server))["result"]["structuredContent"]["token"]
        send(mcp_line(2, "tools/call", watch(token, 3)))
        send(mcp_line(3, "tools/call", watch(token, 1)))
        send("""{"jsonrpc":"2.0","method":"notifications/cancelled","params":{"requestId":3}}""")
        send(mcp_line(4, "ping"))
        send(mcp_line(5, "tools/call", Dict("name" => "noise_make")))
        send(mcp_line(6, "ping"))
        order = [parse_json(readline(server))["id"] for _ in 1:4]
        @test order[1] == 4 && sort(order) == [2, 4, 5, 6]
        close(server.in)
        @test isempty(read(server, String))
        wait(server)
        @test success(server)
        @test occursin("noise", read(errors, String)) && occursin("noise from C", read(errors, String))
    end
end

@testset "에이전트 설정 파일" begin
    mktempdir() do folder
        paths = connect_agents(folder)
        @test relpath.(paths, realpath(folder)) == [".mcp.json", joinpath(".codex", "config.toml"), joinpath(".agents", "mcp_config.json")]
        claude = parse_json(read(paths[1], String))["mcpServers"]["nuri"]
        codex = TOML.parsefile(paths[2])["mcp_servers"]["nuri"]
        @test claude == parse_json(read(paths[3], String))["mcpServers"]["nuri"]
        @test claude["command"] == codex["command"] && claude["args"] == codex["args"]
        @test TOML.parsefile(paths[2])["mcp_optional_startup_grace_ms"] == 0
        @test isfile(claude["command"]) && isfile(claude["args"][3]) && claude["args"][end] == realpath(folder)
        withenv("NURI_CAD_PYTHON" => "C:\\cad\\python.exe") do
            connect_agents(folder)
            @test parse_json(read(paths[1], String))["mcpServers"]["nuri"]["env"]["NURI_CAD_PYTHON"] == "C:\\cad\\python.exe"
            @test TOML.parsefile(paths[2])["mcp_servers"]["nuri"]["env"]["NURI_CAD_PYTHON"] == "C:\\cad\\python.exe"
        end
        # 변수가 없는 곳에서 다시 불러도 전에 적은 값이 남는다. 시험을 돌리는 곳의 변수에 기대지 않는다.
        before = read.(paths, String)
        withenv(() -> connect_agents(folder), "NURI_CAD_PYTHON" => nothing)
        @test read.(paths, String) == before
    end
end

@testset "에이전트 설정 파일: 있던 내용을 지킨다" begin
    mktempdir() do folder
        mkpath(joinpath(folder, ".codex"))
        write(joinpath(folder, ".mcp.json"), """{"mcpServers": {"other": {"command": "x"}, "nuri": {"command": "old", "env": {"A": "1"}}}, "b": 2}""")
        write(joinpath(folder, ".codex", "config.toml"), "# 내 설정\nmodel = \"m\"\n\n[mcp_servers.other]\ncommand = \"x\"\n\n[mcp_servers.nuri]\ncommand = \"old\"\nstartup_timeout_sec = 30\n")
        connect_agents(folder; agents=["claude", "codex"])
        @test !isdir(joinpath(folder, ".agents"))
        config = parse_json(read(joinpath(folder, ".mcp.json"), String))
        @test config["b"] == 2 && config["mcpServers"]["other"]["command"] == "x"
        @test config["mcpServers"]["nuri"]["env"]["A"] == "1" && config["mcpServers"]["nuri"]["command"] != "old"
        text = read(joinpath(folder, ".codex", "config.toml"), String)
        codex = TOML.parse(text)
        @test codex["mcp_optional_startup_grace_ms"] == 0
        @test startswith(text, "# 내 설정\n") && codex["model"] == "m" && codex["mcp_servers"]["other"]["command"] == "x"
        @test codex["mcp_servers"]["nuri"]["startup_timeout_sec"] == 30 && codex["mcp_servers"]["nuri"]["command"] != "old"
        # 읽을 수 없는 파일이 있으면 아무것도 바꾸지 않는다.
        write(joinpath(folder, ".mcp.json"), "{ // 주석")
        @test_throws OperationError connect_agents(folder)
        @test read(joinpath(folder, ".mcp.json"), String) == "{ // 주석"
        @test !isdir(joinpath(folder, ".agents"))
        @test_throws OperationError connect_agents(folder; agents=["none"])
    end
end
