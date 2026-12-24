# MCP (Model Context Protocol) 서버. 에이전트가 조작 목록을 도구로 부른다.
# 표준 입력과 출력으로 한 줄에 JSON 하나씩 주고받는다. 두 세대의 규격에 모두 답한다.
# - 2026-07-28: 요청마다 `_meta`에 규격의 날짜를 적는다. 처음 인사가 없다.
# - 2025-11-25와 그 앞: `initialize`로 인사하고 시작한다.
# 출처: https://modelcontextprotocol.io/specification/2026-07-28

const MCP_VERSION = "2026-07-28"
const MCP_HANDSHAKE_VERSIONS = ("2025-11-25", "2025-06-18", "2024-11-05")
const MCP_PREFIX = "io.modelcontextprotocol/"
# 도구 목록은 서버를 새로 켤 때만 바뀐다.
const MCP_CACHE_MS = 3_600_000
# 입력이 닫힌 뒤, 하던 조작의 답을 기다리는 시간 (s).
const MCP_CLOSING_WAIT_S = 2.0

const MCP_INSTRUCTIONS = """
Nuri는 형상을 만들고 구조, 열, 유동 해석을 하는 툴이다. 저장소의 코드를 읽을 필요가 없다. 단위는 모두 SI다. 경로는 프로젝트 폴더를 기준으로 쓴다. 이 서버에는 도구만 있고 resource와 prompt는 없다.
차례:
1. solver_list로 해석을 고르고, solver_describe로 케이스에 적을 키와 예제를 본다.
2. 형상 파일이 없으면 feature_describe를 보고 model_create와 model_build로 STEP을 만들고, shape_image로 눈으로 확인한다. shape_inspect로 형상의 크기와 면 번호, 면 이름을 본다. 부품이 여러 개면 assembly_describe를 보고 assembly_create와 assembly_build로 맞춘다.
3. case_create로 케이스 파일을 쓴다. 답의 check에 문제가 있으면 case_edit로 고친다.
4. run_start로 풀이를 시작하고, run_status에 wait_s = 30을 주어 끝날 때까지 되풀이해 부른다.
5. result_read로 값, 단위, 경고, 툴이 정한 설정과 이유를 읽는다. 경고는 사용자에게 꼭 알린다."""

"""
    McpServer(project, output)

MCP 서버의 상태. 조작은 저마다 따로 돌고, 답은 한 번에 한 줄씩 `output`에 쓴다.
"""
struct McpServer
    project::Project
    output::IO
    output_lock::ReentrantLock
    # 답하지 않은 조작의 요청 번호. 취소하면 빠지고, 빠진 요청에는 답하지 않는다.
    waiting::Dict{Union{String, Int}, Task}
    waiting_lock::ReentrantLock
end

McpServer(project::Project, output::IO) =
    McpServer(project, output, ReentrantLock(), Dict{Union{String, Int}, Task}(), ReentrantLock())

struct McpError <: Exception
    code::Int
    message::String
    data::Any
end

McpError(code, message) = McpError(code, message, nothing)

"""
    serve_mcp(folder) -> Int

표준 입력이 닫힐 때까지 MCP 서버로 답한다. 규격의 글이 아닌 모든 출력은 표준 오류로 보낸다.
"""
function serve_mcp(folder::AbstractString)
    input, output = stdin, stdout
    redirect_stdout(stderr)
    # 조작이 켜는 프로그램이 규격의 글을 가로채 읽지 못하게 한다. 서버가 끝날 때는 입력이 이미 닫혀 있어 되돌리지 않는다.
    redirect_stdin(devnull)
    try
        serve_mcp(Project(folder), input, output)
    finally
        redirect_stdout(output)
    end
    return 0
end

function serve_mcp(project::Project, input::IO, output::IO)
    server = McpServer(project, output)
    for line in eachline(input)
        if !isempty(strip(line))
            receive_mcp_line!(server, line)
        end
    end
    tasks = lock(() -> collect(values(server.waiting)), server.waiting_lock)
    timedwait(() -> all(istaskdone, tasks), MCP_CLOSING_WAIT_S)
    return nothing
end

function send_mcp(server::McpServer, id, body::Pair)
    # 번호를 읽지 못한 요청의 오류에는 id를 적지 않는다.
    message = id === nothing ? record("jsonrpc" => "2.0", body) : record("jsonrpc" => "2.0", "id" => id, body)
    text = json_text(message)
    lock(server.output_lock) do
        try
            println(server.output, text)
            flush(server.output)
        catch exception
            # 듣는 쪽이 먼저 꺼졌다. 입력도 곧 닫힌다.
            if !isa(exception, Base.IOError)
                rethrow()
            end
        end
    end
    return nothing
end

function mcp_error_body(exception::McpError)
    object = record("code" => exception.code, "message" => exception.message)
    if exception.data !== nothing
        push!(object, "data" => exception.data)
    end
    return "error" => object
end

function receive_mcp_line!(server::McpServer, line::AbstractString)
    id = nothing
    try
        message = parse_mcp_line(line)
        id = mcp_request_id(message)
        method = get(message, "method", nothing)
        params = something(get(message, "params", nothing), Dict{String, Any}())
        if get(message, "jsonrpc", nothing) != "2.0" || !isa(method, AbstractString)
            throw(McpError(-32600, "Invalid Request"))
        elseif !isa(params, AbstractDict)
            throw(McpError(-32602, "params must be an object"))
        elseif id === nothing
            receive_mcp_notification!(server, method, params)
        elseif method == "tools/call"
            start_mcp_call!(server, id, params)
        else
            send_mcp(server, id, "result" => mcp_result(method, params))
        end
    catch exception
        if exception isa McpError
            send_mcp(server, id, mcp_error_body(exception))
        else
            @error "MCP 요청을 처리하지 못했습니다" exception = (exception, catch_backtrace())
            send_mcp(server, id, mcp_error_body(McpError(-32603, "Internal error")))
        end
    end
    return nothing
end

function parse_mcp_line(line::AbstractString)
    message = try
        parse_json(line)
    catch exception
        if !isa(exception, OperationError)
            rethrow()
        end
        throw(McpError(-32700, "Parse error: $(exception.where)"))
    end
    if !isa(message, AbstractDict)
        throw(McpError(-32600, "Invalid Request: each line must be one JSON-RPC message"))
    end
    return message
end

# 알림 (번호가 없는 글)이면 nothing이다.
function mcp_request_id(message::AbstractDict)
    if !haskey(message, "id")
        return nothing
    end
    id = message["id"]
    if !isa(id, Union{String, Int})
        throw(McpError(-32600, "id must be a string or an integer"))
    end
    return id
end

function receive_mcp_notification!(server::McpServer, method, params)
    if method == "notifications/cancelled"
        lock(server.waiting_lock) do
            delete!(server.waiting, get(params, "requestId", nothing))
        end
    end
    return nothing
end

"""
    is_modern_request(params) -> Bool

요청이 2026-07-28 규격이면 참, `initialize`를 쓰는 규격이면 거짓이다. 모르는 날짜이면 오류를 던진다.
"""
function is_modern_request(params::AbstractDict)
    meta = get(params, "_meta", nothing)
    if !isa(meta, AbstractDict) || !haskey(meta, "$(MCP_PREFIX)protocolVersion")
        return false
    end
    version = meta["$(MCP_PREFIX)protocolVersion"]
    if version != MCP_VERSION
        throw(McpError(-32022, "Unsupported protocol version", record("supported" => [MCP_VERSION], "requested" => version)))
    elseif !isa(get(meta, "$(MCP_PREFIX)clientCapabilities", nothing), AbstractDict)
        throw(McpError(-32602, "_meta needs $(MCP_PREFIX)clientCapabilities"))
    end
    return true
end

mcp_server_info() = record("name" => "nuri", "title" => "Nuri", "version" => string(Base.pkgversion(NuriCore)))

# 새 규격의 답에만 있는 칸을 더한다.
function mcp_complete(result::JsonRecord, is_modern::Bool; can_cache::Bool=false)
    if !is_modern
        return result
    end
    push!(result, "resultType" => "complete")
    if can_cache
        push!(result, "ttlMs" => MCP_CACHE_MS)
        push!(result, "cacheScope" => "private")
    end
    return push!(result, "_meta" => record("$(MCP_PREFIX)serverInfo" => mcp_server_info()))
end

mcp_capabilities() = record("tools" => record())

function mcp_result(method::AbstractString, params::AbstractDict)
    is_modern = is_modern_request(params)
    if method == "initialize"
        asked = get(params, "protocolVersion", nothing)
        version = asked in MCP_HANDSHAKE_VERSIONS ? asked : MCP_HANDSHAKE_VERSIONS[1]
        return record("protocolVersion" => version, "capabilities" => mcp_capabilities(), "serverInfo" => mcp_server_info(),
                      "instructions" => MCP_INSTRUCTIONS)
    elseif method == "ping"
        return mcp_complete(record(), is_modern)
    elseif method == "tools/list"
        return mcp_complete(record("tools" => mcp_tool.(available_operations())), is_modern; can_cache=true)
    elseif method == "server/discover"
        if !is_modern
            throw(McpError(-32602, "_meta needs $(MCP_PREFIX)protocolVersion"))
        end
        result = record("supportedVersions" => [MCP_VERSION], "capabilities" => mcp_capabilities(), "instructions" => MCP_INSTRUCTIONS)
        return mcp_complete(result, is_modern; can_cache=true)
    end
    throw(McpError(-32601, "Method not found: $(method)"))
end

# ---- 도구 ----

"""
    mcp_tool(operation) -> JsonRecord

조작 하나를 MCP 도구의 정의로 바꾼다.
"""
function mcp_tool(operation::Operation)
    properties = JsonRecord([field.name => field_schema(field) for field in operation.fields])
    schema = record("type" => "object", "properties" => properties)
    required = [field.name for field in operation.fields if field.required]
    if !isempty(required)
        push!(schema, "required" => required)
    end
    push!(schema, "additionalProperties" => false)
    # 고치기는 되돌릴 수 있고, 모든 조작은 이 컴퓨터 안에서만 일한다.
    annotations = record("readOnlyHint" => operation.read_only, "destructiveHint" => false, "openWorldHint" => false)
    return record("name" => operation.name, "description" => operation.text, "inputSchema" => schema, "annotations" => annotations)
end

const FIELD_SCHEMA_TYPES = Dict(:string => "string", :integer => "integer", :number => "number", :boolean => "boolean",
                                :strings => "array", :object => "object", :objects => "array")

function field_schema(field::InputField)
    schema = record("type" => FIELD_SCHEMA_TYPES[field.type], "description" => field.text)
    if field.type == :strings
        push!(schema, "items" => record("type" => "string"))
    elseif field.type == :objects
        push!(schema, "items" => record("type" => "object"))
    end
    if !isempty(field.choices)
        push!(schema, "enum" => field.choices)
    end
    if field.default !== nothing
        push!(schema, "default" => field.default)
    end
    return schema
end

function start_mcp_call!(server::McpServer, id, params::AbstractDict)
    is_modern = is_modern_request(params)
    name = get(params, "name", nothing)
    input = something(get(params, "arguments", nothing), Dict{String, Any}())
    if !isa(name, AbstractString) || !haskey(OPERATIONS, name)
        throw(McpError(-32602, "Unknown tool: $(name)"))
    elseif !isa(input, AbstractDict)
        throw(McpError(-32602, "arguments must be an object"))
    end
    lock(server.waiting_lock) do
        if haskey(server.waiting, id)
            throw(McpError(-32600, "id is already in use"))
        end
        # 읽는 스레드 (interactive)와 다른 스레드에서 돌아, 긴 조작 가운데에도 취소와 다른 요청을 듣는다.
        server.waiting[id] = Threads.@spawn :default answer_mcp_call(server, id, name, input, is_modern)
    end
    return nothing
end

function answer_mcp_call(server::McpServer, id, name, input, is_modern)
    result = mcp_complete(mcp_call_result(server, name, input), is_modern)
    # 잠근 채로 보낸다. 목록에서 빠진 뒤 보내기 전에 입력이 닫히면, 서버가 이 답을 기다리지 않고 끝난다.
    lock(server.waiting_lock) do
        if pop!(server.waiting, id, nothing) !== nothing
            send_mcp(server, id, "result" => result)
        end
    end
    return nothing
end

function mcp_call_result(server::McpServer, name, input)
    try
        value = call_operation(server.project, name, input)
        content = [record("type" => "text", "text" => json_text(value)); image_contents(server.project, value)]
        return record("content" => content, "structuredContent" => value, "isError" => false)
    catch exception
        if !isa(exception, OperationError)
            @error "$(name) 조작이 뜻밖에 실패했습니다" exception = (exception, catch_backtrace())
        end
        value = record("error" => error_record(exception))
        return record("content" => [record("type" => "text", "text" => json_text(value))], "structuredContent" => value, "isError" => true)
    end
end

# 답에 image_file (PNG의 경로)이 있으면 에이전트가 바로 보게 그림도 함께 보낸다.
function image_contents(project::Project, value)
    if !isa(value, JsonRecord) || !haskey(value, "image_file")
        return JsonRecord[]
    end
    bytes = read(existing_file(project, value["image_file"]))
    return [record("type" => "image", "data" => base64encode(bytes), "mimeType" => "image/png")]
end
