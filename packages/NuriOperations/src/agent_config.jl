# 프로젝트 폴더에 에이전트의 설정 파일을 써서, 에이전트가 Nuri의 MCP 서버를 스스로 켜게 한다.
# 형식의 출처: Claude Code https://code.claude.com/docs/en/mcp, Codex https://developers.openai.com/codex/mcp,
# agy https://antigravity.google/docs/cli/mcp

const AGENT_CONFIG_PATHS = ("claude" => ".mcp.json", "codex" => joinpath(".codex", "config.toml"), "agy" => joinpath(".agents", "mcp_config.json"))
# Codex의 기본 한도 (시작 10 s, 조작 60 s) 가운데 시작이 짧다. Nuri를 고친 뒤 처음 켤 때는 미리 컴파일하느라 몇 분 걸린다.
const CODEX_START_LIMIT_S = 600

# Codex는 정해 둔 환경 변수만 서버에 넘긴다. Nuri가 읽는 변수는 설정 파일에 적어 준다.
const PASSED_VARIABLES = ("NURI_CAD_PYTHON", "NURI_GMSH_PATH", "NURI_OPENCOURANT_PATH", "JULIA_DEPOT_PATH")

passed_environment() = Dict{String, Any}(name => ENV[name] for name in PASSED_VARIABLES if !isempty(get(ENV, name, "")))

# juliaup의 julia는 판이 바뀌어도 자리가 같으므로, 지금 도는 실행 파일보다 먼저 쓴다.
function julia_path()
    found = Sys.which("julia")
    return found === nothing ? joinpath(Sys.BINDIR, Base.julia_exename()) : found
end

function mcp_command(folder::AbstractString)
    root = code_root()
    return julia_path(), ["--startup-file=no", "--project=$(root)", joinpath(root, "bin", "nuri.jl"), "mcp", "--project", folder]
end

"""
    connect_agents(folder; agents=["claude", "codex", "agy"]) -> Vector{String}

프로젝트 폴더에 에이전트의 MCP 설정 파일을 쓰고 그 경로를 돌려준다.
이미 있는 파일에서는 `nuri` 서버의 `command`, `args`, Nuri가 읽는 환경 변수만 바꾸고 나머지는 그대로 둔다.
Codex에는 시작을 기다리는 시간이 없을 때만 함께 적는다.
"""
function connect_agents(folder::AbstractString; agents::AbstractVector{<:AbstractString}=[agent for (agent, _) in AGENT_CONFIG_PATHS])
    project = Project(folder)
    for agent in agents
        if agent ∉ first.(AGENT_CONFIG_PATHS)
            throw(OperationError("invalid_input", "모르는 에이전트입니다: $(agent)"; hint=join(first.(AGENT_CONFIG_PATHS), ", ")))
        end
    end
    # 하나라도 읽을 수 없으면 아무 파일도 바꾸지 않는다.
    contents = [project_path(project, path) => agent_config_text(project, path) for (agent, path) in AGENT_CONFIG_PATHS if agent in agents]
    for (path, text) in contents
        write_whole(path, text)
    end
    return first.(contents)
end

function agent_config_text(project::Project, path::AbstractString)
    full = project_path(project, path)
    text = isfile(full) ? read(full, String) : ""
    command, arguments = mcp_command(project.root)
    return endswith(path, ".toml") ? codex_config_text(text, command, arguments) : json_config_text(text, command, arguments, path)
end

function json_config_text(text, command, arguments, path)
    config = isempty(strip(text)) ? Dict{String, Any}() : try
        parse_json(text)
    catch exception
        if !isa(exception, OperationError)
            rethrow()
        end
        throw(OperationError("invalid_json", "설정 파일을 읽을 수 없어 바꾸지 않았습니다: $(exception.message)"; where=path))
    end
    servers = config isa AbstractDict ? get!(config, "mcpServers", Dict{String, Any}()) : nothing
    if !isa(servers, AbstractDict) || !isa(get(servers, "nuri", Dict()), AbstractDict)
        throw(OperationError("invalid_json", "설정 파일의 꼴이 달라 바꾸지 않았습니다"; where=path))
    end
    server = get!(servers, "nuri", Dict{String, Any}())
    server["command"] = command
    server["args"] = arguments
    environment = passed_environment()
    if !isempty(environment)
        server["env"] = merge(get(server, "env", Dict{String, Any}()), environment)
    end
    return json_text(config; indent=2) * "\n"
end

function codex_config_text(text, command, arguments)
    edits = [Dict{String, Any}("set" => "mcp_servers.nuri.command", "value" => command),
             Dict{String, Any}("set" => "mcp_servers.nuri.args", "value" => arguments)]
    for (name, value) in sort!(collect(passed_environment()); by=first)
        push!(edits, Dict{String, Any}("set" => "mcp_servers.nuri.env.$(name)", "value" => value))
    end
    config = TOML.parse(text)
    # 적지 않으면 Codex는 1초만 기다리고 Nuri의 도구 없이 시작한다. 0이면 startup_timeout_sec까지 기다린다.
    if !haskey(config, "mcp_optional_startup_grace_ms")
        push!(edits, Dict{String, Any}("set" => "mcp_optional_startup_grace_ms", "value" => 0))
    end
    if !haskey(get(get(config, "mcp_servers", Dict()), "nuri", Dict()), "startup_timeout_sec")
        push!(edits, Dict{String, Any}("set" => "mcp_servers.nuri.startup_timeout_sec", "value" => CODEX_START_LIMIT_S))
    end
    return isempty(text) ? String(lstrip(edit_toml(text, edits))) : edit_toml(text, edits)
end

"""
    connect_cli(args; root=pwd()) -> Int

`nuri.jl connect [폴더] [--agents claude,codex,agy]`: 설정 파일을 쓰고 다음에 할 일을 찍는다.
"""
function connect_cli(args::AbstractVector{<:AbstractString}; root::AbstractString=pwd())
    folder = root
    agents = [agent for (agent, _) in AGENT_CONFIG_PATHS]
    rest = collect(args)
    if (position = findfirst(==("--agents"), rest)) !== nothing && position < length(rest)
        agents = String.(split(rest[position + 1], ','))
        deleteat!(rest, position:position + 1)
    end
    if length(rest) > 1 || any(startswith("--"), rest)
        println(stderr, "Usage: nuri.jl connect [folder] [--agents claude,codex,agy]")
        return 1
    elseif length(rest) == 1
        folder = rest[1]
    end
    for path in connect_agents(folder; agents)
        println("썼습니다: ", path)
    end
    println("이 폴더에서 에이전트를 새로 켜고, 물으면 폴더와 nuri 서버를 허락하십시오.")
    return 0
end

"""
    mcp_cli(args; root=pwd()) -> Int

`nuri.jl mcp [--project 폴더]`: MCP 서버로 답한다.
"""
function mcp_cli(args::AbstractVector{<:AbstractString}; root::AbstractString=pwd())
    if isempty(args)
        return serve_mcp(root)
    elseif length(args) == 2 && args[1] == "--project"
        return serve_mcp(args[2])
    end
    println(stderr, "Usage: nuri.jl mcp [--project folder]")
    return 1
end
