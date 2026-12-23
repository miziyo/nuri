# TOML 글을 문장 (표 머리말, 키 = 값)으로 나누고, 문장마다 줄 번호와 키 경로를 붙인다.
# Julia의 TOML 쓰기는 주석과 순서를 잃는다. 문장의 자리를 알면 고칠 줄만 바꿀 수 있다.

"케이스 안의 자리: 키 이름과 목록 번호 (1부터). 예: `[\"load\", 2, \"pressure\"]`"
const CasePath = Vector{Union{String, Int}}

"""
    TomlStatement(kind, path, first_line, last_line)

`kind`는 `:header` (`[표]`, `[[표]]`) 또는 `:value` (`키 = 값`)이다. 여러 줄 값이면 `last_line`이 뒤에 있다.
"""
struct TomlStatement
    kind::Symbol
    path::CasePath
    first_line::Int
    last_line::Int
end

const TOML_KEY = raw"""(?:[A-Za-z0-9_-]+|"(?:[^"\\]|\\.)*"|'[^']*')"""
const TOML_VALUE_START = Regex("^\\s*(" * TOML_KEY * "(?:\\s*\\.\\s*" * TOML_KEY * ")*)\\s*=")
const TOML_HEADER = Regex("^\\s*(\\[\\[?)\\s*(" * TOML_KEY * "(?:\\s*\\.\\s*" * TOML_KEY * ")*)\\s*\\]")

function split_toml_key(text::AbstractString)
    names = String[]
    for found in eachmatch(Regex(TOML_KEY), text)
        name = found.match
        if startswith(name, '"')
            push!(names, TOML.parse("x = " * name)["x"])
        else
            push!(names, startswith(name, '\'') ? name[2:prevind(name, lastindex(name))] : name)
        end
    end
    return names
end

"""
    toml_statements(lines) -> Vector{TomlStatement}

올바른 TOML의 줄 목록을 문장으로 나눈다. 빈 줄과 주석은 문장이 아니다.
"""
function toml_statements(lines::AbstractVector{<:AbstractString})
    statements = TomlStatement[]
    # 배열 표마다 지금까지 나온 원소의 수. 키는 번호까지 붙인 경로다.
    array_counts = Dict{CasePath, Int}()
    current = CasePath()
    line = 1
    while line <= length(lines)
        header = match(TOML_HEADER, lines[line])
        value = header === nothing ? match(TOML_VALUE_START, lines[line]) : nothing
        if header !== nothing
            names = split_toml_key(header.captures[2])
            current = header_path(names, header.captures[1] == "[[", array_counts)
            push!(statements, TomlStatement(:header, current, line, line))
        elseif value !== nothing
            last_line = value_end(lines, line)
            path = CasePath([current; split_toml_key(value.captures[1])])
            push!(statements, TomlStatement(:value, path, line, last_line))
            line = last_line
        end
        line += 1
    end
    return statements
end

# 머리말의 이름에 배열 표의 번호를 붙인다: 두 번째 [[part]] 뒤의 [part.mesh]는 part[2].mesh다.
function header_path(names, is_array::Bool, array_counts)
    path = CasePath()
    for (position, name) in enumerate(names)
        push!(path, name)
        if position == length(names) && is_array
            array_counts[copy(path)] = get(array_counts, path, 0) + 1
        end
        if haskey(array_counts, path)
            push!(path, array_counts[copy(path)])
        end
    end
    return path
end

# 값이 끝나는 줄: 처음 줄부터 이어 붙여 처음으로 올바른 TOML이 되는 줄.
function value_end(lines, first_line::Int)
    for last_line in first_line:length(lines)
        if isa(TOML.tryparse(join(lines[first_line:last_line], "\n")), AbstractDict)
            return last_line
        end
    end
    return first_line
end

"""
    path_text(path) -> String
    parse_path(text) -> CasePath

자리를 `load[2].pressure`처럼 쓰고 읽는다. 목록 번호는 1부터다.
"""
function path_text(path::CasePath)
    io = IOBuffer()
    for part in path
        if part isa Int
            print(io, '[', part, ']')
        else
            print(io, position(io) > 0 ? "." : "", occursin(r"^[A-Za-z0-9_-]+$", part) ? part : repr(part))
        end
    end
    return String(take!(io))
end

# 자리에서는 한글처럼 ASCII가 아닌 이름도 따옴표 없이 쓸 수 있다.
const PATH_PART = r"""^\.?((?:[^\s."'\[\]=#]+|"(?:[^"\\]|\\.)*"|'[^']*'))|^\[([0-9]+)\]"""

function parse_path(text::AbstractString)
    path = CasePath()
    rest = strip(text)
    while !isempty(rest)
        found = match(PATH_PART, rest)
        if found === nothing || (isempty(path) && (startswith(rest, '.') || startswith(rest, '[')))
            throw(OperationError("invalid_path", "키의 경로를 읽을 수 없습니다"; where=String(text), hint="예: mesh.element_size, load[2].pressure (번호는 1부터)"))
        end
        push!(path, found.captures[1] === nothing ? parse(Int, found.captures[2]) : path_name(found.captures[1]))
        rest = SubString(rest, ncodeunits(found.match) + 1)
    end
    if isempty(path)
        throw(OperationError("invalid_path", "키의 경로가 비었습니다"; hint="예: mesh.element_size"))
    end
    return path
end

path_name(text) = startswith(text, r"[\"']") ? only(split_toml_key(text)) : String(text)

starts_with_path(path::CasePath, prefix::CasePath) = length(path) >= length(prefix) && path[1:length(prefix)] == prefix

"""
    toml_line_of(statements, path) -> Int 또는 nothing

그 자리를 적은 줄. 없으면 그 자리를 품은 가장 가까운 표나 값의 줄이고, 그것도 없으면 `nothing`이다.
"""
function toml_line_of(statements::Vector{TomlStatement}, path::CasePath)
    for depth in length(path):-1:1
        found = findfirst(statement -> starts_with_path(statement.path, path[1:depth]), statements)
        if found !== nothing
            return statements[found].first_line
        end
    end
    return nothing
end
