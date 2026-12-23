# JSON을 읽고 쓴다. Julia 표준 라이브러리에는 JSON이 없다.

"""
    JsonRecord(entries)

키의 순서를 지키는 JSON 객체. `record("a" => 1, "b" => 2)`로 만든다. `r["a"]`, `haskey`, `get`을 쓸 수 있다.
"""
struct JsonRecord
    entries::Vector{Pair{String, Any}}
end

"""
    record(pairs...) -> JsonRecord

적은 순서대로 키를 담은 `JsonRecord`를 만든다.
"""
record(pairs::Pair...) = JsonRecord(Pair{String, Any}[String(key) => value for (key, value) in pairs])

Base.haskey(object::JsonRecord, key::AbstractString) = any(entry -> entry.first == key, object.entries)
Base.keys(object::JsonRecord) = [entry.first for entry in object.entries]
Base.push!(object::JsonRecord, entry::Pair) = (push!(object.entries, String(entry.first) => entry.second); object)

function Base.get(object::JsonRecord, key::AbstractString, default)
    position = findfirst(entry -> entry.first == key, object.entries)
    return position === nothing ? default : object.entries[position].second
end

function Base.getindex(object::JsonRecord, key::AbstractString)
    if !haskey(object, key)
        throw(KeyError(key))
    end
    return get(object, key, nothing)
end

"""
    json_text(value; indent=0) -> String

값을 JSON 글로 바꾼다. `indent`가 0이면 한 줄로 쓴다. JSON에는 무한대와 NaN이 없으므로 `null`로 쓴다.
"""
function json_text(value; indent::Integer=0)
    io = IOBuffer()
    write_json(io, value, Int(indent), 0)
    return String(take!(io))
end

write_json(io::IO, ::Union{Nothing, Missing}, indent::Int, depth::Int) = print(io, "null")
write_json(io::IO, value::Bool, indent::Int, depth::Int) = print(io, value ? "true" : "false")
write_json(io::IO, value::Integer, indent::Int, depth::Int) = print(io, string(value))
write_json(io::IO, value::Real, indent::Int, depth::Int) = print(io, isfinite(value) ? string(Float64(value)) : "null")
write_json(io::IO, value::Symbol, indent::Int, depth::Int) = write_json(io, String(value), indent, depth)
write_json(io::IO, value::Dates.TimeType, indent::Int, depth::Int) = write_json(io, string(value), indent, depth)
write_json(io::IO, value::JsonRecord, indent::Int, depth::Int) = write_json_object(io, value.entries, indent, depth)
write_json(io::IO, value::Union{AbstractVector, Tuple, AbstractSet}, indent::Int, depth::Int) =
    write_json_list(io, collect(value), indent, depth)

function write_json(io::IO, value::AbstractDict, indent::Int, depth::Int)
    names = sort!(collect(keys(value)); by=string)
    write_json_object(io, [string(name) => value[name] for name in names], indent, depth)
end

function write_json(io::IO, value::AbstractMatrix, indent::Int, depth::Int)
    write_json_list(io, [collect(row) for row in eachrow(value)], indent, depth)
end

function write_json(io::IO, value::AbstractString, indent::Int, depth::Int)
    print(io, '"')
    for character in value
        if character == '"'
            print(io, "\\\"")
        elseif character == '\\'
            print(io, "\\\\")
        elseif character == '\n'
            print(io, "\\n")
        elseif character == '\r'
            print(io, "\\r")
        elseif character == '\t'
            print(io, "\\t")
        elseif !isvalid(character)
            print(io, '\ufffd')
        elseif character < ' '
            print(io, "\\u", string(UInt32(character); base=16, pad=4))
        else
            print(io, character)
        end
    end
    print(io, '"')
end

# 그 밖의 값은 Julia가 보여 주는 글로 쓴다.
write_json(io::IO, value, indent::Int, depth::Int) = write_json(io, string(value), indent, depth)

new_json_line(io::IO, indent::Int, depth::Int) = indent > 0 ? print(io, '\n', ' '^(indent * depth)) : nothing

function write_json_object(io::IO, entries, indent::Int, depth::Int)
    print(io, '{')
    for (position, (name, value)) in enumerate(entries)
        if position > 1
            print(io, indent > 0 ? "," : ", ")
        end
        new_json_line(io, indent, depth + 1)
        write_json(io, String(name), indent, depth + 1)
        print(io, ": ")
        write_json(io, value, indent, depth + 1)
    end
    if !isempty(entries)
        new_json_line(io, indent, depth)
    end
    print(io, '}')
end

is_json_leaf(value) = value isa Union{Nothing, Missing, Real, AbstractString, Symbol}

# 숫자나 글만 든 목록은 한 줄에 쓴다 (좌표가 세 줄이 되지 않게).
function write_json_list(io::IO, items::AbstractVector, indent::Int, depth::Int)
    line_indent = all(is_json_leaf, items) ? 0 : indent
    print(io, '[')
    for (position, item) in enumerate(items)
        if position > 1
            print(io, line_indent > 0 ? "," : ", ")
        end
        new_json_line(io, line_indent, depth + 1)
        write_json(io, item, line_indent, depth + 1)
    end
    if !isempty(items)
        new_json_line(io, line_indent, depth)
    end
    print(io, ']')
end

# ---- 읽기 ----

mutable struct JsonReader
    text::String
    position::Int
    depth::Int
end

const LARGEST_JSON_DEPTH = 200

json_error(reader::JsonReader, message) =
    throw(OperationError("invalid_json", "JSON이 틀렸습니다: $(message)"; where="글자 위치 $(reader.position)"))

"""
    parse_json(text) -> value

JSON 글을 읽는다. 객체는 `Dict{String, Any}`, 목록은 `Vector{Any}`, `null`은 `nothing`이다.
소수점과 지수가 없는 수는 정수로 읽는다. 틀린 글이면 `OperationError("invalid_json", …)`을 던진다.
"""
function parse_json(text::AbstractString)
    reader = JsonReader(String(text), 1, 0)
    if !isvalid(reader.text)
        json_error(reader, "UTF-8이 아닙니다")
    end
    skip_json_space!(reader)
    value = read_json_value!(reader)
    skip_json_space!(reader)
    if reader.position <= ncodeunits(reader.text)
        json_error(reader, "값 뒤에 글자가 남았습니다")
    end
    return value
end

next_json_byte(reader::JsonReader) =
    reader.position <= ncodeunits(reader.text) ? codeunit(reader.text, reader.position) : 0x00

function skip_json_space!(reader::JsonReader)
    while reader.position <= ncodeunits(reader.text) && next_json_byte(reader) in (0x20, 0x09, 0x0a, 0x0d)
        reader.position += 1
    end
end

function read_json_value!(reader::JsonReader)
    byte = next_json_byte(reader)
    if byte == UInt8('{')
        return read_json_object!(reader)
    elseif byte == UInt8('[')
        return read_json_list!(reader)
    elseif byte == UInt8('"')
        return read_json_string!(reader)
    elseif byte == UInt8('-') || UInt8('0') <= byte <= UInt8('9')
        return read_json_number!(reader)
    end
    for (word, value) in (("true", true), ("false", false), ("null", nothing))
        if startswith(SubString(reader.text, reader.position), word)
            reader.position += ncodeunits(word)
            return value
        end
    end
    json_error(reader, "값이 있어야 할 자리입니다")
end

# \G: 지금 자리에서 시작하는 글만 찾는다.
function read_json_number!(reader::JsonReader)
    found = match(r"\G-?(?:0|[1-9][0-9]*)(\.[0-9]+)?([eE][+-]?[0-9]+)?", reader.text, reader.position)
    if found === nothing
        json_error(reader, "수를 읽을 수 없습니다")
    end
    reader.position += ncodeunits(found.match)
    if found.captures[1] === nothing && found.captures[2] === nothing
        value = tryparse(Int, found.match)
        if value !== nothing
            return value
        end
    end
    return parse(Float64, found.match)
end

function read_json_string!(reader::JsonReader)
    io = IOBuffer()
    reader.position += 1
    while true
        byte = next_json_byte(reader)
        if reader.position > ncodeunits(reader.text)
            json_error(reader, "글이 끝나지 않았습니다")
        elseif byte == UInt8('"')
            reader.position += 1
            return String(take!(io))
        elseif byte == UInt8('\\')
            reader.position += 1
            print(io, read_json_escape!(reader))
        elseif byte < 0x20
            json_error(reader, "글 안에 제어 문자가 있습니다")
        else
            write(io, byte)
            reader.position += 1
        end
    end
end

const JSON_ESCAPES = Dict(UInt8('"') => '"', UInt8('\\') => '\\', UInt8('/') => '/', UInt8('b') => '\b',
                          UInt8('f') => '\f', UInt8('n') => '\n', UInt8('r') => '\r', UInt8('t') => '\t')

function read_json_escape!(reader::JsonReader)
    byte = next_json_byte(reader)
    if haskey(JSON_ESCAPES, byte)
        reader.position += 1
        return JSON_ESCAPES[byte]
    elseif byte != UInt8('u')
        json_error(reader, "모르는 \\ 표기입니다")
    end
    reader.position += 1
    code = read_json_hex!(reader)
    # U+FFFF보다 큰 글자는 두 조각 (surrogate pair)으로 온다.
    if 0xd800 <= code <= 0xdbff
        if !startswith(SubString(reader.text, reader.position), "\\u")
            json_error(reader, "짝이 없는 \\u 조각입니다")
        end
        reader.position += 2
        low = read_json_hex!(reader)
        if low < 0xdc00 || low > 0xdfff
            json_error(reader, "짝이 틀린 \\u 조각입니다")
        end
        code = 0x10000 + ((code - 0xd800) << 10) + (low - 0xdc00)
    elseif 0xdc00 <= code <= 0xdfff
        json_error(reader, "짝이 없는 \\u 조각입니다")
    end
    return Char(code)
end

function read_json_hex!(reader::JsonReader)
    found = match(r"\G[0-9a-fA-F]{4}", reader.text, reader.position)
    if found === nothing
        json_error(reader, "\\u 뒤에는 16진수 네 자리가 옵니다")
    end
    reader.position += 4
    return parse(UInt32, found.match; base=16)
end

function enter_json!(reader::JsonReader)
    reader.position += 1
    reader.depth += 1
    if reader.depth > LARGEST_JSON_DEPTH
        json_error(reader, "너무 깊습니다")
    end
    skip_json_space!(reader)
end

function read_json_list!(reader::JsonReader)
    items = Any[]
    enter_json!(reader)
    while next_json_byte(reader) != UInt8(']')
        if !isempty(items)
            expect_json!(reader, ',')
        end
        push!(items, read_json_value!(reader))
        skip_json_space!(reader)
    end
    reader.position += 1
    reader.depth -= 1
    return items
end

function read_json_object!(reader::JsonReader)
    object = Dict{String, Any}()
    is_first = true
    enter_json!(reader)
    while next_json_byte(reader) != UInt8('}')
        if !is_first
            expect_json!(reader, ',')
        end
        is_first = false
        if next_json_byte(reader) != UInt8('"')
            json_error(reader, "키는 큰따옴표로 감쌉니다")
        end
        name = read_json_string!(reader)
        skip_json_space!(reader)
        expect_json!(reader, ':')
        object[name] = read_json_value!(reader)
        skip_json_space!(reader)
    end
    reader.position += 1
    reader.depth -= 1
    return object
end

function expect_json!(reader::JsonReader, character::Char)
    if next_json_byte(reader) != UInt8(character)
        json_error(reader, "'$(character)'가 있어야 합니다")
    end
    reader.position += 1
    skip_json_space!(reader)
end
