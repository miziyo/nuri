# 케이스 파일을 주석과 순서를 지키며 고친다.

"""
    edit_toml(text, edits) -> String

TOML 글에 고치기를 차례대로 적용한다. 고치기 하나는 다음 가운데 하나다. 경로의 목록 번호는 1부터다.

- `{"set": "mesh.element_size", "value": 0.002}`: 값을 바꾸거나 새로 적는다.
- `{"append": "load", "value": {…}}`: `[[load]]`를 하나 더한다.
- `{"remove": "load[2]"}`: 키, 표, 목록의 원소를 지운다.

고칠 때마다 글을 다시 읽어, 뜻이 부탁한 대로만 바뀌었는지 확인한다. 다르면 오류를 던지고 아무것도 바꾸지 않는다.
"""
function edit_toml(text::AbstractString, edits::AbstractVector)
    current = String(text)
    for edit in edits
        current = apply_toml_edit(current, edit)
    end
    return current
end

function apply_toml_edit(text::String, edit)
    if !isa(edit, AbstractDict)
        throw(OperationError("invalid_edit", "고치기는 객체입니다"; hint=EDIT_HINT))
    end
    actions = [name for name in ("set", "append", "remove") if haskey(edit, name)]
    if length(actions) != 1 || !isa(edit[actions[1]], AbstractString)
        throw(OperationError("invalid_edit", "set, append, remove 가운데 하나를 경로와 함께 적습니다"; hint=EDIT_HINT))
    end
    action = actions[1]
    unknown = setdiff(keys(edit), [action, "value"])
    if !isempty(unknown) || (action != "remove") != haskey(edit, "value")
        throw(OperationError("invalid_edit", action == "remove" ? "remove에는 다른 칸이 없습니다" : "$(action)에는 value 하나가 필요합니다";
                             where=edit[action], hint=EDIT_HINT))
    end
    path = parse_path(edit[action])
    value = action == "remove" ? nothing : toml_value(edit["value"], edit[action])
    before = TOML.parse(text)
    expected = expected_after(before, action, path, value)
    lines = split(text, '\n')
    newline = any(endswith("\r"), lines) ? "\r\n" : "\n"
    plain_lines = String[chomp_return(line) for line in lines]
    edited = edited_lines(plain_lines, action, path, value, before, expected)
    result = join(edited, newline)
    if !is_expected(TOML.tryparse(result), expected, path)
        throw(OperationError("edit_failed", "이 자리는 자동으로 고칠 수 없습니다"; where=edit[action],
                             hint="case_create에 overwrite를 써서 파일 전체를 다시 쓰십시오."))
    end
    return result
end

const EDIT_HINT = "예: {\"set\": \"mesh.element_size\", \"value\": 0.002}, {\"append\": \"load\", \"value\": {\"faces\": [6], \"pressure\": 1e6}}, {\"remove\": \"load[2]\"}"

chomp_return(line) = endswith(line, '\r') ? String(chop(line)) : String(line)

# JSON의 값을 TOML에 쓸 수 있는 값으로 바꾼다. TOML에는 null이 없다.
function toml_value(value, where)
    if value === nothing
        throw(OperationError("invalid_edit", "케이스 파일에는 null이 없습니다"; where=String(where), hint="키를 없애려면 remove를 쓰십시오."))
    elseif value isa AbstractDict
        return Dict{String, Any}(String(name) => toml_value(inner, where) for (name, inner) in value)
    elseif value isa AbstractVector
        return Any[toml_value(inner, where) for inner in value]
    end
    return value
end

# 고친 뒤의 내용 (비교에 쓴다).
function expected_after(before, action, path::CasePath, value)
    after = deepcopy(before)
    holder = after
    for (position, part) in enumerate(path[1:(end - 1)])
        if part isa String && holder isa AbstractDict && !haskey(holder, part) && action != "remove" && path[position + 1] isa String
            holder[part] = Dict{String, Any}()
        end
        holder = child_value(holder, part, path[1:position])
    end
    name = path[end]
    if action == "append"
        items = holder isa AbstractDict && name isa String ? get!(() -> Any[], holder, name) : child_value(holder, name, path)
        if !isa(items, AbstractVector)
            throw(OperationError("invalid_edit", "목록이 아닙니다"; where=path_text(path)))
        end
        if holder isa AbstractDict
            holder[name] = Any[items; value isa AbstractVector ? Any[value] : value]
        end
    elseif action == "remove"
        child_value(holder, name, path)
        if name isa Int
            deleteat!(holder, name)
        else
            delete!(holder, name)
        end
    elseif name isa Int
        child_value(holder, name, path)
        holder[name] = value
    elseif holder isa AbstractDict
        holder[name] = value
    else
        throw(OperationError("not_found", "그 자리는 표가 아닙니다"; where=path_text(path)))
    end
    return after
end

# 배열 표 `[[load]]`의 원소를 모두 지우면 빈 목록이 아니라 키가 사라진다. 둘은 같은 뜻이다.
function is_expected(parsed, expected, path::CasePath)
    if isequal(parsed, expected)
        return true
    elseif length(path) < 2 || !isa(path[end], Int) || !isempty(value_at(expected, path[1:(end - 1)]))
        return false
    end
    without_list = deepcopy(expected)
    delete!(value_at(without_list, path[1:(end - 2)]), path[end - 1])
    return isequal(parsed, without_list)
end

function child_value(holder, part, path)
    found = part isa Int ? (holder isa AbstractVector && 1 <= part <= length(holder)) : (holder isa AbstractDict && haskey(holder, part))
    if !found
        throw(OperationError("not_found", "케이스에 없는 자리입니다"; where=path_text(CasePath(path)), hint="case_read로 지금 내용을 보십시오."))
    end
    return holder[part]
end

value_at(root, path::CasePath) = foldl((holder, part) -> holder[part], path; init=root)

function edited_lines(lines::Vector{String}, action, path::CasePath, value, before, expected)
    statements = toml_statements(lines)
    inside = findfirst(statement -> statement.kind == :value && starts_with_path(path, statement.path), statements)
    if inside !== nothing && (action != "remove" || length(statements[inside].path) < length(path))
        # 이 자리를 품은 `키 = 값`이 있다: 그 값을 통째로 다시 쓴다.
        statement = statements[inside]
        return replace_value(lines, statement, value_at(expected, statement.path))
    elseif action == "remove"
        return remove_statements(lines, statements, path)
    elseif action == "append"
        return insert_section(lines, statements, path, value)
    elseif value isa AbstractDict || path[end] isa Int
        return replace_section(lines, statements, path, value)
    end
    return insert_value(lines, statements, path, value)
end

function replace_value(lines, statement::TomlStatement, value)
    first_line = lines[statement.first_line]
    prefix = match(TOML_VALUE_START, first_line).match
    comment = trailing_comment(lines[statement.last_line])
    replaced = "$(prefix) $(toml_inline(value))" * (isempty(comment) ? "" : "   " * comment)
    return [lines[1:(statement.first_line - 1)]; replaced; lines[(statement.last_line + 1):end]]
end

# 줄 끝의 주석. 따옴표 안의 '#'은 주석이 아니다.
function trailing_comment(line::AbstractString)
    quote_mark = nothing
    is_escaped = false
    for (position, character) in pairs(line)
        if is_escaped
            is_escaped = false
        elseif quote_mark === nothing && character == '#'
            return line[position:end]
        elseif quote_mark === nothing && character in ('"', '\'')
            quote_mark = character
        elseif quote_mark == '"' && character == '\\'
            is_escaped = true
        elseif character == quote_mark
            quote_mark = nothing
        end
    end
    return ""
end

"""
    move_section(text, name, from, to) -> String

배열 표 `[[name]]`의 `from`번째 원소를 `to`번째로 옮긴다. 바로 위의 주석도 함께 옮긴다.
"""
function move_section(text::AbstractString, name::AbstractString, from::Integer, to::Integer)
    if from == to
        return String(text)
    end
    expected = TOML.parse(text)
    items = expected[name]
    insert!(items, to, popat!(items, from))
    newline = occursin("\r\n", text) ? "\r\n" : "\n"
    lines = String[chomp_return(line) for line in split(text, '\n')]
    statements = toml_statements(lines)
    result = if any(statement -> statement.kind == :value && statement.path == CasePath([name]), statements)
        edit_toml(text, [Dict("set" => name, "value" => items)]) # `name = [ … ]`으로 적은 목록
    else
        # 원소마다 차지하는 줄: 머리말 위의 주석부터 다음 원소 앞까지
        starts = map(eachindex(items)) do number
            line = statements[first(section_statements(statements, CasePath([name, number])))].first_line
            while line > 1 && startswith(lstrip(lines[line - 1]), '#')
                line -= 1
            end
            return line
        end
        stops = [starts[2:end] .- 1; statements[last(section_statements(statements, CasePath([name, length(items)])))].last_line]
        blocks = [rstrip(join(lines[start:stop], "\n")) for (start, stop) in zip(starts, stops)]
        insert!(blocks, to, popat!(blocks, from))
        moved_lines = split(join(blocks, "\n\n"), '\n')
        join([lines[1:(starts[1] - 1)]; moved_lines; lines[(stops[end] + 1):end]], newline)
    end
    if !isequal(TOML.tryparse(result), expected)
        throw(OperationError("edit_failed", "차례를 자동으로 바꿀 수 없습니다"; where=name, hint="case_create에 overwrite를 써서 파일 전체를 다시 쓰십시오."))
    end
    return result
end

# 표 하나가 차지하는 문장의 범위: 머리말부터 그 표에 딸린 마지막 문장까지.
section_statements(statements, path::CasePath) = findall(statement -> starts_with_path(statement.path, path), statements)

function remove_statements(lines, statements, path::CasePath)
    removed = falses(length(lines))
    found = section_statements(statements, path)
    for position in found
        statement = statements[position]
        removed[statement.first_line:statement.last_line] .= true
        # 이어서 지우는 두 문장 사이의 주석과 빈 줄도 지운다.
        if position + 1 in found
            removed[statement.last_line:statements[position + 1].first_line] .= true
        end
    end
    kept = lines[.!removed]
    return kept
end

function insert_value(lines, statements, path::CasePath, value)
    parent = path[1:(end - 1)]
    new_line = "$(toml_key(path[end])) = $(toml_inline(value))"
    # 맨 위의 키는 첫 표보다 앞에 온다.
    if isempty(parent)
        first_header = findfirst(statement -> statement.kind == :header, statements)
        line = first_header === nothing ? length(lines) + 1 : statements[first_header].first_line
        return [lines[1:(line - 1)]; new_line; lines[line:end]]
    end
    header = findlast(statement -> statement.kind == :header && statement.path == parent, statements)
    if header === nothing
        return insert_section(lines, statements, parent, Dict{String, Any}(path[end] => value); is_array=false)
    end
    last_statement = header
    while last_statement < length(statements) && statements[last_statement + 1].kind == :value
        last_statement += 1
    end
    line = statements[last_statement].last_line
    return [lines[1:line]; new_line; lines[(line + 1):end]]
end

# 새 표를 넣는다. 배열 표의 원소에 딸린 표는 그 원소 뒤에, 다른 표는 같은 배열의 끝이나 파일의 끝에 넣는다.
function insert_section(lines, statements, path::CasePath, value; is_array::Bool=true)
    anchor = path
    while !isempty(anchor) && isempty(section_statements(statements, anchor))
        anchor = anchor[1:(end - 1)]
    end
    line = isempty(anchor) ? last_content_line(lines) : statements[last(section_statements(statements, anchor))].last_line
    section = section_lines(path, value, is_array)
    after = lines[(line + 1):end]
    needs_gap = !isempty(after) && !isempty(strip(first(after)))
    return [lines[1:line]; ""; section; needs_gap ? [""] : String[]; after]
end

last_content_line(lines) = something(findlast(line -> !isempty(strip(line)), lines), 0)

function replace_section(lines, statements, path::CasePath, value)
    found = section_statements(statements, path)
    if isempty(found)
        return insert_section(lines, statements, path, value; is_array=false)
    end
    first_line = statements[first(found)].first_line
    kept = remove_statements(lines, statements, path)
    section = section_lines(path, value, path[end] isa Int)
    return [kept[1:(first_line - 1)]; section; kept[first_line:end]]
end

function section_lines(path::CasePath, value, is_array::Bool)
    if !isa(value, AbstractDict)
        throw(OperationError("invalid_edit", "여기에는 표 (객체)를 넣습니다"; where=path_text(path)))
    end
    name = join([toml_key(part) for part in path if part isa String], ".")
    lines = [is_array ? "[[$(name)]]" : "[$(name)]"]
    for key_name in sort!(collect(keys(value)))
        push!(lines, "$(toml_key(key_name)) = $(toml_inline(value[key_name]))")
    end
    return lines
end

toml_key(name::AbstractString) = occursin(r"^[A-Za-z0-9_-]+$", name) ? String(name) : json_text(name)

"""
    toml_inline(value) -> String

값을 한 줄의 TOML로 쓴다. 표는 `{ a = 1 }`이 된다.
"""
toml_inline(value::Bool) = value ? "true" : "false"
toml_inline(value::Integer) = string(value)
toml_inline(value::AbstractString) = json_text(value)
toml_inline(value::AbstractVector) = "[" * join(toml_inline.(value), ", ") * "]"
toml_inline(value::Dates.TimeType) = string(value)

function toml_inline(value::Real)
    if isnan(value)
        return "nan"
    elseif isinf(value)
        return value > 0 ? "inf" : "-inf"
    end
    return string(Float64(value))
end

function toml_inline(value::AbstractDict)
    if isempty(value)
        return "{}"
    end
    return "{ " * join(["$(toml_key(name)) = $(toml_inline(value[name]))" for name in sort!(collect(keys(value)))], ", ") * " }"
end
