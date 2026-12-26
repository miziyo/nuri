# 예제가 직접 만든 Simscape 부품 파일 (.ssc)을 읽어 문장과 식의 나무로 만든다. 계산은 ssc_component.jl이 한다.

module SscSyntax

export SscNode, SscDeclaration, SscSection, SscFile, node, read_ssc, SSC_DECLARATIONS

"식의 마디. `kind`는 종류, `args`는 하위 마디나 값이다."
struct SscNode
    kind::Symbol
    args::Vector{Any}
end
node(kind, args...) = SscNode(kind, collect(Any, args))

"이름에 값을 주는 줄. `label`은 줄 끝 주석 (포트 이름과 자리)이다."
struct SscDeclaration
    target::SscNode
    value::Any
    label::String
end

"`parameters`, `equations` 같은 한 절. `items`는 선언, 문장, 연결의 목록이다. for와 if는 안에 절을 담는다."
struct SscSection
    kind::String
    attributes::String
    items::Vector{Any}
end

struct SscFile
    kind::String        # component, domain, function
    name::String
    base::String
    header::Vector{String}      # function의 인수
    results::Vector{String}     # function의 결과
    sections::Vector{SscSection}
    functions::Vector{SscFile}  # 같은 파일 안의 함수
    imports::Vector{String}
    separate_fluids::Bool       # 포트마다 유체가 다를 수 있는 부품 (Propagation = blocks)
end

# ---- 토큰 ----

struct SscToken
    text::String
    kind::Symbol    # number, name, string, symbol, newline
    spaced::Bool
    comment::String # newline 토큰이 지운 주석
end

# 2.*v에서 점은 뒤의 연산자에 속한다. 2.와 2.e-3에서는 수의 일부다.
const SSC_TOKEN = r"\G(?:(\d+(?:\.(?![*/^\x27])\d*)?(?:[eE][+-]?\d+)?|\.\d+(?:[eE][+-]?\d+)?)|(\.(?:if|elseif|else|end)\b|[A-Za-z_]\w*)|(\.\*|\./|\.\^|\.'|->|==|~=|<=|>=|&&|\|\||.))"

function ssc_tokens(text)
    tokens = SscToken[]
    for line in split(replace(text, "\r" => ""), '\n')
        position = 1
        continued = false
        comment = ""
        spaced = true
        while position <= ncodeunits(line)
            character = line[position]
            if isspace(character)
                spaced = true
                position = nextind(line, position)
                continue
            elseif character == '%'
                comment = strip(line[nextind(line, position):end])
                break
            elseif startswith(SubString(line, position), "...")
                continued = true
                break
            end
            previous = isempty(tokens) ? nothing : tokens[end]
            transposes = character == '\'' && !spaced && previous !== nothing &&
                (previous.kind in (:number, :name) || previous.text in (")", "]", "}", "'"))
            if (character == '\'' && !transposes) || character == '"'
                stop = findnext(character, line, nextind(line, position))
                push!(tokens, SscToken(line[nextind(line, position):prevind(line, stop)], :string, spaced, ""))
                position = nextind(line, stop)
            else
                found = match(SSC_TOKEN, line, position)
                kind = found[1] !== nothing ? :number : found[2] !== nothing ? :name : :symbol
                push!(tokens, SscToken(kind == :name ? String(chopprefix(found.match, ".")) : String(found.match), kind, spaced, ""))
                position += ncodeunits(found.match)
            end
            spaced = false
        end
        if !continued
            push!(tokens, SscToken("\n", :newline, false, String(comment)))
        end
    end
    return tokens
end

mutable struct SscReader
    tokens::Vector{SscToken}
    position::Int
end

const SSC_END = SscToken("", :newline, false, "")
current(reader::SscReader) = get(reader.tokens, reader.position, SSC_END)
function advance!(reader)
    token = current(reader)
    reader.position += 1
    return token
end
function accept!(reader, text)
    if current(reader).text == text && current(reader).kind != :string
        reader.position += 1
        return true
    end
    return false
end
function expect!(reader, text)
    if !accept!(reader, text)
        nearby = join((token.text for token in reader.tokens[max(1, reader.position - 12):min(end, reader.position + 3)]), " ")
        throw(ArgumentError(".ssc: '$text' 자리에 '$(current(reader).text)' ($nearby)"))
    end
    return nothing
end
function skip_newlines!(reader)
    while reader.position <= length(reader.tokens) && (current(reader).kind == :newline || current(reader).text in (";", ","))
        reader.position += 1
    end
    return nothing
end
# 줄 안의 남은 `;`을 지나 줄 끝의 주석을 읽는다.
function line_label!(reader)
    while current(reader).text in (";", ",")
        advance!(reader)
    end
    return current(reader).kind == :newline ? current(reader).comment : ""
end

# ---- 식 ----

const SSC_BINARY = (("||", "|"), ("&&", "&"), ("==", "~=", "<", "<=", ">", ">="), (":",), ("+", "-"), ("*", "/", ".*", "./"))

read_expression!(reader; in_matrix=false) = read_binary!(reader, 1, in_matrix)

function read_binary!(reader, level, in_matrix)
    if level > length(SSC_BINARY)
        return read_unary!(reader, in_matrix)
    end
    left = read_binary!(reader, level + 1, in_matrix)
    while current(reader).kind == :symbol && current(reader).text in SSC_BINARY[level]
        token = current(reader)
        following = get(reader.tokens, reader.position + 1, SSC_END)
        if in_matrix && token.text in ("+", "-") && token.spaced && !following.spaced
            break   # [a -b]는 두 원소다.
        end
        if token.text == ":" && following.text in (")", ",")
            break
        end
        advance!(reader)
        right = read_binary!(reader, level + 1, in_matrix)
        left = node(token.text == ":" ? :range : :binary, token.text, left, right)
    end
    return left
end

function read_unary!(reader, in_matrix)
    for symbol in ("-", "+", "~")
        if accept!(reader, symbol)
            return node(:unary, symbol, read_unary!(reader, in_matrix))
        end
    end
    return read_power!(reader, in_matrix)
end

function read_power!(reader, in_matrix)
    value = read_postfix!(reader, in_matrix)
    while current(reader).kind == :symbol && current(reader).text in ("^", ".^")
        advance!(reader)
        sign = accept!(reader, "-") ? -1 : 1
        exponent = read_postfix!(reader, in_matrix)
        value = node(:binary, "^", value, sign < 0 ? node(:unary, "-", exponent) : exponent)
    end
    return value
end

function read_postfix!(reader, in_matrix)
    value = read_atom_node!(reader)
    while true
        token = current(reader)
        if token.kind != :symbol || (in_matrix && token.spaced)
            break
        elseif token.text == "("
            advance!(reader)
            value = node(:index, value, read_arguments!(reader, ")")...)
        elseif token.text == "." && get(reader.tokens, reader.position + 1, SSC_END).kind == :name
            advance!(reader)
            value = node(:field, value, advance!(reader).text)
        elseif token.text in ("'", ".'")
            advance!(reader)
            value = node(:transpose, value)
        else
            break
        end
    end
    return value
end

# 괄호 안의 인수. `이름 = 값`은 :named 마디, 홀로 있는 `:`는 :all, 접지 `*`는 :ground다.
function read_arguments!(reader, closing)
    arguments = SscNode[]
    while true
        skip_newlines!(reader)
        if accept!(reader, closing)
            return arguments
        end
        if current(reader).text in (":", "*") && current(reader).kind == :symbol
            kind = current(reader).text == "*" ? :ground : :all
            advance!(reader)
            push!(arguments, node(kind))
            continue
        end
        value = read_expression!(reader)
        if accept!(reader, "=")
            value = node(:named, value, read_expression!(reader))
        end
        push!(arguments, value)
    end
end

function read_atom_node!(reader)
    token = advance!(reader)
    if token.kind == :number
        return node(:number, parse(Float64, token.text))
    elseif token.kind == :string
        return node(:string, token.text)
    elseif token.text == "("
        skip_newlines!(reader)
        value = read_expression!(reader)
        skip_newlines!(reader)
        expect!(reader, ")")
        return value
    elseif token.text == "["
        return read_matrix_node!(reader)
    elseif token.text == "{"
        return node(:braces, read_braces!(reader)...)
    elseif token.text == "if"
        return read_if_value!(reader)
    elseif token.kind == :name
        return node(:name, token.text)
    end
    throw(ArgumentError(".ssc: 식에서 '$(token.text)'을 읽을 수 없습니다"))
end

# {값, '단위'}는 쉼표 없이 {값 '단위'}로도 쓴다.
function read_braces!(reader)
    parts = SscNode[]
    while true
        skip_newlines!(reader)
        if accept!(reader, "}")
            return parts
        end
        value = read_expression!(reader; in_matrix=current(reader).text != "[")
        push!(parts, accept!(reader, "=") ? node(:named, value, read_expression!(reader)) : value)
    end
end

function read_matrix_node!(reader)
    rows = Vector{Any}[Any[]]
    while true
        token = current(reader)
        if accept!(reader, "]")
            break
        elseif token.text == ";" || token.kind == :newline
            advance!(reader)
            if !isempty(rows[end])
                push!(rows, Any[])
            end
        elseif token.text == ","
            advance!(reader)
        else
            push!(rows[end], read_expression!(reader; in_matrix=true))
        end
    end
    return node(:matrix, filter(!isempty, rows)...)
end

# if 조건, 값 elseif 조건, 값 else 값 end. 값이 여럿이면 `;`로 가른 목록 (:list)이다.
function read_if_value!(reader)
    branches = Any[]
    condition = read_expression!(reader)
    while true
        push!(branches, condition, read_value_list!(reader))
        if accept!(reader, "elseif")
            condition = read_expression!(reader)
        else
            expect!(reader, "else")
            push!(branches, read_value_list!(reader))
            expect!(reader, "end")
            return node(:choose, branches...)
        end
    end
end

function read_value_list!(reader)
    values = SscNode[]
    skip_newlines!(reader)
    while current(reader).text ∉ ("else", "elseif", "end")
        push!(values, read_expression!(reader))
        skip_newlines!(reader)
    end
    return length(values) == 1 ? values[1] : node(:list, values...)
end

# ---- 절과 문장 ----

const SSC_DECLARATIONS = ("nodes", "inputs", "outputs", "parameters", "variables", "intermediates", "components", "definitions")

function read_ssc(text)
    reader = SscReader(ssc_tokens(text), 1)
    imports = String[]
    files = SscFile[]
    while true
        skip_newlines!(reader)
        if reader.position > length(reader.tokens)
            break
        elseif accept!(reader, "import")
            push!(imports, join(token.text for token in read_line!(reader)))
        else
            push!(files, read_definition!(reader, imports))
        end
    end
    main = files[1]
    append!(main.functions, files[2:end])
    return main
end

function read_line!(reader)
    tokens = SscToken[]
    while current(reader).kind != :newline
        token = advance!(reader)
        token.text == ";" || push!(tokens, token)
    end
    return tokens
end

function read_definition!(reader, imports)
    kind = advance!(reader).text
    if kind ∉ ("component", "domain", "function")
        throw(ArgumentError(".ssc: '$kind'로 시작하는 파일은 읽지 않습니다"))
    end
    separate_fluids = false
    if current(reader).text == "("
        start = reader.position
        advance!(reader)
        read_arguments!(reader, ")")
        separate_fluids = contains(join(token.text for token in reader.tokens[start:reader.position-1]), "Propagation=blocks")
    end
    header = read_line!(reader)
    texts = [token.text for token in header]
    if kind == "function"
        equal = findfirst(==("="), texts)
        names(part) = [token.text for token in part if token.kind == :name]
        sections = read_sections!(reader)
        return SscFile(kind, texts[equal+1], "", names(header[equal+2:end]), names(header[1:equal-1]), sections, [], imports, false)
    end
    marker = findfirst(==("<"), texts)
    base = marker === nothing ? "" : join(texts[marker+1:end])
    return SscFile(kind, texts[1], base, String[], String[], read_sections!(reader), SscFile[], imports, separate_fluids)
end

# end까지 절을 읽는다.
function read_sections!(reader; stops=("end",))
    sections = SscSection[]
    while true
        skip_newlines!(reader)
        if current(reader).text in stops
            stops == ("end",) && advance!(reader)
            return sections
        end
        kind = advance!(reader).text
        if kind == "for"
            accept!(reader, "(")
            name = advance!(reader).text
            expect!(reader, "=")
            range = read_expression!(reader)
            accept!(reader, ")")
            push!(sections, SscSection("for", name, Any[range, read_sections!(reader)]))
            continue
        elseif kind == "if"
            push!(sections, SscSection("if", "", read_section_branches!(reader)))
            continue
        end
        attributes = ""
        if current(reader).text == "("
            start = reader.position
            advance!(reader)
            read_arguments!(reader, ")")
            attributes = join(token.text for token in reader.tokens[start+1:reader.position-2])
        end
        push!(sections, SscSection(kind, attributes, read_section_items!(reader, kind)))
    end
end

function read_section_branches!(reader)
    items = Any[]
    while true
        condition = read_expression!(reader)
        push!(items, condition, read_sections!(reader; stops=("else", "elseif", "end")))
        if accept!(reader, "elseif")
            continue
        end
        if accept!(reader, "else")
            push!(items, read_sections!(reader; stops=("end",)))
        else
            expect!(reader, "end")
        end
        return items
    end
end

function read_section_items!(reader, kind)
    if kind in SSC_DECLARATIONS
        return read_declarations!(reader)
    elseif kind == "equations"
        return read_statements!(reader)
    elseif kind == "branches"
        return read_branches!(reader)
    elseif kind == "connections"
        items = read_statements!(reader)
        return items
    elseif kind == "modecharts"
        return read_mode_charts!(reader)
    end
    # annotations의 자리 (Side)만 쓴다. 나머지 (setup)는 글로 남긴다.
    start = reader.position
    depth = 1
    while depth > 0
        token = advance!(reader)
        previous = get(reader.tokens, reader.position - 2, SSC_END)
        if token.kind == :name && token.text in ("modes", "mode", "transitions", "equations", "entry", "modechart", "if", "for", "let") &&
                kind != "annotations"
            depth += 1
        elseif token.kind == :name && token.text == "end"
            depth -= 1
        elseif reader.position > length(reader.tokens) + 1
            throw(ArgumentError(".ssc: $kind 절이 끝나지 않습니다"))
        end
    end
    return Any[reader.tokens[start:reader.position-2]]
end

"한 모드 차트: 이름, 모드들 (이름, 들어갈 때의 값, 식), 전환들 (지나는 모드 이름들, 조건)."
struct SscModeChart
    name::String
    modes::Vector{Any}
    transitions::Vector{Any}
end

# `m = modechart modes … end transitions … end end`의 목록.
function read_mode_charts!(reader)
    charts = Any[]
    while true
        skip_newlines!(reader)
        if accept!(reader, "end")
            return charts
        end
        chart = SscModeChart(advance!(reader).text, Any[], Any[])
        expect!(reader, "=")
        skip_newlines!(reader)
        expect!(reader, "modechart")
        while true
            skip_newlines!(reader)
            if accept!(reader, "end")
                break
            elseif accept!(reader, "modes")
                read_modes!(reader, chart.modes)
            elseif accept!(reader, "transitions")
                read_transitions!(reader, chart.transitions)
            else
                throw(ArgumentError(".ssc: 모드 차트의 '$(current(reader).text)'을 옮기지 않습니다"))
            end
        end
        push!(charts, chart)
    end
end

function read_modes!(reader, modes)
    while true
        skip_newlines!(reader)
        if accept!(reader, "end")
            return nothing
        end
        expect!(reader, "mode")
        names = [token.text for token in read_line!(reader) if token.kind == :name]
        entries, equations = Any[], Any[]
        while true
            skip_newlines!(reader)
            if accept!(reader, "end")
                break
            elseif accept!(reader, "entry")
                append!(entries, read_declarations!(reader))
            else
                expect!(reader, "equations")
                append!(equations, read_statements!(reader))
            end
        end
        foreach(name -> push!(modes, (name, entries, equations)), names)
    end
end

# `A -> B -> C : 조건`.
function read_transitions!(reader, transitions)
    while true
        skip_newlines!(reader)
        if accept!(reader, "end")
            return nothing
        end
        path = [advance!(reader).text]
        while accept!(reader, "->")
            push!(path, advance!(reader).text)
        end
        expect!(reader, ":")
        push!(transitions, (path, read_expression!(reader)))
    end
end

function read_declarations!(reader)
    items = Any[]
    while true
        skip_newlines!(reader)
        if accept!(reader, "end")
            return items
        end
        target = read_postfix!(reader, false)
        value = accept!(reader, "=") ? read_expression!(reader) : nothing
        push!(items, SscDeclaration(target, value, line_label!(reader)))
    end
end

# `i : p.i -> n.i;`
function read_branches!(reader)
    items = Any[]
    while true
        skip_newlines!(reader)
        if accept!(reader, "end")
            return items
        end
        name = read_postfix!(reader, false)
        expect!(reader, ":")
        from = accept!(reader, "*") ? nothing : read_postfix!(reader, false)
        expect!(reader, "->")
        to = accept!(reader, "*") ? nothing : read_postfix!(reader, false)
        push!(items, (name, from, to))
    end
end

# 문장: (:equation, 왼쪽, 오른쪽), (:if, [조건, 문장들, …, 문장들]), (:let, 선언들, 문장들), (:call, 식)
function read_statements!(reader; stops=("end",))
    statements = Any[]
    while true
        skip_newlines!(reader)
        if current(reader).text in stops
            stops == ("end",) && advance!(reader)
            return statements
        elseif accept!(reader, "if")
            push!(statements, (:if, read_statement_branches!(reader)))
        elseif accept!(reader, "let")
            declarations = Any[]
            while true
                skip_newlines!(reader)
                if accept!(reader, "in")
                    break
                end
                target = read_postfix!(reader, false)
                expect!(reader, "=")
                push!(declarations, SscDeclaration(target, read_expression!(reader), ""))
            end
            push!(statements, (:let, declarations, read_statements!(reader)))
        else
            value = read_expression!(reader)
            if value.kind == :binary && value.args[1] == "=="
                push!(statements, (:equation, value.args[2], value.args[3]))
            else
                push!(statements, (:call, value))
            end
        end
    end
end

function read_statement_branches!(reader)
    items = Any[]
    while true
        condition = read_expression!(reader)
        push!(items, condition, read_statements!(reader; stops=("else", "elseif", "end")))
        if accept!(reader, "elseif")
            continue
        end
        if accept!(reader, "else")
            push!(items, read_statements!(reader; stops=("end",)))
        else
            expect!(reader, "end")
        end
        return items
    end
end

end
