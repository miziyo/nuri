# 부품의 설명글 (Julia docstring)에서 첫 문장과 포트, 신호의 이름을 읽는다.

"""
    documentation_table(owner) -> Dict{UInt, String}

모듈의 설명글을 값의 `objectid`로 찾는 표. `const FixedDisplacementPumpTL = …{true}`처럼 다른 이름으로 부르는
타입은 그 이름에 붙은 설명글을 찾는다.
"""
function documentation_table(owner::Module)
    table = Dict{UInt, String}()
    for (binding, documents) in Base.Docs.meta(owner)
        if binding isa Base.Docs.Binding && isdefined(binding.mod, binding.var)
            texts = [join(document.text) for document in values(documents.docs)]
            table[objectid(getglobal(binding.mod, binding.var))] = rstrip(join(texts, "\n\n"))
        end
    end
    return table
end

function component_documentation(table::Dict{UInt, String}, @nospecialize(constructor))
    wrapped = wrapped_constructor(constructor)
    if wrapped !== nothing
        return component_documentation(table, wrapped)
    end
    return get(table, objectid(constructor)) do
        # 매개변수가 있는 타입의 설명글은 매개변수가 없는 이름에 붙는다.
        return constructor isa Type ? get(table, objectid(Base.typename(constructor).wrapper), "") : ""
    end
end

# 4칸 들여 쓴 줄 (서명과 식)을 뺀 글. 문단 사이의 빈 줄은 남긴다.
prose_lines(text::AbstractString) = [strip(line) for line in split(text, '\n') if !startswith(line, "    ")]

"""
    first_sentence(text) -> String

설명글의 첫 문장. 여러 줄에 걸친 문장은 한 줄로 잇는다. 포트의 차례만 적은 문장은 화면에 이미 보이는 것이므로
그다음 문장을 쓴다.
"""
function first_sentence(text::AbstractString)
    paragraph = String[]
    for line in prose_lines(text)
        if !isempty(line)
            push!(paragraph, line)
        elseif !isempty(paragraph)
            break
        end
    end
    sentences = [String(strip(found.match)) for found in eachmatch(r"\S.*?[^0-9\s]\.(?=\s|$)", join(paragraph, " "))]
    if isempty(sentences)
        return join(paragraph, " ")
    end
    position = findfirst(sentence -> !startswith(sentence, "포트"), sentences)
    return sentences[something(position, 1)]
end

"""
    documented_ports(text) -> Vector{Vector{String}}

설명글에 적힌 포트 이름의 목록들. `포트 (p1, p2, R, C)`, `포트 순서는 (+, −, out)`, `포트 R 하나`를 읽는다.
선택지에 따라 포트가 바뀌는 부품은 목록이 여럿이다. 쓰는 쪽에서 포트의 수가 맞는 것을 고른다.
"""
function documented_ports(text::AbstractString)
    prose = join(prose_lines(text), " ")
    lists = Vector{String}[]
    for found in eachmatch(r"포트[^().]{0,40}?\(((?:[^()]|\([^()]*\))+)\)(?:\s*또는\s*\(([^()]+)\))?", prose)
        for part in found.captures
            if part !== nothing
                add_port_lists!(lists, part)
            end
        end
    end
    for found in eachmatch(r"포트(?:는| 순서는)?\s+([A-Z][A-Za-z0-9]{0,4})(?: 하나|만|를 막| \(|에 |의 )", prose)
        push!(lists, [String(found.captures[1])])
    end
    return unique!(filter!(list -> allunique(list), lists))
end

# `a1, b1, c1, [n1], a2`에서 대괄호 안의 포트는 있을 때와 없을 때를 모두 담는다.
function add_port_lists!(lists::Vector{Vector{String}}, part::AbstractString)
    without_options = replace(part, r"\[[^\]]*\],?" => "")
    for text in unique([replace(part, r"[\[\]]" => ""), without_options])
        names = String[]
        for item in split_items(text)
            name = port_name(item)
            if name === nothing
                return nothing
            elseif !isempty(name)
                push!(names, name)
            end
        end
        if !isempty(names)
            push!(lists, names)
        end
    end
    return nothing
end

# 괄호 안의 쉼표는 나누지 않는다.
split_items(text::AbstractString) = [strip(item) for item in split(text, r",(?![^()]*\))") if !isempty(strip(item))]

const SUBSCRIPT_DIGITS = Dict(Char('₀' + digit) => Char('0' + digit) for digit in 0:9)

# 포트 하나의 이름. 짝 절점 (에너지, 수증기)이면 빈 글, 이름으로 볼 수 없으면 nothing.
function port_name(item::AbstractString)
    text = strip(replace(item, r"`" => "", r"\([^()]*\)" => ""))
    if occursin(r"에너지|수증기", text)
        return ""
    elseif occursin(r"…|\.\.\.|=|:", text)
        return nothing
    end
    words = split(text)
    if isempty(words)
        return nothing
    end
    symbol = map(character -> get(SUBSCRIPT_DIGITS, character, character), String(words[1]))
    if occursin(r"^[A-Za-z0-9+−~]{1,8}[+−]?$", symbol)
        return symbol
    elseif length(words) >= 2 && words[1] == "열" && occursin(r"^[A-Z][A-Za-z0-9]{0,3}$", words[end])
        return String(words[end])
    end
    return length(text) <= 8 ? String(text) : nothing
end

"""
    documented_signals(text, word) -> Vector{Vector{Pair{String, String}}}

설명글에서 `word` (`"입력"`이나 `"출력"`) 뒤에 적힌 신호의 이름과 단위의 목록들.
`입력은 (V_w [m/s], β [rad])`, `출력 속도 ω [rad/s]`를 읽는다.
"""
function documented_signals(text::AbstractString, word::AbstractString)
    prose = join(prose_lines(text), " ")
    lists = Vector{Pair{String, String}}[]
    for found in eachmatch(Regex(word * raw"[^().,]{0,12}?\(((?:[^()]|\([^()]*\))+)\)(?:\s*\[([^\]]+)\])?"), prose)
        signals = [signal_name(item) for item in split_items(found.captures[1])]
        common_unit = found.captures[2] === nothing ? "" : String(found.captures[2])
        if all(signal -> signal !== nothing, signals)
            push!(lists, [name => (isempty(unit) ? common_unit : unit) for (name, unit) in signals])
        end
    end
    for found in eachmatch(Regex(word * raw"(?:은|는)?\s+((?:[가-힣]+ ){0,3})(?:[^\s\[\]가-힣]{1,8} )?\[([^\]]+)\]"), prose)
        name = strip(found.captures[1])
        if !isempty(name)
            push!(lists, [String(name) => String(found.captures[2])])
        end
    end
    return filter!(list -> allunique(first.(list)), lists)
end

# `스로틀 Thr 0~1`, `V_w [m/s]`, `제동력 F_b [N]`에서 이름과 단위.
function signal_name(item::AbstractString)
    unit_match = match(r"\[([^\]]+)\]", item)
    unit = unit_match === nothing ? "" : String(unit_match.captures[1])
    text = strip(replace(item, r"\[[^\]]+\]" => "", r"`" => "", r"\([^()]*\)" => ""))
    if isempty(text) || occursin(r"…|=", text) || length(text) > 24
        return nothing
    end
    korean = match(r"^(?:u.\s)?((?:[가-힣]+\s?)+)", text)
    return (korean === nothing ? String(split(text)[1]) : String(strip(korean.captures[1]))) => unit
end
