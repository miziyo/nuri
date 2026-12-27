# 1D 블록이 케이스에서 읽는 키를 찾는다. 블록은 케이스를 읽는 함수만 등록하고 키 표는 없다.
# 그래서 그 함수의 코드를 읽어 `required(params, "k")`, `get(params, "k", 기본값)` 같은 자리를 모은다.
# 이름을 계산해서 읽는 키는 이렇게 찾을 수 없으므로, 읽는 코드도 함께 보인다.

struct BlockReading
    sources::Vector{String}
    documentation::Vector{String}
    # 키 ⇒ (필요한가: "always", "sometimes", "no"; 기본값의 코드)
    keys::Vector{Pair{String, Tuple{String, String}}}
    seen::Set{Any}
end

"""
    block_reading(constructor) -> BlockReading

케이스를 읽는 함수와 그 함수가 부르는 함수에서 키, 코드, 만드는 블록의 설명글을 모은다.
"""
function block_reading(@nospecialize(constructor))
    reading = BlockReading(String[], String[], Pair{String, Tuple{String, String}}[], Set{Any}())
    read_function!(reading, constructor)
    return reading
end

function read_function!(reading::BlockReading, @nospecialize(target))
    if target in reading.seen
        return nothing
    end
    push!(reading.seen, target)
    found = methods(target)
    if isempty(found)
        return nothing
    end
    method = first(found)
    file, line = Base.functionloc(method)
    if file === nothing || !isfile(file)
        return nothing
    end
    text = read(file, String)
    starts = [1; [nextind(text, position) for position in findall(==('\n'), text)]]
    expression, stop = Meta.parse(text, starts[line]; raise=false)
    push!(reading.sources, rstrip(text[starts[line]:prevind(text, stop)]))
    read_expression!(reading, expression, method.module, false)
    return nothing
end

is_case_table(value) = value == :params

# `required`와 `NuriSystem.required`를 같은 이름으로 본다.
called_name(value) = value isa Expr && value.head == :. && value.args[end] isa QuoteNode ? value.args[end].value : value

function read_expression!(reading::BlockReading, expression, owner::Module, is_conditional::Bool)
    if !isa(expression, Expr)
        return nothing
    end
    parts = expression.args
    if expression.head == :call && length(parts) >= 3 && is_case_table(parts[2]) && parts[3] isa String
        name = called_name(parts[1])
        if name in (:required, :required_rod_parameter)
            add_key!(reading, parts[3], is_conditional ? "sometimes" : "always", "")
        elseif name == :get
            add_key!(reading, parts[3], "no", length(parts) >= 4 ? string(parts[4]) : "")
        elseif name == :haskey
            add_key!(reading, parts[3], "no", "")
        end
    elseif expression.head == :ref && length(parts) == 2 && is_case_table(parts[1]) && parts[2] isa String
        add_key!(reading, parts[2], is_conditional ? "sometimes" : "always", "")
    elseif expression.head == :call
        # 블록의 타입은 부르기도 하고 (`Gain(…)`) 인자로 넘기기도 한다 (`from_params(Saturation, params)`).
        for (position, part) in enumerate(parts)
            if part isa Symbol && isdefined(owner, part)
                read_named!(reading, getfield(owner, part), position == 1 && any(is_case_table, parts))
            end
        end
    end
    for (position, part) in enumerate(parts)
        # 조건 자체는 늘 읽는다. 갈래는 조건이 맞을 때만 읽는다.
        in_branch = expression.head in (:if, :elseif, :&&, :||) && position > 1
        read_expression!(reading, part, owner, is_conditional || in_branch)
    end
    return nothing
end

function read_named!(reading::BlockReading, @nospecialize(called), takes_case::Bool)
    if called isa Type && called <: NuriSystem.Block
        text = documentation_of(called)
        if !isempty(text) && text ∉ reading.documentation
            push!(reading.documentation, text)
        end
    elseif takes_case && called isa Function && !(called in (get, haskey, NuriSystem.required))
        read_function!(reading, called)
    end
    return nothing
end

# 같은 키를 여러 번 읽으면, 없어도 되는 자리가 하나라도 있을 때 늘 필요한 키가 아니다.
function add_key!(reading::BlockReading, name::String, need::String, default::String)
    position = findfirst(entry -> entry.first == name, reading.keys)
    if position === nothing
        push!(reading.keys, name => (need, default))
        return nothing
    end
    known_need, known_default = reading.keys[position].second
    merged = known_need == need ? need : "sometimes"
    reading.keys[position] = name => (merged, isempty(known_default) ? default : known_default)
    return nothing
end

function block_key_records(reading::BlockReading)
    return [isempty(default) ? record("name" => name, "required" => need) : record("name" => name, "required" => need, "default" => default)
            for (name, (need, default)) in reading.keys]
end
