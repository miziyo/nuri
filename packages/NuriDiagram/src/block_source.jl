# 부품 생성자의 코드를 읽어 키워드의 기본값과 고를 수 있는 값을 찾는다.
# 생성자는 키 표만 등록하므로 기본값은 `Resistor(; resistance_Ohm=1)` 같은 서명에만 있다.
# 코드를 실행하지 않고, 서명에 적힌 식 (수, 이름, 간단한 셈)만 이 파일의 `source_value`로 계산한다.

"""
    SourceMethod(call, body, owner, file)

코드에서 읽은 메서드 하나: 서명의 식 `call`, 본문 `body`, 이름을 찾을 모듈 `owner`, 파일 경로 `file`.
"""
struct SourceMethod
    call::Expr
    body::Any
    owner::Module
    file::String
end

# 계산할 수 없는 기본값. `nothing`은 진짜 기본값일 수 있으므로 따로 둔다.
struct UnknownValue end
const UNKNOWN_VALUE = UnknownValue()

# 파일의 글과 줄이 시작하는 자리. 한 번 읽은 파일은 목록을 만드는 동안 다시 읽지 않는다.
struct SourceText
    text::String
    starts::Vector{Int}
end

# 목록을 한 번 만드는 동안 읽은 것: 파일, 메서드.
struct SourceCache
    files::Dict{String, SourceText}
    methods::Dict{Tuple{String, Int}, Any}
end

SourceCache() = SourceCache(Dict{String, SourceText}(), Dict{Tuple{String, Int}, Any}())

function source_text(cache::SourceCache, file::String)
    return get!(cache.files, file) do
        text = read(file, String)
        line_ends = findall(==('\n'), text)
        return SourceText(text, [1; [nextind(text, position) for position in line_ends]])
    end
end

"""
    find_method(cache, called, positional_count) -> SourceMethod 또는 nothing

위치 인자의 수가 맞는 메서드의 코드. 케이스 파일은 생성자를 키워드로만 부르므로 생성자는 위치 인자가 0개다.
"""
function find_method(cache::SourceCache, @nospecialize(called), positional_count::Int)
    # `methods`는 타입마다 따로 번역되므로 번역하지 않는 inferencebarrier로 부른다.
    for method in Base.inferencebarrier(methods)(called)::Base.MethodList
        parameter_count = Int(method.nargs) - 1
        if parameter_count == positional_count || (method.isva && parameter_count - 1 <= positional_count)
            return source_method(cache, method)
        end
    end
    return nothing
end

function source_method(cache::SourceCache, method::Method)
    file, line = Base.functionloc(method)
    if file === nothing || !isfile(file)
        return nothing
    end
    return get!(cache.methods, (file, line)) do
        source = source_text(cache, file)
        if line > length(source.starts)
            return nothing
        end
        definition, _ = Meta.parse(source.text, source.starts[line]; raise=false)
        return read_definition(definition, method.module, file)
    end
end

# `function f(; a=1) … end`과 `f(; a=1) = …`에서 서명과 본문을 뗀다.
function read_definition(definition, owner::Module, file::String)
    if !isa(definition, Expr) || definition.head ∉ (:function, :(=))
        return nothing
    end
    signature = definition.args[1]
    while signature isa Expr && signature.head in (:where, :(::))
        signature = signature.args[1]
    end
    if !isa(signature, Expr) || signature.head != :call
        return nothing
    end
    return SourceMethod(signature, definition.args[2], owner, file)
end

# 부름 `f(a; b=1, c...)`의 세미콜론 뒤에 있는 식.
function keyword_expressions(call::Expr)
    for part in call.args
        if part isa Expr && part.head == :parameters
            return part.args
        end
    end
    return Any[]
end

"""
    KeywordDefaults(values, required, methods)

키워드 ⇒ 기본값, 기본값이 없어 꼭 적어야 하는 키워드, 기본값을 읽은 메서드.
"""
struct KeywordDefaults
    values::Dict{Symbol, Any}
    required::Set{Symbol}
    methods::Vector{SourceMethod}
end

"""
    keyword_defaults(cache, constructor) -> KeywordDefaults

생성자의 서명에서 기본값을 읽는다. 서명이 `keywords...`를 다른 생성자에 넘기면 그쪽의 서명도 읽는다.
"""
function keyword_defaults(cache::SourceCache, @nospecialize(constructor))
    defaults = KeywordDefaults(Dict{Symbol, Any}(), Set{Symbol}(), SourceMethod[])
    read_defaults!(defaults, cache, constructor, Set{UInt}())
    return defaults
end

function read_defaults!(defaults::KeywordDefaults, cache::SourceCache, @nospecialize(constructor), seen::Set{UInt})
    # 케이스 값을 바꿔 넘기는 함수 (`fluid_case_constructor`)는 안에 진짜 생성자를 담고 있다.
    wrapped = wrapped_constructor(constructor)
    if wrapped !== nothing
        return read_defaults!(defaults, cache, wrapped, seen)
    end
    method = find_method(cache, constructor, 0)
    if method !== nothing && objectid(method.call) ∉ seen
        read_method_defaults!(defaults, cache, method, Dict{Symbol, Any}(), seen)
    end
    return nothing
end

# 메서드 하나의 서명을 읽는다. known에는 이 메서드의 위치 인자 가운데 값을 아는 것이 들어 있다.
function read_method_defaults!(defaults::KeywordDefaults, cache::SourceCache, method::SourceMethod, known::Dict{Symbol, Any}, seen::Set{UInt})
    push!(seen, objectid(method.call))
    push!(defaults.methods, method)
    for expression in keyword_expressions(method.call)
        if expression isa Expr && expression.head == :...
            follow_keywords!(defaults, cache, method, expression.args[1], known, seen)
            continue
        end
        name = argument_name(expression)
        if expression isa Expr && expression.head == :kw
            known[name] = source_value(expression.args[2], method.owner, known)
            add_default!(defaults, name, known[name])
        elseif !haskey(defaults.values, name)
            push!(defaults.required, name)
        end
    end
    return nothing
end

function wrapped_constructor(@nospecialize(constructor))
    if constructor isa Type || fieldcount(typeof(constructor)) != 1
        return nothing
    end
    return getfield(constructor, 1)
end

function add_default!(defaults::KeywordDefaults, name::Symbol, @nospecialize(value))
    if !haskey(defaults.values, name) && name ∉ defaults.required
        defaults.values[name] = value
    end
    return nothing
end

# `x`, `x::Real`, `x=1`, `x::Real=1`에서 이름.
function argument_name(expression)
    if expression isa Symbol
        return expression
    elseif expression isa Expr && expression.head in (:kw, :(::))
        return argument_name(expression.args[1])
    end
    return Symbol("")
end

# 본문에서 `f(…; kind=:edge, keywords...)`나 `f(…, keywords)`를 찾아 f의 기본값을 더한다.
# 여기서 정한 키워드 (kind)가 먼저다.
function follow_keywords!(defaults::KeywordDefaults, cache::SourceCache, method::SourceMethod, collected::Symbol, known, seen::Set{UInt})
    visit_calls(method.body) do call
        given = keyword_expressions(call)
        positional = filter(part -> !(part isa Expr && part.head == :parameters), call.args[2:end])
        is_splatted = Expr(:..., collected) in given
        if !is_splatted && collected ∉ positional
            return nothing
        end
        for expression in given
            if expression isa Expr && expression.head == :kw
                add_default!(defaults, argument_name(expression), source_value(expression.args[2], method.owner, known))
            end
        end
        called = source_value(call.args[1], method.owner, known)
        if !isa(called, Union{Type, Function}) || parentmodule(called) !== method.owner
            return nothing
        end
        callee = find_method(cache, called, length(positional))
        if callee === nothing || objectid(callee.call) in seen
            return nothing
        end
        bound, names = bind_positional(callee, positional, method.owner, known)
        if is_splatted
            read_method_defaults!(defaults, cache, callee, bound, seen)
        else
            # 모은 키워드를 위치 인자로 넘겼으면 받은 쪽에서 그 인자의 이름을 따라간다.
            push!(seen, objectid(callee.call))
            push!(defaults.methods, callee)
            read_side_defaults!(defaults, cache, bound, seen)
            follow_keywords!(defaults, cache, callee, names[findfirst(==(collected), positional)], bound, seen)
        end
        return nothing
    end
    return nothing
end

# 부르는 쪽의 위치 인자 값을 받는 쪽의 이름에 묶는다.
function bind_positional(callee::SourceMethod, positional, owner::Module, known)
    parameters = filter(part -> !(part isa Expr && part.head == :parameters), callee.call.args[2:end])
    names = Symbol[argument_name(parameter) for parameter in parameters]
    bound = Dict{Symbol, Any}()
    for (name, expression) in zip(names, positional)
        value = source_value(expression, owner, known)
        if value !== UNKNOWN_VALUE
            bound[name] = value
        end
    end
    return bound, names
end

# 열교환기 (`two_fluid_heat_exchanger`)는 생성자를 인자로 받아 `side_1_` 같은 머리말로 키워드를 나눈다.
const SIDE_CONSTRUCTORS = ((:side_1_constructor, "side_1_"), (:side_2_constructor, "side_2_"), (:side_constructor, "side_1_"))

function read_side_defaults!(defaults::KeywordDefaults, cache::SourceCache, bound, seen::Set{UInt})
    for (parameter, prefix) in SIDE_CONSTRUCTORS
        if haskey(bound, parameter)
            side = keyword_defaults(cache, bound[parameter])
            for (name, value) in side.values
                add_default!(defaults, Symbol(prefix, name), value)
            end
        end
    end
    if haskey(bound, :transfer_constructor)
        transfer = find_method(cache, bound[:transfer_constructor], 1)
        if transfer !== nothing
            read_method_defaults!(defaults, cache, transfer, Dict{Symbol, Any}(), seen)
        end
    end
    return nothing
end

# 식 안의 모든 부름에 visit을 부른다.
function visit_calls(visit, expression)
    if !isa(expression, Expr)
        return nothing
    end
    if expression.head == :call
        visit(expression)
    end
    for part in expression.args
        visit_calls(visit, part)
    end
    return nothing
end

"""
    source_value(expression, owner, known) -> value 또는 UNKNOWN_VALUE

서명에 적힌 식의 값. `known`은 먼저 나온 키워드의 값이고, 다른 이름은 모듈 `owner`에서 찾는다.
패키지를 미리 컴파일할 때는 다른 모듈에 `eval`을 쓸 수 없어서 식을 직접 따라간다.
"""
function source_value(expression, owner::Module, known)
    if expression isa QuoteNode
        return expression.value
    elseif expression isa Symbol
        if haskey(known, expression)
            return known[expression]
        elseif isdefined(owner, expression)
            return getglobal(owner, expression)
        end
        return UNKNOWN_VALUE
    elseif !isa(expression, Expr)
        return expression
    end
    return compound_value(expression, owner, known)
end

function compound_value(expression::Expr, owner::Module, known)
    head = expression.head
    if head in (:hcat, :vcat)
        return array_value(expression, owner, known)
    elseif head == :if
        condition = source_value(expression.args[1], owner, known)
        if !isa(condition, Bool) || length(expression.args) != 3
            return UNKNOWN_VALUE
        end
        return source_value(expression.args[condition ? 2 : 3], owner, known)
    elseif head == :block
        statements = filter(part -> !isa(part, LineNumberNode), expression.args)
        return length(statements) == 1 ? source_value(statements[1], owner, known) : UNKNOWN_VALUE
    elseif head == :curly
        values = Any[source_value(part, owner, known) for part in expression.args]
        return any(value -> value === UNKNOWN_VALUE, values) ? UNKNOWN_VALUE : call_value(Core.apply_type, values)
    elseif head == :ref && length(expression.args) == 1
        # `Vector{Float64}[]`는 빈 목록이다.
        return Any[]
    elseif head ∉ (:call, :vect, :tuple, :.) || !isempty(keyword_expressions(expression))
        return UNKNOWN_VALUE
    end
    parts = expression.args
    if head == :. && parts[2] isa Expr && parts[2].head == :tuple
        # 점 부름 `sqrt.(x)`.
        values = Any[source_value(part, owner, known) for part in parts[2].args]
        return call_value(broadcast, Any[source_value(parts[1], owner, known); values])
    end
    values = Any[source_value(part, owner, known) for part in parts]
    if any(value -> value === UNKNOWN_VALUE, values)
        # `a .* b`는 이름이 `.*`인 부름이다.
        operator = head == :call ? dotted_operator(parts[1]) : nothing
        if operator === nothing || any(value -> value === UNKNOWN_VALUE, values[2:end])
            return UNKNOWN_VALUE
        end
        return call_value(broadcast, Any[operator; values[2:end]])
    elseif head == :vect
        return isempty(values) ? Float64[] : [value for value in values]
    elseif head == :tuple
        return Tuple(values)
    elseif head == :.
        return call_value(getproperty, values)
    end
    return call_value(values[1], values[2:end])
end

function call_value(@nospecialize(called), values::Vector{Any})
    try
        return Base.invokelatest(called, values...)
    catch
        return UNKNOWN_VALUE
    end
end

function dotted_operator(name)
    text = string(name)
    if name isa Symbol && startswith(text, '.') && isdefined(Base, Symbol(text[2:end]))
        return getglobal(Base, Symbol(text[2:end]))
    end
    return nothing
end

# 행렬 `[1 2; 3 4]`와 세로로 이은 `[a; b]`.
function array_value(expression::Expr, owner::Module, known)
    rows = Any[]
    is_matrix = expression.head == :hcat
    for part in (is_matrix ? Any[expression] : expression.args)
        is_row = part isa Expr && part.head in (:row, :hcat)
        is_matrix = is_matrix || is_row
        items = Any[source_value(item, owner, known) for item in (is_row ? part.args : Any[part])]
        if any(value -> value === UNKNOWN_VALUE, items)
            return UNKNOWN_VALUE
        end
        push!(rows, is_row ? call_value(hcat, items) : items[1])
    end
    return call_value(vcat, rows)
end
