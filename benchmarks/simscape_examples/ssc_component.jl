# .ssc 부품을 Nuri의 식 부품 (equation_component)으로 옮긴다.
#
# 매개변수로 정해지는 부분은 바로 계산하고, 풀이 때 변하는 부분은 식의 글 (SscText)로 남긴다. 그래서 켜지지 않은 갈래와
# 반복문은 옮길 때 사라진다. 하위 부품이 있는 부품은 하위 부품마다 식 부품 하나가 되고, 연결은 마디를 합친다.

# PS Math Function의 함수 번호.
const MATH_CHOICES = ["sin", "cos", "exp", "log", "pow10", "log10", "square", "sqrt", "reciprocal", "tanh", "pow"]

"풀이 때 값이 정해지는 식의 글이다. 한 이름이면 괄호 없이 쓴다."
struct SscText
    text::String
end

# 식 하나는 숫자 하나처럼 배열의 모든 원소와 짝짓는다.
Base.broadcastable(value::SscText) = Ref(value)

"부품의 연결 자리. `id`는 전체에서 하나뿐인 마디 이름, `name`은 부품 안의 이름, `domain`은 분야 (신호는 `signal`)다."
struct SscTerminal
    id::String
    name::String
    domain::Any
    drives::Bool
end

# 처음 쓸 때 계산하는 값 (순서 없이 적은 매개변수와 중간 값).
mutable struct SscLazy
    expression::Any
    environment::Any
    pick::Int           # 여러 결과 가운데 몇째인지 (0이면 전부)
    kind::Symbol        # :parameter 또는 :definition
    name::String
    value::Any
    busy::Bool
end

struct SscEnvironment
    names::Dict{String, Any}
    outer::Union{Nothing, SscEnvironment}
    instance::Any
end

"""
    SscDomain(name, ports, variables, flows, parameters)

분야 하나. `ports`는 (꼬리, 식 부품의 포트 종류), `variables`와 `flows`는 변수 이름 => 포트 이름 뒤에 붙일 글이다.
"""
struct SscDomain
    name::String
    ports::Vector{Tuple{String, String}}
    variables::Dict{String, String}
    flows::Dict{String, String}
    parameters::Dict{String, Any}
end

mutable struct SscInstance
    path::String
    library::Any
    environment::SscEnvironment
    terminals::Vector{SscTerminal}
    sides::Dict{String, String}
    starts::Dict{String, Float64}
    signal_starts::Dict{String, Float64}
    states::Set{String}
    definitions::Dict{String, String}
    tables::Dict{String, Any}
    flows::Dict{String, Vector{String}}
    equations::Vector{String}
    counter::Int
    children::Vector{SscInstance}
    passed::Set{String}         # 하위 부품이 값을 정하는 출력 포트
    targets::Set{String}        # 시작값을 꼭 지키는 변수 (priority.high)
    modes::Vector{String}
    transitions::Vector{String}
end

"`.ssc` 파일을 찾는 폴더들과 읽은 파일의 기억, 합칠 마디 짝의 목록이다."
struct SscLibrary
    folders::Vector{String}
    files::Dict{String, Union{Nothing, SscFile}}
    domains::Dict{String, SscDomain}
    joins::Vector{Tuple{String, String}}
    # (분야 이름, 매개변수 이름, 물성 블록의 경로) => 물성 블록이 준 값. 경로가 비면 그 분야의 첫 물성 블록이다.
    domain_values::Dict{Tuple{String, String, String}, Any}
    terminal_sources::Dict{String, String}              # 연결 자리 => 그 자리의 물성을 주는 물성 블록의 경로
end

SscLibrary(folders) = SscLibrary(folders, Dict(), Dict(), [], Dict(), Dict())

function find_file(library, name)
    return get!(library.files, name) do
        parts = split(name, '.')
        relative = joinpath(["+" .* parts[1:end-1]; parts[end] * ".ssc"]...)
        for folder in library.folders
            path = joinpath(folder, relative)
            if isfile(path)
                return read_ssc(read(path, String))
            end
        end
        return nothing
    end
end

# ---- 값의 계산 ----

is_symbolic(value) = value isa SscText || (value isa AbstractArray && any(item -> item isa SscText, value))
wrap(text) = occursin(r"^[\w.]+$|^\w+\([^()]*\)$", text) ? text : "($text)"
value_text(value::SscText) = wrap(value.text)
value_text(value::Real) = value < 0 ? "($(Float64(value)))" : string(Float64(value))
value_text(value) = throw(ArgumentError(".ssc: 식에 넣을 수 없는 값 $(typeof(value))"))

both_true(a, b) = a != 0 && b != 0
either_true(a, b) = a != 0 || b != 0

const SSC_OPERATORS = Dict{String, Any}("+" => +, "-" => -, "*" => *, "/" => /, "^" => ^, "<" => <, "<=" => <=, ">" => >,
    ">=" => >=, "==" => ==, "~=" => !=, "&" => both_true, "&&" => both_true, "|" => either_true, "||" => either_true)
const SSC_OPERATOR_TEXT = Dict("~=" => "!=", "&" => "&&", "|" => "||")

function combine_values(operator, a, b)
    if a isa UnknownChoice || b isa UnknownChoice
        unknown = a isa UnknownChoice ? a : b
        throw(ArgumentError(".ssc: 열거 값 $(unknown.number)의 이름을 모릅니다 (기본값 $(unknown.default))"))
    elseif a isa AbstractString || b isa AbstractString
        same = lowercase(string(a)) == lowercase(string(b))
        return operator == "==" ? same : !same
    elseif !isa(a, SscText) && !isa(b, SscText)
        return SSC_OPERATORS[operator](a, b)
    end
    if operator in ("+", "-") && b isa Real && b == 0
        return a
    elseif operator == "+" && a isa Real && a == 0
        return b
    elseif operator == "*" && any(value -> value isa Real && value == 0, (a, b))
        return 0.0
    elseif operator in ("*", "/") && b isa Real && b == 1
        return a
    elseif operator == "*" && a isa Real && a == 1
        return b
    elseif operator == "/" && a isa Real && a == 0
        return 0.0
    end
    return SscText("$(value_text(a)) $(get(SSC_OPERATOR_TEXT, operator, operator)) $(value_text(b))")
end

# 숫자와 식이 섞인 행렬의 곱. C[i,j] = Σ A[i,k] B[k,j]에서 각 항에 기존 식의 단순화를 적용한다.
# 큰 내적도 괄호가 한쪽으로 깊어지지 않도록 두 부분씩 더한다.
function symbolic_product_entry(left, right, row, column, lower, upper)
    if lower == upper
        return combine_values("*", left[row, lower], right[lower, column])
    end
    middle = lower + (upper - lower) ÷ 2
    first_sum = symbolic_product_entry(left, right, row, column, lower, middle)
    last_sum = symbolic_product_entry(left, right, row, column, middle + 1, upper)
    return combine_values("+", first_sum, last_sum)
end

function symbolic_matrix_product(left, right)
    if ndims(left) > 2 || ndims(right) > 2
        throw(ArgumentError(".ssc: 기호 행렬 곱은 행과 열이 있는 배열에만 쓸 수 있습니다"))
    end
    # .ssc의 벡터는 열이다. 전치한 행벡터는 두 번째 차원을 이미 가지고 있다.
    rows = size(left, 1)
    inner = size(left, 2)
    columns = size(right, 2)
    if inner != size(right, 1)
        throw(DimensionMismatch(".ssc: 기호 행렬 곱의 안쪽 크기가 다릅니다 ($(inner), $(size(right, 1)))"))
    end
    if inner == 0
        return simplify(zeros(rows, columns))
    end
    result = Matrix{Any}(undef, rows, columns)
    for column in 1:columns, row in 1:rows
        result[row, column] = symbolic_product_entry(left, right, row, column, 1, inner)
    end
    return simplify(result)
end

function combine_arrays(operator, a, b)
    elementwise = startswith(operator, '.')
    operator = chopprefix(operator, ".")
    if a isa AbstractArray && b isa AbstractArray
        if operator == "*" && !elementwise && length(a) > 1 && length(b) > 1
            if is_symbolic(a) || is_symbolic(b)
                return symbolic_matrix_product(a, b)
            end
            return a * b
        end
        return simplify(combine_values.(operator, a, b))
    elseif a isa AbstractArray
        return simplify(map(item -> combine_values(operator, item, b), a))
    elseif b isa AbstractArray
        return simplify(map(item -> combine_values(operator, a, item), b))
    end
    return combine_values(operator, a, b)
end

simplify(value) = value
simplify(value::AbstractArray) = length(value) == 1 ? only(value) : value

function choose_value(condition, yes, no)
    if !isa(condition, SscText)
        return condition != 0 ? yes : no
    elseif yes isa Tuple
        return ntuple(k -> choose_value(condition, yes[k], no[k]), length(yes))
    elseif yes isa AbstractArray
        return choose_value.(Ref(condition), yes, no)
    elseif yes == no
        return yes
    end
    return SscText("$(value_text(condition)) ? $(value_text(yes)) : $(value_text(no))")
end

function lookup_name(environment, name)
    scope = environment
    while scope !== nothing
        if haskey(scope.names, name)
            return scope.names[name]
        end
        scope = scope.outer
    end
    return nothing
end

function force_value(lazy::SscLazy)
    if lazy.value !== nothing
        return lazy.value
    elseif lazy.busy
        throw(ArgumentError(".ssc: $(lazy.name)이 자기 자신을 씁니다"))
    end
    lazy.busy = true
    value = evaluate_node(lazy.expression, lazy.environment)
    if lazy.pick > 0
        value = value[lazy.pick]
    end
    if lazy.kind == :definition
        value = name_definition!(lazy.environment.instance, lazy.name, value)
    end
    lazy.busy = false
    lazy.value = value
    return value
end
force_value(value) = value

# 긴 식은 중간 값으로 이름을 붙여 글이 불어나지 않게 한다.
name_definition!(instance, name, value) = value
function name_definition!(instance, name, value::SscText)
    if occursin(r"^[\w.]+$", value.text)
        return value
    end
    instance.counter += 1
    label = "d$(instance.counter)_$name"
    instance.definitions[label] = value.text
    return SscText(label)
end
name_definition!(instance, name, value::AbstractArray) = map(item -> name_definition!(instance, name, item), value)

"식의 마디를 계산한다: 수, 배열, 논리값, 글 (열거 이름), SscText, 연결 자리, 하위 부품 가운데 하나다."
function evaluate_node(expression::SscNode, environment)
    kind, args = expression.kind, expression.args
    if kind == :number || kind == :string
        return args[1]
    elseif kind in (:name, :field)
        return read_value(evaluate_reference(expression, environment), environment)
    elseif kind == :binary
        return combine_arrays(args[1], evaluate_node(args[2], environment), evaluate_node(args[3], environment))
    elseif kind == :unary
        value = evaluate_node(args[2], environment)
        if args[1] == "-"
            return combine_arrays("*", -1.0, value)
        elseif args[1] == "~"
            return value isa SscText ? SscText("!$(value_text(value))") : value == 0
        end
        return value
    elseif kind == :transpose
        value = evaluate_node(args[1], environment)
        return value isa AbstractArray ? permutedims(value) : value
    elseif kind == :range
        last_value = evaluate_node(args[3], environment)
        if args[2].kind == :range
            first_value, step_value = (evaluate_node(part, environment) for part in args[2].args[2:3])
            return reshape(collect(Any, first_value:step_value:last_value), 1, :)
        end
        return reshape(collect(Any, evaluate_node(args[2], environment):last_value), 1, :)
    elseif kind == :matrix
        return evaluate_matrix(args, environment)
    elseif kind == :braces
        return evaluate_braces(args, environment)
    elseif kind == :choose
        return evaluate_choice(args, environment)
    elseif kind == :pick
        return force_value(args[1])
    elseif kind == :list
        return Tuple(evaluate_node(argument, environment) for argument in args)
    elseif kind == :index
        return evaluate_call(expression, environment)
    end
    throw(ArgumentError(".ssc: 계산할 수 없는 식 $kind"))
end

as_matrix(value) = value isa AbstractMatrix ? value : value isa AbstractVector ? reshape(value, :, 1) : fill(value, 1, 1)

function evaluate_matrix(rows, environment)
    if isempty(rows)
        return zeros(0, 0)
    end
    lines = [reduce(hcat, [as_matrix(evaluate_node(item, environment)) for item in row]) for row in rows]
    whole = reduce(vcat, lines)
    return length(whole) == 1 ? only(whole) : whole
end

# {값, '단위'}는 SI 값이다. {value = {값, '단위'}, priority = …}는 값만 읽는다.
function evaluate_braces(parts, environment)
    named = Dict(part.args[1].args[1] => part.args[2] for part in parts if part.kind == :named)
    if haskey(named, "value")
        return evaluate_node(named["value"], environment)
    end
    value = evaluate_node(parts[1], environment)
    if length(parts) < 2
        return value
    end
    unit = evaluate_node(parts[2], environment)
    offset = is_symbolic(value) ? 0.0 : get(AFFINE_UNITS, unit, 0.0)
    return combine_arrays("+", combine_arrays("*", value, unit_factor(unit)), offset)
end

function evaluate_choice(args, environment)
    if length(args) == 1
        return evaluate_node(args[1], environment)
    end
    condition = evaluate_node(args[1], environment)
    if !isa(condition, SscText)
        return condition != 0 ? evaluate_node(args[2], environment) : evaluate_choice(args[3:end], environment)
    end
    return choose_value(condition, evaluate_node(args[2], environment), evaluate_choice(args[3:end], environment))
end

# 이름과 `.`이 가리키는 것. 값으로 바꾸기 전의 연결 자리나 하위 부품일 수 있다.
function evaluate_reference(expression, environment)
    if expression.kind == :name
        name = expression.args[1]
        found = lookup_name(environment, name)
        if found !== nothing
            return force_value(found)
        elseif name == "time"
            return SscText("t")
        elseif name in ("true", "false")
            return name == "true"
        elseif name in ("pi", "inf", "Inf")
            return name == "pi" ? Float64(pi) : Inf
        end
        return SscPath(name)
    elseif expression.kind == :field
        return field_value(evaluate_reference(expression.args[1], environment), expression.args[2], environment)
    elseif expression.kind == :index
        base = evaluate_reference(expression.args[1], environment)
        if !isa(base, SscPath)
            return indexed_reference(base, expression.args[2:end], environment)
        end
    end
    return evaluate_node(expression, environment)
end

"아직 뜻을 모르는 점 이름 (파일, 열거, 함수)."
struct SscPath
    text::String
end

function read_value(value, environment)
    if value isa SscTerminal
        return terminal_signal(environment.instance, value)
    elseif value isa AbstractArray
        return map(item -> read_value(item, environment), value)
    elseif value isa SscPath
        if contains(value.text, ".enum.") || !isempty(findall('.', value.text))
            return String(last(split(value.text, '.')))
        end
        return value.text   # interpolation = linear 같은 선택 이름
    end
    return value
end

function field_value(base, name, environment)
    if base isa SscPath
        return SscPath("$(base.text).$name")
    elseif base isa AbstractArray
        return map(item -> field_value(item, name, environment), base)
    elseif base isa SscTerminal
        return terminal_field(environment.instance, base, name)
    elseif base isa SscInstance
        found = get(base.environment.names, name, nothing)
        if found === nothing
            throw(ArgumentError(".ssc: $(base.path)에 $(name)이 없습니다"))
        end
        value = force_value(found)
        return is_symbolic(value) ? import_value!(environment.instance, base, name, value) : value
    end
    throw(ArgumentError(".ssc: '.$name'을 읽을 수 없습니다"))
end

port_label(name) = name in ("t", "pi", "der", "lookup", "end", "in", "for", "if", "do") ? name * "_" : name

# 연결 자리의 위치량이나 분야 매개변수.
function terminal_field(instance, terminal, name)
    domain = terminal.domain
    if haskey(domain.variables, name)
        return SscText(port_label(terminal.name) * domain.variables[name])
    end
    source = get(instance.library.terminal_sources, terminal.id, "")
    # 습기·미량 기체 원천의 분야는 이어진 습공기 체적의 물성 값을 그대로 쓴다.
    owner = replace(domain.name, "moist_air_mixture_source" => "moist_air_mixture")
    if haskey(instance.library.domain_values, (owner, name, source))
        return force_value(instance.library.domain_values[(owner, name, source)])
    elseif haskey(domain.parameters, name)
        return force_value(domain.parameters[name])
    end
    throw(ArgumentError(".ssc: 분야 $(domain.name)에 $(name)이 없습니다"))
end

# 자기 신호 포트는 이름으로, 하위 부품의 신호 포트는 같은 마디에 이은 새 입력으로 읽는다.
function terminal_signal(instance, terminal)
    if terminal.domain != "signal"
        return terminal
    end
    known = findfirst(own -> own.id == terminal.id, instance.terminals)
    if known !== nothing
        return SscText(port_label(instance.terminals[known].name))
    end
    label = "seen_$(length(instance.terminals) + 1)"
    # 하위 부품의 이어지지 않은 입력을 식에 쓰면 바깥 부품이 그 값을 정한다.
    drives = !terminal.drives && !any(pair -> terminal.id in pair, instance.library.joins)
    push!(instance.terminals, SscTerminal(terminal.id, label, "signal", drives))
    return SscText(label)
end

# 하위 부품의 변수는 하위 부품에 신호 출력을 더해 가져온다.
function import_value!(instance, child, name, value)
    if value isa AbstractArray
        return map(enumerate(value)) do (k, item)
            import_value!(instance, child, "$(name)_$k", item)
        end
    end
    id = "$(child.path)@shown_$name"
    if !any(terminal -> terminal.id == id, child.terminals)
        push!(child.terminals, SscTerminal(id, "shown_$name", "signal", true))
        push!(child.equations, "shown_$name == $(value_text(value))")
    end
    return SscTerminal(id, "shown_$name", "signal", true)
end

# 한 값의 첨자도 1×1 배열과 같다. 같은 식을 다시 평가하면 범위 밖 번호에서 끝없이 재귀한다.
function indexed_reference(target, arguments, environment)
    if target isa AbstractArray
        return index_array(target, arguments, environment)
    end
    if isempty(arguments)
        throw(ArgumentError(".ssc: 한 값의 첨자가 비었습니다"))
    end
    values = as_matrix(target)
    try
        return index_array(values, arguments, environment)
    catch problem
        if problem isa BoundsError && problem.a === values
            throw(ArgumentError(".ssc: 한 값의 첨자가 1×1 범위를 벗어났습니다"))
        end
        rethrow()
    end
end

function index_array(values, arguments, environment)
    indices = map(enumerate(arguments)) do (axis, argument)
        if argument.kind == :all
            return Colon()
        end
        # `end`는 그 자리의 마지막 번호다.
        last_index = Float64(length(arguments) == 1 ? length(values) : size(values, axis))
        scope = SscEnvironment(Dict{String, Any}("end" => last_index), environment, environment.instance)
        index = evaluate_node(argument, scope)
        return index isa AbstractArray ? vec(Int.(index)) : Int(index)
    end
    if length(indices) == 1 && !isa(indices[1], Int) && size(values, 1) == 1 && !isa(indices[1], Colon)
        return values[1:1, indices[1]]
    elseif length(indices) == 2 && indices[1] isa Int && !isa(indices[2], Int)
        return as_matrix(values)[indices[1]:indices[1], indices[2]]
    end
    return values[indices...]
end

# ---- 함수 ----

const SSC_MATH = Dict{String, Any}("sqrt" => sqrt, "exp" => exp, "log" => log, "log10" => log10, "sin" => sin, "cos" => cos,
    "tan" => tan, "asin" => asin, "acos" => acos, "atan" => atan, "sinh" => sinh, "cosh" => cosh, "tanh" => tanh,
    "abs" => abs, "sign" => sign, "floor" => floor, "ceil" => ceil)
const SSC_COMPARISONS = Dict("ge" => ">=", "gt" => ">", "le" => "<=", "lt" => "<", "eq" => "==", "ne" => "~=", "and" => "&",
    "or" => "|", "power" => "^", "times" => "*", "plus" => "+", "minus" => "-", "rdivide" => "/")

function map_symbolic(name, value)
    if value isa AbstractArray
        return map(item -> map_symbolic(name, item), value)
    end
    return value isa SscText ? SscText("$name($(value.text))") : SSC_MATH[name](value)
end

function evaluate_call(expression, environment)
    base = expression.args[1]
    arguments = expression.args[2:end]
    target = evaluate_reference(base, environment)
    if !isa(target, SscPath)
        return read_value(indexed_reference(target, arguments, environment), environment)
    end
    name = target.text
    if name == "der"
        return derivative_text!(environment.instance, evaluate_node(arguments[1], environment))
    elseif name == "tablelookup"
        return lookup_text!(environment.instance, arguments, environment)
    elseif name == "delay"
        return delay_text(arguments, environment)
    elseif name == "value"
        unit = evaluate_node(arguments[2], environment)
        value = evaluate_node(arguments[1], environment)
        return combine_arrays("/", combine_arrays("-", value, get(AFFINE_UNITS, unit, 0.0)), unit_factor(unit))
    end
    values = Any[evaluate_node(argument, environment) for argument in arguments if argument.kind != :named]
    if name == "simscape.library.thermal_liquid.invalidBoundaryReplace"
        return checked_property_table(values...)
    elseif name == "HVAC.computeUA"
        return cross_flow_conductance(values...)
    elseif haskey(SSC_MATH, name)
        return map_symbolic(name, values[1])
    elseif haskey(SSC_COMPARISONS, name)
        return combine_arrays(SSC_COMPARISONS[name], values...)
    end
    builtin = builtin_function(name, values)
    return builtin === nothing ? call_function(name, values, environment) : builtin
end

# delay(식, 지연 시간, History = 시작 전의 값, MaximumDelay = 최대 지연).
function delay_text(arguments, environment)
    named = Dict(argument.args[1].args[1] => evaluate_node(argument.args[2], environment)
        for argument in arguments if argument.kind == :named)
    operand, delay = (evaluate_node(argument, environment) for argument in arguments if argument.kind != :named)
    maximum_delay = get(named, "MaximumDelay", delay)
    parts = haskey(named, "History") ? [operand, delay, maximum_delay, named["History"]] : [operand, delay, maximum_delay]
    return SscText("delay($(join(value_text.(parts), ", ")))")
end

# 유효 범위 밖의 점을 다시 채우는 Simscape 내장 함수. 모든 점이 유효하면 표를 그대로 돌려준다.
function checked_property_table(table, T, p, T_min, T_max, p_min, p_max, validity)
    if any(<=(0), validity) || minimum(T) < T_min || maximum(T) > T_max || minimum(p) < p_min || maximum(p) > p_max
        throw(ArgumentError(".ssc: 유효하지 않은 점이 있는 물성표는 옮기지 않습니다"))
    end
    return table
end

# 서로 섞이지 않는 직교류 열교환기의 UA: 열량과 입구 온도에서 효율-NTU 식을 거꾸로 푼다 (예제가 .m 함수로 부른다).
function cross_flow_conductance(heat_flow, first_capacity, second_capacity, first_temperature, second_temperature)
    smaller, larger = minmax(abs(first_capacity), abs(second_capacity))
    ratio = smaller / larger
    target = min(abs(heat_flow) / (smaller * abs(first_temperature - second_temperature)), 0.999)
    effectiveness(units) = 1 - exp(units^0.22 / ratio * (exp(-ratio * units^0.78) - 1))
    low, high = 0.0, 1e4
    while high - low > 1e-15 * high
        middle = (low + high) / 2
        if middle in (low, high)
            break
        elseif effectiveness(middle) < target
            low = middle
        else
            high = middle
        end
    end
    return smaller * high
end

# 행과 열을 정할 수 있는 상수만 받는다. 부품 식의 미지수로 배열을 미리 만들 수는 없다.
function array_dimension(value)
    if !isa(value, Real) || !isinteger(value) || value < 0 || value > typemax(Int)
        throw(ArgumentError(".ssc: 배열 크기는 음이 아닌 정수여야 합니다"))
    end
    return Int(value)
end

# size와 reshape, repmat은 모두 열을 먼저 채우는 순서와 같은 차원 표기를 쓴다.
function array_dimensions(arguments; square=true)
    if isempty(arguments)
        throw(ArgumentError(".ssc: 배열의 크기가 필요합니다"))
    end
    if length(arguments) == 1
        shape = only(arguments)
        if shape isa AbstractArray
            if ndims(shape) != 2 || size(shape, 1) != 1 || length(shape) < 2
                throw(ArgumentError(".ssc: 배열 크기는 행벡터여야 합니다"))
            end
            return Tuple(array_dimension(value) for value in shape)
        elseif !square
            throw(ArgumentError(".ssc: reshape에 행과 열의 크기가 필요합니다"))
        end
        width = array_dimension(shape)
        return (width, width)
    end
    return Tuple(array_dimension(value) for value in arguments)
end

# 한 값은 1×1, 한 줄로 잘라 낸 열은 N×1이다. 세 번째 축부터는 이미 정해진 모양을 쓴다.
function shaped_array(value)
    if value isa AbstractArray && ndims(value) > 2
        return value
    end
    return as_matrix(value)
end

function shaped_result(source, dimensions)
    if prod(big.(dimensions)) != length(source)
        throw(ArgumentError(".ssc: reshape 전후의 원소 수가 다릅니다"))
    end
    return simplify(reshape(source, dimensions))
end

# 신호 배열의 최솟값과 최댓값에서 수치가 정해지지 않은 항은 식으로 남긴다.
function extreme_pair(name, left, right)
    if left isa SscText || right isa SscText
        return SscText("$name($(value_text(left)), $(value_text(right)))")
    elseif name == "min"
        return min(left, right)
    end
    return max(left, right)
end

function builtin_function(name, values)
    first_value = values[1]
    if name in ("min", "max") && length(values) == 2
        return broadcast((left, right) -> extreme_pair(name, left, right), values[1], values[2])
    elseif name in ("min", "max", "sum", "prod")
        operation = Dict("min" => minimum, "max" => maximum, "sum" => sum, "prod" => prod)[name]
        if is_symbolic(first_value) && name in ("min", "max")
            if first_value isa SscText
                return first_value
            elseif length(values) != 1 || count(>(1), size(first_value)) > 1
                throw(ArgumentError(".ssc: 신호의 최솟값과 최댓값은 벡터 하나만 지원합니다"))
            end
            return foldl((left, right) -> extreme_pair(name, left, right), first_value)
        end
        if is_symbolic(first_value) && name == "sum"
            return foldl((a, b) -> combine_values("+", a, b), first_value)
        end
        return operation(first_value)
    elseif name == "isfinite"
        if length(values) != 1 || is_symbolic(first_value)
            throw(ArgumentError(".ssc: isfinite에는 수치로 정해진 인수 하나가 필요합니다"))
        end
        return isfinite.(first_value)
    elseif name in ("all", "any")
        return name == "all" ? all(!=(0), first_value) : any(!=(0), first_value)
    elseif name == "length"
        array = shaped_array(first_value)
        return isempty(array) ? 0.0 : Float64(maximum(size(array)))
    elseif name == "numel"
        return Float64(length(shaped_array(first_value)))
    elseif name == "size"
        matrix = shaped_array(first_value)
        if length(values) == 1
            # size(A)는 [행 수, 열 수]를 담은 행벡터다. 스칼라도 1×1로 본다.
            return reshape(Float64.(collect(size(matrix))), 1, :)
        elseif length(values) != 2
            throw(ArgumentError(".ssc: size의 인수는 한 개 또는 두 개여야 합니다"))
        end
        axis = array_dimension(values[2])
        if axis == 0
            throw(ArgumentError(".ssc: 축 번호는 1부터 시작합니다"))
        end
        return Float64(size(matrix, axis))
    elseif name in ("ones", "zeros")
        value = name == "ones" ? 1.0 : 0.0
        dimensions = array_dimensions(values)
        return simplify(fill(value, dimensions))
    elseif name == "repmat"
        copies = array_dimensions(values[2:end])
        return repeat(shaped_array(first_value), copies...)
    elseif name == "reshape"
        dimensions = array_dimensions(values[2:end]; square=false)
        return shaped_result(shaped_array(first_value), dimensions)
    elseif name in ("diff", "cumsum")
        # 차례 차이와 누적 합은 벡터의 방향이나 주어진 축을 따른다.
        table = Float64.(as_matrix(first_value))
        axis = length(values) > (name == "diff" ? 2 : 1) ? Int(values[end]) : size(table, 1) == 1 ? 2 : 1
        return name == "diff" ? diff(table; dims=axis) : cumsum(table; dims=axis)
    elseif name == "mod"
        return mod(first_value, values[2])
    elseif name == "not"
        return first_value isa SscText ? SscText("!$(value_text(first_value))") : first_value == 0
    elseif name in ("double", "int32", "logical", "convert", "integerround")
        return first_value
    elseif name == "atan2"
        return any(is_symbolic, values) ? SscText("atan2($(value_text(values[1])), $(value_text(values[2])))") :
            atan(values...)
    end
    return nothing
end

function call_function(name, values, environment)
    instance = environment.instance
    file = nothing
    local_functions = lookup_name(environment, "#functions")
    if local_functions !== nothing
        position = findfirst(item -> item.name == name, local_functions)
        file = position === nothing ? nothing : local_functions[position]
    end
    file = something(file, find_file(instance.library, name), Some(nothing))
    if file === nothing || file.kind != "function"
        throw(ArgumentError(".ssc: 함수 $(name)을 찾지 못했습니다"))
    end
    # 파일 안의 함수는 같은 파일의 다른 함수를 부를 수 있다.
    functions = isempty(file.functions) ? something(local_functions, []) : file.functions
    inner = SscEnvironment(Dict{String, Any}("#functions" => functions), nothing, instance)
    for (argument, value) in zip(file.header, values)
        inner.names[argument] = value
    end
    for section in file.sections, item in section.items
        declare_lazy!(inner, item, :definition)
    end
    results = [force_value(inner.names[result]) for result in file.results]
    return length(results) == 1 ? results[1] : Tuple(results)
end

function derivative_text!(instance, value)
    if value isa AbstractArray
        return map(item -> derivative_text!(instance, item), value)
    elseif value isa Real
        return 0.0
    elseif !haskey(instance.starts, value.text)
        throw(ArgumentError(".ssc: 변수가 아닌 식 $(value.text)의 미분은 옮기지 않습니다"))
    end
    push!(instance.states, value.text)
    return SscText("der($(value.text))")
end

function lookup_text!(instance, arguments, environment)
    options = Dict(argument.args[1].args[1] => evaluate_node(argument.args[2], environment)
        for argument in arguments if argument.kind == :named)
    if get(options, "interpolation", "linear") != "linear"
        throw(ArgumentError(".ssc: 부드러운 표 보간은 옮기지 않습니다"))
    end
    values = [evaluate_node(argument, environment) for argument in arguments if argument.kind != :named]
    axes_count = (length(values) - 1) ÷ 2
    names = map(values[1:axes_count+1]) do table
        label = findfirst(==(table), instance.tables)
        if label === nothing
            label = "table$(length(instance.tables) + 1)"
            instance.tables[label] = table
        end
        label
    end
    queries = values[axes_count+2:end]
    if !any(is_symbolic, queries) && length(as_matrix(queries[1])) == 1
        table = NuriNetwork.LookupTable([vec(Float64.(grid)) for grid in values[1:axes_count]],
            axes_count == 1 ? vec(Float64.(values[2])) : Float64.(values[axes_count+1]),
            Symbol(get(options, "extrapolation", "linear")))
        return first(NuriNetwork.table_value(table, Tuple(Float64.(queries))))
    end
    return SscText("lookup($(join([names; value_text.(queries)], ", ")), \"$(get(options, "extrapolation", "linear"))\")")
end

# ---- 부품 만들기 ----

function declare_lazy!(environment, item::SscDeclaration, kind)
    target = item.target
    if target.kind == :matrix
        whole = SscLazy(item.value, environment, 0, :parameter, "", nothing, false)
        for (k, entry) in enumerate(reduce(vcat, target.args))
            name = entry.args[1]
            environment.names[name] = SscLazy(node(:pick, whole), environment, k, kind, name, nothing, false)
        end
        return nothing
    end
    name = target.args[1]
    environment.names[name] = SscLazy(item.value, environment, 0, kind, name, nothing, false)
    return nothing
end

# 분야 파일에 적힌 매개변수의 기본값. 물성 블록이 값을 주지 않은 것 (단위 등)에 쓴다.
function domain_defaults(library, name)
    parameters = Dict{String, Any}()
    file = find_file(library, name)
    if file !== nothing
        environment = SscEnvironment(parameters, nothing, nothing)
        for section in file.sections, item in section.items
            section.kind == "parameters" && declare_lazy!(environment, item, :parameter)
        end
    end
    return parameters
end

function domain_of(library, name)
    return get!(library.domains, name) do
        for (path, kind) in ("foundation.electrical.electrical" => "electrical", "foundation.thermal.thermal" => "thermal",
                "foundation.mechanical.rotational.rotational" => "rotational", "foundation.gas.gas" => "gas",
                "foundation.mechanical.translational.translational" => "translational",
                "foundation.magnetic.magnetic" => "magnetic", "foundation.thermal_liquid.thermal_liquid" => "thermal_liquid",
                "foundation.two_phase_fluid.two_phase_fluid" => "two_phase", "foundation.moist_air.moist_air" => "moist_air_mixture",
                "foundation.moist_air.moist_air_source" => "moist_air_mixture_source")
            if name == path
                rows = NuriNetwork.EQUATION_PORT_KINDS[kind]
                return SscDomain(kind, [("", kind)], Dict(row[2] => "." * row[2] for row in rows),
                    Dict(row[3] => "." * row[3] for row in rows), domain_defaults(library, name))
            end
        end
        file = find_file(library, name)
        if file === nothing || file.kind != "domain"
            throw(ArgumentError(".ssc: 분야 $(name)을 찾지 못했습니다"))
        end
        across, through, parameters = String[], String[], Dict{String, Any}()
        environment = SscEnvironment(parameters, nothing, nothing)
        for section in file.sections, item in section.items
            if section.kind == "variables"
                push!(contains(section.attributes, "Balancing=true") ? through : across, item.target.args[1])
            elseif section.kind == "parameters"
                declare_lazy!(environment, item, :parameter)
            end
        end
        label = replace(name, "." => "_")
        return SscDomain(name, [("_$variable", "custom $(label)_$variable") for variable in across],
            Dict(variable => "_$variable.e" for variable in across),
            Dict(flow => "_$variable.q" for (flow, variable) in zip(through, across)), parameters)
    end
end

# 부품에 줄 값: 이름 => 값, `이름.priority` 같은 키는 시작값의 뜻만 바꾼다.
function build_instance(library, file, path, overrides)
    environment = SscEnvironment(Dict{String, Any}("#functions" => file.functions, "#imports" => file.imports), nothing, Ref{Any}())
    instance = SscInstance(path, library, environment, [], Dict(), Dict(), Dict(), Set(), Dict(), Dict(), Dict(), [], 0, [], Set(), Set(), [], [])
    environment = SscEnvironment(environment.names, nothing, instance)
    instance.environment = environment
    collect_sections!(instance, file, environment, overrides)
    return instance
end

function collect_sections!(instance, file, environment, overrides)
    if !isempty(file.base)
        base = find_file(instance.library, file.base)
        if base === nothing
            throw(ArgumentError(".ssc: 바탕 부품 $(file.base)을 찾지 못했습니다"))
        end
        collect_sections!(instance, base, environment, overrides)
    end
    # 선언을 모두 읽은 뒤 연결과 식을 읽는다.
    later = Tuple{SscSection, SscEnvironment}[]
    # 포트의 개수처럼 뒤에 적은 매개변수를 쓰는 선언이 있어 매개변수를 먼저 읽는다.
    walk_sections!(instance, file.sections, environment, overrides, nothing)
    walk_sections!(instance, file.sections, environment, overrides, later)
    order = Dict("branches" => 1, "connections" => 2, "equations" => 3, "modecharts" => 4)
    for (section, scope) in sort!(later; by=entry -> order[first(entry).kind])
        if section.kind == "branches"
            foreach(item -> add_branch!(instance, item, scope), section.items)
        elseif section.kind == "connections"
            foreach(item -> add_connection!(instance, item, scope), section.items)
        elseif section.kind == "modecharts"
            foreach(chart -> add_mode_chart!(instance, chart, scope), section.items)
        else
            foreach(pair -> add_equation!(instance, pair...), statement_equations(instance, section.items, scope))
        end
    end
    return nothing
end

function walk_sections!(instance, sections, environment, overrides, later)
    for section in sections
        kind = section.kind
        if later === nothing && kind ∉ ("if", "parameters", "intermediates")
            continue
        elseif later !== nothing && kind in ("parameters", "intermediates")
            continue
        elseif kind == "for"
            for index in evaluate_node(section.items[1], environment)
                scope = SscEnvironment(Dict{String, Any}(section.attributes => Float64(index)), environment, instance)
                walk_sections!(instance, section.items[2], scope, overrides, later)
            end
        elseif kind == "if"
            items = section.items
            position = 1
            while position < length(items) && evaluate_node(items[position], environment) == 0
                position += 2
            end
            if position <= length(items)
                walk_sections!(instance, items[position < length(items) ? position + 1 : position], environment, overrides, later)
            end
        elseif kind in ("branches", "connections", "equations", "modecharts")
            push!(later, (section, environment))
        elseif kind == "annotations"
            read_sides!(instance, section.items[1])
        elseif kind in SSC_DECLARATIONS
            # 온도의 차이인 매개변수 (Conversion = relative)는 섭씨의 0도를 더하지 않는다.
            values = contains(section.attributes, "relative") ? difference_values(overrides) : overrides
            member_kind = kind == "variables" && contains(section.attributes, "Event=true") ? "event_variables" : kind
            foreach(item -> declare_member!(instance, member_kind, item, environment, values), section.items)
        else
            throw(ArgumentError(".ssc: '$kind' 절은 옮기지 않습니다"))
        end
    end
    return nothing
end

difference_values(overrides) = merge(overrides, Dict(chopprefix(key, "#difference ") => value for (key, value) in overrides
    if startswith(key, "#difference ")))

# annotations의 `[a, b] : Side = left`.
function read_sides!(instance, tokens)
    for position in eachindex(tokens)
        if tokens[position].text == "Side" && position + 2 <= length(tokens)
            back = position - 2
            while back >= 1 && tokens[back].text != ";" && tokens[back].kind != :newline
                if tokens[back].kind == :name
                    instance.sides[tokens[back].text] = lowercase(tokens[position + 2].text)
                end
                back -= 1
            end
        end
    end
    return nothing
end

label_side(label) = (found = match(r":\s*(left|right|top|bottom)\s*$"i, label)) === nothing ? "" : lowercase(found[1])

function declare_member!(instance, kind, item, environment, overrides)
    target = item.target
    name = target.kind == :index ? target.args[1].args[1] : target.kind == :matrix ? "" : target.args[1]
    names = instance.environment.names
    if kind == "parameters"
        if haskey(overrides, name)
            names[name] = named_choice(item.value, overrides[name])
        else
            declare_lazy!(instance.environment, item, :parameter)
        end
    elseif kind == "intermediates"
        declare_lazy!(instance.environment, item, :definition)
    elseif kind == "event_variables"
        return nothing    # 모드에 들어갈 때 값을 받는다 (`add_mode_chart!`).
    elseif kind == "nodes"
        path = evaluate_node_type(item.value, environment)
        names[name] = map_value(path) do suffix, type
            terminal = SscTerminal("$(instance.path)@$name$suffix", name * suffix, domain_of(instance.library, type), false)
            push!(instance.terminals, terminal)
            terminal
        end
        instance.sides[name] = get(instance.sides, name, label_side(item.label))
    elseif kind in ("inputs", "outputs")
        start = item.value === nothing ? 0.0 : evaluate_node(item.value, environment)
        names[name] = map_value(start) do suffix, value
            terminal = SscTerminal("$(instance.path)@$name$suffix", name * suffix, "signal", kind == "outputs")
            if value isa Real && value != 0
                instance.signal_starts[port_label(name * suffix)] = Float64(value)
            end
            push!(instance.terminals, terminal)
            terminal
        end
        side = label_side(item.label)
        instance.sides[name] = get(instance.sides, name, isempty(side) && kind == "outputs" ? "right" : side)
    elseif kind == "variables"
        value = haskey(overrides, name) ? overrides[name] : haskey(overrides, "$name.value") ? overrides["$name.value"] :
            evaluate_node(item.value, instance.environment)
        # 블록에서 고른 우선순위가 `.ssc`의 우선순위를 대신한다.
        fixed = haskey(overrides, "#priority $name") ? overrides["#priority $name"] == "High" :
            haskey(overrides, "$name.value") || has_high_priority(item.value)
        names[name] = map_value(force_value(value)) do suffix, start
            label = port_label(name) * suffix
            fixed && push!(instance.targets, label)
            instance.starts[label] = Float64(start)
            SscText(label)
        end
    elseif kind == "components"
        declare_child!(instance, item, name, environment)
    end
    return nothing
end

function has_high_priority(expression)
    return expression.kind == :braces && any(expression.args) do part
        part.kind == :named && part.args[1].args[1] == "priority" && part.args[2].args[end] == "high"
    end
end

# 넷리스트가 열거 값을 번호로 적었으면 이름으로 바꾼다.
const ENUM_NAMES = Dict("math_function" => MATH_CHOICES, "interpolation" => ["linear", "smooth"],
    "extrapolation" => ["linear", "nearest", "error"], "gas_spec" => ["perfect_gas", "semiperfect_gas", "real_gas"], "T_range_G" => ["from_props", "min_max"],
    "pT_region_G" => ["from_props", "min_max", "validity_matrix"], "pT_region_TL" => ["min_max", "validity_matrix"],
    "table_dimensions_TL" => ["two_dimensional", "one_dimensional"],
    "rho_parameterization_2D" => ["rho_beta_alpha", "rho_table", "rho_reference"], "rho_parameterization_1D" => ["rho_vector", "rho_reference"],
    "u_parameterization_2D" => ["u_cp", "u", "cp"], "u_parameterization_1D" => ["u", "cp"],
    "trace_gas_model" => ["none", "track_fraction", "track_properties"])

"번호의 뜻을 모르는 열거 값. 견주어 보려고 하면 멈춘다. 그냥 두면 틀린 갈래의 식을 조용히 고른다."
struct UnknownChoice
    default::String
    number::Float64
end

named_choice(expression, value) = value
function named_choice(expression, value::Real)
    if expression.kind == :field && expression.args[1].kind == :field && expression.args[1].args[1].args[end] == "enum"
        choices = get(ENUM_NAMES, expression.args[1].args[2], nothing)
        number = endswith(expression.args[1].args[2], "_TL") ? value + 1 : value    # 열액체의 열거는 0부터 센다.
        return choices === nothing || number ∉ eachindex(choices) ? UnknownChoice(expression.args[2], value) : choices[Int(number)]
    end
    return value
end

# 배열이면 원소마다 `_번호`를 붙여 만든다.
function map_value(make, value)
    if value isa AbstractArray && length(value) > 1
        return reshape(Any[make("_$k", item) for (k, item) in enumerate(value)], size(value))
    end
    return make("", value isa AbstractArray ? only(value) : value)
end

# 분야 이름이나 repmat(분야, 1, n).
function evaluate_node_type(expression, environment)
    if expression.kind == :index && expression.args[2].kind == :named
        # 물성 블록의 마디는 분야의 매개변수 값을 준다.
        path = evaluate_node_type(expression.args[1], environment)
        domain = domain_of(environment.instance.library, path).name
        for argument in expression.args[2:end]
            value = SscLazy(argument.args[2], environment, 0, :parameter, argument.args[1].args[1], nothing, false)
            for source in ("", environment.instance.path)
                environment.instance.library.domain_values[(domain, argument.args[1].args[1], source)] = value
            end
        end
        return path
    elseif expression.kind == :index
        counts = [Int(evaluate_node(argument, environment)) for argument in expression.args[3:end]]
        return fill(evaluate_node_type(expression.args[2], environment), counts...)
    end
    return resolve_path(evaluate_reference(expression, environment).text, environment)
end

# import로 줄인 이름을 원래 경로로 되돌린다.
function resolve_path(name, environment)
    for path in something(lookup_name(environment, "#imports"), String[])
        if endswith(path, ".*")
            candidate = chopsuffix(path, "*") * name
            if find_file(environment.instance.library, candidate) !== nothing
                return candidate
            end
        elseif endswith(path, "." * name)
            return path
        end
    end
    return name
end

function declare_child!(instance, item, name, environment)
    call = item.value
    type, arguments = call.kind == :index ? (call.args[1], call.args[2:end]) : (call, [])
    path = resolve_path(evaluate_reference(type, environment).text, environment)
    file = find_file(instance.library, path)
    if file === nothing
        throw(ArgumentError(".ssc: 하위 부품 $(path)을 찾지 못했습니다"))
    end
    overrides = Dict{String, Any}()
    for argument in arguments
        target = argument.args[1]
        if target.kind == :field
            key = "$(target.args[1].args[1]).$(target.args[2])"
            if target.args[2] == "value"
                overrides[key] = evaluate_node(argument.args[2], environment)
            end
        else
            overrides[target.args[1]] = evaluate_node(argument.args[2], environment)
        end
    end
    names = instance.environment.names
    if item.target.kind == :index
        index = Int(evaluate_node(item.target.args[2], environment))
        child = build_instance(instance.library, file, "$(instance.path)/$name$index", overrides)
        list = get!(() -> Matrix{Any}(undef, 1, 0), names, name)
        names[name] = index > size(list, 2) ? hcat(list, reshape(Any[child], 1, 1)) : list
    else
        child = build_instance(instance.library, file, "$(instance.path)/$name", overrides)
        names[name] = child
    end
    push!(instance.children, child)
    return nothing
end

function add_branch!(instance, item, environment)
    variable, from, to = item
    texts = as_matrix(evaluate_node(variable, environment))
    for (ending, sign) in ((from, ""), (to, "-"))
        if ending === nothing
            continue
        end
        terminals = as_matrix(evaluate_reference(ending.args[1], environment))
        for (terminal, text) in zip(terminals, texts)
            flow = port_label(terminal.name) * terminal.domain.flows[ending.args[2]]
            push!(get!(instance.flows, flow, String[]), sign * value_text(text))
        end
    end
    return nothing
end

function add_connection!(instance, statement, environment)
    kind, call = statement
    if kind != :call || call.kind != :index || call.args[1].args[1] != "connect"
        throw(ArgumentError(".ssc: 연결 절에서 connect만 읽습니다"))
    end
    ends = map(call.args[2:end]) do argument
        vec(as_matrix(evaluate_connection(argument, environment)))
    end
    count = maximum(length, ends)
    if any(list -> length(list) != 1 && length(list) != count, ends)
        throw(DimensionMismatch(".ssc: 연결할 단자 수가 다릅니다"))
    end
    for k in 1:count
        selected = [length(list) == 1 ? list[1] : list[k] for list in ends]
        joined = filter(!isnothing, selected)
        if isempty(joined)
            throw(ArgumentError(".ssc: 연결에 접지만 있습니다"))
        end
        for terminal in joined
            if any(own -> own.id == terminal.id && own.drives, instance.terminals)
                push!(instance.passed, terminal.id)
            end
        end
        suffixes = joined[1].domain == "signal" ? [""] : first.(joined[1].domain.ports)
        for suffix in suffixes
            ids = [terminal.id * suffix for terminal in joined]
            if any(isnothing, selected)
                push!(ids, "ground")
            end
            foreach(other -> push!(instance.library.joins, (ids[1], other)), ids[2:end])
        end
    end
    return nothing
end

function evaluate_connection(argument, environment)
    if argument.kind == :ground
        return nothing
    elseif argument.kind == :index && argument.args[1].kind == :name && argument.args[1].args[1] == "repmat"
        # 연결 자리와 접지는 신호 식으로 바꾸지 않고 단자 배열로 복제한다.
        terminals = as_matrix(evaluate_connection(argument.args[2], environment))
        counts = [evaluate_node(item, environment) for item in argument.args[3:end]]
        copies = array_dimensions(counts)
        return repeat(terminals, copies...)
    elseif argument.kind == :matrix
        return reduce(vcat, [reduce(hcat, [as_matrix(evaluate_connection(item, environment)) for item in row]) for row in argument.args])
    end
    return evaluate_reference(argument, environment)
end

# 문장들을 (왼쪽, 오른쪽) 값의 목록으로 펼친다. 조건이 풀이 때 정해지면 갈래의 식을 하나로 합친다.
function statement_equations(instance, statements, environment)
    equations = Tuple{Any, Any}[]
    for statement in statements
        kind = statement[1]
        if kind == :equation
            pass_start!(statement[2], statement[3], environment)
            pass_start!(statement[3], statement[2], environment)
            left = as_matrix(evaluate_node(statement[2], environment))
            right = as_matrix(evaluate_node(statement[3], environment))
            for k in 1:max(length(left), length(right))
                push!(equations, (left[min(k, end)], right[min(k, end)]))
            end
        elseif kind == :let
            scope = SscEnvironment(Dict{String, Any}(), environment, instance)
            foreach(item -> declare_lazy!(scope, item, :definition), statement[2])
            append!(equations, statement_equations(instance, statement[3], scope))
        elseif kind == :if
            append!(equations, branch_equations(instance, statement[2], environment))
        end
    end
    return equations
end

# `하위 부품.변수 == 변수`이고 변수의 시작값이 꼭 지킬 값이면 하위 부품도 그 값에서 시작한다.
function pass_start!(inner, own, environment)
    instance = environment.instance
    if inner.kind != :field || own.kind != :name || own.args[1] ∉ instance.targets
        return nothing
    end
    child = evaluate_reference(inner.args[1], environment)
    if child isa SscInstance && haskey(child.starts, inner.args[2])
        child.starts[inner.args[2]] = instance.starts[own.args[1]]
    end
    return nothing
end

function branch_equations(instance, items, environment)
    if isempty(items)
        return Tuple{Any, Any}[]
    elseif length(items) == 1
        return statement_equations(instance, items[1], environment)
    end
    condition = evaluate_node(items[1], environment)
    if !isa(condition, SscText)
        return condition != 0 ? statement_equations(instance, items[2], environment) :
            branch_equations(instance, items[3:end], environment)
    end
    yes = statement_equations(instance, items[2], environment)
    no = branch_equations(instance, items[3:end], environment)
    if length(yes) != length(no)
        if isempty(yes) || isempty(no)
            return Tuple{Any, Any}[]    # 갈래에 assert만 있다.
        end
        throw(ArgumentError(".ssc: 갈래마다 식의 수가 다릅니다"))
    end
    return [(choose_value(condition, combine_values("-", a...), combine_values("-", b...)), 0.0) for (a, b) in zip(yes, no)]
end

"""
    add_mode_chart!(instance, chart, environment)

모드 차트를 식 부품의 모드와 전환으로 바꾼다. 모드마다 다른 식은 모드 번호로 고르는 식 하나로 모은다.
`A -> B -> C`처럼 순간만 지나는 모드 B는 그 식 `속도 == 값`을 전환의 속도로 쓴다. 속도가 일정한 값으로 묶이는 모드로
들어가는 전환도 속도를 그 값에 맞춘다.
"""
function add_mode_chart!(instance, chart, environment)
    if !isempty(instance.modes)
        throw(ArgumentError(".ssc: 모드 차트는 하나만 옮깁니다"))
    end
    modes = Dict(mode[1] => mode for mode in chart.modes)
    passing = Set(name for (path, _) in chart.transitions for name in path[2:end-1])
    append!(instance.modes, first.(chart.modes))
    flow_texts = Set(chopprefix(text, "-") for texts in values(instance.flows) for text in texts)
    # 모드의 식 `왼쪽 == 오른쪽`에서 오른쪽을 전환의 속도로 읽는다. 왼쪽이 흐름량이면 속도가 아니다.
    function fixed_velocity(name, scope)
        pairs = statement_equations(instance, modes[name][3], scope)
        if length(pairs) != 1 || value_text(pairs[1][1]) in flow_texts || value_text(pairs[1][1]) ∉ keys(instance.starts)
            return nothing
        end
        return value_text(pairs[1][2])
    end
    for (path, condition) in chart.transitions
        velocity = nothing
        for name in path[2:end]
            entries = Dict{String, Any}(entry.target.args[1] => evaluate_node(entry.value, environment) for entry in modes[name][2])
            found = fixed_velocity(name, SscEnvironment(entries, environment, instance))
            velocity = found === nothing ? velocity : found
        end
        text = "$(path[1]) -> $(path[end]): $(value_text(evaluate_node(condition, environment)))"
        push!(instance.transitions, velocity === nothing ? text : "$text; velocity = $velocity")
    end
    lasting = [k for (k, mode) in enumerate(chart.modes) if mode[1] ∉ passing]
    combined = nothing
    for k in reverse(lasting)
        gaps = [combine_values("-", pair...) for pair in statement_equations(instance, chart.modes[k][3], environment)]
        if combined !== nothing && length(gaps) != length(combined)
            throw(ArgumentError(".ssc: 모드마다 식의 수가 다릅니다"))
        end
        combined = combined === nothing ? gaps : choose_value.(Ref(SscText("mode == $k")), gaps, combined)
    end
    if length(lasting) == 1
        # 속도를 맞추는 순간에는 이 식을 끈다. Nuri는 `mode`가 있는 식을 끈다.
        combined = [SscText("mode > 0 ? $(value_text(gap)) : 0") for gap in combined]
    end
    foreach(gap -> add_equation!(instance, gap, 0.0), combined)
    return nothing
end

function add_equation!(instance, left, right)
    push!(instance.equations, "$(value_text(left)) == $(value_text(right))")
    return nothing
end

# ---- 식 부품의 케이스 ----

"""
    instance_parts(instance) -> Vector{SscPart}

부품과 하위 부품을 식 부품의 케이스 값으로 바꾼다. 마디 id는 `nodes`의 순서와 같다.
"""
function instance_parts(instance)
    parts = SscPart[]
    foreach(child -> append!(parts, instance_parts(child)), instance.children)
    if !isempty(instance.equations) || !isempty(instance.flows)
        push!(parts, own_part(instance))
    end
    # 하위 부품의 변수를 정하는 식이 바깥 부품에 있으면 둘의 식 수가 따로는 맞지 않는다. 맞지 않는 것끼리 하나로 합친다.
    balanced = is_balanced.(parts)
    if count(!, balanced) < 2
        return parts
    end
    return [parts[balanced]; merge_parts(instance.path, parts[.!balanced])]
end

"식 부품 하나: 경로, 케이스 값, 마디 id들, 출력 이름들."
struct SscPart
    path::String
    params::Dict{String, Any}
    nodes::Vector{String}
    names::Vector{String}
end

function is_balanced(part)
    driven = count(endswith(": signal_out"), part.params["ports"])
    return length(part.params["states"]) + length(part.params["variables"]) + driven == length(part.params["equations"])
end

const PART_TABLES = ("states", "variables", "starts", "definitions", "flows", "parameters")

# 부품들의 이름 앞에 번호를 붙여 한 부품으로 모은다. 마지막 부품 (바깥)의 이름은 그대로 둔다.
function merge_parts(path, parts)
    if any(part -> haskey(part.params, "modes"), parts)
        throw(ArgumentError(".ssc: 모드가 있는 부품은 합치지 않습니다"))
    end
    params = Dict{String, Any}("type" => "equation_component", "ports" => String[], "equations" => String[],
        "outputs" => Dict{String, String}(), (key => Dict{String, Any}() for key in PART_TABLES)...)
    nodes = String[]
    for (k, part) in enumerate(parts)
        prefix = part.path == path ? "" : "part$(k)_"
        ports = part.params["ports"]
        labels = Set([first.(split.(ports, ": ")); [name for key in PART_TABLES if key != "flows" && key != "starts"
            for name in keys(part.params[key])]])
        rename(text) = isempty(prefix) ? text : replace(text, r"(?<![\w.])[A-Za-z_]\w*" => name -> name in labels ? prefix * name : name)
        append!(params["ports"], rename.(ports))
        append!(params["equations"], rename.(part.params["equations"]))
        append!(nodes, part.nodes)
        for key in PART_TABLES, (name, value) in part.params[key]
            params[key][rename(name)] = value isa AbstractString ? rename(value) : value
        end
        inside = part.path == path ? "" : replace(chopprefix(part.path, path * "/"), "/" => ".") * "."
        for (name, text) in part.params["outputs"]
            params["outputs"][inside * name] = rename(text)
        end
    end
    drop_inner_signals!(params, nodes)
    return SscPart(path, params, nodes, sort!(collect(keys(params["outputs"]))))
end

# 모은 부품 안에서 내보내고 바로 읽는 신호는 미지수로 두지 않고 그 식을 바로 쓴다. 신호가 0에서 시작하면 밀도로 나누는 식이 무한이 된다.
function drop_inner_signals!(params, nodes)
    ports = split.(params["ports"], ": ")
    texts = Dict{String, String}()
    for (port, node) in zip(ports, nodes)
        k = port[2] == "signal_out" && contains(node, "@shown_") ? findfirst(startswith("$(port[1]) == "), params["equations"]) : nothing
        if k !== nothing
            texts[node] = "(" * chopprefix(params["equations"][k], "$(port[1]) == ") * ")"
        end
    end
    readers = Dict(String(port[1]) => texts[node] for (port, node) in zip(ports, nodes) if port[2] == "signal_in" && haskey(texts, node))
    if isempty(readers)
        return nothing
    end
    use(text) = replace(text, r"(?<![\w.])[A-Za-z_]\w*" => name -> get(readers, name, name))
    map!(use, params["equations"], params["equations"])
    for key in ("definitions", "flows", "outputs"), (name, text) in params[key]
        params[key][name] = use(text)
    end
    kept = [!haskey(readers, port[1]) for port in ports]
    keepat!(params["ports"], kept)
    keepat!(nodes, kept)
    return nothing
end

const FLOW_GUESS_KG_S = 1e-3

names_in(text) = Set(found.match for found in eachmatch(r"(?<![\w.])[A-Za-z_]\w*(?![\w.]*\()(?:\.\w+)?", text))

# 식에 쓴 이름을 중간 값의 식까지 따라가 모은다.
function names_behind(instance, text)
    found = Set{String}()
    waiting = collect(names_in(text))
    while !isempty(waiting)
        name = pop!(waiting)
        if name ∉ found
            push!(found, name)
            haskey(instance.definitions, name) && append!(waiting, names_in(instance.definitions[name]))
        end
    end
    return found
end

"""
    match_start_targets!(instance)

꼭 지킬 시작값이 상태가 아닌 변수 (예: 상대 습도)에 있으면, 그 값이 되도록 꼭 지키지 않아도 되는 상태의 시작값을 정한다.
그 변수와 상태만 있는 대수식을 모아 상태를 푼다. 식과 상태의 수가 다르면 시작값을 바꾸지 않는다.
"""
function match_start_targets!(instance)
    wanted = [name for name in instance.targets if name ∉ instance.states && haskey(instance.starts, name)]
    known = union(instance.states, wanted, keys(instance.definitions), keys(instance.tables))
    equations = filter(instance.equations) do text
        names = names_behind(instance, text)
        return !contains(text, "der(") && any(in(names), wanted) && all(name -> name in known || name == "linear", names)
    end
    if isempty(equations)
        return nothing
    end
    used = union((names_behind(instance, text) for text in equations)...)
    free = sort!([name for name in instance.states if name in used && name ∉ instance.targets])
    if length(free) != length(equations)
        return nothing
    end
    values(names) = Dict{String, Any}(name => instance.starts[name] for name in names)
    fixed = values(name for name in used if name in instance.states && name ∉ free)
    tables = Dict{String, Any}(name => case_table(table) for (name, table) in instance.tables if name in used)
    component = NuriNetwork.EquationComponent(; ports=String[], equations, variables=values(free),
        definitions=Dict(name => text for (name, text) in instance.definitions if name in used),
        parameters=merge(fixed, values(wanted), tables), outputs=Dict(name => name for name in free))
    network = NuriNetwork.PhysicalNetwork()
    NuriNetwork.add_component!(network, "start", component)
    block = NuriNetwork.NetworkBlock(network)
    solution = zeros(NuriSystem.n_outputs(block))
    NuriSystem.outputs!(solution, block, Float64[], Float64[], 0.0)
    for (name, value) in zip(free, solution)
        instance.starts[name] = value
    end
    return nothing
end

function own_part(instance)
    match_start_targets!(instance)
    ports, nodes = String[], String[]
    outputs = Dict{String, String}()
    for terminal in instance.terminals
        name = port_label(terminal.name)
        if terminal.domain == "signal"
            push!(ports, "$name: $(terminal.drives && terminal.id ∉ instance.passed ? "signal_out" : "signal_in")")
            push!(nodes, terminal.id)
            outputs[terminal.name] = name
            continue
        end
        for (suffix, kind) in terminal.domain.ports
            push!(ports, "$name$suffix: $kind")
            push!(nodes, terminal.id * suffix)
        end
        for (variable, ending) in terminal.domain.variables
            outputs["$(terminal.name).$variable"] = name * ending
        end
    end
    if !isempty(instance.modes)
        outputs["internal_mode_var_m__"] = "mode"
    end
    # 압력 차가 유량 × |유량|에 비례하면 유량 0에서 기울기가 없다. 대수 미지수인 유량은 작은 값에서 풀이를 시작한다.
    variables = Dict(name => start == 0 && startswith(name, "mdot") ? FLOW_GUESS_KG_S : start
        for (name, start) in instance.starts if name ∉ instance.states)
    foreach(name -> outputs[chopsuffix(name, "_")] = name, keys(instance.starts))
    for (name, value) in instance.environment.names
        # 식에 쓴 중간 값도 정답과 견줄 수 있게 내보낸다.
        if value isa SscLazy && value.kind == :definition && value.value isa SscText
            outputs[name] = value.value.text
        end
    end
    params = Dict{String, Any}("type" => "equation_component", "ports" => ports, "equations" => instance.equations,
        "states" => Dict(name => instance.starts[name] for name in instance.states), "variables" => variables,
        "starts" => instance.signal_starts,
        "definitions" => instance.definitions, "flows" => Dict(flow => replace(join(texts, " + "), "+ -" => "- ")
            for (flow, texts) in instance.flows),
        "parameters" => Dict(name => case_table(table) for (name, table) in instance.tables), "outputs" => outputs)
    if !isempty(instance.modes)
        params["modes"], params["transitions"] = instance.modes, instance.transitions
    end
    return SscPart(instance.path, params, nodes, sort!(collect(keys(outputs))))
end

case_table(table) = size(table, 1) == 1 || size(table, 2) == 1 ? Float64.(vec(table)) :
    [Float64.(table[row, :]) for row in axes(table, 1)]

"""
    ordered_terminals(instance)

포트를 Simscape의 L, R 차례로 늘어놓는다. L은 왼쪽 다음에 위, R은 오른쪽 다음에 아래다.
같은 쪽에서는 선언한 차례를 지킨다.
"""
function ordered_terminals(instance)
    base_name(terminal) = haskey(instance.sides, terminal.name) ? terminal.name : replace(terminal.name, r"_\d+$" => "")
    names = unique(base_name.(instance.terminals))
    filter!(name -> haskey(instance.sides, name), names)
    sort!(names; by=name -> instance.sides[name] in ("top", "bottom"), alg=MergeSort)
    side(name) = instance.sides[name] in ("right", "bottom") ? "R" : "L"
    grouped = Pair{String, Vector{SscTerminal}}[]
    for label in ("L", "R"), (k, name) in enumerate(filter(name -> side(name) == label, names))
        push!(grouped, "$label$k" => filter(terminal -> base_name(terminal) == name, instance.terminals))
    end
    return grouped
end
