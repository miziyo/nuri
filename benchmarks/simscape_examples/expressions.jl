# 넷리스트에 적힌 MATLAB 값 식과 Simscape 단위 식을 계산한다.
# 값은 Float64이거나 Array{Float64}다. 단위도 같은 문법이라 단위 이름을 SI 배율로 바꿔 같은 계산기로 읽는다.

const ExpressionValue = Union{Float64, Array{Float64}}

struct ExpressionTokens
    tokens::Vector{String}
    spaced::Vector{Bool}    # 토큰 앞에 빈칸이 있는지 (행렬 안에서 원소를 가른다)
    names::Dict{String, ExpressionValue}
    position::Base.RefValue{Int}
end

const TOKEN_PATTERN =
    r"\G(\s*)(?:((?:\d+\.?\d*|\.\d+)(?:[eE][+-]?\d+)?)|([A-Za-z_]\w*(?:\.[A-Za-z_]\w*)*)|(\.\*|\./|\.\^|==|~=|<=|>=|&&|\|\||.))"

function read_tokens(text, names)
    tokens = String[]
    spaced = Bool[]
    position = 1
    while position <= ncodeunits(text)
        found = match(TOKEN_PATTERN, text, position)
        if isnothing(found)
            break
        end
        number, name, symbol = found.captures[2:4]
        push!(tokens, something(number, name, symbol))
        push!(spaced, !isempty(found.captures[1]))
        position = found.offset + ncodeunits(found.match)
    end
    return ExpressionTokens(tokens, spaced, names, Ref(1))
end

peek_token(stream) = get(stream.tokens, stream.position[], "")

function take_token!(stream)
    token = peek_token(stream)
    stream.position[] += 1
    return token
end

function expect_token!(stream, wanted)
    token = take_token!(stream)
    if token != wanted
        throw(ArgumentError("'$wanted' 자리에 '$token'이 있습니다"))
    end
    return nothing
end

"""
    evaluate_expression(text, names) -> Float64 또는 Array{Float64}

MATLAB 값 식을 계산한다. `names`는 이름에 묶인 값이다. 모르는 이름이나 문법이면 `ArgumentError`를 던진다.
"""
function evaluate_expression(text, names=Dict{String, ExpressionValue}())
    stream = read_tokens(strip(text), names)
    value = read_range!(stream, false)
    if stream.position[] <= length(stream.tokens)
        throw(ArgumentError("식 '$text'의 '$(peek_token(stream))'부터 읽을 수 없습니다"))
    end
    return value
end

function read_range!(stream, in_matrix)
    first_value = read_sum!(stream, in_matrix)
    if peek_token(stream) != ":"
        return first_value
    end
    take_token!(stream)
    second_value = read_sum!(stream, in_matrix)
    step_value, last_value = 1.0, second_value
    if peek_token(stream) == ":"
        take_token!(stream)
        step_value, last_value = second_value, read_sum!(stream, in_matrix)
    end
    count = floor(Int, (last_value - first_value) / step_value + 1e-9)
    return Matrix(transpose([first_value + step_value * i for i in 0:count]))
end

# 행렬 안에서는 `[a -b]`가 두 원소다: 앞에 빈칸이 있고 뒤에 없는 +, -는 새 원소의 부호다.
function starts_element(stream)
    position = stream.position[]
    next_spaced = get(stream.spaced, position + 1, true)
    return stream.spaced[position] && !next_spaced
end

function read_sum!(stream, in_matrix)
    value = read_product!(stream, in_matrix)
    while peek_token(stream) in ("+", "-") && !(in_matrix && starts_element(stream))
        operator = take_token!(stream)
        other = read_product!(stream, in_matrix)
        value = normalized(operator == "+" ? value .+ other : value .- other)
    end
    return value
end

function read_product!(stream, in_matrix)
    value = read_signed!(stream, in_matrix)
    while peek_token(stream) in ("*", "/", ".*", "./")
        operator = take_token!(stream)
        other = read_signed!(stream, in_matrix)
        if operator == "*" && value isa AbstractArray && other isa AbstractArray && (ndims(value) > 2 || ndims(other) > 2)
            throw(ArgumentError("다차원 표의 행렬 곱은 지원하지 않습니다"))
        end
        if operator == "*" && value isa Matrix && other isa Matrix
            value = normalized(value * other)
        else
            value = normalized(endswith(operator, "*") ? value .* other : value ./ other)
        end
    end
    return value
end

function read_signed!(stream, in_matrix)
    if peek_token(stream) == "-"
        take_token!(stream)
        return normalized(-1 .* read_signed!(stream, in_matrix))
    elseif peek_token(stream) == "+"
        take_token!(stream)
        return read_signed!(stream, in_matrix)
    end
    return read_power!(stream, in_matrix)
end

function read_power!(stream, in_matrix)
    value = read_atom!(stream)
    while peek_token(stream) in ("^", ".^", "'")
        if take_token!(stream) == "'"
            if value isa AbstractArray && ndims(value) > 2
                throw(ArgumentError("다차원 표의 전치는 지원하지 않습니다"))
            end
            value = normalized(permutedims(value isa Matrix ? value : fill(value, 1, 1)))
        else
            sign = 1.0
            while peek_token(stream) in ("-", "+")
                sign *= take_token!(stream) == "-" ? -1 : 1
            end
            value = normalized(value .^ (sign .* read_atom!(stream)))
        end
    end
    return value
end

normalized(value::Real) = Float64(value)
normalized(value::AbstractArray) = Array{Float64}(value)
normalized(value::AbstractMatrix) = length(value) == 1 ? Float64(only(value)) : Matrix{Float64}(value)

const EXPRESSION_FUNCTIONS = Dict{String, Any}("sqrt" => sqrt, "exp" => exp, "log" => log, "log10" => log10,
    "sin" => sin, "cos" => cos, "tan" => tan, "abs" => abs, "round" => round, "deg2rad" => deg2rad, "single" => identity,
    "double" => identity, "int32" => identity, "boolean" => identity)

const EXPRESSION_CONSTANTS = Dict{String, Float64}("pi" => pi, "inf" => Inf, "Inf" => Inf, "eps" => eps(),
    "true" => 1.0, "false" => 0.0)

function read_atom!(stream)
    token = take_token!(stream)
    if token == "("
        value = read_range!(stream, false)
        expect_token!(stream, ")")
        return value
    elseif token == "["
        return read_matrix!(stream)
    elseif !isempty(token) && (isdigit(token[1]) || token[1] == '.')
        return parse(Float64, token)
    elseif haskey(stream.names, token)
        return stream.names[token]
    elseif haskey(EXPRESSION_CONSTANTS, token)
        return EXPRESSION_CONSTANTS[token]
    elseif haskey(EXPRESSION_FUNCTIONS, token) && peek_token(stream) == "("
        take_token!(stream)
        argument = read_range!(stream, false)
        expect_token!(stream, ")")
        return normalized(EXPRESSION_FUNCTIONS[token].(argument))
    elseif token in ("max", "min") && peek_token(stream) == "("
        take_token!(stream)
        first_value = read_range!(stream, false)
        expect_token!(stream, ",")
        second_value = read_range!(stream, false)
        expect_token!(stream, ")")
        return normalized(token == "max" ? max.(first_value, second_value) : min.(first_value, second_value))
    end
    throw(ArgumentError("'$token'의 값을 모릅니다"))
end

function read_matrix!(stream)
    rows = Matrix{Float64}[]
    elements = Matrix{Float64}[]
    while true
        token = peek_token(stream)
        if token == ""
            throw(ArgumentError("행렬이 닫히지 않았습니다"))
        elseif token in (";", "]")
            take_token!(stream)
            if !isempty(elements)
                push!(rows, reduce(hcat, elements))
                empty!(elements)
            end
            if token == "]"
                break
            end
        elseif token == ","
            take_token!(stream)
        else
            value = read_range!(stream, true)
            if value isa AbstractArray && ndims(value) > 2
                throw(ArgumentError("다차원 표를 행렬의 원소로 쓸 수 없습니다"))
            end
            push!(elements, value isa Matrix ? value : fill(value, 1, 1))
        end
    end
    return isempty(rows) ? zeros(0, 0) : normalized(reduce(vcat, rows))
end

# 단위 이름 하나의 SI 배율. 접두어가 붙은 이름은 아래에서 만든다.
const BASE_UNITS = Dict{String, Float64}("m" => 1, "g" => 1e-3, "s" => 1, "A" => 1, "K" => 1, "mol" => 1, "N" => 1,
    "J" => 1, "W" => 1, "Pa" => 1, "V" => 1, "Ohm" => 1, "F" => 1, "H" => 1, "S" => 1, "Wb" => 1, "T" => 1, "C" => 1,
    "Hz" => 1, "bar" => 1e5, "l" => 1e-3, "eV" => 1.602176634e-19)
const UNIT_PREFIXES = Dict{String, Float64}("" => 1, "p" => 1e-12, "n" => 1e-9, "u" => 1e-6, "m" => 1e-3, "c" => 1e-2,
    "d" => 1e-1, "k" => 1e3, "M" => 1e6, "G" => 1e9)
const OTHER_UNITS = Dict{String, Float64}("rad" => 1, "deg" => pi / 180, "rev" => 2pi, "rpm" => 2pi / 60, "min" => 60,
    "hr" => 3600, "d" => 86400, "atm" => 101325, "psi" => 6894.757293168361, "in" => 0.0254, "ft" => 0.3048,
    "lbf" => 4.4482216152605, "lbm" => 0.45359237, "gal" => 3.785411784e-3, "gpm" => 6.30901964e-5, "lpm" => 1e-3 / 60,
    "degC" => 1, "deltadegC" => 1, "deltaK" => 1, "degF" => 5 / 9, "deltadegF" => 5 / 9, "cSt" => 1e-6, "cP" => 1e-3,
    "mph" => 0.44704, "kph" => 1 / 3.6, "HP_DIN" => 735.49875, "HP" => 735.49875, "L" => 1e-3, "%" => 0.01)

const UNIT_VALUES = let table = Dict{String, ExpressionValue}()
    for (prefix, factor) in UNIT_PREFIXES, (name, value) in BASE_UNITS
        table[prefix * name] = factor * value
    end
    merge!(table, OTHER_UNITS)
end

"단위의 SI 배율. 빈 단위와 `1`은 1이다."
unit_factor(unit) = strip(unit) in ("", "1", "inherit") ? 1.0 : Float64(evaluate_expression(unit, UNIT_VALUES))

const AFFINE_UNITS = Dict("degC" => 273.15, "degF" => 459.67 * 5 / 9)

"`value` [unit]를 SI 값으로 바꾼다. 단위가 degC나 degF 하나뿐이면 절대 온도로 본다."
to_si(value, unit) = normalized(value .* unit_factor(unit) .+ get(AFFINE_UNITS, unit, 0.0))
