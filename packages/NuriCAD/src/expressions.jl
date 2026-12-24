# 치수 식을 계산한다. 예: "80 mm", "length / 2 - 5 mm", "0.65 * length".
# 단위를 함께 계산하므로 길이와 그냥 숫자를 섞어 더하면 오류가 난다. 각도는 도 (단위 없는 숫자)다.

"""
    Quantity(value, power)

단위가 있는 값. `value`의 단위는 mm^`power`다. 길이는 `power` = 1, 그냥 숫자는 `power` = 0이다.
"""
struct Quantity
    value::Float64
    power::Int
end

# 길이 단위 하나가 몇 mm인지
const LENGTH_UNITS_MM = Dict("mm" => 1.0, "cm" => 10.0, "m" => 1000.0, "um" => 0.001, "in" => 25.4)

const NAME_PATTERN = r"^[A-Za-z][A-Za-z0-9_]*$"

# 식을 읽는 동안의 자리. `lookup(name)`은 매개변수의 값을 준다.
mutable struct ExpressionReader{F}
    text::String
    tokens::Vector{String}
    position::Int
    lookup::F
    where::String
end

expression_error(reader::ExpressionReader, message) =
    ModelError("bad_expression", "$(message) in $(repr(reader.text))"; where=reader.where,
               hint="Write lengths with a unit, for example \"80 mm\" or \"length / 2 - 5 mm\".")

function split_tokens(text::AbstractString, where::AbstractString)
    tokens = String[]
    pattern = r"\G\s*((?:\d+\.?\d*|\.\d+)(?:[eE][+-]?\d+)?|[A-Za-z][A-Za-z0-9_]*|[-+*/()])"
    position = 1
    stripped = rstrip(text)
    while position <= lastindex(stripped)
        found = match(pattern, stripped, position)
        if found === nothing
            throw(ModelError("bad_expression", "cannot read $(repr(text)) from $(repr(stripped[position:end]))"; where=where))
        end
        push!(tokens, found.captures[1])
        position = found.offset + ncodeunits(found.match)
    end
    return tokens
end

current_token(reader::ExpressionReader) = reader.position > length(reader.tokens) ? "" : reader.tokens[reader.position]

function next_token!(reader::ExpressionReader)
    token = current_token(reader)
    reader.position += 1
    return token
end

"""
    evaluate_expression(value, lookup; where="") -> Quantity

숫자나 식을 계산한다. `lookup(name)`은 매개변수 `name`의 `Quantity`를 돌려준다.

곱은 mm^a · mm^b = mm^(a+b)이고, 합은 두 항의 단위가 같을 때만 된다.
0은 단위가 없어도 길이로 쓸 수 있다.
"""
function evaluate_expression(value::Real, lookup; where::AbstractString="")
    return Quantity(Float64(value), 0)
end

function evaluate_expression(text::AbstractString, lookup; where::AbstractString="")
    reader = ExpressionReader(String(text), split_tokens(text, where), 1, lookup, String(where))
    if isempty(reader.tokens)
        throw(expression_error(reader, "nothing to read"))
    end
    result = read_sum!(reader)
    if !isempty(current_token(reader))
        throw(expression_error(reader, "unexpected $(repr(current_token(reader)))"))
    end
    if !isfinite(result.value)
        throw(expression_error(reader, "the result is not a finite number"))
    end
    return result
end

evaluate_expression(value, lookup; where::AbstractString="") =
    throw(ModelError("bad_value", "expected a number or an expression, got $(repr(value))"; where=where))

function read_sum!(reader::ExpressionReader)
    total = read_product!(reader)
    while current_token(reader) in ("+", "-")
        sign = next_token!(reader) == "+" ? 1.0 : -1.0
        term = read_product!(reader)
        is_plain_zero = (total.value == 0 && total.power == 0) || (term.value == 0 && term.power == 0)
        if total.power != term.power && !is_plain_zero
            throw(expression_error(reader, "cannot add values with different units"))
        end
        total = Quantity(total.value + sign * term.value, max(total.power, term.power))
    end
    return total
end

function read_product!(reader::ExpressionReader)
    product = read_factor!(reader)
    while current_token(reader) in ("*", "/")
        operator = next_token!(reader)
        factor = read_factor!(reader)
        if operator == "*"
            product = Quantity(product.value * factor.value, product.power + factor.power)
        else
            if factor.value == 0
                throw(expression_error(reader, "division by zero"))
            end
            product = Quantity(product.value / factor.value, product.power - factor.power)
        end
    end
    return product
end

function read_factor!(reader::ExpressionReader)
    token = next_token!(reader)
    if token == "-"
        factor = read_factor!(reader)
        return Quantity(-factor.value, factor.power)
    elseif token == "("
        inner = read_sum!(reader)
        if next_token!(reader) != ")"
            throw(expression_error(reader, "missing \")\""))
        end
        return inner
    elseif isempty(token)
        throw(expression_error(reader, "the expression ends too early"))
    elseif isdigit(token[1]) || token[1] == '.'
        number = parse(Float64, token)
        unit = current_token(reader)
        if haskey(LENGTH_UNITS_MM, unit)
            next_token!(reader)
            return Quantity(number * LENGTH_UNITS_MM[unit], 1)
        end
        return Quantity(number, 0)
    elseif occursin(NAME_PATTERN, token)
        if current_token(reader) == "("
            return read_function!(reader, token)
        end
        return reader.lookup(token)
    end
    throw(expression_error(reader, "unexpected $(repr(token))"))
end

# 숫자를 받아 숫자를 주는 함수. 각도는 도다.
const NUMBER_FUNCTIONS = Dict("sin" => sind, "cos" => cosd, "tan" => tand, "asin" => asind, "acos" => acosd, "atan" => atand,
                              "abs" => abs, "floor" => floor, "exp" => exp)

# 이름 뒤의 괄호를 읽고 함수를 계산한다. sqrt는 넓이 (mm²)를 길이로 바꾼다.
function read_function!(reader::ExpressionReader, name::AbstractString)
    if name != "sqrt" && !haskey(NUMBER_FUNCTIONS, name)
        throw(expression_error(reader, "no function is named $(repr(name)) (available: $(join(sort([collect(keys(NUMBER_FUNCTIONS)); "sqrt"]), ", ")))"))
    end
    argument = read_factor!(reader)
    if name == "sqrt"
        if argument.value < 0 || isodd(argument.power)
            throw(expression_error(reader, "sqrt needs a number or an area that is not negative"))
        end
        return Quantity(sqrt(argument.value), argument.power ÷ 2)
    end
    if argument.power != 0
        throw(expression_error(reader, "$(name) needs a number without a unit"))
    end
    if name in ("asin", "acos") && abs(argument.value) > 1
        throw(expression_error(reader, "$(name) needs a number from -1 to 1"))
    end
    return Quantity(NUMBER_FUNCTIONS[name](argument.value), 0)
end

"""
    evaluate_parameters(parameters) -> Dict{String, Quantity}

`[parameters]` 표의 값을 모두 계산한다. 매개변수는 다른 매개변수를 쓸 수 있고, 적은 순서는 상관없다.
서로를 돌아가며 부르면 오류다.
"""
function evaluate_parameters(parameters::AbstractDict)
    values = Dict{String, Quantity}()
    in_progress = String[]
    function lookup(name)
        if haskey(values, name)
            return values[name]
        end
        if name in in_progress
            throw(ModelError("parameter_loop", "parameters refer to each other: $(join([in_progress; name], " -> "))";
                             where="parameters.$(name)"))
        end
        if !haskey(parameters, name)
            known = join(sort(collect(keys(parameters))), ", ")
            throw(ModelError("unknown_parameter", "no parameter is named $(repr(name))";
                             where=isempty(in_progress) ? "" : "parameters.$(in_progress[end])",
                             hint=isempty(known) ? "" : "Available: $(known)"))
        end
        push!(in_progress, name)
        values[name] = evaluate_expression(parameters[name], lookup; where="parameters.$(name)")
        pop!(in_progress)
        return values[name]
    end
    for name in sort(collect(keys(parameters)))
        if !occursin(NAME_PATTERN, name) || haskey(LENGTH_UNITS_MM, name)
            throw(ModelError("bad_name", "$(repr(name)) cannot be a parameter name"; where="parameters.$(name)",
                             hint="Use letters, digits and _, and do not use a unit name (mm, cm, m, um, in)."))
        end
        lookup(name)
    end
    return values
end
