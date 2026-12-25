# 글로 쓴 부품 식을 읽어 계산 순서 목록으로 만들고, 값과 편미분을 함께 계산한다.
#
# 식은 Julia의 문법 분석기로 나누기만 하고 실행하지 않는다. 아래 표에 있는 연산과 함수만 받는다.
# 그래서 케이스 파일의 글이 다른 코드를 부를 수 없다.

"""
    TapeStep(operation, first, second, third, table)

계산 순서 목록의 한 줄이다. `first`, `second`, `third`는 앞줄의 번호 (쓰지 않으면 0)다.
표 조회는 `table`이 표 번호이고 나머지는 조회 값의 줄 번호다. 조건 (값이 0 또는 1)은 `table`이 −1이다.
"""
struct TapeStep
    operation::Symbol
    first::Int
    second::Int
    third::Int
    table::Int
end

"""
    LookupTable(grids, values, extrapolation)

격자점 `grids[k]`와 표 값 `values` (축마다 한 차원)다. 표 안은 축마다 선형으로 보간한다.
표 밖은 끝 구간의 직선을 잇거나 (`extrapolation = :linear`) 끝값을 쓴다 (`:nearest`).
"""
struct LookupTable
    grids::Vector{Vector{Float64}}
    values::Array{Float64}
    extrapolation::Symbol

    function LookupTable(grids, values, extrapolation)
        for grid in grids
            if length(grid) < 2 || !all(diff(grid) .> 0)
                throw(ArgumentError("lookup breakpoints must have at least two increasing values"))
            end
        end
        if length.(grids) != collect(size(values))
            throw(ArgumentError("lookup table size $(size(values)) must match the breakpoint counts $(length.(grids))"))
        end
        if extrapolation ∉ (:linear, :nearest)
            throw(ArgumentError("lookup extrapolation must be linear or nearest"))
        end
        return new(grids, values, extrapolation)
    end
end

# 한 축에서 구간 번호, 구간 안의 비율 r, dr/dq를 구한다.
function table_position(grid, query, extrapolation)
    if extrapolation == :nearest && !(first(grid) <= query <= last(grid))
        return query < first(grid) ? (1, 0.0, 0.0) : (length(grid) - 1, 1.0, 0.0)
    end
    cell = clamp(searchsortedlast(grid, query), 1, length(grid) - 1)
    width = grid[cell + 1] - grid[cell]
    return cell, (query - grid[cell]) / width, 1 / width
end

"""
    table_value(table, queries) -> (값, 편미분 묶음)

표를 축마다 선형으로 보간한 값 f와 ∂f/∂qₖ를 구한다. 꼭짓점 2ⁿ개의 값에 축마다 (1 − r) 또는 r을 곱해 더한다.
"""
function table_value(table::LookupTable, queries::NTuple{N, Float64}) where {N}
    if any(isnan, queries)
        return NaN, ntuple(_ -> NaN, Val(N))
    end
    positions = ntuple(axis -> table_position(table.grids[axis], queries[axis], table.extrapolation), Val(N))
    total = 0.0
    slopes = ntuple(_ -> 0.0, Val(N))
    for corner in 0:2^N-1
        upper = ntuple(axis -> (corner >> (axis - 1)) & 1, Val(N))
        value = table.values[CartesianIndex(ntuple(axis -> positions[axis][1] + upper[axis], Val(N)))]
        weights = ntuple(axis -> upper[axis] == 1 ? positions[axis][2] : 1 - positions[axis][2], Val(N))
        total += value * prod(weights)
        slopes = ntuple(Val(N)) do axis
            others = prod(ntuple(other -> other == axis ? 1.0 : weights[other], Val(N)))
            slopes[axis] + (upper[axis] == 1 ? 1.0 : -1.0) * value * others * positions[axis][3]
        end
    end
    return total, slopes
end

# 식에 쓸 수 있는 이름과 인수의 수. 두 번째 표의 연산은 값이 0 또는 1이다.
# 지수가 1보다 작으면 밑이 0일 때 기울기가 무한하다. 기울기만 이 밑에서 멈춘다. 값은 바꾸지 않는다.
const SMALLEST_SLOPE_BASE = 1e-20
slope_base(a, b) = b < 1 && 0 <= a < SMALLEST_SLOPE_BASE ? SMALLEST_SLOPE_BASE : a

const TAPE_FUNCTIONS = Dict(:+ => 2, :- => 2, :* => 2, :/ => 2, :^ => 2, :sqrt => 1, :exp => 1, :log => 1, :log10 => 1,
    :sin => 1, :cos => 1, :tan => 1, :asin => 1, :acos => 1, :atan => 1, :atan2 => 2, :sinh => 1, :cosh => 1, :tanh => 1,
    :abs => 1, :min => 2, :max => 2, :sign => 1, :floor => 1, :ceil => 1)
const TAPE_CONDITIONS = Dict(:< => 2, :<= => 2, :> => 2, :>= => 2, :(==) => 2, :!= => 2, :& => 2, :| => 2, :! => 1)

# 정의되지 않는 자리는 오류 대신 NaN을 준다. 고르지 않은 갈래의 식도 함께 계산하기 때문이다.
guarded(operation, x, valid) = valid ? operation(x) : NaN

# 두 값의 연산 (값, ∂/∂a, ∂/∂b).
function apply_binary(operation::Symbol, a::Float64, b::Float64)
    if operation === :+
        return a + b, 1.0, 1.0
    elseif operation === :-
        return a - b, 1.0, -1.0
    elseif operation === :*
        return a * b, b, a
    elseif operation === :/
        return a / b, 1 / b, -a / b^2
    elseif operation === :^
        if a < 0 && !isinteger(b)
            return NaN, NaN, NaN
        end
        value = a^b
        return value, b == 0 ? 0.0 : b * slope_base(a, b)^(b - 1), a > 0 ? value * log(a) : 0.0
    elseif operation === :atan2
        square = a^2 + b^2
        return atan(a, b), b / square, -a / square
    elseif operation === :min
        return a <= b ? (a, 1.0, 0.0) : (b, 0.0, 1.0)
    end
    return a >= b ? (a, 1.0, 0.0) : (b, 0.0, 1.0)    # max
end

# 한 값의 함수 (값, 기울기).
function apply_unary(operation::Symbol, x::Float64)
    if operation === :sqrt
        root = guarded(sqrt, x, x >= 0)
        return root, 1 / (2 * guarded(sqrt, slope_base(x, 0.5), x >= 0))
    elseif operation === :exp
        value = exp(x)
        return value, value
    elseif operation === :log
        return guarded(log, x, x >= 0), 1 / x
    elseif operation === :log10
        return guarded(log10, x, x >= 0), 1 / (x * log(10.0))
    elseif operation === :sin
        return sin(x), cos(x)
    elseif operation === :cos
        return cos(x), -sin(x)
    elseif operation === :tan
        return tan(x), 1 + tan(x)^2
    elseif operation === :asin
        return guarded(asin, x, abs(x) <= 1), guarded(y -> 1 / sqrt(1 - y^2), x, abs(x) <= 1)
    elseif operation === :acos
        return guarded(acos, x, abs(x) <= 1), guarded(y -> -1 / sqrt(1 - y^2), x, abs(x) <= 1)
    elseif operation === :atan
        return atan(x), 1 / (1 + x^2)
    elseif operation === :sinh
        return sinh(x), cosh(x)
    elseif operation === :cosh
        return cosh(x), sinh(x)
    elseif operation === :tanh
        return tanh(x), 1 - tanh(x)^2
    elseif operation === :abs
        return abs(x), x < 0 ? -1.0 : 1.0
    elseif operation === :sign
        return sign(x), 0.0
    elseif operation === :floor
        return floor(x), 0.0
    end
    return ceil(x), 0.0    # ceil
end

function apply_condition(operation::Symbol, a::Float64, b::Float64)
    if operation === :<
        return a < b
    elseif operation === :<=
        return a <= b
    elseif operation === :>
        return a > b
    elseif operation === :>=
        return a >= b
    elseif operation === :(==)
        return a == b
    elseif operation === :!=
        return a != b
    elseif operation === :&
        return a != 0 && b != 0
    elseif operation === :|
        return a != 0 || b != 0
    end
    return a == 0    # !
end

"""
    EquationTape

여러 식을 함께 계산하는 순서 목록이다. 앞쪽 `n_leaves`줄은 잎 (국소 미지수, 시각, 상태, 입력, 상수 `n_constants`개)이다.
- `values[k]`: k번째 줄의 값. `gradients[:, k]`: 미지수 M개와 시각 t에 대한 편미분 (M + 1개).
- `delays`: 지연 함수의 기록.
- `moving[k]`: k번째 줄이 미지수나 시각에 달려 있으면 true다. 거짓이면 편미분을 계산하지 않는다.
"""
struct EquationTape
    steps::Vector{TapeStep}
    tables::Vector{LookupTable}
    values::Vector{Float64}
    gradients::Matrix{Float64}
    moving::Vector{Bool}
    n_leaves::Int
    n_constants::Int
    delays::DelayMemory
end

# gradients[:, k] = α gradients[:, a]를 더한다.
@inline function add_gradient!(tape::EquationTape, k, slope, source)
    if source != 0 && tape.moving[source] && slope != 0
        gradients = tape.gradients
        @inbounds @simd for row in axes(gradients, 1)
            gradients[row, k] += slope * gradients[row, source]
        end
    end
    return nothing
end

"""
    run_tape!(tape; with_gradients)

잎의 값이 채워진 목록을 차례로 계산한다. `with_gradients`가 거짓이면 값만 구한다.
"""
function run_tape!(tape::EquationTape; with_gradients::Bool)
    values = tape.values
    for (offset, step) in enumerate(tape.steps)
        k = tape.n_leaves + offset
        operation = step.operation
        needs_gradient = with_gradients && tape.moving[k]
        if needs_gradient
            fill!(view(tape.gradients, :, k), 0.0)
        end
        if operation === :select
            chosen = values[step.first] != 0 ? step.second : step.third
            values[k] = values[chosen]
            needs_gradient && add_gradient!(tape, k, 1.0, chosen)
        elseif operation === :lookup
            run_lookup!(tape, step, k, needs_gradient)
        elseif operation === :delay
            run_delay!(tape, step, k, needs_gradient)
        elseif step.table == -1
            values[k] = apply_condition(operation, values[step.first], step.second == 0 ? 0.0 : values[step.second])
        elseif step.second == 0
            values[k], slope = apply_unary(operation, values[step.first])
            needs_gradient && add_gradient!(tape, k, slope, step.first)
        else
            values[k], first_slope, second_slope = apply_binary(operation, values[step.first], values[step.second])
            if needs_gradient
                add_gradient!(tape, k, first_slope, step.first)
                add_gradient!(tape, k, second_slope, step.second)
            end
        end
    end
    return nothing
end

function run_lookup!(tape, step, k, needs_gradient)
    table = tape.tables[step.table]
    values = tape.values
    if step.second == 0
        value, slopes = table_value(table, (values[step.first],))
    elseif step.third == 0
        value, slopes = table_value(table, (values[step.first], values[step.second]))
    else
        value, slopes = table_value(table, (values[step.first], values[step.second], values[step.third]))
    end
    values[k] = value
    if needs_gradient
        for (slope, source) in zip(slopes, (step.first, step.second, step.third))
            add_gradient!(tape, k, slope, source)
        end
    end
    return nothing
end

"""
    TapeBuilder(leaves, parameters, definitions, state_rates)

식을 읽어 `EquationTape`의 줄을 만드는 동안의 기억이다. `leaves`는 이름 => 잎 번호, `parameters`는 이름 => 수나 배열,
`definitions`는 이름 => 식 (글), `state_rates`는 상태 이름 => 그 미분의 잎 번호다.
"""
struct TapeBuilder
    leaves::Dict{String, Int}
    parameters::Dict{String, Any}
    definitions::Dict{String, Any}
    state_rates::Dict{String, Int}
    n_fixed_leaves::Int
    constants::Vector{Float64}
    steps::Vector{TapeStep}
    tables::Vector{LookupTable}
    delays::Vector{Tuple{Int, Float64}}
    known::Dict{Any, Int}
    resolving::Vector{String}
end

TapeBuilder(leaves, parameters, definitions, state_rates, n_fixed_leaves) = TapeBuilder(leaves, parameters, definitions,
    state_rates, n_fixed_leaves, Float64[], TapeStep[], LookupTable[], Tuple{Int, Float64}[], Dict{Any, Int}(), String[])

# 만드는 동안 상수는 음수 번호, 계산 줄은 큰 번호로 적고 끝에 차례를 맞춘다.
const STEP_OFFSET = 1 << 40

function constant_step!(builder, value)
    return get!(builder.known, (:constant, reinterpret(UInt64, Float64(value)))) do
        push!(builder.constants, Float64(value))
        -length(builder.constants)
    end
end

constant_value(builder, index) = index < 0 ? builder.constants[-index] : nothing

# 같은 연산은 한 번만 적고, 인수가 모두 상수면 바로 계산한다.
function add_step!(builder, operation, first_index, second_index=0, third_index=0, table=0)
    arguments = [constant_value(builder, index) for index in (first_index, second_index, third_index) if index != 0]
    if operation ∉ (:lookup, :delay) && !any(isnothing, arguments)
        if operation === :select
            return arguments[1] != 0 ? second_index : third_index
        elseif haskey(TAPE_CONDITIONS, operation)
            return constant_step!(builder, apply_condition(operation, arguments[1], get(arguments, 2, 0.0)))
        end
        return constant_step!(builder, first(length(arguments) == 1 ? apply_unary(operation, arguments...) :
            apply_binary(operation, arguments...)))
    elseif operation === :select && first_index < 0
        return builder.constants[-first_index] != 0 ? second_index : third_index
    end
    step = TapeStep(operation, first_index, second_index, third_index, haskey(TAPE_CONDITIONS, operation) ? -1 : table)
    return get!(builder.known, step) do
        push!(builder.steps, step)
        STEP_OFFSET + length(builder.steps)
    end
end

"""
    read_expression(text)

식을 나눈다. 비교, `&&`, `||`, `조건 ? a : b`, `A.p` 꼴의 이름을 쓸 수 있다. 실행하지 않는다.
"""
function read_expression(text::AbstractString)
    parsed = Meta.parse(String(text); raise=false)
    if parsed === nothing || (parsed isa Expr && parsed.head in (:error, :incomplete))
        throw(ArgumentError("cannot read equation $(repr(text))"))
    end
    return parsed
end

# `A.p`와 `A.gas.p` 같은 점 이름을 한 글로 잇는다. 이름이 아니면 nothing이다.
function dotted_name(node)
    if node isa Symbol
        return String(node)
    elseif node isa Expr && node.head === :. && length(node.args) == 2 && node.args[2] isa QuoteNode
        outer = dotted_name(node.args[1])
        return outer === nothing ? nothing : "$outer.$(node.args[2].value)"
    end
    return nothing
end

function name_step!(builder, name)
    if haskey(builder.leaves, name)
        return builder.leaves[name]
    elseif haskey(builder.parameters, name)
        value = builder.parameters[name]
        if !isa(value, Real)
            throw(ArgumentError("$name is an array; use it only in lookup or with an index"))
        end
        return constant_step!(builder, value)
    elseif haskey(builder.definitions, name)
        if name in builder.resolving
            throw(ArgumentError("definitions $(join([builder.resolving; name], " -> ")) refer to each other in a circle"))
        end
        push!(builder.resolving, name)
        index = get!(() -> expression_step!(builder, builder.definitions[name]), builder.known, (:definition, name))
        pop!(builder.resolving)
        return index
    elseif name == "pi"
        return constant_step!(builder, pi)
    end
    throw(ArgumentError("unknown name $name in an equation"))
end

"식 하나를 줄로 옮기고 그 결과의 번호를 돌려준다."
function expression_step!(builder, node)
    if node isa Real
        return constant_step!(builder, node)
    end
    name = dotted_name(node)
    if name !== nothing
        return name_step!(builder, name)
    elseif node isa Expr && node.head === :block
        parts = filter(part -> !isa(part, LineNumberNode), node.args)
        if length(parts) == 1
            return expression_step!(builder, parts[1])
        end
    elseif node isa Expr && node.head in (:if, :elseif) && length(node.args) == 3
        return add_step!(builder, :select, (expression_step!(builder, part) for part in node.args)...)
    elseif node isa Expr && node.head in (:&&, :||)
        operation = node.head === :&& ? :& : :|
        return add_step!(builder, operation, expression_step!(builder, node.args[1]), expression_step!(builder, node.args[2]))
    elseif node isa Expr && node.head === :comparison
        # a < b < c는 (a < b) & (b < c)다.
        result = nothing
        for position in 2:2:length(node.args)-1
            part = call_step!(builder, node.args[position], [node.args[position - 1], node.args[position + 1]])
            result = result === nothing ? part : add_step!(builder, :&, result, part)
        end
        return result
    elseif node isa Expr && node.head === :ref
        return constant_step!(builder, indexed_parameter(builder, node))
    elseif node isa Expr && node.head === :call
        return call_step!(builder, node.args[1], node.args[2:end])
    end
    throw(ArgumentError("equation part $(node) is not supported"))
end

function indexed_parameter(builder, node)
    name = dotted_name(node.args[1])
    values = name === nothing ? nothing : get(builder.parameters, name, nothing)
    indices = node.args[2:end]
    if !isa(values, AbstractArray) || !all(index -> index isa Integer, indices) || !checkbounds(Bool, values, indices...)
        throw(ArgumentError("$(node) must index an array parameter with whole numbers inside its size"))
    end
    return values[indices...]
end

function call_step!(builder, operation, arguments)
    if operation === :der
        name = length(arguments) == 1 ? dotted_name(arguments[1]) : nothing
        if name === nothing || !haskey(builder.state_rates, name)
            throw(ArgumentError("der needs the name of one state"))
        end
        return builder.state_rates[name]
    elseif operation === :lookup
        return lookup_step!(builder, arguments)
    elseif operation === :delay
        return delay_step!(builder, arguments)
    elseif operation in (:+, :*) && length(arguments) > 2
        return foldl((index, part) -> add_step!(builder, operation, index, expression_step!(builder, part)),
            arguments[2:end]; init=expression_step!(builder, arguments[1]))
    elseif operation in (:min, :max) && length(arguments) > 2
        return call_step!(builder, operation, [Expr(:call, operation, arguments[1:end-1]...), arguments[end]])
    elseif operation === :- && length(arguments) == 1
        return add_step!(builder, :*, constant_step!(builder, -1.0), expression_step!(builder, arguments[1]))
    elseif operation === :+ && length(arguments) == 1
        return expression_step!(builder, arguments[1])
    end
    count = get(TAPE_FUNCTIONS, operation, get(TAPE_CONDITIONS, operation, nothing))
    if count === nothing
        throw(ArgumentError("function $operation is not available in equations"))
    elseif count != length(arguments)
        throw(ArgumentError("$operation needs $count arguments"))
    end
    return add_step!(builder, operation, (expression_step!(builder, argument) for argument in arguments)...)
end

# lookup(격자 1, …, 격자 n, 표, 값 1, …, 값 n[, "nearest" 또는 "linear"]).
function lookup_step!(builder, arguments)
    extrapolation = :linear
    if !isempty(arguments) && arguments[end] isa String
        extrapolation = Symbol(arguments[end])
        arguments = arguments[1:end-1]
    end
    axes_count, remainder = divrem(length(arguments) - 1, 2)
    if remainder != 0 || !(1 <= axes_count <= 3)
        throw(ArgumentError("lookup needs n breakpoint arrays, one table and n values (n = 1 to 3)"))
    end
    arrays = map(arguments[1:axes_count+1]) do argument
        name = dotted_name(argument)
        value = name === nothing ? nothing : get(builder.parameters, name, nothing)
        if !isa(value, AbstractArray)
            throw(ArgumentError("lookup tables must be array parameters, got $(argument)"))
        end
        value
    end
    grids = [vec(Float64.(grid)) for grid in arrays[1:axes_count]]
    values = Float64.(axes_count == 1 ? vec(arrays[end]) : arrays[end])
    push!(builder.tables, LookupTable(grids, values, extrapolation))
    queries = [expression_step!(builder, argument) for argument in arguments[axes_count+2:end]]
    return add_step!(builder, :lookup, queries..., ntuple(_ -> 0, 3 - axes_count)..., length(builder.tables))
end

# delay(식, 지연 시간, 최대 지연[, 시작 전의 값]). 최대 지연은 상수다.
function delay_step!(builder, arguments)
    if length(arguments) ∉ (3, 4)
        throw(ArgumentError("delay needs an expression, the delay time, the maximum delay and optionally the value before the start"))
    end
    operand, delay, maximum_delay = (expression_step!(builder, argument) for argument in arguments[1:3])
    before = length(arguments) == 4 ? expression_step!(builder, arguments[4]) : 0
    maximum_delay_s = constant_value(builder, maximum_delay)
    if maximum_delay_s === nothing || !isfinite(maximum_delay_s) || maximum_delay_s <= 0
        throw(ArgumentError("the maximum delay must be a positive constant"))
    end
    delay_s = constant_value(builder, delay)
    if delay_s !== nothing && !(0 <= delay_s <= maximum_delay_s)
        throw(ArgumentError("the delay time must be from 0 to the maximum delay"))
    end
    entry = (operand, maximum_delay_s)
    number = findfirst(==(entry), builder.delays)
    if number === nothing
        push!(builder.delays, entry)
        number = length(builder.delays)
    end
    return add_step!(builder, :delay, operand, delay, before, number)
end

"""
    finish_tape(builder, n_moving) -> (tape, number)

목록을 마무리한다. 앞의 `n_moving`개 잎은 편미분을 구할 미지수와 시각이다. `number(index)`는 만드는 동안의 번호를 줄 번호로 바꾼다.
"""
function finish_tape(builder::TapeBuilder, n_moving)
    n_leaves = builder.n_fixed_leaves + length(builder.constants)
    number = function (index)
        if index > STEP_OFFSET
            return n_leaves + (index - STEP_OFFSET)
        end
        return index < 0 ? builder.n_fixed_leaves - index : index
    end
    steps = [TapeStep(step.operation, number(step.first), number(step.second), number(step.third), step.table)
        for step in builder.steps]
    total = n_leaves + length(steps)
    values = zeros(total)
    values[builder.n_fixed_leaves+1:n_leaves] .= builder.constants
    moving = falses(total)
    moving[1:n_moving] .= true
    gradients = zeros(n_moving, total)
    for leaf in 1:n_moving
        gradients[leaf, leaf] = 1.0
    end
    for (offset, step) in enumerate(steps)
        depends = any(source -> source != 0 && moving[source], (step.first, step.second, step.third))
        moving[n_leaves + offset] = (depends && step.table != -1) || step.operation === :delay
    end
    # 미지수 뒤의 마지막 움직이는 잎이 시각이다.
    delays = DelayMemory(n_moving)
    for (operand, maximum_delay_s) in builder.delays
        push!(delays.operands, number(operand))
        push!(delays.maximum_delays_s, maximum_delay_s)
    end
    return EquationTape(steps, builder.tables, values, gradients, collect(moving), n_leaves, length(builder.constants),
        delays), number
end

"""
    tape_levels(tape, n_unknowns) -> Vector{Int}

줄마다 미지수 z에 대한 꼴을 구한다: 0은 상수, 1은 상태·입력·시각의 함수, 2는 계수가 상수인 z의 1차식, 3은 나머지다.
모든 식이 2 이하면 야코비안 ∂F/∂z가 일정하다.
"""
function tape_levels(tape::EquationTape, n_unknowns)
    levels = zeros(Int, length(tape.values))
    levels[1:n_unknowns] .= 2
    levels[n_unknowns+1:tape.n_leaves] .= 1
    levels[tape.n_leaves-tape.n_constants+1:tape.n_leaves] .= 0
    for (offset, step) in enumerate(tape.steps)
        arguments = [levels[source] for source in (step.first, step.second, step.third) if source != 0]
        # 지난 값은 상수를 지연해도 시각에 달려 있다고 본다.
        highest = max(maximum(arguments), step.operation === :delay ? 1 : 0)
        keeps_form = step.operation in (:+, :-) || (step.operation === :* && minimum(arguments) == 0) ||
            (step.operation === :/ && arguments[2] == 0)
        levels[tape.n_leaves + offset] = highest <= 1 ? highest : (highest == 2 && keeps_form ? 2 : 3)
    end
    return levels
end
