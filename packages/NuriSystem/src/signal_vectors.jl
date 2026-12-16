# 벡터와 행렬은 열 우선 순서의 연속 스칼라 포트로 전달한다.

function signal_port_count(value, name)
    if !isa(value, Integer) || value isa Bool || value < 1 || value > typemax(Int)
        throw(ArgumentError("$name must be a positive integer representable as Int"))
    end
    return Int(value)
end

function signal_matrix_size(dimensions, name)
    if (!isa(dimensions, Tuple) && !isa(dimensions, AbstractVector)) || length(dimensions) != 2
        throw(ArgumentError("$name must contain two dimensions"))
    end
    return (signal_port_count(first(dimensions), "$name row count"),
        signal_port_count(last(dimensions), "$name column count"))
end

"""
    Concatenate(; first_size=(1, 1), second_size=(1, 1), columns=false)

크기 (행, 열)의 행렬 두 개를 세로 y = [I₁; I₂] 또는 가로 y = [I₁ I₂]로 붙인다.
세로는 열 수, 가로는 행 수가 같아야 한다. 입출력은 합계 r₁c₁ + r₂c₂개이며
입력은 I₁(:), I₂(:), 출력은 y(:) 순서다. 각 성분의 SI 단위를 유지한다.
"""
struct Concatenate <: Block
    first_size::Tuple{Int, Int}
    second_size::Tuple{Int, Int}
    columns::Bool

    function Concatenate(; first_size=(1, 1), second_size=(1, 1), columns::Bool=false)
        first_shape = signal_matrix_size(first_size, "Concatenate first_size")
        second_shape = signal_matrix_size(second_size, "Concatenate second_size")
        if columns && first_shape[1] != second_shape[1]
            throw(ArgumentError("Concatenate inputs must have the same row count when joining columns"))
        end
        if !columns && first_shape[2] != second_shape[2]
            throw(ArgumentError("Concatenate inputs must have the same column count when joining rows"))
        end
        return new(first_shape, second_shape, columns)
    end
end

n_inputs(block::Concatenate) = prod(block.first_size) + prod(block.second_size)
n_outputs(block::Concatenate) = n_inputs(block)
has_direct_feedthrough(::Concatenate) = true

@inline function concatenate_input(block::Concatenate, output_port)
    if block.columns
        return output_port
    end

    # 세로 연결은 출력 열마다 두 입력 열의 행을 차례로 가져온다.
    first_rows, column_count = block.first_size
    second_rows = block.second_size[1]
    column_offset, row_offset = divrem(output_port - 1, first_rows + second_rows)
    if row_offset < first_rows
        return column_offset * first_rows + row_offset + 1
    end
    return first_rows * column_count + column_offset * second_rows + row_offset - first_rows + 1
end

function output_dependencies(block::Concatenate)
    output_count = n_outputs(block)
    return dense_dependency_rows(output_count, 0), [[concatenate_input(block, i)] for i in 1:output_count]
end

function outputs!(y, block::Concatenate, x, u, t)
    for i in 1:n_outputs(block)
        y[i] = u[concatenate_input(block, i)]
    end
    return nothing
end

"""
    DotProduct(; width=3)

길이 width의 벡터 I₁, I₂를 차례로 2·width개 포트에서 읽어 y = Σᵢ I₁ᵢ I₂ᵢ를 낸다.
출력은 스칼라이며 단위는 두 입력 벡터의 SI 단위의 곱이다.
"""
struct DotProduct <: Block
    width::Int

    function DotProduct(; width=3)
        return new(signal_port_count(width, "DotProduct width"))
    end
end

n_inputs(block::DotProduct) = 2 * block.width
n_outputs(::DotProduct) = 1
has_direct_feedthrough(::DotProduct) = true

function outputs!(y, block::DotProduct, x, u, t)
    output = 0.0
    for i in 1:block.width
        output += u[i] * u[block.width + i]
    end
    y[1] = output
    return nothing
end

"""
    SumOfElements(; size=(3, 1), all=false)

r×c 입력을 열 우선 순서의 r·c개 포트에서 읽는다. 벡터이거나 all=true이면
y₁ = Σᵢ uᵢ, 나머지 행렬은 열마다 yⱼ = Σᵢ Iᵢⱼ를 낸다. 출력은 입력과 같은 SI 단위다.
"""
struct SumOfElements <: Block
    size::Tuple{Int, Int}
    all::Bool

    function SumOfElements(; size=(3, 1), all::Bool=false)
        return new(signal_matrix_size(size, "SumOfElements size"), all)
    end
end

n_inputs(block::SumOfElements) = prod(block.size)
has_direct_feedthrough(::SumOfElements) = true

function n_outputs(block::SumOfElements)
    rows, columns = block.size
    if block.all || rows == 1
        return 1
    end
    return columns
end

@inline function sum_input_ports(block::SumOfElements, output_port)
    if n_outputs(block) == 1
        return 1:n_inputs(block)
    end
    rows = block.size[1]
    return ((output_port - 1) * rows + 1):(output_port * rows)
end

function output_dependencies(block::SumOfElements)
    output_count = n_outputs(block)
    return dense_dependency_rows(output_count, 0), [collect(sum_input_ports(block, i)) for i in 1:output_count]
end

function outputs!(y, block::SumOfElements, x, u, t)
    for output_port in 1:n_outputs(block)
        output = 0.0
        for input_port in sum_input_ports(block, output_port)
            output += u[input_port]
        end
        y[output_port] = output
    end
    return nothing
end

"""
    Selector(; width=1, indices=[1])

width개 입력에서 yᵢ = u[indices[i]]를 골라 length(indices)개 포트로 낸다.
번호는 1부터 세며 중복을 허용한다. 각 출력은 고른 입력과 같은 SI 단위다.
"""
struct Selector <: Block
    width::Int
    indices::Vector{Int}

    function Selector(; width=1, indices=[1])
        input_count = signal_port_count(width, "Selector width")
        if (!isa(indices, Tuple) && !isa(indices, AbstractVector)) || isempty(indices)
            throw(ArgumentError("Selector indices must be a nonempty sequence of integers"))
        end
        ports = Int[]
        for index in indices
            if !isa(index, Integer) || index isa Bool || index < 1 || index > input_count
                throw(ArgumentError("Selector indices must be integers between 1 and width"))
            end
            push!(ports, Int(index))
        end
        return new(input_count, ports)
    end
end

n_inputs(block::Selector) = block.width
n_outputs(block::Selector) = length(block.indices)
has_direct_feedthrough(::Selector) = true

function output_dependencies(block::Selector)
    return dense_dependency_rows(n_outputs(block), 0), [[index] for index in block.indices]
end

function outputs!(y, block::Selector, x, u, t)
    for i in eachindex(block.indices)
        y[i] = u[block.indices[i]]
    end
    return nothing
end

# Measurement Selector (MA)의 습도 지정과 F의 성분 번호.
const MEASUREMENT_SELECTOR_MOISTURE_INDICES = (relative_humidity=3, specific_humidity=4, mole_fraction=5,
    humidity_ratio=6)
const MEASUREMENT_SELECTOR_TRACE_GAS_INDICES = (mass_fraction=7, mole_fraction=8)

"""
    MeasurementSelectorMA(; moisture_spec=:relative_humidity, trace_gas_spec=:mass_fraction)

습공기 체적실 출력 F = [p, T, RH, x_w, y_w, HR, x_g, y_g, r_d] (9개 입력)에서 P = F₁ [Pa], T = F₂ [K],
W (습도), G (미량 기체), D = F₉를 고른다 (Simscape Measurement Selector (MA)).
W는 `moisture_spec`이 `:relative_humidity`이면 F₃, `:specific_humidity`이면 F₄, `:mole_fraction`이면 F₅,
`:humidity_ratio`이면 F₆이다. G는 `trace_gas_spec`이 `:mass_fraction`이면 F₇, `:mole_fraction`이면 F₈이다.
`Selector(width=9, indices=[1, 2, W, G, 9])`를 돌려준다.
"""
function MeasurementSelectorMA(; moisture_spec=:relative_humidity, trace_gas_spec=:mass_fraction)
    moisture_spec = Symbol(moisture_spec)
    trace_gas_spec = Symbol(trace_gas_spec)
    if !haskey(MEASUREMENT_SELECTOR_MOISTURE_INDICES, moisture_spec)
        throw(ArgumentError("moisture_spec must be relative_humidity, specific_humidity, mole_fraction or humidity_ratio"))
    end
    if !haskey(MEASUREMENT_SELECTOR_TRACE_GAS_INDICES, trace_gas_spec)
        throw(ArgumentError("trace_gas_spec must be mass_fraction or mole_fraction"))
    end
    moisture_index = MEASUREMENT_SELECTOR_MOISTURE_INDICES[moisture_spec]
    trace_gas_index = MEASUREMENT_SELECTOR_TRACE_GAS_INDICES[trace_gas_spec]
    return Selector(; width=9, indices=[1, 2, moisture_index, trace_gas_index, 9])
end

"""
    ThreeElementDemux()

1×3 행 벡터의 입력 세 개를 yᵢ = uᵢ (i = 1, 2, 3)로 각각 전달한다.
각 스칼라 출력은 대응하는 입력과 같은 SI 단위다.
"""
struct ThreeElementDemux <: Block end

n_inputs(::ThreeElementDemux) = 3
n_outputs(::ThreeElementDemux) = 3
has_direct_feedthrough(::ThreeElementDemux) = true

function output_dependencies(::ThreeElementDemux)
    return dense_dependency_rows(3, 0), [[1], [2], [3]]
end

function outputs!(y, ::ThreeElementDemux, x, u, t)
    for i in 1:3
        y[i] = u[i]
    end
    return nothing
end

"""
    VectorNorm(; width=3)

width개 입력의 유클리드 노름 y = √(Σᵢ uᵢ²)을 스칼라로 낸다.
출력은 입력과 같은 SI 단위다.
"""
struct VectorNorm <: Block
    width::Int

    function VectorNorm(; width=3)
        return new(signal_port_count(width, "VectorNorm width"))
    end
end

n_inputs(block::VectorNorm) = block.width
n_outputs(::VectorNorm) = 1
has_direct_feedthrough(::VectorNorm) = true

function outputs!(y, block::VectorNorm, x, u, t)
    squared_norm = 0.0
    for i in 1:block.width
        squared_norm += u[i] * u[i]
    end
    y[1] = sqrt(squared_norm)
    return nothing
end
