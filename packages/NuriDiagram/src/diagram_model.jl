# 케이스의 표를 블록, 단자, 신호 번호로 읽는다. 그림을 읽는 일과 고치는 일이 함께 쓴다.

const NETWORK_TYPES = ("physical_network", "electrical_network")
const GROUND_NODE = "ground"

"""
    TerminalRef(block, side, index)

블록의 단자 하나를 가리킨다. `side`는 `:port`, `:input`, `:output`이고 `index`는 1부터다.
망의 신호 번호와 달리, 다른 부품을 넣고 빼도 바뀌지 않는다.
"""
struct TerminalRef
    block::String
    side::Symbol
    index::Int
end

"""
    DiagramBlock

그림의 블록 하나. `block_index`는 `[[block]]`의 번호이고, `component_index`는 그 안의 `[[block.component]]`의 번호다 (신호 블록이면 0).
`shape_error`는 풀이가 이 블록을 만들지 못하는 까닭이다. 그때의 `shape`는 짐작한 모양이다.
"""
struct DiagramBlock
    id::String
    name::String
    kind::String
    type::String
    model::String
    network::String
    block_index::Int
    component_index::Int
    params::Dict{String, Any}
    shape::BlockShape
    shape_error::String
end

struct DiagramNetwork
    name::String
    block_index::Int
    blocks::Vector{DiagramBlock}
end

struct DiagramModel
    params::Dict{String, Any}
    blocks::Vector{DiagramBlock}
    networks::Vector{DiagramNetwork}
    # id ⇒ blocks의 번호. 이름이 겹치면 앞의 블록이다.
    positions::Dict{String, Int}
    duplicate_ids::Set{String}
end

"블록의 표를 적은 글 ⇒ (모양, 만들 수 없는 까닭). 고치는 동안 같은 블록을 다시 만들지 않게 한다."
const ShapeCache = Dict{String, Tuple{BlockShape, String}}

"""
    diagram_model(params; shapes=ShapeCache()) -> DiagramModel

`solver = "system"`인 케이스의 내용을 블록의 목록으로 읽는다. 만들 수 없는 블록도 목록에 남는다.
"""
function diagram_model(params::AbstractDict; shapes::ShapeCache=ShapeCache())
    blocks = DiagramBlock[]
    networks = DiagramNetwork[]
    for (block_index, table) in enumerate(table_list(params, "block"))
        name = table_name(table, block_index)
        if is_network(table)
            network = DiagramNetwork(name, block_index, DiagramBlock[])
            for (component_index, component) in enumerate(table_list(table, "component"))
                push!(network.blocks, read_block(component, "component", network.name, block_index, component_index, shapes))
            end
            push!(networks, network)
            append!(blocks, network.blocks)
        else
            push!(blocks, read_block(table, "block", "", block_index, 0, shapes))
        end
    end
    positions = Dict{String, Int}()
    duplicate_ids = Set{String}()
    for (position, block) in enumerate(blocks)
        if haskey(positions, block.id)
            push!(duplicate_ids, block.id)
        else
            positions[block.id] = position
        end
    end
    return DiagramModel(params, blocks, networks, positions, duplicate_ids)
end

# 표의 목록. 모양이 틀린 원소는 번호를 지키도록 빈 표로 읽는다.
function table_list(table::AbstractDict, key::AbstractString)
    items = get(table, key, Any[])
    if !isa(items, AbstractVector)
        return Dict{String, Any}[]
    end
    return [item isa AbstractDict ? item : Dict{String, Any}() for item in items]
end

is_network(table::AbstractDict) = get(table, "type", "") in NETWORK_TYPES

function table_name(table::AbstractDict, index::Int)
    name = get(table, "name", "")
    if name isa AbstractString && !isempty(name)
        return String(name)
    end
    return "?$(index)"
end

function read_block(params, kind, network, block_index, component_index, shapes)
    name = table_name(params, kind == "component" ? component_index : block_index)
    id = kind == "component" ? "$(network)/$(name)" : name
    type = get(params, "type", "")
    type = type isa AbstractString ? String(type) : ""
    shape, shape_error = shape_of_table(params, kind, shapes)
    model = kind == "component" ? model_of_table(params, type) : ""
    return DiagramBlock(id, name, kind, type, model, network, block_index, component_index, params, shape, shape_error)
end

# `model`이 블록의 갈래 (다이오드의 모델 등)인 부품만 갈래를 적는다. 케이스에 없으면 풀이가 고르는 갈래다.
# 다른 부품의 `model` 키 (멈춤쇠의 모델 등)는 보통 값이다.
function model_of_table(params, type::String)
    given = get(params, "model", "")
    entry = given isa AbstractString ? catalog_entry(type, given; kind="component") : nothing
    if entry === nothing
        entry = catalog_entry(type, ""; kind="component")
    end
    return entry === nothing ? "" : String(entry["model"])
end

entry_of_block(block::DiagramBlock) = catalog_entry(block.type, block.model; kind=block.kind)

block_path(block_index::Int, component_index::Int) =
    component_index == 0 ? "block[$(block_index)]" : "block[$(block_index)].component[$(component_index)]"
block_path(block::DiagramBlock) = block_path(block.block_index, block.component_index)

# ---- 블록의 모양 ----

function shape_of_table(params::AbstractDict, kind::String, shapes::ShapeCache)
    inner = Dict{String, Any}(name => value for (name, value) in params if name != "name")
    nodes = pop!(inner, "nodes", nothing)
    key = "$(kind) $(node_count(nodes)) $(NuriOperations.toml_inline(inner))"
    return get!(shapes, key) do
        return shape_or_guess(params, kind)
    end
end

node_count(nodes) = nodes isa AbstractVector ? length(nodes) : 0

function shape_or_guess(params::AbstractDict, kind::String)
    if !isa(get(params, "type", nothing), AbstractString)
        return guessed_shape(params, kind), "블록의 종류 (type)가 없습니다"
    end
    try
        return block_shape(params; kind=kind), ""
    catch exception
        return guessed_shape(params, kind), korean_reason(plain_error(exception))
    end
end

function try_shape(params::AbstractDict, kind::String)
    try
        return block_shape(params; kind=kind)
    catch exception
        if exception isa InterruptException
            rethrow()
        end
        return nothing
    end
end

function plain_error(exception)
    if exception isa InterruptException
        throw(exception)
    elseif exception isa ArgumentError
        return exception.msg
    end
    return String(first(split(sprint(showerror, exception), '\n')))
end

"""
    guessed_shape(params, kind) -> BlockShape

만들 수 없는 블록의 모양을 짐작한다. 값 하나만 틀렸으면 그 값을 빼거나 기본값으로 바꾼 모양이고,
그래도 안 되면 목록의 기본값으로 만든 모양, 마지막으로 `nodes`의 수만큼 포트가 있는 모양이다.
"""
function guessed_shape(params::AbstractDict, kind::String)
    type = get(params, "type", nothing)
    if type isa AbstractString
        model = get(params, "model", "")
        entry = model isa AbstractString ? catalog_entry(type, model; kind=kind) : nothing
        if entry === nothing
            entry = catalog_entry(type, ""; kind=kind)
        end
        initial_values = entry === nothing ? Dict{String, Any}() : required_values(entry)
        for key in sort!(collect(keys(params)))
            if key in ("name", "type", "nodes")
                continue
            end
            repaired = Dict{String, Any}(params)
            delete!(repaired, key)
            if haskey(initial_values, key)
                repaired[key] = initial_values[key]
            end
            shape = try_shape(repaired, kind)
            if shape !== nothing
                return shape
            end
        end
        plain = Dict{String, Any}(initial_values)
        plain["type"] = type
        plain["name"] = "guess"
        if entry !== nothing && !isempty(entry["model"])
            plain["model"] = entry["model"]
        end
        shape = try_shape(plain, kind)
        if shape !== nothing
            return shape
        end
    end
    ports = [DiagramTerminal(string(port), "", "") for port in 1:node_count(get(params, "nodes", nothing))]
    return BlockShape(ports, DiagramTerminal[], DiagramTerminal[])
end

# 꼭 적어야 하는 값과, 새로 놓을 때 쓸 값.
function required_values(entry)
    found = Dict{String, Any}()
    for value in entry["values"]
        if value["required"] == true
            initial = get(value, "initial", nothing)
            if initial === nothing
                initial = get(value, "default", nothing)
            end
            if initial !== nothing
                found[value["key"]] = initial
            end
        end
    end
    return found
end

function terminals(shape::BlockShape, side::Symbol)
    if side == :port
        return shape.ports
    elseif side == :input
        return shape.inputs
    end
    return shape.outputs
end

# ---- 절점 ----

"케이스에 적힌 절점 이름. 글의 목록이 아니면 빈 목록이다."
function written_nodes(block::DiagramBlock)
    nodes = get(block.params, "nodes", nothing)
    if nodes isa AbstractVector && all(node -> node isa AbstractString, nodes)
        return String[node for node in nodes]
    end
    return String[]
end

"""
    node_ends(network) -> Vector{Pair{String, Vector{TerminalRef}}}

망의 절점마다 거기 이은 포트를 처음 나온 순서로 모은다. `ground`도 한 절점이다.
"""
function node_ends(network::DiagramNetwork)
    ends = Pair{String, Vector{TerminalRef}}[]
    positions = Dict{String, Int}()
    for block in network.blocks
        for (port, node) in enumerate(written_nodes(block))
            if port > length(block.shape.ports)
                break
            end
            position = get!(positions, node) do
                push!(ends, node => TerminalRef[])
                return length(ends)
            end
            push!(ends[position].second, TerminalRef(block.id, :port, port))
        end
    end
    return ends
end

# ---- 신호 번호 ----

"""
    network_signals(network, side) -> Vector{TerminalRef}

망의 신호 번호 순서로 늘어놓은 부품의 단자. 번호는 부품의 차례로 이어 센다: 부품 i의 k번째 신호는 Σ_{j<i} n_j + k번이다.
"""
function network_signals(network::DiagramNetwork, side::Symbol)
    signals = TerminalRef[]
    for block in network.blocks
        for index in eachindex(terminals(block.shape, side))
            push!(signals, TerminalRef(block.id, side, index))
        end
    end
    return signals
end

"""
    SignalNumbers(model)

케이스의 신호 이름 (`"net:3"`)과 단자 (`TerminalRef`)를 서로 바꾼다.
"""
struct SignalNumbers
    model::DiagramModel
    of_text::Dict{Tuple{Symbol, String}, TerminalRef}
    of_terminal::Dict{TerminalRef, String}
end

function SignalNumbers(model::DiagramModel)
    numbers = SignalNumbers(model, Dict{Tuple{Symbol, String}, TerminalRef}(), Dict{TerminalRef, String}())
    for side in (:input, :output)
        for network in model.networks
            for (number, terminal) in enumerate(network_signals(network, side))
                add_signal!(numbers, "$(network.name):$(number)", terminal)
            end
        end
        for block in model.blocks
            if block.kind == "block"
                for index in eachindex(terminals(block.shape, side))
                    add_signal!(numbers, "$(block.name):$(index)", TerminalRef(block.id, side, index))
                end
            end
        end
    end
    return numbers
end

# 이름이 겹친 블록은 어느 것을 가리키는지 알 수 없으므로 번호를 매기지 않는다.
function add_signal!(numbers::SignalNumbers, text::String, terminal::TerminalRef)
    if terminal.block in numbers.model.duplicate_ids
        return nothing
    end
    key = (terminal.side, text)
    if !haskey(numbers.of_text, key)
        numbers.of_text[key] = terminal
        numbers.of_terminal[terminal] = text
    end
    return nothing
end

"케이스의 `from`이나 `to`를 단자로 바꾼다. 가리키는 단자가 없으면 적힌 글을 그대로 돌려준다."
function read_signal(numbers::SignalNumbers, value, side::Symbol)
    text = value isa AbstractString ? String(value) : ""
    return get(numbers.of_text, (side, plain_signal(text)), text)
end

# "net:01"처럼 쓴 번호도 풀이가 읽는 대로 읽는다.
function plain_signal(text::String)
    parts = split(text, ':')
    if length(parts) != 2
        return text
    end
    number = tryparse(Int, parts[2])
    return number === nothing ? text : "$(parts[1]):$(number)"
end
