# 고치는 중인 그림. 글은 바꾸기마다 고치고, 신호 선은 단자로 풀어 두었다가 마지막에 번호를 다시 매긴다.

"""
    DraftWire(from, to, entry)

신호 선 하나. 양 끝은 단자이고, 케이스가 없는 단자를 가리켰으면 적힌 글이다. `entry`는 `[[connection]]`의 번호다 (새 선이면 0).
"""
mutable struct DraftWire
    from::Union{TerminalRef, String}
    to::Union{TerminalRef, String}
    entry::Int
end

"""
    DiagramDraft(text, params)

고치는 중인 케이스. `text`가 원본이고 `model`은 그것을 읽은 것이다.
`held_shapes`는 고치는 동안 만들 수 없게 된 블록의 마지막 모양이다. 뒤의 바꾸기가 그 블록을 고칠 때까지 단자를 지킨다.
"""
mutable struct DiagramDraft
    text::String
    model::DiagramModel
    shapes::ShapeCache
    held_shapes::Dict{String, BlockShape}
    wires::Vector{DraftWire}
    # 케이스에 적을 자리와, 케이스에서 지울 자리의 id
    places::Dict{String, Place}
    dropped_places::Set{String}
    added::Vector{String}
    notes::Vector{String}
    # 되돌리기 기록에 남길 말
    changes::Vector{String}
end

function DiagramDraft(text::AbstractString, params::AbstractDict)
    shapes = ShapeCache()
    model = diagram_model(params; shapes)
    numbers = SignalNumbers(model)
    wires = [DraftWire(read_signal(numbers, get(connection, "from", ""), :output), read_signal(numbers, get(connection, "to", ""), :input), entry)
             for (entry, connection) in enumerate(table_list(params, "connection"))]
    return DiagramDraft(text, model, shapes, Dict{String, BlockShape}(), wires, stored_places(params), Set{String}(), String[], String[], String[])
end

function edit_text!(draft::DiagramDraft, edits::AbstractVector)
    if isempty(edits)
        return draft
    end
    draft.text = edit_toml(draft.text, edits)
    draft.model = diagram_model(TOML.parse(draft.text); shapes=draft.shapes)
    return draft
end

set_edit(path, value) = Dict{String, Any}("set" => path, "value" => value)
append_edit(path, value) = Dict{String, Any}("append" => path, "value" => value)
remove_edit(path) = Dict{String, Any}("remove" => path)
key_path(path, key) = "$(path).$(json_text(String(key)))"
place_path(id) = key_path("diagram.place", id)

current_shape(draft::DiagramDraft, block::DiagramBlock) = get(draft.held_shapes, block.id, block.shape)

find_network(model::DiagramModel, name::String) = model.networks[findfirst(network -> network.name == name, model.networks)]

# ---- 바꾸기의 칸을 읽는다 ----

function find_block(draft::DiagramDraft, id)
    model = draft.model
    if !isa(id, AbstractString) || !haskey(model.positions, id)
        shown = id isa AbstractString ? id : json_text(id)
        throw(OperationError("unknown_block", "블록 $(repr(shown))이(가) 없습니다"; hint=nearest_names(shown, [block.id for block in model.blocks])))
    elseif id in model.duplicate_ids
        throw(OperationError("duplicate_name", "이름이 같은 블록이 둘 이상이라 어느 것인지 알 수 없습니다: $(id)"; hint="case_edit으로 이름을 먼저 가르십시오."))
    end
    return model.blocks[model.positions[id]]
end

const TERMINAL_HINT = "단자의 예: {\"block\": \"net/R1\", \"side\": \"port\", \"index\": 1}. side는 port, input, output이고 번호는 1부터다"

function find_terminal(draft::DiagramDraft, value)
    if !isa(value, AbstractDict) || !issetequal(keys(value), ("block", "side", "index"))
        throw(OperationError("invalid_terminal", "단자를 읽을 수 없습니다"; hint=TERMINAL_HINT))
    end
    side_name, index = value["side"], value["index"]
    if side_name ∉ ("port", "input", "output") || !isa(index, Integer) || index isa Bool
        throw(OperationError("invalid_terminal", "단자의 side나 index가 틀렸습니다"; hint=TERMINAL_HINT))
    end
    block = find_block(draft, value["block"])
    side = Symbol(side_name)
    shape = current_shape(draft, block)
    count = length(terminals(shape, side))
    if index < 1 || index > count
        throw(OperationError("unknown_terminal", "$(block.id)에는 $(SIDE_TITLES[side]) $(index)번이 없습니다"; hint=terminal_list_text(shape)))
    end
    return TerminalRef(block.id, side, Int(index))
end

function terminal_list_text(shape::BlockShape)
    parts = String[]
    for side in (:port, :input, :output)
        names = [terminal.name for terminal in terminals(shape, side)]
        if !isempty(names)
            push!(parts, "$(side) $(join(["$(index) ($(name))" for (index, name) in enumerate(names)], ", "))")
        end
    end
    return isempty(parts) ? "이 블록에는 단자가 없습니다." : "있는 단자: $(join(parts, "; "))"
end

draft_title(draft::DiagramDraft, terminal::TerminalRef) = terminal_title(terminal, current_shape(draft, find_block(draft, terminal.block)))

function draft_domain(draft::DiagramDraft, terminal::TerminalRef)
    shape = current_shape(draft, find_block(draft, terminal.block))
    return terminals(shape, terminal.side)[terminal.index].domain
end

# 모양이 바뀐 블록의 단자 번호: 옛 번호 ⇒ 새 번호 (없어졌으면 0).
# 이름이 모두 다르면 이름으로 찾는다. 센서의 압력 출력을 끄면 온도 출력이 2번에서 1번이 되어도 선은 온도를 따라간다.
# 이름이 번호뿐이거나 겹치면 같은 분야의 몇 번째 단자인지로 찾는다.
function terminal_map(old_terminals, new_terminals)
    by_name = has_clear_names(old_terminals) && has_clear_names(new_terminals)
    old_keys, new_keys = terminal_keys(old_terminals, by_name), terminal_keys(new_terminals, by_name)
    return map(eachindex(old_keys)) do index
        found = findfirst(==(old_keys[index]), new_keys)
        if found !== nothing
            return found
        end
        # 이름만 바뀐 단자는 번호를 지킨다.
        is_renamed = length(old_keys) == length(new_keys) && new_keys[index] ∉ old_keys
        return is_renamed ? index : 0
    end
end

function has_clear_names(terminals)
    names = [terminal.name for terminal in terminals]
    return allunique(names) && !any(name -> occursin(r"^[0-9]*$", name), names)
end

function terminal_keys(terminals, by_name::Bool)
    if by_name
        return [terminal.name for terminal in terminals]
    end
    counts = Dict{String, Int}()
    return map(terminals) do terminal
        counts[terminal.domain] = get(counts, terminal.domain, 0) + 1
        return "$(terminal.domain) $(counts[terminal.domain])"
    end
end

"""
    follow_shape!(draft, id, old_shape, new_shape)

블록의 단자가 바뀌면 신호 선과 절점을 따라 옮긴다. 없어진 단자의 선은 지우고 `notes`에 적는다.
"""
function follow_shape!(draft::DiagramDraft, id::String, old_shape::BlockShape, new_shape::BlockShape)
    maps = Dict(side => terminal_map(terminals(old_shape, side), terminals(new_shape, side)) for side in (:port, :input, :output))
    kept = DraftWire[]
    for wire in draft.wires
        lost = nothing
        for side in (:from, :to)
            terminal = getfield(wire, side)
            if terminal isa TerminalRef && terminal.block == id
                index = maps[terminal.side][terminal.index]
                if index == 0
                    lost = terminal
                else
                    setfield!(wire, side, TerminalRef(id, terminal.side, index))
                end
            end
        end
        if lost === nothing
            push!(kept, wire)
        else
            push!(draft.notes, "$(terminal_title(lost, old_shape))이(가) 없어져 신호 선을 지웠습니다")
        end
    end
    draft.wires = kept
    return maps[:port]
end

# 블록의 절점 이름을 포트의 수에 맞춘다. 없는 자리는 새 절점으로 채운다.
function full_nodes(draft::DiagramDraft, block::DiagramBlock)
    nodes = written_nodes(block)
    count = length(current_shape(draft, block).ports)
    if length(nodes) < count
        append!(nodes, fresh_nodes(find_network(draft.model, block.network), count - length(nodes)))
    end
    return nodes[1:count]
end

function nodes_edits(draft::DiagramDraft, block::DiagramBlock, nodes)
    return nodes == get(block.params, "nodes", nothing) ? Dict{String, Any}[] : [set_edit(key_path(block_path(block), "nodes"), nodes)]
end

# ---- 마무리 ----

"""
    write_signals!(draft)

신호 선을 지금의 부품 차례로 번호를 매겨 `[[connection]]`에 쓴다. 바뀌지 않은 선의 줄은 건드리지 않는다.
"""
function write_signals!(draft::DiagramDraft)
    # 끝까지 만들 수 없는 블록은 다음에 읽을 때의 모양에 맞춘다.
    for (id, shape) in collect(draft.held_shapes)
        delete!(draft.held_shapes, id)
        follow_shape!(draft, id, shape, find_block(draft, id).shape)
    end
    numbers = SignalNumbers(draft.model)
    entries = table_list(draft.model.params, "connection")
    kept = Set{Int}()
    edits = Dict{String, Any}[]
    appended = Dict{String, Any}[]
    for wire in draft.wires
        from = written_signal(numbers, wire.from, :output)
        to = written_signal(numbers, wire.to, :input)
        if from === nothing || to === nothing
            push!(draft.notes, "없는 단자를 가리키던 신호 선 $(wire_text(wire))을(를) 지웠습니다")
        elseif wire.entry == 0
            push!(appended, append_edit("connection", Dict{String, Any}("from" => from, "to" => to)))
        else
            push!(kept, wire.entry)
            for (key, value) in (("from", from), ("to", to))
                old_value = get(entries[wire.entry], key, "")
                if old_value isa AbstractString && plain_signal(String(old_value)) != value && old_value != value
                    push!(edits, set_edit("connection[$(wire.entry)].$(key)", value))
                end
            end
        end
    end
    removed = [remove_edit("connection[$(entry)]") for entry in length(entries):-1:1 if entry ∉ kept]
    return edit_text!(draft, [edits; removed; appended])
end

wire_text(wire::DraftWire) = join([side isa String ? side : "$(side.block):$(side.index)" for side in (wire.from, wire.to)], " → ")

written_signal(numbers::SignalNumbers, terminal::TerminalRef, side::Symbol) = get(numbers.of_terminal, terminal, nothing)

# 없는 번호를 가리키던 글이 부품이 늘어 있는 번호가 되면, 뜻하지 않은 선이 생긴다. 그런 선은 지운다.
function written_signal(numbers::SignalNumbers, text::String, side::Symbol)
    terminal = get(numbers.of_text, (side, plain_signal(text)), nothing)
    is_network_signal = terminal !== nothing && numbers.model.blocks[numbers.model.positions[terminal.block]].kind == "component"
    return is_network_signal ? nothing : text
end

"""
    write_places!(draft)

바뀐 자리만 `[diagram.place]`에 쓴다. 자리가 하나라도 있으면 새 블록도 빈자리에 놓는다.
"""
function write_places!(draft::DiagramDraft)
    params = draft.model.params
    stored = stored_places(params)
    ids = [block.id for block in draft.model.blocks]
    if any(id -> haskey(draft.places, id), ids) && any(id -> !haskey(draft.places, id), draft.added)
        complete = complete_places(draft.model, draft.places)
        for id in draft.added
            draft.places[id] = complete[id]
        end
    end
    table = get(get(params, "diagram", Dict{String, Any}()), "place", Dict{String, Any}())
    dropped = sort!([id for id in draft.dropped_places if haskey(table, id) && !haskey(draft.places, id)])
    changed = unique(id for id in ids if haskey(draft.places, id) && get(stored, id, nothing) != draft.places[id])
    edits = [remove_edit(place_path(id)) for id in dropped]
    if isempty(table) && !isempty(changed)
        push!(edits, set_edit("diagram.place", Dict{String, Any}(id => place_values(draft.places[id]) for id in changed)))
    else
        append!(edits, [set_edit(place_path(id), place_values(draft.places[id])) for id in changed])
    end
    return edit_text!(draft, edits)
end
