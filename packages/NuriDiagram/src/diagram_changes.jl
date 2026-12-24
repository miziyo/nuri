# 그림의 바꾸기 하나하나: 블록을 놓고, 지우고, 옮기고, 값을 바꾸고, 이름을 바꾸고, 잇고, 떼고, 풀이 설정을 바꾼다.

"바꾸기의 이름 ⇒ 함께 쓸 수 있는 칸"
const CHANGE_FIELDS = [
    "add" => ["model", "kind", "place", "values", "name"],
    "remove" => String[],
    "move" => ["place"],
    "set" => ["key", "value"],
    "rename" => ["name"],
    "connect" => String[],
    "disconnect" => String[],
    "simulation" => String[],
]

"조작 설명에 쓰는 바꾸기의 예."
const DIAGRAM_EDIT_HINT = "바꾸기: 놓기 {\"add\": \"resistor\", \"place\": [200, 100, 0], \"values\": {\"R\": 2.0}, \"name\": \"R1\"} (model, place, values, name은 없어도 된다. 신호 블록과 회로망 부품에 모두 있는 종류는 \"kind\": \"block\"이나 \"component\"를 적는다), 지우기 {\"remove\": \"net/R1\"}, 옮기기 {\"move\": \"net/R1\", \"place\": [x, y, 회전]} (격자 20 px, 회전 0, 90, 180, 270), 값 {\"set\": \"net/R1\", \"key\": \"R\", \"value\": 3.0} (null이면 기본값), 이름 {\"rename\": \"net/R1\", \"name\": \"R2\"}, 잇기 {\"connect\": [{\"block\": \"net/R1\", \"side\": \"port\", \"index\": 2}, {\"block\": \"net/C1\", \"side\": \"port\", \"index\": 1}]} (둘째가 \"ground\"이면 기준 절점. side는 port, input, output, 번호는 1부터), 떼기 {\"disconnect\": {\"block\": \"net/R1\", \"side\": \"port\", \"index\": 2}}, 풀이 설정 {\"simulation\": {\"t_end\": 2.0, \"n_steps\": 400}}"

"바꾸기의 이름을 찾고 칸을 검사한다."
function change_action(change)
    actions = [action for (action, _) in CHANGE_FIELDS if haskey(change, action)]
    if length(actions) != 1
        problem = isempty(actions) ? "바꾸기의 이름이 없습니다" : "바꾸기 하나에는 이름이 하나만 옵니다: $(join(actions, ", "))"
        throw(OperationError("invalid_change", problem; hint="쓸 수 있는 이름: $(join(first.(CHANGE_FIELDS), ", "))"))
    end
    action = actions[1]
    fields = CHANGE_FIELDS[findfirst(entry -> entry.first == action, CHANGE_FIELDS)].second
    for name in sort!(collect(keys(change)))
        if name != action && name ∉ fields
            throw(OperationError("invalid_change", "$(action)에는 $(repr(name)) 칸이 없습니다"; hint=NuriOperations.name_hint(name, [action; fields])))
        end
    end
    return action
end

function required_field(change, name::String)
    if !haskey(change, name)
        throw(OperationError("invalid_change", "$(name) 칸이 필요합니다"; hint="diagram_edit의 설명에 바꾸기마다 예가 있습니다."))
    end
    return change[name]
end

function apply_change!(draft::DiagramDraft, change)
    action = change_action(change)
    if action == "add"
        add_block!(draft, change)
    elseif action == "remove"
        remove_block!(draft, change["remove"])
    elseif action == "move"
        move_block!(draft, change["move"], required_field(change, "place"))
    elseif action == "set"
        set_block_value!(draft, change["set"], required_field(change, "key"), required_field(change, "value"))
    elseif action == "rename"
        rename_block!(draft, change["rename"], required_field(change, "name"))
    elseif action == "connect"
        connect_terminals!(draft, change["connect"])
    elseif action == "disconnect"
        disconnect_terminal!(draft, change["disconnect"])
    else
        change_simulation!(draft, change["simulation"])
    end
    return draft
end

# ---- 놓기 ----

function add_block!(draft::DiagramDraft, change)
    entry = find_entry(change["add"], get(change, "model", ""), get(change, "kind", nothing))
    kind, type = entry["kind"], entry["type"]
    values = block_values(entry, get(change, "values", Dict{String, Any}()))
    place = haskey(change, "place") ? needed_place(change["place"]) : nothing
    network_name = kind == "component" ? first_network!(draft) : ""
    model = draft.model
    name = haskey(change, "name") ? check_block_name(model, change["name"], network_name) : new_block_name(model, type, network_name)
    settings = Pair{String, Any}["type" => type]
    if !isempty(entry["model"])
        push!(settings, "model" => entry["model"])
    end
    if kind == "component"
        network = find_network(model, network_name)
        table = Dict{String, Any}([settings; values; "name" => name])
        shape, _ = shape_of_table(table, kind, draft.shapes)
        push!(settings, "nodes" => fresh_nodes(network, length(shape.ports)))
        list_path = "block[$(network.block_index)].component"
        path = "$(list_path)[$(length(network.blocks) + 1)]"
        id = "$(network_name)/$(name)"
    else
        list_path = "block"
        path = "block[$(length(table_list(model.params, "block")) + 1)]"
        id = name
    end
    # 한 번에 더하면 키가 글자 순서로 적힌다. 이름과 종류가 앞에 오도록 하나씩 적는다.
    edit_text!(draft, [append_edit(list_path, Dict{String, Any}("name" => name)); [set_edit(key_path(path, key), value) for (key, value) in [settings; values]]])
    push!(draft.added, id)
    push!(draft.changes, "$(id) 놓기")
    if place !== nothing
        draft.places[id] = place
    end
    return draft
end

"종류와 모델에 맞는 블록 목록의 항목. 신호 블록과 부품에 같은 이름이 있으면 `kind`로 가른다."
function find_entry(type, model, kind)
    if !isa(type, AbstractString) || !isa(model, AbstractString) || kind ∉ (nothing, "component", "block")
        throw(OperationError("invalid_change", "add와 model에는 글이, kind에는 \"component\"나 \"block\"이 옵니다"; hint="예: {\"add\": \"diode\", \"model\": \"exponential\"}"))
    elseif type in NETWORK_TYPES
        throw(OperationError("unknown_type", "$(type)은(는) 부품을 담는 망이라 놓을 수 없습니다"; hint="부품을 놓으면 망은 저절로 생깁니다."))
    end
    kinds = kind === nothing ? ("component", "block") : (kind,)
    found = [entry for entry in (catalog_entry(type, model; kind=candidate) for candidate in kinds) if entry !== nothing]
    if length(found) > 1
        throw(OperationError("ambiguous_type", "$(type)은(는) 신호 블록과 회로망 부품에 모두 있습니다"; hint="\"kind\": \"block\" (신호)이나 \"kind\": \"component\" (부품)를 함께 적으십시오."))
    elseif length(found) == 1
        return found[1]
    end
    models = known_models(type)
    if !isempty(models)
        throw(OperationError("unknown_type", "$(type)에 모델 $(repr(model))이(가) 없습니다"; hint=NuriOperations.name_hint(model, models)))
    end
    throw(OperationError("unknown_type", "블록 종류 $(repr(type))이(가) 없습니다"; hint="$(nearest_names(type, known_types())). 모든 블록은 block_catalog로 봅니다."))
end

catalog_blocks() = (entry for group in block_catalog() for entry in group["blocks"])
known_types() = unique(entry["type"] for entry in catalog_blocks())
known_models(type) = [entry["model"] for entry in catalog_blocks() if entry["type"] == type]

function block_values(entry, given)
    if !isa(given, AbstractDict)
        throw(OperationError("invalid_change", "values에는 객체가 옵니다"; hint="예: {\"R\": 2.0}"))
    end
    listed = String[value["key"] for value in entry["values"]]
    for key in sort!(collect(keys(given)))
        if key ∉ listed
            throw(unknown_key_error(entry["type"], key, listed))
        end
    end
    needed = required_values(entry)
    values = Pair{String, Any}[]
    for key in listed
        value = get(given, key, nothing)
        if value === nothing
            value = get(needed, key, nothing)
        end
        if value !== nothing
            push!(values, key => value)
        end
    end
    return values
end

unknown_key_error(type, key, listed) =
    OperationError("unknown_key", "$(type)에는 값 $(repr(key))이(가) 없습니다"; where=String(key), hint=isempty(listed) ? "이 블록에는 값이 없습니다." : nearest_names(String(key), listed))

# 부품을 넣을 망. 없으면 net을 만든다.
function first_network!(draft::DiagramDraft)
    if isempty(draft.model.networks)
        taken = taken_ids(draft.model, "")
        name = "net"
        number = 2
        while name in taken
            name = "net$(number)"
            number += 1
        end
        edit_text!(draft, [append_edit("block", Dict{String, Any}("name" => name, "type" => "physical_network"))])
    end
    return first(draft.model.networks).name
end

function needed_place(value; turn::Int=0)
    place = read_place(value; turn=turn)
    if place === nothing
        throw(OperationError("invalid_place", "자리는 [x, y, 회전]입니다"; where="place", hint="x와 y는 유한한 수 (px), 회전은 0, 90, 180, 270 가운데 하나입니다."))
    end
    return place
end

# ---- 지우기, 옮기기, 이름 ----

function remove_block!(draft::DiagramDraft, id)
    block = find_block(draft, id)
    filter!(wire -> !any(side -> side isa TerminalRef && side.block == block.id, (wire.from, wire.to)), draft.wires)
    # 마지막 부품을 지우면 빈 망이 남는다. 빈 망은 풀 수 없으므로 함께 지운다.
    is_last = block.kind == "component" && length(find_network(draft.model, block.network).blocks) == 1
    edit_text!(draft, [remove_edit(is_last ? block_path(block.block_index, 0) : block_path(block))])
    forget_id!(draft, block.id)
    filter!(!=(block.id), draft.added)
    push!(draft.changes, "$(block.id) 지우기")
    return draft
end

function forget_id!(draft::DiagramDraft, id::String)
    delete!(draft.held_shapes, id)
    delete!(draft.places, id)
    push!(draft.dropped_places, id)
    return draft
end

function move_block!(draft::DiagramDraft, id, value)
    block = find_block(draft, id)
    known = get(draft.places, block.id, Place(0, 0, 0))
    draft.places[block.id] = needed_place(value; turn=known.turn)
    push!(draft.changes, "$(block.id) 옮기기")
    return draft
end

function rename_block!(draft::DiagramDraft, id, name)
    block = find_block(draft, id)
    new_name = check_block_name(draft.model, name, block.network; except=block.id)
    if new_name == block.name
        return draft
    end
    new_id = isempty(block.network) ? new_name : "$(block.network)/$(new_name)"
    edit_text!(draft, [set_edit("$(block_path(block)).name", new_name)])
    place = get(draft.places, block.id, nothing)
    held_shape = get(draft.held_shapes, block.id, nothing)
    forget_id!(draft, block.id)
    if place !== nothing
        draft.places[new_id] = place
    end
    if held_shape !== nothing
        draft.held_shapes[new_id] = held_shape
    end
    renamed(side) = side isa TerminalRef && side.block == block.id ? TerminalRef(new_id, side.side, side.index) : side
    for wire in draft.wires
        wire.from = renamed(wire.from)
        wire.to = renamed(wire.to)
    end
    replace!(draft.added, block.id => new_id)
    push!(draft.changes, "$(block.id)의 이름을 $(new_name)(으)로")
    return draft
end

# ---- 값 ----

const FIXED_KEYS = Dict("name" => "이름은 rename으로 바꿉니다.", "type" => "종류를 바꾸려면 지우고 새로 놓으십시오.",
                        "nodes" => "절점은 connect와 disconnect로 바꿉니다.")

function set_block_value!(draft::DiagramDraft, id, key, value)
    block = find_block(draft, id)
    if !isa(key, AbstractString)
        throw(OperationError("invalid_change", "key에는 값의 이름이 옵니다"))
    elseif haskey(FIXED_KEYS, key)
        throw(OperationError("invalid_change", "$(key)은(는) set으로 바꾸지 않습니다"; where=key, hint=FIXED_KEYS[key]))
    end
    if key == "model" && !isempty(block.model)
        return change_model!(draft, block, value)
    end
    check_value_key(block, key, value)
    if value === nothing && !haskey(block.params, key)
        return draft
    end
    path = key_path(block_path(block), key)
    if value === nothing
        edit_text!(draft, [remove_edit(path)])
    elseif !is_same_value(get(block.params, key, nothing), value) || !isempty(block.shape_error)
        edit_text!(draft, [set_edit(path, value)])
    end
    follow_block!(draft, block)
    push!(draft.changes, "$(block.id)의 $(key) = $(shown_value(value))")
    return draft
end

# 갈래를 바꾸면 새 갈래가 모르는 값은 지운다. 남기면 풀이가 블록을 만들지 못한다.
function change_model!(draft::DiagramDraft, block::DiagramBlock, model)
    models = known_models(block.type)
    if model !== nothing && model ∉ models
        throw(OperationError("invalid_value", "$(block.type)에 모델 $(json_text(model))이(가) 없습니다"; where="model", hint="쓸 수 있는 모델: $(join(models, ", "))"))
    end
    path = block_path(block)
    edits = Dict{String, Any}[]
    if model !== nothing
        push!(edits, set_edit("$(path).model", model))
    elseif haskey(block.params, "model")
        push!(edits, remove_edit("$(path).model"))
    end
    entry = catalog_entry(block.type, model === nothing ? "" : model; kind=block.kind)
    listed = [value["key"] for value in entry["values"]]
    for key in sort!(collect(keys(block.params)))
        if key ∉ listed && key ∉ ("name", "type", "nodes", "model")
            push!(edits, remove_edit(key_path(path, key)))
            push!(draft.notes, "$(block.id)의 새 모델이 쓰지 않는 값 $(key)을(를) 지웠습니다")
        end
    end
    edit_text!(draft, edits)
    follow_block!(draft, block)
    push!(draft.changes, "$(block.id)의 모델 = $(shown_value(model))")
    return draft
end

shown_value(value) = value === nothing ? "기본값" : first(json_text(value), 60)

# 화면은 2.0을 2로 보낸다. 케이스에 2.0이 있으면 같은 값으로 보고 줄을 그대로 둔다.
function is_same_value(old, new)
    if old isa AbstractFloat && new isa Integer && !isa(new, Bool)
        return old == new
    end
    return typeof(old) == typeof(new) && isequal(old, new)
end

function check_value_key(block::DiagramBlock, key::AbstractString, value)
    entry = entry_of_block(block)
    if entry === nothing || haskey(block.params, key) && value !== nothing
        return nothing
    end
    position = findfirst(listed -> listed["key"] == key, entry["values"])
    if position === nothing && !haskey(block.params, key)
        throw(unknown_key_error(block.type, key, String[listed["key"] for listed in entry["values"]]))
    elseif position !== nothing && value === nothing && entry["values"][position]["required"]
        throw(OperationError("required_key", "$(block.type)의 $(key)은(는) 꼭 있어야 하는 값이라 지울 수 없습니다"; where=String(key), hint="다른 값을 적으십시오."))
    end
    return nothing
end

"값을 바꾼 뒤 단자의 수와 차례가 달라졌으면 절점과 신호 선을 맞춘다. 만들 수 없게 되었으면 앞의 모양을 지킨다."
function follow_block!(draft::DiagramDraft, old_block::DiagramBlock)
    old_shape = current_shape(draft, old_block)
    block = find_block(draft, old_block.id)
    if !isempty(block.shape_error)
        draft.held_shapes[block.id] = old_shape
        return draft
    end
    delete!(draft.held_shapes, block.id)
    port_map = follow_shape!(draft, block.id, old_shape, block.shape)
    if block.kind == "component"
        old_nodes = written_nodes(block)
        nodes = fill("", length(block.shape.ports))
        for (old_port, port) in enumerate(port_map)
            if port > 0 && old_port <= length(old_nodes)
                nodes[port] = old_nodes[old_port]
            end
        end
        empty_ports = findall(isempty, nodes)
        nodes[empty_ports] .= fresh_nodes(find_network(draft.model, block.network), length(empty_ports))
        edit_text!(draft, nodes_edits(draft, block, nodes))
    end
    return draft
end

# ---- 잇기와 떼기 ----

function connect_terminals!(draft::DiagramDraft, ends)
    if !isa(ends, AbstractVector) || length(ends) != 2 || all(==(GROUND_NODE), ends)
        throw(OperationError("invalid_change", "connect에는 단자 두 개가 옵니다. 둘째는 \"ground\"일 수 있습니다"; hint=TERMINAL_HINT))
    end
    if any(==(GROUND_NODE), ends)
        ground_port!(draft, find_terminal(draft, ends[1] == GROUND_NODE ? ends[2] : ends[1]))
        return draft
    end
    first, second = find_terminal(draft, ends[1]), find_terminal(draft, ends[2])
    if first == second
        throw(OperationError("invalid_connection", "$(draft_title(draft, first))을(를) 자기 자신에 이을 수 없습니다"))
    end
    sides = (first.side, second.side)
    if sides == (:port, :port)
        connect_ports!(draft, first, second)
    elseif sides == (:output, :input)
        connect_signal!(draft, first, second)
    elseif sides == (:input, :output)
        connect_signal!(draft, second, first)
    elseif :port in sides
        throw(OperationError("invalid_connection", "물리 포트와 신호 단자는 이을 수 없습니다: $(draft_title(draft, first)), $(draft_title(draft, second))";
                             hint="값을 재려면 센서를, 신호로 움직이려면 controlled 원천을 사이에 놓으십시오."))
    else
        side_text = first.side == :output ? "출력과 출력" : "입력과 입력"
        throw(OperationError("invalid_connection", "$(side_text)은 이을 수 없습니다: $(draft_title(draft, first)), $(draft_title(draft, second))"; hint="신호 선은 출력에서 입력으로 갑니다."))
    end
    push!(draft.changes, "$(first.block)과 $(second.block) 잇기")
    return draft
end

function connect_signal!(draft::DiagramDraft, from::TerminalRef, to::TerminalRef)
    # 입력에는 선이 하나만 온다. 있던 선이 있으면 그 줄을 고쳐 쓴다.
    existing = findfirst(wire -> wire.to == to, draft.wires)
    entry = existing === nothing ? 0 : draft.wires[existing].entry
    filter!(wire -> wire.to != to, draft.wires)
    push!(draft.wires, DraftWire(from, to, entry))
    return draft
end

function connect_ports!(draft::DiagramDraft, first::TerminalRef, second::TerminalRef)
    first_block, second_block = find_block(draft, first.block), find_block(draft, second.block)
    if first_block.network != second_block.network
        throw(OperationError("different_networks", "다른 망의 포트는 이을 수 없습니다: $(first.block), $(second.block)"; hint="같은 망의 부품끼리만 절점을 함께 씁니다."))
    end
    first_domain, second_domain = draft_domain(draft, first), draft_domain(draft, second)
    # 만들 수 없는 블록의 포트는 분야를 모른다. 그때는 고친 뒤의 문제 목록이 알려 준다.
    if first_domain != second_domain && !isempty(first_domain) && !isempty(second_domain)
        throw(OperationError("different_domains", "분야가 다른 포트는 이을 수 없습니다: $(draft_title(draft, first))은(는) $(domain_title(first_domain)), $(draft_title(draft, second))은(는) $(domain_title(second_domain))";
                             hint="두 분야를 잇는 변환기 (converter)를 사이에 놓으십시오."))
    end
    fill_nodes!(draft, first.block)
    fill_nodes!(draft, second.block)
    first_node, second_node = port_node(draft, first), port_node(draft, second)
    kept = kept_node(first_node, second_node)
    replaced = kept == first_node ? second_node : first_node
    if kept != replaced
        rename_node!(draft, first_block.network, replaced, kept)
    end
    return draft
end

# 기준 절점, 사람이 지은 이름, 먼저 고른 포트의 이름 순서로 남긴다.
function kept_node(first::String, second::String)
    if GROUND_NODE in (first, second)
        return GROUND_NODE
    elseif is_automatic_node(first) && !is_automatic_node(second)
        return second
    end
    return first
end

function fill_nodes!(draft::DiagramDraft, id::String)
    block = find_block(draft, id)
    return edit_text!(draft, nodes_edits(draft, block, full_nodes(draft, block)))
end

port_node(draft::DiagramDraft, terminal::TerminalRef) = written_nodes(find_block(draft, terminal.block))[terminal.index]

function rename_node!(draft::DiagramDraft, network_name::String, old::String, new::String)
    edits = Dict{String, Any}[]
    for block in find_network(draft.model, network_name).blocks
        nodes = written_nodes(block)
        if old in nodes
            append!(edits, nodes_edits(draft, block, replace(nodes, old => new)))
        end
    end
    return edit_text!(draft, edits)
end

function ground_port!(draft::DiagramDraft, terminal::TerminalRef)
    if terminal.side != :port
        throw(OperationError("invalid_connection", "신호 단자는 기준 절점에 이을 수 없습니다: $(draft_title(draft, terminal))"; hint="0을 넣으려면 constant 블록을 이으십시오."))
    end
    fill_nodes!(draft, terminal.block)
    node = port_node(draft, terminal)
    if node != GROUND_NODE
        rename_node!(draft, find_block(draft, terminal.block).network, node, GROUND_NODE)
    end
    push!(draft.changes, "$(terminal.block)을 기준 절점에 잇기")
    return draft
end

function disconnect_terminal!(draft::DiagramDraft, value)
    terminal = find_terminal(draft, value)
    if terminal.side == :port
        fill_nodes!(draft, terminal.block)
        block = find_block(draft, terminal.block)
        network = find_network(draft.model, block.network)
        nodes = written_nodes(block)
        node = nodes[terminal.index]
        is_shared = count(==(node), (other for member in network.blocks for other in written_nodes(member))) > 1
        if node == GROUND_NODE || is_shared
            nodes[terminal.index] = only(fresh_nodes(network, 1))
            edit_text!(draft, nodes_edits(draft, block, nodes))
        end
    else
        # 출력에서 떼면 그 출력이 가는 선을 모두 지운다.
        filter!(wire -> wire.from != terminal && wire.to != terminal, draft.wires)
    end
    push!(draft.changes, "$(terminal.block)의 $(SIDE_TITLES[terminal.side]) $(terminal.index)번 떼기")
    return draft
end

# ---- 풀이 설정 ----

const SIMULATION_KEYS = ["method", "t_end", "n_steps", "relative_tolerance", "absolute_tolerance", "order", "variable_order",
                         "maximum_step", "auto_scale_absolute_tolerance", "steady_start"]

# 고정 간격 방법은 오차 설정을 읽지 않고, 차수는 bdf와 ndf만 읽는다. 남아 있으면 풀이가 거절한다.
function unused_simulation_keys(method)
    if method in ("bdf", "ndf")
        return String[]
    elseif method == "dopri5"
        return ["order", "variable_order"]
    end
    return ["order", "variable_order", "relative_tolerance", "absolute_tolerance", "maximum_step", "auto_scale_absolute_tolerance"]
end

function change_simulation!(draft::DiagramDraft, settings)
    if !isa(settings, AbstractDict)
        throw(OperationError("invalid_change", "simulation에는 객체가 옵니다"; hint="예: {\"simulation\": {\"t_end\": 2.0}}"))
    end
    simulation = get(draft.model.params, "simulation", Dict{String, Any}())
    edits = Dict{String, Any}[]
    for key in sort!(collect(keys(settings)))
        value = settings[key]
        if key ∉ SIMULATION_KEYS
            throw(OperationError("unknown_key", "simulation에는 $(repr(key)) 값이 없습니다"; where=key, hint=NuriOperations.name_hint(key, SIMULATION_KEYS)))
        elseif value === nothing
            if haskey(simulation, key)
                push!(edits, remove_edit("simulation.$(key)"))
            end
        else
            message = simulation_value_problem(key, value)
            if !isempty(message)
                throw(OperationError("invalid_value", message; where=key))
            elseif !is_same_value(get(simulation, key, nothing), value) || !isempty(simulation_value_problem(key, simulation[key]))
                push!(edits, set_edit("simulation.$(key)", value))
            end
        end
        push!(draft.changes, "simulation.$(key) = $(shown_value(value))")
    end
    if get(settings, "method", nothing) !== nothing
        for key in unused_simulation_keys(settings["method"])
            if haskey(simulation, key) && !haskey(settings, key)
                push!(edits, remove_edit("simulation.$(key)"))
                push!(draft.notes, "$(settings["method"]) 방법은 $(key)을(를) 쓰지 않아 지웠습니다")
            end
        end
    end
    return edit_text!(draft, edits)
end
