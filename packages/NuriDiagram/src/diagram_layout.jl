# 블록의 자리. 케이스의 [diagram.place]를 읽고, 자리가 없는 블록을 왼쪽 (원천)에서 오른쪽 (끝)으로 늘어놓는다.

"""
    Place(x, y, turn)

블록 가운데의 자리 [px]와 시계 방향 회전 [deg] (0, 90, 180, 270).
"""
struct Place
    x::Int
    y::Int
    turn::Int
end

const GRID_PX = 20
const BLOCK_WIDTH_PX = 80
const BLOCK_GAP_PX = 60
const COLUMN_PITCH_PX = 160
const MARGIN_PX = 100
const LONGEST_COLUMN = 6
const LARGEST_PLACE_PX = 1_000_000

place_values(place::Place) = [place.x, place.y, place.turn]

on_grid(value) = GRID_PX * round(Int, value / GRID_PX)

"`[x, y]`나 `[x, y, turn]`을 자리로 읽는다. 자리가 아니면 `nothing`이다. 가운데는 가까운 격자점으로 옮긴다."
function read_place(value; turn::Int=0)
    if !isa(value, AbstractVector) || length(value) ∉ (2, 3) || !all(NuriOperations.is_number, value)
        return nothing
    elseif !all(isfinite, value) || abs(value[1]) > LARGEST_PLACE_PX || abs(value[2]) > LARGEST_PLACE_PX
        return nothing
    end
    given_turn = length(value) == 3 ? value[3] : turn
    if mod(given_turn, 90) != 0
        return nothing
    end
    return Place(on_grid(value[1]), on_grid(value[2]), Int(mod(given_turn, 360)))
end

"케이스에 적힌 자리: id ⇒ Place."
function stored_places(params::AbstractDict)
    places = Dict{String, Place}()
    diagram = get(params, "diagram", nothing)
    table = diagram isa AbstractDict ? get(diagram, "place", nothing) : nothing
    if table isa AbstractDict
        for (id, value) in table
            place = read_place(value)
            if place !== nothing
                places[id] = place
            end
        end
    end
    return places
end

# 단자가 많은 블록은 화면에서 길다: 포트는 두 쪽에 나뉘고 단자마다 20 px다. 가운데가 격자에 오도록 40의 배수로 늘린다.
function block_height(shape::BlockShape)
    longest_side = cld(length(shape.ports), 2) + max(length(shape.inputs), length(shape.outputs))
    # 단자가 짝수면 가운데 격자점을 비운다 (packages/NuriScreen/web/diagram_shape.js와 같다).
    longest_side += iseven(longest_side) ? 1 : 0
    return max(80, 40 * cld(GRID_PX * longest_side, 40))
end

struct LayoutGraph
    # 번호 ⇒ 신호가 나가는 블록이나 같은 절점에 이은 블록
    forward::Vector{Vector{Int}}
    # 번호 ⇒ 이어진 모든 블록
    neighbors::Vector{Vector{Int}}
    has_signal_input::BitVector
    has_signal_output::BitVector
end

function LayoutGraph(model::DiagramModel)
    count = length(model.blocks)
    forward = [Int[] for _ in 1:count]
    neighbors = [Int[] for _ in 1:count]
    has_signal_input = falses(count)
    has_signal_output = falses(count)
    for network in model.networks
        for (node, ends) in node_ends(network)
            if node != GROUND_NODE
                positions = unique(model.positions[terminal.block] for terminal in ends)
                for first in positions, second in positions
                    if first != second
                        push!(forward[first], second)
                        push!(neighbors[first], second)
                    end
                end
            end
        end
    end
    for (from, to) in signal_wires(model)
        source, target = model.positions[from.block], model.positions[to.block]
        if source != target
            push!(forward[source], target)
            push!(neighbors[source], target)
            push!(neighbors[target], source)
            has_signal_output[source] = true
            has_signal_input[target] = true
        end
    end
    return LayoutGraph(forward, neighbors, has_signal_input, has_signal_output)
end

"양쪽 단자가 모두 있는 신호 선."
function signal_wires(model::DiagramModel)
    numbers = SignalNumbers(model)
    wires = Pair{TerminalRef, TerminalRef}[]
    for connection in table_list(model.params, "connection")
        from = read_signal(numbers, get(connection, "from", ""), :output)
        to = read_signal(numbers, get(connection, "to", ""), :input)
        if from isa TerminalRef && to isa TerminalRef
            push!(wires, from => to)
        end
    end
    return wires
end

# 이어진 블록끼리 묶는다. 묶음과 그 안의 차례는 케이스의 차례다.
function connected_groups(graph::LayoutGraph)
    is_seen = falses(length(graph.neighbors))
    groups = Vector{Int}[]
    for root in eachindex(graph.neighbors)
        if is_seen[root]
            continue
        end
        is_seen[root] = true
        group = [root]
        for position in group
            for neighbor in graph.neighbors[position]
                if !is_seen[neighbor]
                    is_seen[neighbor] = true
                    push!(group, neighbor)
                end
            end
        end
        push!(groups, sort!(group))
    end
    return groups
end

# 원천: 신호를 내기만 하는 블록, 없으면 이름에 source나 reservoir가 있는 블록, 없으면 첫 블록.
function group_starts(model::DiagramModel, graph::LayoutGraph, group)
    starts = [position for position in group if graph.has_signal_output[position] && !graph.has_signal_input[position] && isempty(model.blocks[position].shape.ports)]
    if isempty(starts)
        starts = [position for position in group if occursin(r"source|reservoir", model.blocks[position].type) && !graph.has_signal_input[position]]
        # 저장조와 원천이 여럿이면 양 끝에 하나씩 있기 쉽다. 첫 번째만 왼쪽에 둔다.
        starts = first(starts, 1)
    end
    return isempty(starts) ? group[1:1] : starts
end

"""
    block_ranks(model, graph, group) -> Dict{Int, Int}

원천에서 블록까지 선을 따라간 가장 짧은 걸음 수. 걸음 수가 같은 블록은 같은 세로줄에 놓는다.
"""
function block_ranks(model::DiagramModel, graph::LayoutGraph, group)
    starts = group_starts(model, graph, group)
    ranks = Dict{Int, Int}(start => 0 for start in starts)
    queue = copy(starts)
    while true
        for position in queue
            for neighbor in graph.forward[position]
                if !haskey(ranks, neighbor)
                    ranks[neighbor] = ranks[position] + 1
                    push!(queue, neighbor)
                end
            end
        end
        # 신호를 거꾸로 따라가야 닿는 블록은 그 신호를 받는 블록의 왼쪽에 둔다.
        left = findfirst(position -> !haskey(ranks, position) && any(neighbor -> haskey(ranks, neighbor), graph.neighbors[position]), group)
        if left === nothing
            return ranks
        end
        position = group[left]
        ranks[position] = max(0, minimum(ranks[neighbor] for neighbor in graph.neighbors[position] if haskey(ranks, neighbor)) - 1)
        queue = [position]
    end
end

"""
    automatic_places(model) -> Vector{Place}

모든 블록의 자리를 새로 정한다. 이어진 묶음은 위에서 아래로, 묶음 안에서는 걸음 수마다 세로줄 하나로 놓는다.
이어지지 않은 블록은 마지막에 가로줄로 모은다. 같은 케이스의 답은 언제나 같다.
"""
function automatic_places(model::DiagramModel)
    places = fill(Place(0, 0, 0), length(model.blocks))
    graph = LayoutGraph(model)
    groups = connected_groups(graph)
    top = MARGIN_PX - 40
    for group in groups
        if length(group) > 1
            top = place_group!(places, model, graph, group, top)
        end
    end
    singles = [only(group) for group in groups if length(group) == 1]
    for row in Iterators.partition(singles, LONGEST_COLUMN)
        height = maximum(block_height(model.blocks[position].shape) for position in row)
        for (column, position) in enumerate(row)
            places[position] = Place(MARGIN_PX + (column - 1) * COLUMN_PITCH_PX, top + height ÷ 2, 0)
        end
        top += height + BLOCK_GAP_PX
    end
    return places
end

function place_group!(places, model::DiagramModel, graph::LayoutGraph, group, top::Int)
    ranks = block_ranks(model, graph, group)
    x = MARGIN_PX
    bottom = top
    is_placed = Set{Int}()
    for rank in sort!(unique(values(ranks)))
        members = [position for position in group if ranks[position] == rank]
        # 앞줄에서 이어진 블록의 평균 높이로 차례를 정하면 선이 덜 엇갈린다.
        heights = Dict(position => mean_height(places, graph.neighbors[position], is_placed) for position in members)
        sort!(members; by=position -> heights[position], alg=MergeSort)
        for column in Iterators.partition(members, LONGEST_COLUMN)
            y = top
            for position in column
                height = block_height(model.blocks[position].shape)
                turn = rank == 0 && is_grounded_on_right(model, position) ? 180 : 0
                places[position] = Place(x, y + height ÷ 2, turn)
                y += height + BLOCK_GAP_PX
            end
            bottom = max(bottom, y)
            x += COLUMN_PITCH_PX
        end
        union!(is_placed, members)
    end
    return bottom
end

# 왼쪽 끝의 원천은 이어진 단자가 오른쪽을 보게 돌린다. 신호가 드나드는 블록은 돌리지 않는다.
function is_grounded_on_right(model::DiagramModel, position::Int)
    shape = model.blocks[position].shape
    if length(shape.ports) != 2 || !isempty(shape.inputs) || !isempty(shape.outputs)
        return false
    end
    grounds = [terminal.index for network in model.networks for (node, ends) in node_ends(network) if node == GROUND_NODE for terminal in ends if model.positions[terminal.block] == position]
    return grounds == [2]
end

function mean_height(places, neighbors, is_placed)
    heights = [places[neighbor].y for neighbor in neighbors if neighbor in is_placed]
    return isempty(heights) ? Inf : sum(heights) / length(heights)
end

"""
    complete_places(model, known) -> Dict{String, Place}

자리를 아는 블록은 그대로 두고, 나머지는 이어진 블록의 옆이나 그림의 아래에서 빈자리를 찾는다. 아는 자리가 하나도 없으면 모두 늘어놓는다.
"""
function complete_places(model::DiagramModel, known::AbstractDict{String, Place})
    places = Dict{String, Place}(block.id => known[block.id] for block in model.blocks if haskey(known, block.id))
    if isempty(places)
        automatic = automatic_places(model)
        for (position, block) in enumerate(model.blocks)
            get!(places, block.id, automatic[position])
        end
        return places
    elseif all(block -> haskey(places, block.id), model.blocks)
        return places
    end
    graph = LayoutGraph(model)
    boxes = [block_box(places[block.id], block.shape) for block in model.blocks if haskey(places, block.id)]
    for (position, block) in enumerate(model.blocks)
        if haskey(places, block.id)
            continue
        end
        near = [places[model.blocks[neighbor].id] for neighbor in graph.neighbors[position] if haskey(places, model.blocks[neighbor].id)]
        if isempty(near)
            wanted = Place(minimum(box -> box[1], boxes), maximum(box -> box[2] + box[4], boxes) + BLOCK_GAP_PX + 40, 0)
        else
            wanted = Place(sum(place -> place.x, near) ÷ length(near) + COLUMN_PITCH_PX, sum(place -> place.y, near) ÷ length(near), 0)
        end
        place = free_place(wanted, block.shape, boxes)
        places[block.id] = place
        push!(boxes, block_box(place, block.shape))
    end
    return places
end

# (가운데 x, 가운데 y, 너비의 반, 높이의 반)
function block_box(place::Place, shape::BlockShape)
    half_width, half_height = BLOCK_WIDTH_PX ÷ 2, block_height(shape) ÷ 2
    if place.turn in (90, 270)
        half_width, half_height = half_height, half_width
    end
    return (place.x, place.y, half_width, half_height)
end

function is_apart(first, second)
    return abs(first[1] - second[1]) >= first[3] + second[3] + BLOCK_GAP_PX || abs(first[2] - second[2]) >= first[4] + second[4] + BLOCK_GAP_PX
end

# 바라는 자리에서 네모난 고리를 넓혀 가며 다른 블록과 떨어진 첫 자리를 찾는다.
function free_place(wanted::Place, shape::BlockShape, boxes)
    step = 2 * GRID_PX
    center_x, center_y = on_grid(wanted.x), on_grid(wanted.y)
    ring = 0
    while true
        for row in -ring:ring, column in -ring:ring
            if max(abs(row), abs(column)) == ring
                place = Place(center_x + step * column, center_y + step * row, wanted.turn)
                box = block_box(place, shape)
                if all(other -> is_apart(box, other), boxes)
                    return place
                end
            end
        end
        ring += 1
    end
end
