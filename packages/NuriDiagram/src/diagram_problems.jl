# 케이스를 풀 수 없는 까닭을 모은다. 블록과 선을 먼저 보고, 문제가 없으면 회로망을 실제로 조립해 본다.

struct DiagramProblem
    block::String
    message::String
end

problem_record(problem::DiagramProblem) = record("block" => problem.block, "message" => problem.message)

"""
    diagram_problems(model) -> Vector{DiagramProblem}

풀 수 없는 까닭의 목록. 비어 있으면 풀이가 시스템을 만들 수 있다. 시간 적분이 끝까지 가는지는 알 수 없다.
"""
function diagram_problems(model::DiagramModel)
    problems = DiagramProblem[]
    add_block_problems!(problems, model)
    add_node_problems!(problems, model)
    add_signal_problems!(problems, model)
    add_simulation_problems!(problems, model.params)
    if isempty(problems)
        add_assembly_problems!(problems, model)
    end
    return problems
end

function add_block_problems!(problems, model::DiagramModel)
    if isempty(model.blocks)
        push!(problems, DiagramProblem("", "블록이 없습니다"))
    end
    for id in sort!(collect(model.duplicate_ids))
        push!(problems, DiagramProblem(id, "이름이 같은 블록이 둘 이상 있습니다: $(id)"))
    end
    for block in model.blocks
        message = block_problem(block)
        if !isempty(message)
            push!(problems, DiagramProblem(block.id, message))
        end
    end
    names = [[network.name for network in model.networks]; [block.name for block in model.blocks if block.kind == "block"]]
    for name in unique(names)
        if count(==(name), names) > 1 && name ∉ model.duplicate_ids
            push!(problems, DiagramProblem("", "[[block]]의 이름이 겹칩니다: $(name)"))
        elseif occursin(':', name)
            push!(problems, DiagramProblem(haskey(model.positions, name) ? name : "", "[[block]]의 이름에 ':'을 쓸 수 없습니다: $(name)"))
        end
    end
    for network in model.networks
        if isempty(network.blocks)
            push!(problems, DiagramProblem("", "회로망 $(network.name)에 부품이 없습니다"))
        end
    end
end

"블록 하나만 보고 알 수 있는 문제. 없으면 빈 글이다."
function block_problem(block::DiagramBlock)
    if startswith(block.name, '?') && !haskey(block.params, "name")
        return "블록의 이름 (name)이 없습니다"
    elseif !isempty(block.shape_error)
        return block.shape_error
    elseif block.kind == "component"
        nodes = get(block.params, "nodes", nothing)
        port_count = length(block.shape.ports)
        if !isa(nodes, AbstractVector) || !all(node -> node isa AbstractString, nodes)
            return "nodes에는 절점 이름 $(port_count)개가 와야 합니다"
        elseif length(nodes) != port_count
            return "포트는 $(port_count)개인데 nodes에는 절점이 $(length(nodes))개 있습니다"
        end
        reserved = findfirst(node -> any(suffix -> endswith(node, suffix), NODE_SUFFIXES), nodes)
        if reserved !== nothing
            return "절점 이름 $(nodes[reserved])은(는) 풀이가 짝 절점에 쓰는 꼬리로 끝납니다"
        end
    end
    return ""
end

function add_node_problems!(problems, model::DiagramModel)
    for network in model.networks
        for (node, ends) in node_ends(network)
            domains = unique(domain for domain in (terminal_of(model, terminal).domain for terminal in ends) if !isempty(domain))
            if node != GROUND_NODE && length(domains) > 1
                first_domain = terminal_of(model, ends[1]).domain
                other = findfirst(terminal -> terminal_of(model, terminal).domain ∉ ("", first_domain), ends)
                block = ends[something(other, 1)].block
                push!(problems, DiagramProblem(block, "절점 $(node)에 다른 분야의 포트가 함께 이어졌습니다: $(join(domain_title.(domains), ", "))"))
            end
        end
    end
end

# 이름이 겹친 블록은 앞의 블록으로 찾으므로 그 번호의 단자가 없을 수 있다.
terminal_of(model::DiagramModel, terminal::TerminalRef) =
    get(terminals(model.blocks[model.positions[terminal.block]].shape, terminal.side), terminal.index, DiagramTerminal("", "", ""))

function add_signal_problems!(problems, model::DiagramModel)
    numbers = SignalNumbers(model)
    connected = Set{TerminalRef}()
    for (index, connection) in enumerate(table_list(model.params, "connection"))
        from = read_signal(numbers, get(connection, "from", ""), :output)
        to = read_signal(numbers, get(connection, "to", ""), :input)
        for (value, side, title) in ((from, "from", "출력"), (to, "to", "입력"))
            if value isa String
                block = to isa TerminalRef ? to.block : from isa TerminalRef ? from.block : ""
                push!(problems, DiagramProblem(block, "신호 선 connection[$(index)].$(side)이(가) 가리키는 $(title) $(repr(value))이(가) 없습니다"))
            end
        end
        if to isa TerminalRef
            if to in connected
                push!(problems, DiagramProblem(to.block, "$(terminal_title(model, to))에 신호 선이 둘 이상 이어졌습니다"))
            end
            push!(connected, to)
        end
    end
    for block in model.blocks
        if block.id in model.duplicate_ids
            continue
        end
        for index in eachindex(block.shape.inputs)
            terminal = TerminalRef(block.id, :input, index)
            if terminal ∉ connected
                push!(problems, DiagramProblem(block.id, "$(terminal_title(model, terminal))이(가) 이어지지 않았습니다"))
            end
        end
    end
end

const SIDE_TITLES = Dict(:port => "포트", :input => "신호 입력", :output => "신호 출력")

function terminal_title(terminal::TerminalRef, shape::BlockShape)
    name = terminals(shape, terminal.side)[terminal.index].name
    shown = isempty(name) || name == string(terminal.index) ? "" : " ($(name))"
    return "$(terminal.block)의 $(SIDE_TITLES[terminal.side]) $(terminal.index)번$(shown)"
end
terminal_title(model::DiagramModel, terminal::TerminalRef) = terminal_title(terminal, model.blocks[model.positions[terminal.block]].shape)

# ---- 풀이 설정 ----

const SIMULATION_METHODS = ["bdf", "ndf", "dopri5", "rk4", "heun", "euler"]

function add_simulation_problems!(problems, params::AbstractDict)
    simulation = get(params, "simulation", nothing)
    if !isa(simulation, AbstractDict)
        push!(problems, DiagramProblem("", "[simulation] 표가 없습니다. t_end, n_steps, method가 필요합니다"))
        return nothing
    end
    missing_keys = [key for key in ("t_end", "n_steps", "method") if !haskey(simulation, key)]
    if !isempty(missing_keys)
        push!(problems, DiagramProblem("", "simulation에 $(join(missing_keys, ", ")) 값이 없습니다"))
    end
    for key in sort!(collect(keys(simulation)))
        message = simulation_value_problem(key, simulation[key])
        if !isempty(message)
            push!(problems, DiagramProblem("", message))
        end
    end
    if isempty(problems)
        try
            NuriSystem.simulation_method(simulation)
        catch exception
            push!(problems, DiagramProblem("", "풀이 설정이 맞지 않습니다: $(plain_error(exception))"))
        end
    end
    return nothing
end

"풀이 설정의 값 하나를 검사한다. 맞거나 모르는 키면 빈 글이다."
function simulation_value_problem(key::AbstractString, value)
    if key == "method"
        return value in SIMULATION_METHODS ? "" : "simulation.method는 $(join(SIMULATION_METHODS, ", ")) 가운데 하나입니다"
    elseif key == "n_steps"
        is_count = value isa Integer && !isa(value, Bool) && value >= 1
        return is_count ? "" : "simulation.n_steps는 1 이상의 정수입니다"
    elseif key == "order"
        is_order = value isa Integer && !isa(value, Bool) && 1 <= value <= 5
        return is_order ? "" : "simulation.order는 1부터 5까지의 정수입니다"
    elseif key in ("t_end", "relative_tolerance", "absolute_tolerance", "maximum_step")
        is_positive = NuriOperations.is_number(value) && value > 0 && (isfinite(value) || key == "maximum_step")
        return is_positive ? "" : "simulation.$(key)는 0보다 큰 수입니다"
    elseif key in ("variable_order", "auto_scale_absolute_tolerance", "steady_start")
        return value isa Bool ? "" : "simulation.$(key)는 true나 false입니다"
    end
    return ""
end

# ---- 조립 ----

"""
    add_assembly_problems!(problems, model)

풀이와 같은 함수로 회로망을 조립해, 앞의 검사가 모르는 까닭 (유체 물성의 겹침, 맞지 않는 시작 위치 등)을 찾는다.
`NuriSystem.system_from_case`는 부품의 조합마다 새 타입을 만들어 컴파일에 몇 초가 걸리므로,
오류를 던지는 단계 (부품 더하기, 물성 정하기, 번호 매기기)만 부른다.
"""
function add_assembly_problems!(problems, model::DiagramModel)
    for network in model.networks
        assembled = NuriNetwork.PhysicalNetwork()
        for block in network.blocks
            try
                component = NuriNetwork.filtered_component_from_params(block.params)
                NuriNetwork.add_component!(assembled, block.name, component, written_nodes(block)...)
            catch exception
                push!(problems, DiagramProblem(block.id, korean_reason(plain_error(exception))))
            end
        end
        if !isempty(problems)
            continue
        end
        try
            table = table_list(model.params, "block")[network.block_index]
            NuriNetwork.validate_case_keys(table, (:name, :type, :component, :linear_solver))
            assembled.components .= NuriNetwork.resolve_domain_parameters(assembled)
            layout = NuriNetwork.network_layout(assembled)
            NuriNetwork.network_linear_solver(Symbol(get(table, "linear_solver", "auto")), layout.internal_end)
        catch exception
            message = plain_error(exception)
            push!(problems, DiagramProblem(named_block(network, message), korean_reason(message)))
        end
    end
    return problems
end

# 오류 글에 이름이 나온 부품의 id. 합성 부품의 하위 부품 (sync/dog)이면 합성 부품이다.
function named_block(network::DiagramNetwork, message::AbstractString)
    words = split(message, r"[\s:,]+")
    for word in words
        for block in network.blocks
            if word == block.name || startswith(word, block.name * "/")
                return block.id
            end
        end
    end
    return ""
end
