# 예제가 직접 만든 부품 (.ssc)을 식 부품으로 놓고, 그 부품에 닿는 신호 블록과 센서, 원천도 같은 방법으로 놓는다.
#
# 신호를 회로망 안의 마디로 두면 센서에서 신호 블록을 지나 원천으로 돌아오는 대수 고리를 회로 식과 함께 푼다.

is_custom_block(block) = haskey(block.parameters, "#ssc") && (!isempty(block.library) || block.type == "SimscapeComponentBlock") &&
    !startswith(block.parameters["#ssc"], "foundation.") && !startswith(block.library, r"fl_lib/|ee_lib/|sdl_lib/|nesl_utility/|batt_lib/|batteryecm_lib/|fluids_lib/|SimscapeFluids_lib/")

# 신호를 회로망 안에서 풀 라이브러리 부품: 기억이 없는 신호 함수, 전기·열·기계의 센서와 조절 원천.
const INLINE_LIBRARY = r"^foundation\.(signal\.(functions|sources\.constant|nonlinear|lookup_tables\.(one|two)_dimensional$)|(electrical|thermal|mechanical)\.(sources\.controlled|sensors)|mechanical\.(rotational|translational)\.(sources|sensors))"

function place_custom_blocks!(builder, groups, placed, used_blocks)
    netlist = builder.netlist
    paths = Set{String}()
    if !builder.inline_signals
        return paths
    end
    read_domain_values!(builder)
    for path in netlist.order
        block = netlist.blocks[path]
        component = get(block.parameters, "#ssc", "")
        custom = is_custom_block(block)
        inline = custom || occursin(INLINE_LIBRARY, component)
        if !inline || (!isempty(used_blocks) && path ∉ used_blocks)
            continue
        end
        file = find_file(builder.library, component)
        if file === nothing
            custom && throw(UnsupportedBlock(path, "부품 파일 $(component)을 찾지 못함"))
            continue
        end
        try
            parts = custom_parts!(builder, groups, block, file)
            if contains(component, ".signal.")
                foreach(part -> set_signal_guesses!(part.params), parts)
            end
            append!(placed, parts)
            push!(paths, path)
        catch error
            if !isa(error, ArgumentError) || custom
                error isa ArgumentError && throw(UnsupportedBlock(path, error.msg))
                rethrow()
            end
        end
    end
    foreach(path -> join_array_connection!(groups, netlist.blocks[path]), netlist.order)
    for (a, b) in builder.library.joins
        join_nodes!(groups, a, b)
    end
    return paths
end

# SimscapeArrayConnection은 마디 여러 개를 마디 배열 하나로 묶는다. 배열의 번호는 열을 먼저 센다.
function join_array_connection!(groups, block)
    if block.type != "SimscapeArrayConnection"
        return nothing
    end
    ports = Dict(block.ports)
    whole, side = haskey(ports, "R2") ? ("L1", "R") : ("R1", "L")
    parts = [ports["$side$k"] for k in 1:count(startswith(side), keys(ports))]
    scalar = block.parameters["Mode"] == "Scalar Elements"
    sizes = scalar ? fill((1, 1), length(parts)) :
        [Tuple(parse.(Int, size)) for size in eachmatch(r"\[(\d+),\s*(\d+)\]", block.parameters["ElementSizes"])]
    by_rows = block.parameters["ConcatenateDimension"] == "1"
    rows = by_rows ? sum(first, sizes) : sizes[1][1]
    offset = 0
    for (part, (part_rows, part_columns)) in zip(parts, sizes)
        for column in 1:part_columns, row in 1:part_rows
            element = part_rows * part_columns == 1 ? "" : "[$((column - 1) * part_rows + row)]"
            position = by_rows ? (column - 1) * rows + offset + row : (offset + column - 1) * rows + row
            join_nodes!(groups, "$(ports[whole])[$position]", part * element)
        end
        offset += by_rows ? part_rows : part_columns
    end
    return nothing
end

# 유체 물성 블록이 분야에 주는 값을 읽는다. 자체 부품이 `A.R`처럼 쓴다. 같은 분야의 물성 블록이 여럿이면 첫 블록을 쓴다.
function read_domain_values!(builder)
    netlist = builder.netlist
    for path in reverse(netlist.order)
        block = netlist.blocks[path]
        if occursin(r"^fl_lib/(Gas|Thermal Liquid|Two-Phase Fluid|Moist Air)/Utilities/.*(Properties|Settings)", block.library)
            file = find_file(builder.library, get(block.parameters, "#ssc", ""))
            if file !== nothing
                build_instance(builder.library, file, path, block_overrides(builder, block))
            end
        end
    end
    return nothing
end

function block_overrides(builder, block)
    overrides = Dict{String, Any}()
    for (key, text) in block.parameters
        if startswith(key, "#")
            continue
        end
        value = physical_value(builder.netlist, block, text)
        if !isnothing(value.value) && value.target != :off
            overrides[key] = value.value
            value.target == :on && (overrides["#priority $key"] = value.priority)
            offset = contains(text, "[degC]") ? 273.15 : contains(text, "[degF]") ? 459.67 * 5 / 9 : 0.0
            if offset != 0
                overrides["#difference $key"] = value.value .- offset
            end
        end
    end
    return overrides
end

# 물성 블록마다 그 유체가 지나는 마디를 찾는다: 마디 => 물성 블록의 경로.
# 같은 분야의 블록을 따라간다. 다른 분야의 블록도 닿는 마디 (열, 신호)로는 건너가지 않는다. 자체 부품도 건너지 않는다.
function fluid_nodes(netlist, sources)
    folder(block) = (name = match(r"^fl_lib/(Gas|Thermal Liquid|Two-Phase Fluid|Moist Air)/", block.library)) === nothing ? "" : name[1]
    touching = Dict{String, Vector{String}}()
    for path in netlist.order, (_, node) in netlist.blocks[path].ports
        push!(get!(touching, node, String[]), path)
    end
    found = Dict{String, String}()
    for source in sources
        fluid = folder(netlist.blocks[source])
        waiting = String[last(port) for port in netlist.blocks[source].ports]
        while !isempty(waiting)
            node = pop!(waiting)
            neighbors = [netlist.blocks[path] for path in touching[node] if startswith(netlist.blocks[path].library, "fl_lib/")]
            if haskey(found, node) || any(block -> folder(block) != fluid, neighbors)
                continue
            end
            found[node] = source
            foreach(block -> append!(waiting, last.(block.ports)), neighbors)
        end
    end
    return found
end

# 유체가 둘 이상인 모델에서는 부품의 연결 자리마다 어느 물성 블록의 유체인지 적는다. 적은 것이 있으면 `true`다.
function mark_terminal_fluids!(builder, instance, ports)
    netlist = builder.netlist
    sources = unique(last.(collect(keys(builder.library.domain_values))))
    filter!(!isempty, sources)
    if length(sources) < 2
        return false
    end
    nodes = fluid_nodes(netlist, sources)
    marked = false
    for (label, terminals) in ordered_terminals(instance)
        source = get(nodes, get(ports, label, ""), nothing)
        if source !== nothing
            foreach(terminal -> builder.library.terminal_sources[terminal.id] = source, terminals)
            marked = true
        end
    end
    # 하위 부품의 연결 자리도 바깥 자리와 같은 유체다.
    pending = marked
    while pending
        pending = false
        for (a, b) in builder.library.joins, (from, to) in ((a, b), (b, a))
            source = get(builder.library.terminal_sources, from, nothing)
            if source !== nothing && !haskey(builder.library.terminal_sources, to)
                builder.library.terminal_sources[to] = source
                pending = true
            end
        end
    end
    return marked
end

function custom_parts!(builder, groups, block, file)
    instance = build_instance(builder.library, file, block.path, block_overrides(builder, block))
    ports = Dict{String, String}(block.ports)
    if is_custom_block(block) && mark_terminal_fluids!(builder, instance, ports)
        # 물성 값은 식을 읽을 때 들어가므로 연결 자리의 유체를 안 뒤에 다시 읽는다.
        instance = build_instance(builder.library, file, block.path, block_overrides(builder, block))
    end
    drives = Dict{String, String}()
    for (label, terminals) in ordered_terminals(instance)
        if !haskey(ports, label)
            throw(ArgumentError("포트 $label ($(terminals[1].name))이 넷리스트에 없음"))
        end
        for (k, terminal) in enumerate(terminals)
            element = length(terminals) == 1 ? "" : "[$k]"
            suffixes = terminal.domain == "signal" ? [""] : first.(terminal.domain.ports)
            for suffix in suffixes
                join_nodes!(groups, ports[label] * element * suffix, terminal.id * suffix)
            end
            if terminal.domain == "signal" && terminal.drives
                drives[terminal.name] = label * element
                builder.drivers[ports[label] * element] = (block.path, label * element)
            end
        end
        if length(terminals) > 1 && terminals[1].domain == "signal" && terminals[1].drives
            builder.drivers[ports[label]] = (block.path, label)
            builder.vectors[(block.path, label)] = length(terminals)
        end
    end
    parts = instance_parts(instance)
    return map(parts) do part
        (; path, params, nodes, names) = part
        if file.separate_fluids && path == block.path
            params["separate_fluids"] = true
        end
        outputs = Pair{String, UnitRange{Int}}["#$name" => k:k for (k, name) in enumerate(names)]
        if path == block.path
            for (name, label) in drives
                push!(outputs, label => (k = findfirst(==(name), names); k:k))
            end
        end
        shape = NuriDiagram.block_shape(params; kind="component")
        PlacedComponent(path, params, nodes, Pair{Int, String}[], outputs, shape)
    end
end

# 신호 함수의 풀이를 0에서 시작하면 나누기와 곱의 기울기가 없다. 시작값이 없는 신호는 1에서 시작한다.
function set_signal_guesses!(params)
    for port in params["ports"]
        get!(params["starts"], String(first(split(port, ": "))), 1.0)
    end
    return nothing
end

const ELEMENT_NODE = r"^(.*)\[(\d+)\]$"

"""
    wire_signal_nodes!(builder, groups, placed)

Nuri 부품으로 놓은 센서와 조절 원천의 신호를 회로망 안의 신호 절점에 잇는다 (`input_nodes`, `output_nodes`).
신호가 같은 회로로 돌아오는 모델 (`build_case`의 `inline_signals=true`)에서만 한다. 고리가 없으면 신호를 먼저 계산하는 편이
낫다. 신호 절점은 임시 시작값에서 출발하므로 시작 순간의 Newton 반복이 실패할 수 있다. 모드가 있는 부품과 벡터 신호는 블록의 신호로 남긴다.
"""
function wire_signal_nodes!(builder, groups, placed)
    if !builder.wire_signals
        return nothing
    end
    root(node) = group_root(groups, node)
    ends(suffix) = Set(root(node) for component in placed
        for (port, node) in zip(get(component.params, "ports", String[]), component.nodes) if endswith(port, suffix))
    library = filter(placed) do component
        component.params["type"] != "equation_component" && !(isempty(component.inputs) && isempty(component.outputs)) &&
            Base.invokelatest(NuriNetwork.component_guards, NuriDiagram.build_block(component.params, component.params["type"], "component")) == 0
    end
    read = union(ends(": signal_in"), Set(root(last(input)) for component in library for input in component.inputs))
    driven = ends(": signal_out")
    for component in library, (port, range) in component.outputs
        node = root(Dict(builder.netlist.blocks[component.path].ports)[port])
        if length(range) == 1 && node in read && node ∉ driven
            names = get!(() -> fill("", length(component.shape.outputs)), component.params, "output_nodes")
            names[only(range)] = node
            push!(driven, node)
        end
    end
    for component in library
        wired = filter(input -> root(last(input)) in driven, component.inputs)
        if isempty(wired)
            continue
        end
        names = fill("", length(component.shape.inputs))
        for (index, node) in wired
            names[index] = root(node)
        end
        component.params["input_nodes"] = names
        # 남은 입력의 번호는 절점으로 바뀐 입력을 빼고 다시 센다.
        filter!(input -> root(last(input)) ∉ driven, component.inputs)
        map!(input -> first(input) - count(!isempty, names[1:first(input)]) => last(input), component.inputs, component.inputs)
    end
    return nothing
end

# 회로망 안의 신호 마디 가운데 값을 정하는 부품이 없는 것에, 밖의 신호를 넣는 부품을 단다.
function signal_sources!(builder, groups, placed)
    # 센서가 신호 절점에 내보내면 (`wire_signal_nodes!`) 블록의 입력이 필요 없다.
    wired = Set(node for component in placed for node in get(component.params, "output_nodes", String[]))
    readers = Dict{String, Bool}()
    for component in placed
        ports = get(component.params, "ports", String[])
        for (port, node) in zip(ports, component.nodes)
            if endswith(port, ": signal_in")
                get!(readers, group_root(groups, node), false)
            elseif endswith(port, ": signal_out")
                readers[group_root(groups, node)] = true
            end
        end
    end
    drivers = Dict(group_root(groups, node) => node for node in keys(builder.drivers))
    for node in keys(groups.parents)
        # 벡터 신호의 원소 마디 (`n2[3]`)는 벡터 전체를 내보내는 블록에서 온다.
        if occursin(ELEMENT_NODE, node) && haskey(builder.drivers, match(ELEMENT_NODE, node)[1])
            get!(drivers, group_root(groups, node), node)
        end
    end
    sources = PlacedComponent[]
    for root in sort!([root for (root, driven) in readers if !driven && root ∉ wired])
        params = Dict{String, Any}("type" => "equation_component", "ports" => ["S: signal_out"], "inputs" => ["u"],
            "equations" => ["S == u"])
        push!(sources, PlacedComponent("$(builder.netlist.model)/signal $root", params, [root], [1 => get(drivers, root, root)],
            [], NuriDiagram.block_shape(params; kind="component")))
    end
    return sources
end

# `블록|변수|단위` 열 가운데 식 부품이 내보내는 것을 잇는다.
function probe_custom_parts!(builder, placed, columns)
    known = Dict{String, String}()
    for component in placed, (port, _) in component.outputs
        if startswith(port, "#")
            path = chopprefix(component.path, builder.netlist.model * "/")
            known["$path|$(port[2:end])"] = only(builder.outputs[(component.path, port)])
        end
    end
    for column in columns
        output = get(known, String(first(rsplit(column, '|'; limit=2))), nothing)
        if output !== nothing
            builder.probes[column] = [output]
        end
    end
    return nothing
end
