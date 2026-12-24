# 예제가 직접 만든 부품 (.ssc)을 식 부품으로 놓고, 그 부품에 닿는 신호 블록과 센서, 원천도 같은 방법으로 놓는다.
#
# 신호를 회로망 안의 마디로 두면 센서에서 신호 블록을 지나 원천으로 돌아오는 대수 고리를 회로 식과 함께 푼다.

is_custom_block(block) = haskey(block.parameters, "#ssc") && (!isempty(block.library) || block.type == "SimscapeComponentBlock") &&
    !startswith(block.parameters["#ssc"], "foundation.") && !startswith(block.library, r"fl_lib/|ee_lib/|sdl_lib/|nesl_utility/|batt_lib/|fluids_lib/|SimscapeFluids_lib/")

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
            offset = contains(text, "[degC]") ? 273.15 : contains(text, "[degF]") ? 459.67 * 5 / 9 : 0.0
            if offset != 0
                overrides["#difference $key"] = value.value .- offset
            end
        end
    end
    return overrides
end

function custom_parts!(builder, groups, block, file)
    instance = build_instance(builder.library, file, block.path, block_overrides(builder, block))
    ports = Dict{String, String}(block.ports)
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

# 회로망 안의 신호 마디 가운데 값을 정하는 부품이 없는 것에, 밖의 신호를 넣는 부품을 단다.
function signal_sources!(builder, groups, placed)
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
    for root in sort!([root for (root, driven) in readers if !driven])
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
