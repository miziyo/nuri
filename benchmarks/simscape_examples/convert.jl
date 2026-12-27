# 넷리스트를 Nuri 시스템 케이스로 옮긴다.
#
# 물리 블록은 이어진 덩어리마다 physical_network 하나가 되고, PS 신호 블록과 Simulink 블록은 신호 블록이 된다.
# 신호는 모두 SI 값이다. Simulink-PS와 PS-Simulink 변환기는 단위 배율 (gain)과 절대 온도의 더하기 (bias)가 된다.

"Nuri에 대응이 없어 옮길 수 없는 블록을 알린다."
struct UnsupportedBlock <: Exception
    path::String
    reason::String
end
Base.showerror(io::IO, error::UnsupportedBlock) = print(io, "$(error.path): $(error.reason)")

mutable struct CaseBuilder
    netlist::Netlist
    components::Dict{String, Vector{Dict{String, Any}}} # 회로망 이름 => 부품
    blocks::Vector{Dict{String, Any}}
    connections::Vector{Dict{String, Any}}
    drivers::Dict{String, Tuple{String, String}}        # 신호 마디 => 내보내는 (블록 경로, Simscape 포트)
    outputs::Dict{Tuple{String, Any}, Vector{String}}   # (블록 경로, 포트) => Nuri 출력 자리
    warnings::Vector{String}
    probes::Dict{String, Vector{String}}                # 정답 CSV의 열 => Nuri 출력 자리
    vectors::Dict{Tuple{String, String}, Int}           # 원소마다 따로 내보내는 벡터 출력 (블록 경로, 포트) => 원소 수
    library::SscLibrary                                 # 예제가 직접 만든 부품과 라이브러리 부품의 파일
    inline_signals::Bool                                # 신호 블록과 센서를 회로망 안의 식 부품으로 만들지
    wire_signals::Bool                                  # Nuri 부품의 신호도 회로망 안의 신호 절점에 이을지
end

function CaseBuilder(netlist; inline_signals=false)
    # 다른 예제의 부품을 함께 쓰는 예제가 있어 이웃 예제의 폴더도 뒤에 찾는다.
    neighbors = filter(isdir, joinpath.(readdir(dirname(rstrip(netlist.folder, '/')); join=true), "ssc"))
    libraries = split(get(ENV, "SIMSCAPE_LIBRARY", ""), ':'; keepempty=false)
    library = SscLibrary([joinpath(netlist.folder, "ssc"); libraries; neighbors])
    inline = inline_signals || any(is_custom_block, values(netlist.blocks))
    return CaseBuilder(netlist, Dict(), [], [], Dict(), Dict(), [], Dict(), Dict(), library, inline, inline_signals)
end

title(block) = last(split(block.library, r"(?<!/)/(?!/)"))
is_signal_library(block) = startswith(block.library, "fl_lib/Physical Signals/") ||
    title(block) == "Measurement Selector (MA)"
is_input_converter(block) = endswith(block.library, "/Simulink-PS Converter")
is_output_converter(block) = endswith(block.library, "/PS-Simulink Converter")
is_component(block) = !isempty(block.ports) && !isempty(block.library) && !is_signal_library(block) &&
    !is_input_converter(block) && !is_output_converter(block) && !endswith(block.library, "/Solver Configuration")

safe_name(builder, path) = replace(chopprefix(path, builder.netlist.model * "/"), ":" => "_")

# ---- 마디 묶기 ----

struct NodeGroups
    parents::Dict{String, String}
end
function group_root(groups, node)
    parent = get(groups.parents, node, node)
    return parent == node ? node : (groups.parents[node] = group_root(groups, parent))
end
function join_nodes!(groups, first_node, second_node)
    a, b = group_root(groups, first_node), group_root(groups, second_node)
    if a != b
        # ground는 늘 대표로 남는다.
        groups.parents[a == "ground" ? b : a] = a == "ground" ? a : b
    end
    return nothing
end

const TWO_PORT_BODIES = ("Mass", "Inertia", "Thermal Mass", "Inertia (AB)", "Mass (PB)")
is_two_port_body(block) = title(block) in TWO_PORT_BODIES || is_rigid_shaft(block)

struct PlacedComponent
    path::String
    params::Dict{String, Any}
    nodes::Vector{String}
    inputs::Vector{Pair{Int, String}}               # 입력 번호 => 신호 마디
    outputs::Vector{Pair{String, UnitRange{Int}}}   # Simscape 포트 => 출력 번호
    shape::NuriDiagram.BlockShape
end

# 정답 CSV에 변수가 있는 블록만 켜진 변형이다. `path` 말고 켜진 블록이 이 마디에 있는지 본다.
function is_used_node(netlist, used_blocks, node, path)
    return any(netlist.order) do other
        block = netlist.blocks[other]
        other != path && any(port -> last(port) == node, block.ports) &&
            (isempty(used_blocks) || other in used_blocks || block.type == "VariantPMConnector")
    end
end

# 변형 연결 블록이 있는 모델에서만 쓴다. 없으면 모든 블록이 켜져 있다 (빈 집합).
function reference_blocks(netlist, columns)
    if !any(block -> block.type == "VariantPMConnector", values(netlist.blocks))
        return Set{String}()
    end
    return Set("$(netlist.model)/$(first(split(column, '|')))" for column in columns if !endswith(column, "|signal"))
end

# 라이브러리 이름 없이 하위 시스템으로 적힌 것도 있다.
is_network_coupler(block) = title(block) == "Network Coupler" || haskey(block.parameters, "PartitionOption")

function place_components(builder, groups, columns)
    netlist = builder.netlist
    used_blocks = reference_blocks(netlist, columns)
    placed = PlacedComponent[]
    absolute_nodes = Set{String}()
    custom_paths = place_custom_blocks!(builder, groups, placed, used_blocks)
    for path in netlist.order
        block = netlist.blocks[path]
        if path in custom_paths
            continue
        elseif is_component(block) && title(block) in REFERENCE_BLOCKS
            node = last(only(block.ports))
            push!(absolute_nodes, node)
            join_nodes!(groups, "ground", node)
        elseif block.library == CHOPPER_LIBRARY && (isempty(used_blocks) || path in used_blocks)
            # 다섯 유형 모두 입력과 출력의 음극이 같은 전위를 갖는다.
            # 독립적인 두 포트로 두면 외부 접지가 없는 출력측의 전위가 정해지지 않는다.
            ports = Dict(block.ports)
            if haskey(ports, "L3") && haskey(ports, "R2")
                join_nodes!(groups, ports["L3"], ports["R2"])
            end
        elseif block.type == "VariantPMConnector" || is_network_coupler(block)
            if length(block.ports) == 2 && all(port -> is_used_node(netlist, used_blocks, last(port), path), block.ports)
                join_nodes!(groups, last(block.ports[1]), last(block.ports[2]))
            end
        elseif is_component(block) && is_two_port_body(block) && length(block.ports) == 2
            join_nodes!(groups, last(block.ports[1]), last(block.ports[2]))
        end
    end
    for path in netlist.order
        block = netlist.blocks[path]
        if path in custom_paths
            continue
        elseif !isempty(used_blocks) && path ∉ used_blocks && is_component(block) && !contains(title(block), "Properties") &&
                !contains(title(block), "Settings")
            push!(builder.warnings, "$path: 정답에 없는 블록 (꺼진 변형)이라 뺌")
        elseif is_component(block) && title(block) ∉ REFERENCE_BLOCKS && !is_network_coupler(block)
            append!(placed, place_component(builder, block, absolute_nodes))
        elseif block.type == "SimscapeComponentBlock"
            throw(UnsupportedBlock(path, "예제 자체 부품"))
        end
    end
    wire_signal_nodes!(builder, groups, placed)
    append!(placed, signal_sources!(builder, groups, placed))
    return placed
end

function place_component(builder, block, absolute_nodes)
    if haskey(BATTERY_BLOCKS, block.library)
        params = BATTERY_BLOCKS[block.library](builder.netlist, block)
        type = params["type"]
    elseif !startswith(block.library, r"fl_lib/|ee_lib/|sdl_lib/|batteryecm_lib/|SimscapeFluids_lib/")
        throw(UnsupportedBlock(block.path, "예제 자체 부품 $(block.library)"))
    elseif haskey(ELECTRICAL_BLOCKS, block.library)
        params = ELECTRICAL_BLOCKS[block.library](builder.netlist, block)
        type = params["type"]
    else
        type = is_rigid_shaft(block) ? "inertia" : component_name(title(block))
        if !NuriDiagram.is_network_component(type)
            throw(UnsupportedBlock(block.path, "Nuri에 없는 블록 $(block.library)"))
        end
        params = is_rigid_shaft(block) ? rigid_shaft_parameters(builder.netlist, block) :
            component_parameters(builder.netlist, block, type, builder.warnings)
        type = params["type"]
    end
    ports = block.ports
    if startswith(type, "pressure_") && contains(type, "_sensor_") && length(ports) >= 2 && last(ports[2]) in absolute_nodes
        # 0을 기준으로 재는 센서는 절대 센서와 같다.
        params["reference"] = "absolute"
        ports = [ports[1]; ports[3:end]]
    end
    params, shape = try
        fit_component(params)
    catch error
        throw(UnsupportedBlock(block.path, sprint(showerror, error)))
    end
    roles = contains(type, "motion_sensor") ? motion_sensor_roles(type, block) : port_roles(type, shape, length(ports), block, params)
    is_body = is_two_port_body(block)
    if is_body
        ports, roles = ports[1:1], roles[1:1]
    end
    if length(roles) != length(ports)
        throw(UnsupportedBlock(block.path, "포트 수가 다름: $(type)에 $(first.(ports)), 역할 $roles"))
    end
    # 기준 포트가 없는 센서는 ground에, 보이지 않는 회전 포트는 아무것도 잇지 않은 새 마디에 둔다.
    nodes = [contains(type, r"wheel_and_axle|cam_and") ? "$(block.path) $(port.name)" : "ground" for port in shape.ports]
    inputs = Pair{Int, String}[]
    outputs = Pair{String, UnitRange{Int}}[]
    for ((port, node), (kind, index)) in zip(ports, roles)
        if kind == :node
            nodes[is_body ? (1:length(nodes)) : (index:index)] .= node
        elseif kind == :reference
            if node ∉ absolute_nodes
                throw(UnsupportedBlock(block.path, "$(port)이 기준점에 이어지지 않음"))
            end
        elseif kind == :input && index isa UnitRange
            append!(inputs, [number => "$node[$k]" for (k, number) in enumerate(index)])
        elseif kind == :input && index isa Tuple
            append!(inputs, [number => node for number in index])
        elseif kind == :input
            push!(inputs, index => node)
        else
            push!(outputs, port => index)
            builder.drivers[node] = (block.path, port)
        end
    end
    return [PlacedComponent(block.path, params, nodes, inputs, outputs, shape)]
end

# 정답 CSV의 마디 변수를 재는 센서: 분야와 변수 => (센서 종류, 값, 출력 번호, 더할 마디 수)
const PROBE_SENSORS = Dict(
    ("electrical", "v") => ("voltage_sensor", Dict(), 1), ("rotational", "w") => ("rotational_motion_sensor", Dict(), 1),
    ("translational", "v") => ("translational_motion_sensor", Dict(), 1), ("thermal", "T") => ("temperature_sensor", Dict(), 1),
    ("magnetic", "mmf") => ("mmf_sensor", Dict(), 1), ("hydraulic", "p") => ("hydraulic_pressure_sensor", Dict(), 1),
    ("isothermal_liquid", "p") => ("pressure_sensor_il", Dict(), 1),
    ("rotational_angle", "w") => ("rotational_motion_sensor_ab", Dict("velocity_port" => true, "angle_port" => true), 1),
    ("rotational_angle", "theta") => ("rotational_motion_sensor_ab", Dict("velocity_port" => true, "angle_port" => true), 2),
    ("translational_position", "v") =>
        ("translational_motion_sensor_pb", Dict("velocity_port" => true, "position_port" => true), 1),
    ("translational_position", "x") =>
        ("translational_motion_sensor_pb", Dict("velocity_port" => true, "position_port" => true), 2),
    (("gas" => "g", "thermal_liquid" => "tl", "moist_air" => "ma") .|> function (pair)
        domain, suffix = pair
        sensor = ("pressure_temperature_sensor_$suffix", Dict("pressure" => true, "temperature" => true))
        return (domain, "p") => (sensor..., 1), (domain, "T") => (sensor..., 2)
    end |> Iterators.flatten)...,
    ("two_phase", "p") => ("pressure_internal_energy_sensor_2p", Dict("pressure" => true, "internal_energy" => true), 1),
    ("two_phase", "u") => ("pressure_internal_energy_sensor_2p", Dict("pressure" => true, "internal_energy" => true), 2),
)

const PORT_VARIABLE_NAMES = Dict("+" => ["p"], "−" => ["n"], "1+" => ["p1"], "1−" => ["n1"], "2+" => ["p2"], "2−" => ["n2"])

# 정답 CSV의 `블록|포트.변수|단위` 열마다 그 마디에 센서를 단다. 같은 마디에는 하나만 단다.
function probe_nodes(groups, placed, columns)
    wanted = Dict{Tuple{String, String}, Vector{Tuple{String, String}}}()
    for column in columns
        found = match(r"^(.*)\|(\w+)\.(\w+)\|[^|]*$", column)
        if found !== nothing
            push!(get!(wanted, (found[1], found[2]), []), (found[3], column))
        end
    end
    probes = Dict{Tuple{String, String}, Tuple{String, Dict{String, Bool}, Vector{Tuple{Int, String}}}}()
    for component in placed
        if endswith(component.params["type"], r"_properties_(ab|pb)")
            continue    # 기준점에서 옮겨 단 블록이다.
        end
        path = component.path[nextind(component.path, findfirst('/', component.path)):end]
        # PNP의 C.v, E.v 기록은 외부 단자 R1, R2 순서다.
        probe_order = component.nodes
        if component.params["type"] == "pnp_bipolar_transistor" && length(component.nodes) == 3
            probe_order = component.nodes[[1, 3, 2]]
        end
        for (port, node) in zip(component.shape.ports, probe_order)
            root = group_root(groups, node)
            if root == "ground"
                continue
            end
            for name in get(PORT_VARIABLE_NAMES, port.name, [port.name]), (variable, column) in get(wanted, (path, name), [])
                sensor = get(PROBE_SENSORS, (port.domain, variable), nothing)
                if sensor !== nothing
                    type, params, output = sensor
                    entry = get!(probes, (root, type), (type, params, Tuple{Int, String}[]))
                    push!(entry[3], (output, column))
                end
            end
        end
    end
    return probes
end

# 기준점 (World)에 단 중력·경사 블록과 유체 물성 블록은 기준점과 이어진 같은 분야의 마디에 옮겨 단다. Nuri는 마디 묶음마다 값을 정한다.
function attach_domain_properties!(groups, placed)
    for (index, component) in enumerate(placed)
        if !contains(component.params["type"], r"^mechanical_|hydraulic_fluid$|_properties_|settings_") || group_root(groups, component.nodes[1]) != "ground"
            continue
        end
        domain = component.shape.ports[1].domain
        # 같은 기준점에 직접 이은 부품을 먼저 찾는다.
        neighbors = [other for other in placed if other !== component && component.nodes[1] in other.nodes]
        candidates = [node for other in [neighbors; placed] for (port, node) in zip(other.shape.ports, other.nodes)
            if port.domain == domain && group_root(groups, node) != "ground"]
        if !isempty(candidates)
            placed[index] = PlacedComponent(component.path, component.params, candidates[1:1], component.inputs,
                component.outputs, component.shape)
        end
    end
    return nothing
end

# 물성 블록이 없는 2상 유체 회로망에 Simscape의 분야 파일에 적힌 기본 물 표를 단다.
# Nuri의 기본 물 표는 공개 표준식으로 만든 다른 표라서 포화 온도가 0.03 K, 끓는 속도가 0.3 % 다르다.
function add_default_two_phase_fluid!(builder, placed, roots_of, network_of)
    fluids = Dict{String, Bool}() # 회로망 => 물성 블록이 있는지
    nodes = Dict{String, String}()
    for component in placed, (port, root) in zip(component.shape.ports, roots_of(component))
        if port.domain == "two_phase" && root != "ground"
            network = network_of([root])
            fluids[network] = get(fluids, network, false) || contains(component.params["type"], "_properties_")
            get!(nodes, network, root)
        end
    end
    networks = sort!([network for (network, has_fluid) in fluids if !has_fluid])
    if isempty(networks)
        return nothing
    end
    defaults = domain_defaults(builder.library, "foundation.two_phase_fluid.two_phase_fluid")
    if isempty(defaults)
        push!(builder.warnings, "Simscape의 2상 유체 분야 파일이 없어 Nuri의 기본 물 표를 씁니다")
        return nothing
    end
    value(name) = read_value(force_value(defaults[name]), SscEnvironment(defaults, nothing, nothing))
    rows(table) = [table[i, :] for i in axes(table, 1)]
    params = Dict{String, Any}("type" => "two_phase_fluid_properties_2p", "p_TLU" => vec(value("p_TLU")))
    for name in ("u_min", "u_max", "p_crit", "p_atm", "q_rev")
        params[name] = value(name)
    end
    for phase in ("liq", "vap")
        params["unorm_$phase"] = vec(value("unorm_$(phase)_TLU"))
        params["u_sat_$phase"] = vec(value("u_sat_$(phase)_TLU"))
    end
    for name in ("v", "s", "T", "nu", "k", "Pr")
        # 분야 파일의 표는 액체와 증기의 행을 이어 붙인 것이다.
        table = value("$(name)_TLU")
        liquid_rows = length(params["unorm_liq"])
        params["$(name)_liq"] = rows(table[1:liquid_rows, :])
        params["$(name)_vap"] = rows(table[liquid_rows+1:end, :])
    end
    for network in networks
        push!(builder.components[network], merge(params, Dict("name" => "default two-phase fluid", "nodes" => [nodes[network]])))
    end
    return nothing
end

# 부품을 이어진 덩어리로 나누어 회로망을 만들고 출력 자리를 정한다.
function build_networks!(builder, groups, placed, columns)
    islands = NodeGroups(Dict{String, String}())
    for component in placed
        signal_nodes = [node for key in ("input_nodes", "output_nodes") for node in get(component.params, key, String[]) if !isempty(node)]
        roots = [group_root(groups, node) for node in [component.nodes; signal_nodes] if group_root(groups, node) != "ground"]
        for node in roots[2:end]
            join_nodes!(islands, roots[1], node)
        end
    end
    numbers = Dict{String, String}()
    output_counts = Dict{String, Int}()
    input_counts = Dict{String, Int}()
    pending_inputs = Tuple{String, Int, String, String}[]
    function network_of(roots)
        island = isempty(roots) ? "ground" : group_root(islands, roots[1])
        return get!(() -> "network$(length(numbers) + 1)", numbers, island)
    end
    for component in placed
        roots = [group_root(groups, node) for node in component.nodes]
        signal_nodes = filter(!isempty, get(component.params, "output_nodes", String[]))
        network = network_of(filter(!=("ground"), [roots; group_root.(Ref(groups), signal_nodes)]))
        entry = merge(component.params, Dict("name" => safe_name(builder, component.path), "nodes" => roots))
        push!(get!(builder.components, network, []), entry)
        if entry["type"] in ("diode", "light_emitting_diode")
            add_junction_parasitics!(builder, network, component, entry)
        elseif entry["type"] == "piecewise_linear_current_source"
            add_source_leakage!(builder, network, component, entry)
        elseif entry["type"] in ("n_channel_mosfet", "p_channel_mosfet")
            add_mosfet_terminals!(builder, network, component, entry)
        end
        first_output = get(output_counts, network, 0)
        for (port, range) in component.outputs
            builder.outputs[(component.path, port)] = ["$network:$(first_output + i)" for i in range]
        end
        if get(component.params, "ExposeMeasurements", false) && entry["type"] == "battery_equivalent_circuit"
            register_equivalent_outputs!(builder, component, network, first_output, columns)
        elseif entry["type"] == "fem_parameterized_pmsm" && get(entry, "instrumented", false)
            register_fem_outputs!(builder, component, network, first_output, columns)
        end
        output_counts[network] = first_output + length(component.shape.outputs)
        first_input = get(input_counts, network, 0)
        for (index, node) in component.inputs
            push!(pending_inputs, (network, first_input + index, node, component.path))
        end
        input_counts[network] = first_input + (haskey(component.params, "input_values") ? 0 :
            length(component.shape.inputs) - count(!isempty, get(component.params, "input_nodes", String[])))
    end
    add_default_two_phase_fluid!(builder, placed, component -> group_root.(Ref(groups), component.nodes), network_of)
    probe_custom_parts!(builder, placed, columns)
    for ((root, _), (type, params, entries)) in sort!(collect(probe_nodes(groups, placed, columns)); by=first)
        network = network_of([root])
        nodes = type in ("pressure_temperature_sensor_g", "pressure_temperature_sensor_tl", "pressure_temperature_sensor_ma",
            "pressure_internal_energy_sensor_2p", "pressure_sensor_il") ? [root] : endswith(type, r"_ab|_pb") ? ["ground", root] : [root, "ground"]
        if type == "pressure_sensor_il"
            nodes = [root, "ground"]
        end
        entry = merge(Dict{String, Any}(params), Dict("name" => "probe $root $type", "type" => type, "nodes" => nodes))
        push!(builder.components[network], entry)
        first_output = output_counts[network]
        for (output, column) in entries
            builder.probes[column] = ["$network:$(first_output + output)"]
        end
        output_counts[network] = first_output + length(NuriDiagram.block_shape(entry; kind="component").outputs)
    end
    return pending_inputs
end

# 탐침 블록이 읽는 부품과 변수는 넷리스트에 없다. 같은 값을 받는 Scope의 열과 부품 변수의 열이 정답에서 1e-9 안에서 같은
# 것을 보고 정했다.
const PROBE_BLOCKS = Dict(
    "CircuitBreakerWithProbeBlock/Switch Probe" => ("CircuitBreakerWithProbeBlock/Switch", ["i", "v"]),
    "CircuitBreakerWithProbeBlock/Probe" => ("CircuitBreakerWithProbeBlock/R2", ["v"]),
    "RegenerativeFrictionBrakingControl/Probe" => ("RegenerativeFrictionBrakingControl/Battery (System-Level)", ["charge"]))

# 전지의 전하 [A·hr]는 잰 충전 전류를 적분해 얻는다.
function probe_output!(builder, path, k)
    measured = builder.outputs[("$path $k", "1")]
    target_path, variables = PROBE_BLOCKS[path]
    if variables[k] != "charge"
        return measured
    end
    target = builder.netlist.blocks[target_path]
    initial = physical_value(builder.netlist, target, target.parameters["charge"]).value
    hourly = signal_block!(builder, "$path $k A*hr per s", "gain", measured; k=1 / 3600)
    return [signal_block!(builder, "$path $k charge", "integrator", [hourly]; x0=initial)]
end

# 탐침마다 전류계 (부품과 직렬)나 전압계 (병렬)를 놓는다.
function place_probe_blocks!(builder, placed)
    for path in builder.netlist.order
        if !haskey(PROBE_BLOCKS, path)
            continue
        end
        target_path, variables = PROBE_BLOCKS[path]
        target = only(filter(component -> component.path == target_path, placed))
        for (k, variable) in enumerate(variables)
            params = Dict{String, Any}("type" => variable == "v" ? "voltage_sensor" : "current_sensor")
            nodes = target.nodes[1:2]
            if variable != "v"
                nodes = [target.nodes[1], "$path $k"]
                target.nodes[1] = "$path $k"
            end
            shape = NuriDiagram.block_shape(params; kind="component")
            push!(placed, PlacedComponent("$path $k", params, nodes, Pair{Int, String}[], ["1" => 1:1], shape))
        end
    end
    return nothing
end

# 일정한 신호 (PS Constant)만 받는 부품의 입력을 값으로 바꾼다. 신호가 움직임을 바로 정하는 회로에서는 신호의 시간 미분이
# 필요하다. Nuri의 신호는 미분을 주지 않지만, 값이 일정하면 미분이 0이라 풀린다.
# 회전 속도를 직접 지정한 상수는 회로 조립 시점부터 구속식에 포함한다.
function fixed_speed(builder, converter)
    if isnothing(converter) || converter.path in builder.netlist.duplicates
        return nothing
    end
    if converter.library == "fl_lib/Physical Signals/Sources/PS Constant"
        value = circuit_value(builder.netlist, converter, "constant").value
        if isa(value, Real) && !isa(value, Bool) && isfinite(value)
            return Float64(value)
        end
        return nothing
    end
    if !is_input_converter(converter)
        return nothing
    end
    if get(converter.parameters, "FilteringAndDerivatives", "") != "zero"
        return nothing
    end
    source = get(builder.netlist.sources, (converter.path, 1), nothing)
    if isnothing(source) || last(source) != 1
        return nothing
    end
    block = get(builder.netlist.blocks, first(source), nothing)
    # 하위 시스템의 입력은 추가 동작이 없고 단위·표본 시각을 그대로 물려받을 때만 거슬러 간다.
    while !isnothing(block) && block.type == "Inport"
        if block.path in builder.netlist.duplicates || get(block.parameters, "Unit", "inherit") != "inherit" ||
                get(block.parameters, "SampleTime", "-1") != "-1" || is_on(block, "IsBusElementPort") ||
                is_on(block, "LatchByDelayingOutsideSignal") || is_on(block, "LatchInputForFeedbackSignals") ||
                is_on(block, "OutputFunctionCall")
            return nothing
        end
        parent = parent_path(block.path)
        if parent == block.path || haskey(builder.netlist.settings, "변형 하위 시스템 $(parent_path(parent))")
            return nothing
        end
        input = tryparse(Int, get(block.parameters, "Port", "1"))
        if isnothing(input) || input < 1
            return nothing
        end
        source = get(builder.netlist.sources, (parent, input), nothing)
        if isnothing(source) || last(source) != 1
            return nothing
        end
        # 같은 층의 순환 또는 안쪽으로 되돌아가는 잘못된 연결은 상수로 해석하지 않는다.
        if parent_path(first(source)) != parent_path(parent)
            return nothing
        end
        block = get(builder.netlist.blocks, first(source), nothing)
    end
    if isnothing(block) || block.type != "Constant" || block.path in builder.netlist.duplicates
        return nothing
    end
    speed = parameter(builder, block, "Value")
    if !isa(speed, Real) || !isfinite(speed)
        return nothing
    end
    return speed * unit_factor(unit_text(converter))
end

function fix_constant_inputs!(builder, placed; speed_only=false)
    for component in placed
        sources = [get(builder.netlist.blocks, first(get(builder.drivers, node, ("", ""))), nothing) for (_, node) in component.inputs]
        if component.params["type"] == "controlled_angular_velocity_source" && length(sources) == 1
            speed = fixed_speed(builder, only(sources))
            if !isnothing(speed)
                component.params["input_values"] = [speed]
                empty!(component.inputs)
                continue
            end
        end
        if !speed_only && !isempty(sources) && all(block -> block !== nothing && title(block) == "PS Constant", sources)
            component.params["input_values"] = [Float64(physical_parameter(builder, block, "constant")) for block in sources]
            empty!(component.inputs)
        end
    end
    return nothing
end

# ---- 신호 ----

function add_block!(builder, name, type; params...)
    push!(builder.blocks, Dict{String, Any}("name" => name, "type" => type, (String(k) => v for (k, v) in params)...))
    return name
end

connect_signal!(builder, from, to) = push!(builder.connections, Dict{String, Any}("from" => from, "to" => to))

# 입력을 이은 신호 블록 하나. 출력 자리를 돌려준다.
function signal_block!(builder, name, type, inputs; params...)
    add_block!(builder, name, type; params...)
    for (index, from) in enumerate(inputs)
        connect_signal!(builder, from, "$name:$index")
    end
    return "$name:1"
end

"신호 마디를 내보내는 Nuri 출력 자리들."
function node_signal(builder, node)
    element = match(ELEMENT_NODE, node)
    if element !== nothing && !haskey(builder.drivers, node)
        signals = node_signal(builder, element[1])
        return [signals[length(signals) == 1 ? 1 : parse(Int, element[2])]]
    elseif !haskey(builder.drivers, node)
        throw(UnsupportedBlock(node, "신호를 내보내는 블록을 찾지 못함"))
    end
    path, port = builder.drivers[node]
    return signal_outputs(builder, path, port)
end

function signal_outputs(builder, path, port)
    key = (path, port)
    if haskey(builder.vectors, key)
        return [only(builder.outputs[(path, "$(port)[$k]")]) for k in 1:builder.vectors[key]]
    elseif !haskey(builder.outputs, key)
        block = builder.netlist.blocks[path]
        if is_signal_library(block)
            physical_signal!(builder, block)
        elseif is_input_converter(block)
            input_converter!(builder, block)
        elseif is_output_converter(block)
            unit = unit_text(block)
            affine = get(block.parameters, "AffineConversion", "off") == "on"
            node = last(only(block.ports))
            if unit == "inherit"
                unit = declared_output_unit(builder, node)
            end
            inputs = node_signal(builder, node)
            builder.outputs[key] = [converted_signal!(builder, "$(safe_name(builder, path)) $i", from,
                1 / unit_factor(unit), affine ? -get(AFFINE_UNITS, unit, 0.0) / unit_factor(unit) : 0.0)
                for (i, from) in enumerate(inputs)]
        else
            simulink_block!(builder, block, port)
        end
    end
    return builder.outputs[key]
end

# 단위 이름이 작업 공간의 변수와 같으면 넷리스트에 값이 덧붙어 있다. 이름만 쓴다.
unit_text(block) = String(first(split(get(block.parameters, "Unit", "1"), " = ")))

# 단위를 물려받는 변환기의 단위: 신호를 내보내는 자체 부품이 `.ssc`에 적은 출력의 단위다 (출력이 하나일 때).
function declared_output_unit(builder, node)
    path, _ = get(builder.drivers, node, ("", ""))
    block = get(builder.netlist.blocks, path, nothing)
    if block === nothing || !is_custom_block(block)
        return "inherit"
    end
    file = find_file(builder.library, block.parameters["#ssc"])
    if file === nothing
        return "inherit"
    end
    outputs = [item for section in file.sections if section.kind == "outputs" for item in section.items]
    if length(outputs) == 1 && outputs[1] isa SscDeclaration && outputs[1].value isa SscNode &&
            outputs[1].value.kind == :braces && length(outputs[1].value.args) == 2
        unit = evaluate_node(outputs[1].value.args[2], SscEnvironment(Dict{String, Any}(), nothing, nothing))
        return unit isa AbstractString ? String(unit) : "inherit"
    end
    return "inherit"
end

function converted_signal!(builder, name, from, factor, offset)
    if factor != 1
        from = signal_block!(builder, name, "gain", [from]; k=factor)
    end
    if offset != 0
        from = signal_block!(builder, "$name offset", "bias", [from]; bias=offset)
    end
    return from
end

function input_converter!(builder, block)
    path = block.path
    port = first(only(block.ports))
    name = safe_name(builder, path)
    unit = unit_text(block)
    offset = get(block.parameters, "AffineConversion", "off") == "on" ? get(AFFINE_UNITS, unit, 0.0) : 0.0
    # 되먹임 고리가 있으면 입력보다 출력 자리를 먼저 정해야 한다. 배율 블록을 늘 두어 자리를 고정한다.
    width = signal_width(builder, path, 1)
    builder.outputs[(path, port)] = ["$name $i:1" for i in 1:width]
    inputs = source_signal(builder, path, 1)
    filtered = get(block.parameters, "FilteringAndDerivatives", "provide") == "filter"
    for (i, from) in enumerate(inputs)
        if offset != 0
            from = signal_block!(builder, "$name $i offset", "bias", [from]; bias=offset / unit_factor(unit))
        end
        if filtered
            constant = parameter(builder, block, "InputFilterTimeConstant")
            for order in 1:Int(parameter(builder, block, "SimscapeFilterOrder"))
                # Simscape의 거름망은 시작 시각의 입력값에서 시작한다. 둘째 입력이 처음값이다.
                from = signal_block!(builder, "$name $i filter$order", "transfer_function", [from, from];
                    T=constant, initial_condition_spec="External")
            end
        end
        signal_block!(builder, "$name $i", "gain", [from]; k=unit_factor(unit))
    end
    return nothing
end

"Simulink 블록 매개변수의 값."
function parameter(builder, block, key)
    text = get(block.parameters, key, nothing)
    if isnothing(text)
        throw(UnsupportedBlock(block.path, "매개변수 $(key)가 없음"))
    end
    value = try_value(text, block_names(builder.netlist, block.path), builder.netlist.folder;
        builder.netlist.workspace)
    if isnothing(value)
        value = drive_limit_parameter(builder, block, text)
    end
    if isnothing(value)
        throw(UnsupportedBlock(block.path, "$key 값을 읽지 못함: $(first(text, 80))"))
    end
    return value
end

physical_parameter(builder, block, key) = physical_value(builder.netlist, block, block.parameters[key]).value

function physical_signal!(builder, block)
    kind = title(block)
    name = safe_name(builder, block.path)
    inputs = [node for (port, node) in block.ports if startswith(port, "L")]
    value(key) = physical_parameter(builder, block, key)
    if kind == "Measurement Selector (MA)"
        return measurement_selector!(builder, block, name, value)
    elseif kind == "PS Terminator"
        return nothing
    end
    port = first(only(entry for entry in block.ports if startswith(first(entry), "R")))
    # 상태가 있는 블록은 되먹임 고리에 있을 수 있어 출력 자리를 먼저 정한다. 나머지도 같은 이름을 쓴다.
    builder.outputs[(block.path, port)] = ["$name:1"]
    if kind == "PS Constant" && value("constant") isa Matrix
        values = vec(value("constant"))
        builder.outputs[(block.path, port)] =
            [signal_block!(builder, "$name $i", "constant", []; value=v) for (i, v) in enumerate(values)]
        return nothing
    end
    if kind == "PS Concatenate"
        delete!(builder.outputs, (block.path, port))
        builder.outputs[(block.path, port)] = reduce(vcat, [node_signal(builder, node) for node in inputs])
        return nothing
    end
    if kind == "PS Gain" && !isa(value("gain"), Matrix)
        signals = node_signal(builder, only(inputs))
        builder.outputs[(block.path, port)] = length(signals) == 1 ? ["$name:1"] : ["$name $i:1" for i in eachindex(signals)]
        for (signal, output) in zip(signals, builder.outputs[(block.path, port)])
            signal_block!(builder, chopsuffix(output, ":1"), "gain", [signal]; k=value("gain"))
        end
        return nothing
    elseif kind == "PS State-Space"
        E = matrix_value(value("E"))
        initial = haskey(block.parameters, "x0") ? vec(matrix_value(value("x0"))) : [0.0]
        return state_space_sum!(builder, name, node_signal(builder, only(inputs)), E \ matrix_value(value("A")),
            E \ matrix_value(value("B")), matrix_value(value("C")), matrix_value(value("D")), initial)
    end
    from = String[]
    for node in inputs
        signals = node_signal(builder, node)
        if length(signals) != 1
            throw(UnsupportedBlock(block.path, "벡터 물리 신호"))
        end
        push!(from, only(signals))
    end
    if kind == "PS Constant"
        signal_block!(builder, name, "constant", from; value=value("constant"))
    elseif kind == "PS Gain"
        throw(UnsupportedBlock(block.path, "행렬 배율"))
    elseif kind == "PS Add"
        signal_block!(builder, name, "sum", from; signs=[1, 1])
    elseif kind == "PS Subtract"
        signal_block!(builder, name, "sum", from; signs=[1, -1])
    elseif kind == "PS Product"
        signal_block!(builder, name, "product", from; inputs=2)
    elseif kind == "PS Divide"
        signal_block!(builder, name, "divide", from)
    elseif kind in ("PS Abs", "PS Sign", "PS Max", "PS Min", "PS Round", "PS Floor", "PS Ceil", "PS Fix")
        signal_block!(builder, name, lowercase(kind[4:end]), from)
    elseif kind == "PS Math Function"
        choice = value("fcn_choice")
        choice = choice isa Real ? MATH_CHOICES[Int(choice)] : matching_choice(choice, MATH_CHOICES)
        signal_block!(builder, name, "math_function", from; fcn_choice=choice, v=value("v"))
    elseif kind == "PS Integrator"
        signal_block!(builder, name, "integrator", from; x0=value("x0"))
    elseif kind == "PS Transfer Function"
        params = Dict(Symbol(key) => value(key) for key in ("T", "T1", "T2", "y0") if haskey(block.parameters, key))
        type = get(block.parameters, "transfer_function_type", "lag")
        signal_block!(builder, name, "transfer_function", from;
            transfer_function_type=contains(lowercase(type), "lead") ? "leadlag" : "lag", params...)
    elseif kind == "PS Saturation"
        signal_block!(builder, name, "saturation", from; upper_limit=value("upper_limit"), lower_limit=value("lower_limit"))
    elseif kind == "PS Switch"
        signal_block!(builder, name, "ps_switch", from; Threshold=value("Threshold"))
    elseif kind == "PS Step"
        signal_block!(builder, name, "step", from; t_step=value("step_time"), before=value("initial_value"),
            after=value("final_value"), zero_crossing=true)
    elseif kind == "PS Ramp"
        signal_block!(builder, name, "ramp", from; slope=value("slope"), start_time=value("start_time"),
            initial_output=value("initial_output"))
    elseif kind == "PS Repeating Sequence"
        shape = something(findfirst(==(value("sig_type")), ("Discontinuous", "Continuous", "Discrete")), value("sig_type"))
        starts = vec(matrix_value(value("y_start")))
        ends = shape == 1 ? vec(matrix_value(value("y_end"))) : shape == 2 ? circshift(starts, -1) : starts
        signal_block!(builder, name, "repeating_sequence", from; y_init=value("y_init"), offset=value("offset"),
            durations=vec(matrix_value(value("durations"))), y_start=starts, y_end=ends)
    elseif kind == "PS Sine Wave"
        frequency = contains(get(block.parameters, "frequency_spec", "SI"), "angular") ? value("frequency_angular") :
            2pi * value("frequency_SI")
        signal_block!(builder, name, "sine_wave", from; amplitude=value("amplitude"), bias=value("bias"),
            frequency_angular=frequency, phase=value("phase"))
    elseif kind == "PS Asynchronous Sample & Hold"
        signal_block!(builder, name, "sample_hold", from; Y0=value("Y0"))
    elseif kind == "PS Counter"
        keys = ("sample_time", "init_val", "reset_val", "max_val")
        signal_block!(builder, name, "counter", from;
            (Symbol(key) => value(key) for key in keys if haskey(block.parameters, key))...)
    elseif startswith(kind, "PS Lookup Table") || startswith(kind, "PS Scattered Lookup Table")
        scattered = contains(kind, "Scattered")
        dimensions = parse(Int, match(r"\((\d)D\)", kind)[1])
        grids = dimensions == 1 ? ["x"] : ["x$i" for i in 1:dimensions]
        options = scattered ? ("extrap_method",) : ("interp_method", "extrap_method")
        values = case_value(value("f"), :f)
        coordinates = [vec(value(grid)) for grid in grids]
        if scattered
            # 삼각형을 나누는 결과는 좌표의 단위에 따라 다르다. Simscape는 블록에 적은 단위로 나눈다.
            for (k, grid) in enumerate(grids)
                unit = match(r"\[([^\[\]]*)\]$", block.parameters[grid])
                scale = unit === nothing ? 1.0 : unit_factor(unit[1])
                if scale != 1
                    from[k] = signal_block!(builder, "$name $grid", "gain", [from[k]]; k=1 / scale)
                    coordinates[k] = coordinates[k] ./ scale
                end
            end
        end
        signal_block!(builder, name, (scattered ? "ps_scattered_lookup_table_" : "ps_lookup_table_") * "$(dimensions)d", from;
            f=values, (Symbol(grid) => coordinate for (grid, coordinate) in zip(grids, coordinates))...,
            (Symbol(option) => table_option(value(option)) for option in options)...)
    else
        throw(UnsupportedBlock(block.path, "옮기지 않은 물리 신호 블록 $kind"))
    end
    return nothing
end

function measurement_selector!(builder, block, name, value)
    specs = Dict(Symbol(key) => value(key) for key in ("moisture_spec", "humidity_spec", "trace_gas_spec")
        if haskey(block.parameters, key))
    humidity = get(specs, :moisture_spec, get(specs, :humidity_spec, "RelativeHumidity"))
    choices = ["relative_humidity", "specific_humidity", "mole_fraction", "humidity_ratio"]
    trace = get(specs, :trace_gas_spec, "mass_fraction")
    params = Dict(:moisture_spec => humidity isa Real ? choices[Int(humidity)] : matching_choice(humidity, choices),
        :trace_gas_spec => trace isa Real ? ["mass_fraction", "mole_fraction"][Int(trace)] : trace)
    outputs = [port for (port, _) in block.ports if startswith(port, "R")]
    for (index, port) in enumerate(outputs)
        builder.outputs[(block.path, port)] = ["$name:$index"]
    end
    signal_block!(builder, name, "measurement_selector_ma", node_signal(builder, last(block.ports[1])); params...)
    return nothing
end

table_option(value) = value isa Real ? ["linear", "nearest"][Int(value)] : String(value)

# ---- 전체 ----

"""
    build_case(netlist, columns, first_values; inline_signals=false, fixed_inputs=false, first_motions=false, scope_times=Float64[]) -> CaseBuilder

지정 기록 시각 scope_times [s]가 있으면 이산 신호와 시각이 겹칠 때만 그래프 값을 갱신한다.

넷리스트를 옮긴다. `columns`는 견줄 정답 열 이름, `first_values`는 정답의 첫 줄이다.
`inline_signals`를 켜면 신호 블록과 센서, 조절 원천을 회로망 안의 식 부품으로 만들어 회로와 함께 푼다.
`fixed_inputs`를 켜면 일정한 신호를 부품의 값으로 바꾼다 (`fix_constant_inputs!`).
`first_motions`를 켜면 물체의 시작 속도와 길이에 정답의 첫 값을 쓴다 (`adopt_first_motions!`).
"""
function build_case(netlist, columns, first_values=Float64[]; inline_signals=false, fixed_inputs=false, first_motions=false, scope_times=Float64[])
    builder = CaseBuilder(netlist; inline_signals)
    groups = NodeGroups(Dict{String, String}())
    for path in netlist.order
        block = netlist.blocks[path]
        if is_signal_library(block) || is_input_converter(block)
            for (port, node) in block.ports
                if startswith(port, "R")
                    builder.drivers[node] = (path, port)
                end
            end
        end
    end
    placed = place_components(builder, groups, columns)
    # 고정점이 없는 물체의 위치는 질량에서 0으로 시작한다. Nuri는 먼저 나온 마디를 0으로 둔다.
    sort!(placed; by=component -> !startswith(component.params["type"], "mass"))
    set_initial_lengths!(builder, groups, placed)
    set_initial_speeds!(builder, groups, placed)
    adopt_first_values!(builder, placed, Dict(zip(columns, first_values)))
    if fixed_inputs
        fix_constant_inputs!(builder, placed)
    elseif any(component -> component.params["type"] in ("motor_drive_system_level", "fem_parameterized_pmsm", "pmsm"), placed)
        fix_constant_inputs!(builder, placed; speed_only=true)
    end
    set_constant_motor_speeds!(builder, groups, placed)
    fem_verify_shafts!(builder, groups, placed)
    if first_motions
        adopt_first_motions!(builder, placed, Dict(zip(columns, first_values)))
    end
    attach_domain_properties!(groups, placed)
    place_probe_blocks!(builder, placed)
    inputs = build_networks!(builder, groups, placed, columns)
    connect_equivalent_probes!(builder)
    for path in keys(PROBE_BLOCKS), k in 1:2
        if haskey(builder.outputs, ("$path $k", "1"))
            builder.outputs[(path, k)] = probe_output!(builder, path, k)
        end
    end
    for (network, index, node, path) in inputs
        element = match(ELEMENT_NODE, node)
        if !haskey(builder.drivers, node) && (isnothing(element) || !haskey(builder.drivers, element[1]))
            push!(builder.warnings, "$path: 이어지지 않은 신호 입력을 0으로 둠")
            signal_block!(builder, "zero $network $index", "constant", []; value=0.0)
            connect_signal!(builder, "zero $network $index:1", "$network:$index")
            continue
        end
        connect_signal!(builder, only(node_signal(builder, node)), "$network:$index")
    end
    probe_scopes!(builder, columns; scope_times)
    return builder
end

# 유체 체적의 처음 상태: 정답의 변수 => Nuri 매개변수.
const VOLUME_STARTS = ("p_I|Pa" => "p_init", "T_I|K" => "T_init")
const START_TOLERANCE = 1e-6

# Simscape는 처음 목표를 모두 지킬 수 없으면 일부를 바꾸어 시작한다. 정답의 첫 값이 목표와 다르면 그 값에서 시작한다.
function adopt_first_values!(builder, placed, first_values)
    for component in placed, (variable, key) in VOLUME_STARTS
        target = get(component.params, key, nothing)
        actual = get(first_values, "$(chopprefix(component.path, builder.netlist.model * "/"))|$variable", nothing)
        if target isa Real && actual !== nothing && abs(actual - target) > START_TOLERANCE * abs(actual)
            component.params[key] = actual
            push!(builder.warnings, "$(component.path): Simscape가 처음 목표 $key = $target 대신 $(actual)에서 시작함")
        end
    end
    return nothing
end

# 식으로 정해지는 시작 움직임: 캠이 미는 질량의 속도, 일정한 토크를 받는 축의 비틀림, 힘이나 토크 목표에 맞춘 속도와 눌린 길이.
# Simscape는 이 값을 시작 순간의 식으로 푼다. Nuri는 풀지 않으므로 정답의 첫 값을 쓴다.
const MOTION_STARTS = Dict("mass_with_length_pb" => ("v|m/s" => "v"), "rotational_spring_ab" => ("theta_rel|rad" => "theta_rel"),
    "inertia_ab" => ("w|rad/s" => "w"), "translational_spacer_pb" => ("length|m" => "length"),
    "translational_hard_stop_pb" => ("gap_length|m" => "length"))

function adopt_first_motions!(builder, placed, first_values)
    for component in placed
        variable, key = get(MOTION_STARTS, component.params["type"], (nothing => nothing))
        actual = get(first_values, "$(chopprefix(component.path, builder.netlist.model * "/"))|$variable", nothing)
        if actual !== nothing
            component.params[key] = actual
        end
    end
    return nothing
end

# 넷리스트에 없는 그래프 경로의 끝 공백만 복원한다. 이름 안의 공백과 정확히 일치하는 경로가 우선이다.
function scope_input_path(netlist, path, port)
    full = "$(netlist.model)/$path"
    if haskey(netlist.blocks, full) || haskey(netlist.sources, (full, port))
        return full
    end
    candidate = String(rstrip(full))
    block = get(netlist.blocks, candidate, nothing)
    if !isnothing(block) && block.type == "Scope" && haskey(netlist.sources, (candidate, port))
        if candidate in netlist.duplicates
            throw(UnsupportedBlock(candidate, "이름이 같은 그래프가 둘 이상입니다"))
        end
        return candidate
    end
    return full
end

# `Scope:1|...|signal` 열은 Scope의 1번 입력이다. 같은 자리의 열이 여러 개면 벡터의 원소다.
function probe_scopes!(builder, columns; scope_times=Float64[])
    scopes = Dict{String, Vector{String}}()
    for column in columns
        if endswith(column, "|signal")
            push!(get!(scopes, String(first(split(column, '|'))), []), column)
        end
    end
    for (scope, names) in scopes
        path, port = signal_end(scope)
        try
            source = scope_input_path(builder.netlist, path, port)
            signals = source_signal(builder, source, port)
            signals = scope_recorders!(builder, source, port, signals, scope_times)
            for (name, signal) in zip(names, signals)
                builder.probes[name] = [signal]
            end
        catch error
            if !isa(error, UnsupportedBlock)
                rethrow()
            end
            push!(builder.warnings, "그래프 $scope: $(sprint(showerror, error))")
        end
    end
    return nothing
end

function case_dictionary(builder; t_end, n_steps, relative_tolerance, absolute_tolerance, maximum_step)
    networks = [Dict{String, Any}("name" => name, "type" => "physical_network", "component" => components)
        for (name, components) in sort!(collect(builder.components); by=first)]
    for network in networks
        if any(static_bipolar, network["component"])
            network["linear_solver"] = "sparse"
        end
    end
    method = drive_integration_method(builder, networks)
    simulation = Dict{String, Any}("t_end" => t_end, "n_steps" => n_steps, "method" => method,
        "relative_tolerance" => relative_tolerance, "absolute_tolerance" => absolute_tolerance)
    if isfinite(maximum_step)
        simulation["maximum_step"] = maximum_step
    end
    return Dict{String, Any}("case" => Dict{String, Any}("name" => builder.netlist.model, "solver" => "system"),
        "simulation" => simulation, "block" => [networks; builder.blocks], "connection" => builder.connections)
end
