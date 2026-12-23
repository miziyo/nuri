# 이름으로 부품을 연결하고 전역 방정식의 번호를 정한다.

import NuriSystem
import NuriSystem: add_component!

"""
    PhysicalNetwork()

이름으로 절점을 공유하는 부품 목록을 만든다. 각 비기준 절점에서 Σq = 0을 적용한다.
"""
struct PhysicalNetwork
    nodes::Dict{String, Int}
    node_domains::Vector{Type{<:Domain}}
    names::Vector{String}
    name_set::Set{String}
    components::Vector{Component}
    connections::Vector{Vector{Int}}
end

PhysicalNetwork() = PhysicalNetwork(Dict{String, Int}(), Type{<:Domain}[], String[],
    Set{String}(), Component[], Vector{Int}[])

PhysicalNetwork(nodes, node_domains, names, components, connections) =
    PhysicalNetwork(nodes, node_domains, names, Set{String}(names), components, connections)

"""
    add_component!(network::PhysicalNetwork, name, component, nodes...)

부품을 절점에 연결한다. 절점 위치량 e를 공유하고 각 포트 흐름량 q를 보존식에 더한다.
이름이 ground인 절점은 e = 0이다. 중복 부품 이름, 포트 수나 분야가 맞지 않으면 오류다.
"""
function add_component!(network::PhysicalNetwork, name::AbstractString, component::Component, given_nodes::AbstractString...)
    if name in network.name_set
        throw(ArgumentError("duplicate component name: $name"))
    end
    domains = port_domains(component)
    nodes = expand_port_nodes(name, component, given_nodes)
    # 먼저 모두 검사해 오류가 난 부품의 절점이 남지 않게 한다.
    new_domains = Dict{String, Type{<:Domain}}()
    for (port, node) in enumerate(nodes)
        if node == "ground"
            continue
        end
        number = get(network.nodes, node, 0)
        domain = domains[port]
        known_domain = number == 0 ? get(new_domains, node, domain) : network.node_domains[number]
        if domain != known_domain
            throw(ArgumentError("$name port $port is $domain, node $node is $known_domain"))
        end
        new_domains[node] = domain
    end
    connections = Int[]
    for (port, node) in enumerate(nodes)
        if node == "ground"
            push!(connections, 0)
        else
            number = get!(network.nodes, node) do
                push!(network.node_domains, domains[port])
                return length(network.node_domains)
            end
            push!(connections, number)
        end
    end
    push!(network.names, name)
    push!(network.name_set, name)
    push!(network.components, component)
    push!(network.connections, connections)
    return length(network.components)
end

# 사용자 절점 이름을 포트마다의 절점 이름으로 늘린다. 꼬리가 있는 포트는 앞 절점의 짝 절점이다.
function expand_port_nodes(name, component, given_nodes)
    suffixes = port_node_suffixes(component)
    user_ports = count(isempty, suffixes)
    if length(given_nodes) != user_ports
        throw(ArgumentError("$name ($(typeof(component))) needs $user_ports nodes, got $(length(given_nodes))"))
    end
    for node in given_nodes
        if endswith(node, THERMAL_LIQUID_ENERGY_SUFFIX)
            throw(ArgumentError("node name $node must not end with $THERMAL_LIQUID_ENERGY_SUFFIX"))
        end
        if endswith(node, MOIST_AIR_WATER_SUFFIX)
            throw(ArgumentError("node name $node must not end with $MOIST_AIR_WATER_SUFFIX"))
        end
        if endswith(node, TWO_PHASE_ENERGY_SUFFIX)
            throw(ArgumentError("node name $node must not end with $TWO_PHASE_ENERGY_SUFFIX"))
        end
    end
    nodes = String[]
    given = 0
    for suffix in suffixes
        if isempty(suffix)
            given += 1
            push!(nodes, String(given_nodes[given]))
        elseif given == 0
            throw(ArgumentError("$(typeof(component)) port suffix needs a preceding user port"))
        elseif given_nodes[given] == "ground"
            push!(nodes, "ground")
        else
            push!(nodes, given_nodes[given] * suffix)
        end
    end
    return nodes
end

function network_layout(network::PhysicalNetwork)
    displacements = initial_node_displacements(network)
    views = LocalView[]
    initial = Float64[]
    directions = Int[]
    rest_directions = Int[]
    owners = Int[]
    modes = Int[]
    internal_end = length(network.nodes)
    state_end = 0
    input_end = 0
    output_end = 0
    guard_end = 0
    for (i, component) in enumerate(network.components)
        internals = (internal_end + 1):(internal_end + component_internals(component))
        states = (state_end + 1):(state_end + component_states(component))
        inputs = (input_end + 1):(input_end + component_inputs(component))
        outputs = (output_end + 1):(output_end + component_outputs(component))
        guards = (guard_end + 1):(guard_end + component_guards(component))
        nodes = network.connections[i]
        push!(views, LocalView(nodes, internals, states, inputs, outputs, guards))
        port_displacements = [displacements[node + 1] for node in nodes]
        append!(initial, initial_states(component, port_displacements))
        append!(directions, guard_directions(component))
        append!(rest_directions, crosses_from_rest(component) ? guard_directions(component) : fill(0, length(guards)))
        append!(owners, fill(i, length(guards)))
        push!(modes, initial_mode(component, port_displacements))
        internal_end = last(internals)
        state_end = last(states)
        input_end = last(inputs)
        output_end = last(outputs)
        guard_end = last(guards)
    end
    return (; views, initial, directions, rest_directions, owners, modes, internal_end, input_end, output_end)
end
