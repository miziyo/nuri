# 절점과 부품의 추가 순서를 보존해 상태와 포트의 순서를 결정한다.

struct ThermalConnection
    name::String
    component::ThermalComponent
    nodes::Vector{Int}
end

struct NonlinearThermalConnection
    component::ThermalComponent
    nodes::Vector{Int}
end

function identical_nodes_error(::ThermalResistor, name, node)
    return ArgumentError("resistor $name has identical nodes $node")
end

function identical_nodes_error(::ThermalRadiation, name, node)
    return ArgumentError("radiation $name has identical nodes $node")
end

abstract type ThermalOutput end

struct TemperatureOutput <: ThermalOutput
    node::Int
end

struct HeatFlowOutput <: ThermalOutput
    component::Int
end

"""
    ThermalNetwork()

열 부품을 이름 있는 절점에 연결하는 회로망을 만든다.
온도 [K], 열유량 [W]로 절점 열수지를 구성한다.
이름과 열용량·온도원 위치는 사전에 저장하고 번호는 추가 순서대로 정한다.

    C dT/dt = q - G T
"""
struct ThermalNetwork
    nodes::Vector{String}
    connections::Vector{ThermalConnection}
    outputs::Vector{ThermalOutput}
    node_indices::Dict{String, Int}
    component_indices::Dict{String, Int}
    anchor_indices::Dict{Int, Int}
end

function ThermalNetwork()
    return ThermalNetwork(String[], ThermalConnection[], ThermalOutput[],
        Dict{String, Int}(), Dict{String, Int}(), Dict{Int, Int}())
end

function thermal_connection_index(network, name)
    index = get(network.component_indices, name, 0)
    if index == 0
        throw(ArgumentError("unknown component $name"))
    end
    return index
end

function check_anchor(network, name, component, node)
    node_index = get(network.node_indices, node, 0)
    existing_index = get(network.anchor_indices, node_index, 0)
    if existing_index == 0
        return nothing
    end
    existing = network.connections[existing_index].component
    if is_capacitor(component) && is_capacitor(existing)
        throw(ArgumentError("node $node has two capacitors: $name"))
    end
    if is_temperature_source(component) && is_temperature_source(existing)
        throw(ArgumentError("node $node has two temperature sources: $name"))
    end
    throw(ArgumentError("node $node has a capacitor and a temperature source: $name"))
end

"""
    add_component!(network, name, component, nodes...)

부품을 추가하고 갱신한 `network`를 반환한다.
열저항과 복사 부품은 두 절점 사이에 열유량 [W]를 전달한다. 나머지 부품은 한 절점에 연결된다.

    Q_ab = (T_a - T_b)/R 또는 ε σ A (T_a⁴ - T_b⁴)

# 인자
- `network`: 절점과 부품을 보관할 회로망.
- `name`: 고유한 부품 이름.
- `component`: SI 단위의 열 부품.
- `nodes`: 연결할 절점 이름. 온도는 [K], 열유량은 [W]를 사용한다.

새 이름은 절점을 만든다. 중복 부품, 두 절점 부품의 같은 절점, 중복 열용량이나 온도원,
열용량과 온도원의 동시 연결, 잘못된 절점 개수에는 `ArgumentError`를 던진다.
"""
function add_component!(network::ThermalNetwork, name::String, component::ThermalComponent,
                        nodes::String...)
    if haskey(network.component_indices, name)
        throw(ArgumentError("duplicate component $name"))
    end
    expected_count = node_count(component)
    if length(nodes) != expected_count
        throw(ArgumentError("component $name needs $expected_count nodes"))
    end
    if expected_count == 2 && nodes[1] == nodes[2]
        throw(identical_nodes_error(component, name, nodes[1]))
    end
    # 검사에 통과한 뒤에만 절점과 부품 번호를 등록한다.
    is_anchor = is_capacitor(component) || is_temperature_source(component)
    if is_anchor
        check_anchor(network, name, component, nodes[1])
    end
    node_indices = Int[]
    for node in nodes
        index = get!(network.node_indices, node) do
            push!(network.nodes, node)
            return length(network.nodes)
        end
        push!(node_indices, index)
    end
    push!(network.connections, ThermalConnection(name, component, node_indices))
    component_index = length(network.connections)
    network.component_indices[name] = component_index
    if is_anchor
        network.anchor_indices[node_indices[1]] = component_index
    end
    return network
end

"""
    add_temperature_output!(network, node)

절점 온도 [K] 출력 포트를 추가하고 `network`를 반환한다.
`node`는 이미 등록된 절점 이름이다.

    y = T_node

없는 절점 이름에는 `ArgumentError`를 던진다.
"""
function add_temperature_output!(network::ThermalNetwork, node::String)
    index = get(network.node_indices, node, 0)
    if index == 0
        throw(ArgumentError("unknown temperature output node $node"))
    end
    push!(network.outputs, TemperatureOutput(index))
    return network
end

"""
    add_heat_flow_output!(network, name)

두 절점 부품의 열유량 [W] 출력 포트를 추가하고 `network`를 반환한다.
`name`은 등록된 열저항 또는 복사 부품의 이름이다.

    y = Q_ab(T_a, T_b)

첫째 절점에서 둘째 절점으로 흐르면 양수다. 이름이 없거나 두 절점 부품이 아니면
`ArgumentError`를 던진다.
"""
function add_heat_flow_output!(network::ThermalNetwork, name::String)
    index = thermal_connection_index(network, name)
    if node_count(network.connections[index].component) != 2
        throw(ArgumentError("heat flow output $name is not a two-node component"))
    end
    push!(network.outputs, HeatFlowOutput(index))
    return network
end
