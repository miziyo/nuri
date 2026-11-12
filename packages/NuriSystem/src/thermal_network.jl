# 절점과 부품의 추가 순서를 보존해 상태와 포트의 순서를 결정한다.

struct ThermalConnection
    name::String
    component::ThermalComponent
    nodes::Vector{Int}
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
절점 방정식은 `C dT/dt = q - G T`이며 온도 [K], 열유량 [W]를 사용한다.
"""
struct ThermalNetwork
    nodes::Vector{String}
    connections::Vector{ThermalConnection}
    outputs::Vector{ThermalOutput}
end

function ThermalNetwork()
    return ThermalNetwork(String[], ThermalConnection[], ThermalOutput[])
end

function is_temperature_source(component)
    return component isa FixedTemperature || component isa ControlledTemperature
end

function thermal_connection_index(network, name)
    index = findfirst(connection -> connection.name == name, network.connections)
    if isnothing(index)
        throw(ArgumentError("unknown component $name"))
    end
    return index
end

"""
    add_component!(network, name, component, nodes...)

부품을 추가하고 갱신한 `network`를 반환한다. 열저항은 두 절점 사이에
`Q_ab = (T_a - T_b)/R` [W]를 전달하고, 나머지 부품은 한 절점에 연결된다.
새 이름은 절점을 만든다. 중복 부품, 같은 절점의 저항, 중복 열용량이나 온도원,
열용량과 온도원의 동시 연결, 잘못된 절점 개수에는 `ArgumentError`를 던진다.
"""
function add_component!(network::ThermalNetwork, name::String, component::ThermalComponent,
                        nodes::String...)
    for connection in network.connections
        if connection.name == name
            throw(ArgumentError("duplicate component $name"))
        end
    end
    expected_count = component isa ThermalResistor ? 2 : 1
    if length(nodes) != expected_count
        throw(ArgumentError("component $name needs $expected_count nodes"))
    end
    if component isa ThermalResistor && nodes[1] == nodes[2]
        throw(ArgumentError("resistor $name has identical nodes $(nodes[1])"))
    end
    if component isa ThermalCapacitor || is_temperature_source(component)
        # 오류가 나기 전에 회로를 바꾸지 않아 재시도할 때 절점 순서를 보존한다.
        for connection in network.connections
            if network.nodes[connection.nodes[1]] == nodes[1]
                existing = connection.component
                if component isa ThermalCapacitor && existing isa ThermalCapacitor
                    throw(ArgumentError("node $(nodes[1]) has two capacitors: $name"))
                end
                if is_temperature_source(component) && is_temperature_source(existing)
                    throw(ArgumentError("node $(nodes[1]) has two temperature sources: $name"))
                end
                if component isa ThermalCapacitor && is_temperature_source(existing)
                    throw(ArgumentError("node $(nodes[1]) has a capacitor and a temperature source: $name"))
                end
                if is_temperature_source(component) && existing isa ThermalCapacitor
                    throw(ArgumentError("node $(nodes[1]) has a capacitor and a temperature source: $name"))
                end
            end
        end
    end
    node_indices = Int[]
    for node in nodes
        index = findfirst(==(node), network.nodes)
        if isnothing(index)
            push!(network.nodes, node)
            index = length(network.nodes)
        end
        push!(node_indices, index)
    end
    push!(network.connections, ThermalConnection(name, component, node_indices))
    return network
end

"""
    add_temperature_output!(network, node)

절점 온도 `y = T_node` [K] 출력 포트를 추가하고 `network`를 반환한다.
없는 절점 이름에는 `ArgumentError`를 던진다.
"""
function add_temperature_output!(network::ThermalNetwork, node::String)
    index = findfirst(==(node), network.nodes)
    if isnothing(index)
        throw(ArgumentError("unknown temperature output node $node"))
    end
    push!(network.outputs, TemperatureOutput(index))
    return network
end

"""
    add_heat_flow_output!(network, name)

열저항의 `y = (T_a - T_b)/R` [W] 출력 포트를 추가하고 `network`를 반환한다.
첫째 절점에서 둘째 절점으로 흐르면 양수다. 이름이 없거나 열저항이 아니면
`ArgumentError`를 던진다.
"""
function add_heat_flow_output!(network::ThermalNetwork, name::String)
    index = thermal_connection_index(network, name)
    if (network.connections[index].component isa ThermalResistor) == false
        throw(ArgumentError("heat flow output $name is not a resistor"))
    end
    push!(network.outputs, HeatFlowOutput(index))
    return network
end
