# 상수 변위 차이를 연결 그래프로 풀어 포트의 시작 변위를 정한다.

# 부품 i의 연결 (a, b, d)를 절점 연결 (절점 a, 절점 b, d, i)로 바꿔 links에 더한다.
function push_displacement_links!(links, network, component_index, port_links)
    component = network.components[component_index]
    domains = port_domains(component)
    for (base_port, follower_port, offset) in port_links
        if !has_displacement(domains[base_port]) || !has_displacement(domains[follower_port])
            name = network.names[component_index]
            throw(ArgumentError("component $name has a displacement link on a port without displacement"))
        end
        base_node = network.connections[component_index][base_port]
        follower_node = network.connections[component_index][follower_port]
        push!(links, (base_node, follower_node, offset, component_index))
    end
    return links
end

# 절점 연결 모음을 너비 우선으로 풀어 절점 변위 (첫 칸은 ground)를 반환한다.
function solve_displacement_links(network::PhysicalNetwork, links)
    neighbors = Dict{Int, Vector{Tuple{Int, Float64, Int}}}()
    for (base_node, follower_node, offset, component_index) in links
        push!(get!(Vector{Tuple{Int, Float64, Int}}, neighbors, base_node), (follower_node, offset, component_index))
        push!(get!(Vector{Tuple{Int, Float64, Int}}, neighbors, follower_node), (base_node, -offset, component_index))
    end
    # 첫 칸은 절점 번호 0인 ground다. 연결되지 않은 절점도 0으로 둔다.
    displacements = zeros(length(network.nodes) + 1)
    if isempty(neighbors)
        return displacements
    end
    assigned = falses(length(displacements))
    queue = Int[]
    for root in 0:length(network.nodes)
        if assigned[root + 1] || !haskey(neighbors, root)
            continue
        end
        # ground를 먼저 보고, 그 뒤에는 절점 번호 순으로 묶음의 기준점을 고른다.
        assigned[root + 1] = true
        empty!(queue)
        push!(queue, root)
        next_index = 1
        while next_index <= length(queue)
            node = queue[next_index]
            next_index += 1
            displacement = displacements[node + 1]
            for (neighbor, offset, component_index) in neighbors[node]
                neighbor_index = neighbor + 1
                if assigned[neighbor_index]
                    neighbor_displacement = displacements[neighbor_index]
                    tolerance = 1e-12 * max(1.0, abs(displacement), abs(neighbor_displacement))
                    if abs(neighbor_displacement - displacement - offset) > tolerance
                        name = network.names[component_index]
                        throw(ArgumentError("inconsistent initial displacement link on component $name"))
                    end
                else
                    displacements[neighbor_index] = displacement + offset
                    assigned[neighbor_index] = true
                    push!(queue, neighbor)
                end
            end
        end
    end
    return displacements
end

"""
    initial_node_displacements(network)

1. 모든 부품의 상수 연결 `initial_displacement_links`를 푼다.
2. 그 결과의 포트 변위로 `derived_displacement_links`를 계산한다.
3. 2에서 연결이 하나라도 나오면 상수 연결과 함께 다시 푼다.
결과 벡터의 첫 칸은 ground (절점 번호 0)다.
"""
function initial_node_displacements(network::PhysicalNetwork)
    links = Tuple{Int, Int, Float64, Int}[]
    for i in eachindex(network.components)
        push_displacement_links!(links, network, i, initial_displacement_links(network.components[i]))
    end
    displacements = solve_displacement_links(network, links)

    derived_links = Tuple{Int, Int, Float64, Int}[]
    for i in eachindex(network.components)
        port_displacements = [displacements[node + 1] for node in network.connections[i]]
        port_links = derived_displacement_links(network.components[i], port_displacements)
        push_displacement_links!(derived_links, network, i, port_links)
    end
    if isempty(derived_links)
        return displacements
    end
    return solve_displacement_links(network, vcat(links, derived_links))
end
