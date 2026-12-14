# 상수 변위 차이를 연결 그래프로 풀어 포트의 시작 변위를 정한다.

function initial_node_displacements(network::PhysicalNetwork)
    neighbors = Dict{Int, Vector{Tuple{Int, Float64, Int}}}()
    for (i, component) in enumerate(network.components)
        for (base_port, follower_port, offset) in initial_displacement_links(component)
            domains = port_domains(component)
            if !has_displacement(domains[base_port]) || !has_displacement(domains[follower_port])
                throw(ArgumentError("component $(network.names[i]) has a displacement link on a port without displacement"))
            end
            base_node = network.connections[i][base_port]
            follower_node = network.connections[i][follower_port]
            push!(get!(Vector{Tuple{Int, Float64, Int}}, neighbors, base_node), (follower_node, offset, i))
            push!(get!(Vector{Tuple{Int, Float64, Int}}, neighbors, follower_node), (base_node, -offset, i))
        end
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
