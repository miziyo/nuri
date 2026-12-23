# 같은 분야의 포트가 이어진 절점 묶음마다 영역 매개변수를 정한다.

function domain_parameter_root!(parents, index)
    while parents[index] != index
        parents[index] = parents[parents[index]]
        index = parents[index]
    end
    return index
end

"""
    resolve_domain_parameters(network::PhysicalNetwork)

매개변수를 공유하는 분야의 포트만 모은다. 같은 분야의 같은 절점이나, 같은 부품에서 같은 무리
(`parameter_domain`, `port_parameter_group`)인 포트를 한 묶음으로 본다. ground도 같은 분야의 한 절점이다. 출처가 둘 이상인 묶음은
오류이고 출처가 없는 묶음은 분야의 기본값을 쓴다. 위치 기반 병진 분야에서 질량은
결정된 g와 β로 m g sin β [N]를 계산한다. 원본 망을 바꾸지 않고 새 부품 목록을 반환한다.
"""
function resolve_domain_parameters(network::PhysicalNetwork)
    node_indices = Dict{Tuple{Type, Int}, Int}()
    parents = Int[]

    # 분야와 절점 번호를 함께 써서 다른 분야의 ground를 구분한다.
    for (i, component) in enumerate(network.components)
        connections = network.connections[i]
        component_roots = Dict{Tuple{Type, Int}, Int}()
        for (port, domain) in enumerate(port_domains(component))
            if !has_domain_parameters(domain)
                continue
            end
            node_index = get!(node_indices, (domain, connections[port])) do
                index = length(parents) + 1
                push!(parents, index)
                return index
            end
            # 부품 안에서는 같은 무리 (`parameter_domain`, `port_parameter_group`)의 포트를 한 묶음으로 잇는다.
            group = (parameter_domain(domain), port_parameter_group(component, port))
            component_root = get!(component_roots, group, node_index)
            parents[domain_parameter_root!(parents, node_index)] = domain_parameter_root!(parents, component_root)
        end
    end

    sources = Dict{Int, Tuple{String, Any}}()
    for (i, component) in enumerate(network.components)
        values = domain_parameter_source(component)
        if values === nothing
            continue
        end
        domain = first(port_domains(component))
        node = first(network.connections[i])
        root = domain_parameter_root!(parents, node_indices[(domain, node)])
        name = network.names[i]
        if haskey(sources, root)
            other_name = first(sources[root])
            throw(ArgumentError("domain parameter sources $other_name and $name share a connected group"))
        end
        sources[root] = (name, values)
    end

    components = Component[]
    sizehint!(components, length(network.components))
    for (i, component) in enumerate(network.components)
        domains = port_domains(component)
        connections = network.connections[i]
        parameters = ntuple(length(domains)) do port
            domain = domains[port]
            if !has_domain_parameters(domain)
                return nothing
            end
            root = domain_parameter_root!(parents, node_indices[(domain, connections[port])])
            if haskey(sources, root)
                return last(sources[root])
            end
            return default_domain_parameters(domain)
        end
        push!(components, with_domain_parameters(component, parameters))
    end
    return components
end
