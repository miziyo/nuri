# 502h 기체·열액체 포트의 질량 마디와 에너지 마디를 합성 부품에서도 한 이름으로 묶는다.
# 공통 합성 부품 검사는 펼친 마디 이름을 받지만, 일반 부품의 추가 함수는 사용자 포트 이름을 받는다.
abstract type FluidAssembly <: CompositeComponent end

function add_component!(network::PhysicalNetwork, name::AbstractString, assembly::FluidAssembly,
        given_nodes::AbstractString...)
    nodes = expand_port_nodes(name, assembly, given_nodes)
    parts = composite_parts(assembly)
    validate_composite_component(network, name, assembly, parts, nodes)
    # 잘못된 꼬리나 짝이 하나라도 있으면 하위 부품을 하나도 더하지 않는다.
    connections = Vector{String}[]
    for (suffix, component, ports) in parts
        part_name = "$name/$suffix"
        expanded = composite_part_nodes(name, nodes, ports)
        suffixes = port_node_suffixes(component)
        visible = [expanded[i] for i in eachindex(suffixes) if isempty(suffixes[i])]
        if expand_port_nodes(part_name, component, visible) != expanded
            throw(ArgumentError("inconsistent energy nodes on $part_name"))
        end
        push!(connections, visible)
    end
    indices = Int[]
    for ((suffix, component, _), visible) in zip(parts, connections)
        index = add_component!(network, "$name/$suffix", component, visible...)
        push!(indices, index)
    end
    return indices
end
