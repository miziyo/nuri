# 합성 부품: 여러 하위 부품과 안쪽 마디를 한 이름으로 회로망에 넣는다 (작업 046).
# 합성 부품은 자기 식이 없다. `add_component!`가 하위 부품을 기존 `add_component!`로 하나씩 더해서 펼친다.
# 펼친 뒤의 회로망은 같은 하위 부품을 손으로 조립한 회로망과 같다. 그래서 모드, 감시 함수, 충격량 되맞춤,
# 겹친 잠김은 하위 부품과 회로망 규칙이 그대로 다룬다.

"""
    CompositeComponent

하위 부품 여러 개와 안쪽 마디를 묶은 부품의 상위 타입이다. `Component`의 하위 타입이 아니다.
합성 부품 타입은 두 함수를 정의한다.

- `composite_port_domains(composite)`: 바깥 포트의 분야 튜플.
- `composite_parts(composite)`: 하위 부품 목록. 원소는 `(suffix, component, ports)`이고
  `suffix::String`은 하위 이름의 끝, `component::Component`는 하위 부품, `ports`는 하위 부품 포트마다
  바깥 포트 번호 (`Int`) 또는 안쪽 마디 이름 (`String`)을 적은 튜플이다.
"""
abstract type CompositeComponent end

"""
    composite_port_domains(composite)

합성 부품의 바깥 포트마다 위치량 e와 흐름량 q를 규정하는 분야 타입을 포트 순서로 반환한다.
"""
function composite_port_domains end

"""
    composite_parts(composite)

합성 부품의 하위 부품 목록을 `(suffix, component, ports)` 튜플의 벡터로 반환한다. 순서가 회로망에
더하는 순서이고 회로망 출력의 순서다. `ports`의 원소는 바깥 포트 번호 (`Int`) 또는 안쪽 마디 이름 (`String`)이다.
"""
function composite_parts end

# 하위 부품의 포트 목록 ports를 회로망 마디 이름으로 바꾼다.
# 정수는 바깥 포트 번호라서 nodes의 이름을 쓰고, 문자열은 안쪽 마디라서 "$name/$inner"를 쓴다.
function composite_part_nodes(name, nodes, ports)
    part_nodes = String[]
    for port in ports
        if port isa Integer
            push!(part_nodes, String(nodes[port]))
        else
            push!(part_nodes, "$name/$port")
        end
    end
    return part_nodes
end

# 마디 node가 포트의 분야 domain과 맞는지 확인하고, 새 마디면 그 분야를 new_domains에 적는다.
# owner는 오류 문장에 쓰는 부품 이름이다. "ground"는 분야를 검사하지 않는다 (기존 `add_component!`와 같다).
# 기존 마디의 분야, 이 검사에서 먼저 정한 분야, 포트의 분야가 모두 같아야 한다.
function check_composite_node_domain!(network::PhysicalNetwork, new_domains, owner, port, node, domain)
    if node == "ground"
        return nothing
    end
    number = get(network.nodes, node, 0)
    if number == 0
        known_domain = get(new_domains, node, domain)
    else
        known_domain = network.node_domains[number]
    end
    if domain != known_domain
        throw(ArgumentError("$owner port $port is $domain, node $node is $known_domain"))
    end
    new_domains[node] = domain
    return nothing
end

# 회로망을 바꾸기 전에 합성 부품을 모두 검사한다. 오류가 나면 회로망은 그대로다.
# 순서: 바깥 마디 수, 하위 이름 중복, 안쪽 마디 중복, 마디 분야.
function validate_composite_component(network::PhysicalNetwork, name, composite, parts, nodes)
    outer_domains = composite_port_domains(composite)
    if length(nodes) != length(outer_domains)
        throw(ArgumentError("$name ($(typeof(composite))) needs $(length(outer_domains)) nodes, got $(length(nodes))"))
    end

    # 하위 부품 이름 "$name/$suffix"는 회로망과 서로 겹치면 안 된다.
    part_names = Set{String}()
    for (suffix, _, _) in parts
        part_name = "$name/$suffix"
        if part_name in network.name_set || part_name in part_names
            throw(ArgumentError("duplicate component name: $part_name"))
        end
        push!(part_names, part_name)
    end

    # 안쪽 마디 "$name/$inner"는 회로망 마디나 바깥 마디와 겹치면 안 된다.
    for (_, _, ports) in parts
        for port in ports
            if port isa Integer
                continue
            end
            inner_node = "$name/$port"
            if haskey(network.nodes, inner_node) || inner_node in nodes
                throw(ArgumentError("internal node $inner_node already exists"))
            end
        end
    end

    # 마디마다 분야가 하나여야 한다. 바깥 포트는 합성 부품이 정한 분야와도 맞아야 한다.
    new_domains = Dict{String, Type{<:Domain}}()
    for (port, node) in enumerate(nodes)
        check_composite_node_domain!(network, new_domains, name, port, node, outer_domains[port])
    end
    for (suffix, component, ports) in parts
        part_name = "$name/$suffix"
        part_domains = port_domains(component)
        if length(ports) != length(part_domains)
            throw(ArgumentError("$part_name ($(typeof(component))) needs $(length(part_domains)) nodes, got $(length(ports))"))
        end
        part_nodes = composite_part_nodes(name, nodes, ports)
        for (port, node) in enumerate(part_nodes)
            check_composite_node_domain!(network, new_domains, part_name, port, node, part_domains[port])
        end
    end
    return nothing
end

"""
    add_component!(network::PhysicalNetwork, name, composite::CompositeComponent, nodes...)

합성 부품을 회로망에 하위 부품으로 펼쳐서 더한다. 합성 부품은 자기 식이 없고, 하위 부품 각각이
기존 `add_component!`로 들어간다. 하위 부품 이름은 `"name/suffix"`이고 안쪽 마디 이름은 `"name/inner"`다.
하위 부품은 `composite_parts` 순서로 더한다. 그래서 회로망 출력도 그 순서다.
바깥 포트 번호는 `nodes`의 같은 번호 이름으로, 안쪽 마디 이름은 `"name/inner"`로 바뀐다.

회로망을 바꾸기 전에 아래를 모두 검사한다. 오류가 나면 회로망의 부품, 마디, 이름이 그대로다.
- `nodes` 수가 `composite_port_domains`의 길이와 같아야 한다.
- 하위 부품 이름 `"name/suffix"`가 이미 있으면 안 된다.
- 안쪽 마디 `"name/inner"`가 회로망 마디나 `nodes`에 이미 있으면 안 된다.
- 마디마다 분야가 같아야 한다: 기존 마디의 분야, 먼저 정한 분야, 하위 부품 포트의 분야,
  바깥 포트에서는 `composite_port_domains`의 분야. 이름이 `ground`인 마디는 분야를 검사하지 않는다.

더한 하위 부품 번호의 벡터를 반환한다. 예로 Synchronizer를 마디 h, r, s에 `sync`라는 이름으로 더하면
하위 부품 `sync/dog`, `sync/cone`, `sync/detent`와 안쪽 마디 `sync/sc`가 생긴다.

    network = PhysicalNetwork()
    indices = add_component!(network, "sync", Synchronizer(), "h", "r", "s")
"""
function add_component!(network::PhysicalNetwork, name::AbstractString, composite::CompositeComponent,
        nodes::AbstractString...)
    parts = composite_parts(composite)
    validate_composite_component(network, name, composite, parts, nodes)
    indices = Int[]
    for (suffix, component, ports) in parts
        part_nodes = composite_part_nodes(name, nodes, ports)
        index = add_component!(network, "$name/$suffix", component, part_nodes...)
        push!(indices, index)
    end
    return indices
end
