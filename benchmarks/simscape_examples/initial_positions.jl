# 위치 기준 (PB)과 각도 기준 (AB) 부품의 시작 길이를 정한다.
#
# Simscape는 켜진 초기 목표를 우선순위 차례로 맞추고, 나머지 길이는 스스로 정한다. Nuri는 부품에 적은 길이가 서로
# 맞아야 한다. 여기서 정해진 길이와 높은 우선순위부터 마디 위치를 정하고, 그 위치로 모든 부품의 길이를 다시 적는다.

# 부품 => (Nuri 케이스 키, Simscape 매개변수)
const LENGTH_TARGETS = Dict(
    "translational_spring_pb" => ("length", "length"), "translational_damper_pb" => ("length", "length"),
    "translational_spacer_pb" => ("length", "length"), "initial_length_pb" => ("length", "length"),
    "translational_hard_stop_pb" => ("length", "gap_length"),
    "rotational_spring_ab" => ("theta_rel", "theta_rel"), "rotational_damper_ab" => ("theta_rel", "theta_rel"),
    "rotational_spacer_ab" => ("theta_rel", "theta_rel"), "initial_relative_angle_ab" => ("theta_rel", "theta_rel"),
    "rotational_hard_stop_ab" => ("theta_rel", "gap_angle"),
)
const RIGID_LENGTHS = ("mass_with_length_pb", "mass_with_length_friction_pb", "inertia_ab", "inertia_with_friction_ab",
    "force_sensor_pb", "torque_sensor_ab", "wheel_and_axle_ab_pb")

# 스프링 => (강성, 힘, 변형, 자연 길이의 Simscape 매개변수, 자연 길이의 Nuri 키)
const SPRING_KEYS = Dict(
    "translational_spring_pb" => ("stiffness", "f", "deformation", "rest_length", "rest_length"),
    "rotational_spring_ab" => ("stiffness", "t", "deformation", "theta_rel_unloaded", "theta_rel_unloaded"),
)

struct Target
    value::Float64
    rank::Int       # 작을수록 먼저 맞춘다: 1 High, 2 Low, 3 None, 4 꺼짐 (추정값)
end

function initial_target(netlist, block, key)
    if !haskey(block.parameters, key)
        return nothing
    end
    found = physical_value(netlist, block, block.parameters[key])
    if !isa(found.value, Real)
        return nothing
    elseif found.target == :off
        return Target(found.value, 4)
    end
    return Target(found.value, get(Dict("High" => 1, "Low" => 2), found.priority, 3))
end

# 꺼진 자연 길이도 우선순위가 High이면 (병진 스프링의 기본값) 켜진 목표가 없을 때 그 추정값으로 남는다.
is_high_priority(netlist, block, key) = physical_value(netlist, block, block.parameters[key]).priority == "High"

is_active(target) = target !== nothing && target.rank < 4

# 켜진 변형이나 힘 목표가 뜻하는 변형. 없으면 nothing이다. PB와 AB에서 힘은 −k × 변형이다.
function spring_deformation(netlist, block, type)
    stiffness, force, deformation = SPRING_KEYS[type]
    target = initial_target(netlist, block, deformation)
    if is_active(target)
        return target
    end
    target = initial_target(netlist, block, force)
    if is_active(target)
        k = physical_value(netlist, block, block.parameters[stiffness]).value
        return Target(-target.value / k, target.rank)
    end
    return nothing
end

function length_target(netlist, block, type)
    target = initial_target(netlist, block, LENGTH_TARGETS[type][2])
    if haskey(SPRING_KEYS, type) && !is_active(target)
        deformation = spring_deformation(netlist, block, type)
        rest = initial_target(netlist, block, SPRING_KEYS[type][4])
        if deformation !== nothing && is_active(rest)
            return Target(rest.value + deformation.value, max(rest.rank, deformation.rank))
        elseif deformation === nothing && (is_active(rest) || is_high_priority(netlist, block, SPRING_KEYS[type][4]))
            return Target(rest.value, 3)
        end
    end
    return something(target, Target(0.0, 4))
end

"""
    set_initial_lengths!(builder, groups, placed)

마디 위치를 정하고 PB·AB 부품의 시작 길이와 스프링의 자연 길이를 적는다. 캠과 길이 액추에이터는 위치를 따로 정하므로
그것이 있는 모델은 그대로 둔다.
"""
function set_initial_lengths!(builder, groups, placed)
    netlist = builder.netlist
    if any(component -> component.params["type"] in ("cam_and_follower_ab_pb", "length_actuator_pb",
            "relative_angle_actuator_ab", "slider_crank_ab_pb"), placed)
        return nothing
    end
    links = Tuple{Int, String, String, Float64, String}[]
    for component in placed
        type = component.params["type"]
        if !haskey(LENGTH_TARGETS, type) && type ∉ RIGID_LENGTHS
            continue
        end
        first_node, second_node = [group_root(groups, node) for node in component.nodes[1:2]]
        target = type in RIGID_LENGTHS ? Target(get(component.params, "length", 0.0), 0) :
            length_target(netlist, netlist.blocks[component.path], type)
        if target.rank == 4
            continue    # 꺼진 목표는 추정값이다. Simscape는 마디 위치 0에서 시작한다.
        end
        push!(links, (target.rank, first_node, second_node, target.value, component.path))
    end
    positions = solve_positions(sort!(links; by=first))
    for component in placed
        type = component.params["type"]
        if haskey(LENGTH_TARGETS, type)
            first_node, second_node = [group_root(groups, node) for node in component.nodes[1:2]]
            distance = get(positions, second_node, 0.0) - get(positions, first_node, 0.0)
            component.params[LENGTH_TARGETS[type][1]] = distance
            if haskey(SPRING_KEYS, type)
                set_rest_length!(netlist, component, type, distance)
            end
        end
    end
    return nothing
end

function set_rest_length!(netlist, component, type, distance)
    block = netlist.blocks[component.path]
    rest_name, key = SPRING_KEYS[type][4:5]
    rest = initial_target(netlist, block, rest_name)
    if is_active(rest)
        component.params[key] = rest.value
    else
        deformation = spring_deformation(netlist, block, type)
        if deformation !== nothing
            component.params[key] = distance - deformation.value
        else
            component.params[key] = distance
        end
    end
    return nothing
end

# 우선순위 차례의 길이 연결로 마디 위치를 정한다. 이미 이어진 두 마디의 연결은 버린다. ground는 0이다.
function solve_positions(links)
    clusters = Dict{String, Set{String}}()
    positions = Dict{String, Float64}("ground" => 0.0)
    clusters["ground"] = Set(["ground"])
    for (_, first_node, second_node, distance, _) in links
        for node in (first_node, second_node)
            get!(positions, node, 0.0)
            get!(() -> Set([node]), clusters, node)
        end
        kept, moved = clusters[first_node], clusters[second_node]
        if kept === moved
            continue
        end
        shift = positions[first_node] + distance - positions[second_node]
        if "ground" in moved
            kept, moved, shift = moved, kept, -shift
        end
        for node in moved
            positions[node] += shift
            clusters[node] = kept
        end
        union!(kept, moved)
    end
    return positions
end
