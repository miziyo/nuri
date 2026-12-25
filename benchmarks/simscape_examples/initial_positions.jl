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

# 길이를 신호로 받는 액추에이터 => 시작 길이의 Nuri 키
const ACTUATOR_LENGTH_KEYS = Dict("length_actuator_pb" => "length", "relative_angle_actuator_ab" => "theta_rel")

# Simscape는 길이 신호를 식으로 미분하고 Nuri는 2차 필터로 미분한다. 필터의 늦음이 비교 한계보다 작도록 짧게 둔다.
const ACTUATOR_FILTER_TIME_CONSTANT_S = 1e-8

# 신호 마디의 시작 순간 값 (SI). 시작값이 매개변수로 정해지는 블록만 안다. 모르면 nothing이다.
function initial_signal(builder, node)
    if !haskey(builder.drivers, node)
        return nothing
    end
    block = builder.netlist.blocks[first(builder.drivers[node])]
    key = get(Dict("PS Constant" => "constant", "PS Transfer Function" => "y0", "PS Step" => "initial_value"),
        title(block), nothing)
    leads = contains(get(block.parameters, "transfer_function_type", ""), "leadlag")
    external = contains(get(block.parameters, "initial_condition_spec", ""), "External")
    return key === nothing || leads || external ? nothing : physical_parameter(builder, block, key)
end

"""
    set_initial_lengths!(builder, groups, placed)

마디 위치를 정하고 PB·AB 부품의 시작 길이와 스프링의 자연 길이를 적는다. 길이 액추에이터는 시작 순간의 입력 신호가 길이다.
캠이 있거나 액추에이터의 시작 신호를 모르는 모델은 그대로 둔다.
"""
function set_initial_lengths!(builder, groups, placed)
    netlist = builder.netlist
    if any(component -> component.params["type"] in ("cam_and_follower_ab_pb", "slider_crank_ab_pb"), placed)
        return nothing
    end
    actuators = filter(component -> haskey(ACTUATOR_LENGTH_KEYS, component.params["type"]), placed)
    starts = Dict(component.path => initial_signal(builder, last(only(component.inputs))) for component in actuators)
    if any(isnothing, values(starts))
        return nothing
    end
    for component in actuators
        component.params[ACTUATOR_LENGTH_KEYS[component.params["type"]]] = starts[component.path]
        component.params["filter_time_constant"] = ACTUATOR_FILTER_TIME_CONSTANT_S
    end
    links = Tuple{Int, String, String, Float64, String}[]
    for component in placed
        type = component.params["type"]
        if haskey(starts, component.path)
            first_node, second_node = [group_root(groups, node) for node in component.nodes[1:2]]
            push!(links, (0, first_node, second_node, starts[component.path], component.path))
            continue
        elseif !haskey(LENGTH_TARGETS, type) && type ∉ RIGID_LENGTHS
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

"""
    set_initial_speeds!(builder, groups, placed)

바퀴 (`wheel_and_axle_ab_pb`)에 이은 질량과 관성의 시작 속도를 v = o R ω로 맞춘다.
한쪽 몸체의 속도 목표만 우선순위가 높으면 다른 쪽을 그 속도에서 구한다. 둘 다 높거나 낮으면 그대로 둔다.
"""
function set_initial_speeds!(builder, groups, placed)
    netlist = builder.netlist
    roots(component) = [group_root(groups, node) for node in component.nodes]
    bodies(type, node) = filter(component -> component.params["type"] == type && first(roots(component)) == node, placed)
    for wheel in filter(component -> component.params["type"] == "wheel_and_axle_ab_pb", placed)
        axle, follower, rim = roots(wheel)
        inertias = [bodies("inertia_ab", axle); axle == follower ? [] : bodies("inertia_ab", follower)]
        masses = bodies("mass_pb", rim)
        radius_m = wheel.params["R"] * (get(wheel.params, "or", "positive") == "negative" ? -1 : 1)
        fixes_speed(name) = component -> is_active(initial_target(netlist, netlist.blocks[component.path], name)) &&
            is_high_priority(netlist, netlist.blocks[component.path], name)
        driving_mass = findfirst(fixes_speed("v"), masses)
        driving_inertia = findfirst(fixes_speed("w"), inertias)
        if driving_mass !== nothing && driving_inertia === nothing
            foreach(body -> body.params["w"] = masses[driving_mass].params["v"] / radius_m, inertias)
        elseif driving_mass === nothing && driving_inertia !== nothing
            foreach(body -> body.params["v"] = inertias[driving_inertia].params["w"] * radius_m, masses)
        end
    end
    return nothing
end
