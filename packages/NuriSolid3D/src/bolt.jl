# 볼트 조임: 볼트를 축에 수직인 면에서 자르고, 한쪽 (조인 쪽)을 축을 따라 δ만큼 당긴다.
#
# 조인 쪽의 진짜 변위는 u = v − δ a (a는 축 방향)이다. 풀이는 볼트의 탄성 변위 v를 구한다. v는 자른 면에서 끊기지 않으므로
# 볼트의 요소와 강성은 그대로이고, 조인 쪽이 다른 부품이나 고정 면과 만나는 자리에만 δ가 들어간다.

# 볼트를 잡는 접촉: 법선과 축이 이루는 각의 코사인이 이보다 크면 축 방향으로 버티는 것으로 본다 (붙임은 언제나 버틴다).
const BEARING_COSINE = 0.5
# 축을 찾을 때, 축에 수직인 두 방향의 법선 넓이가 전체의 이 비율 안에서 같아야 한다.
const AXIS_SYMMETRY_TOLERANCE = 0.05
# 쌍마다 찾은 축이 이 비율 이상 같은 방향이어야 한다 (넓이로 무게를 준다).
const AXIS_AGREEMENT = 0.8
# 축의 이보다 작은 성분은 반올림 오차로 보고 0으로 둔다.
const AXIS_ROUNDOFF = 1e-6

"""
    bolt_section(parts, pairs, part; force_n, axis=nothing, section_point=nothing) -> BoltSection

부품 번호 `part`인 볼트의 축과 자를 자리를 찾는다.

- `axis`가 없으면 볼트가 닿은 면의 법선에서 찾는다. 머리 밑면, 너트 쪽 면, 나사 원통은 모두 축을 중심으로 고르게 놓여 있다.
- `section_point`가 없으면 볼트를 축 방향으로 잡는 자리 (머리 밑면, 붙인 나사, 고정 면) 사이에서 가장 긴 빈 구간의 가운데를 자른다.
"""
function bolt_section(parts::Vector{SolidPart}, pairs::Vector{ContactPair}, part::Integer; force_n::Real, axis=nothing, section_point=nothing)
    name = parts[part].name
    if !isfinite(force_n) || force_n <= 0
        throw(ArgumentError("bolt $(repr(name)): the tightening force must be positive, got $(force_n)"))
    end
    direction = axis === nothing ? bolt_axis(name, pairs, part) : unit_axis(name, axis)
    held_m = held_positions(parts[part].problem, pairs, part, direction)
    if section_point !== nothing
        position_m = dot3(point3(section_point), direction)
        is_between = !isempty(held_m) && minimum(held_m) < position_m < maximum(held_m)
        if !is_between
            throw(ArgumentError("bolt $(repr(name)): the section must lie between the two places that hold the bolt along its axis"))
        end
    else
        position_m = widest_gap_middle(name, held_m)
    end
    section = BoltSection(part, direction, position_m, force_n)
    check_section(name, parts[part].problem, section)
    return section
end

function unit_axis(name, axis)
    direction = point3(axis)
    length_of_axis = norm3(direction)
    if !isfinite(length_of_axis) || length_of_axis <= 0
        throw(ArgumentError("bolt $(repr(name)): axis must be a nonzero vector, got $(axis)"))
    end
    return scale3(direction, 1 / length_of_axis)
end

# 부품 쌍마다 닿은 면의 ∫ n nᵀ dA를 본다. 축을 중심으로 고르면 고윳값 두 개가 같고, 나머지 하나의 방향이 축이다.
# 쌍을 섞어서 더하면 안 된다. 머리 밑면과 나사 원통의 넓이가 비슷하면 세 고윳값이 모두 같아져서 축이 사라진다.
# 구멍 벽처럼 틈이 있는 면은 빼고 센다. 닿은 면이 하나도 없으면 마주 보는 면을 모두 센다.
function bolt_axis(name, pairs, part)
    touching, facing = Matrix{Float64}[], Matrix{Float64}[]
    for pair in pairs
        if part ∉ (pair.part_a, pair.part_b)
            continue
        end
        push!(touching, zeros(3, 3))
        push!(facing, zeros(3, 3))
        for patch in pair.patches, (normal, weight_m2, gap_m) in zip(patch.normals, patch.weights_m2, patch.gaps_m)
            n = collect(normal)
            spread = weight_m2 .* n .* transpose(n)
            facing[end] .+= spread
            if gap_m <= 0 || pair.kind == :bonded
                touching[end] .+= spread
            end
        end
    end
    spreads = any(spread -> tr(spread) > 0, touching) ? touching : facing
    found = filter(!isnothing, clear_axis.(spreads))
    # 쌍 하나로 알 수 없으면 (육각 머리의 옆면 등) 모두 더해서 본다.
    if isempty(found)
        found = filter(!isnothing, [clear_axis(sum(spreads; init=zeros(3, 3)))])
    end
    votes = eigen(Symmetric(sum(strength .* axis .* transpose(axis) for (axis, strength) in found; init=zeros(3, 3))))
    if isempty(found) || votes.values[3] < AXIS_AGREEMENT * sum(votes.values)
        throw(ArgumentError("bolt $(repr(name)): cannot tell the axis from its contacts; give `axis`"))
    end
    vector = votes.vectors[:, 3]
    vector[abs.(vector) .< AXIS_ROUNDOFF] .= 0.0
    # 방향은 가장 큰 성분이 양수인 쪽으로 정한다.
    return unit_axis(name, Tuple(vector .* sign(vector[argmax(abs.(vector))])))
end

# ∫ n nᵀ dA의 고윳값 가운데 둘만 같으면 (나머지 하나의 방향, 다른 정도), 아니면 `nothing`.
function clear_axis(spread)
    values, vectors = eigen(Symmetric(spread))
    limit = AXIS_SYMMETRY_TOLERANCE * sum(values)
    # 고윳값은 작은 것부터 온다.
    low_gap, high_gap = values[2] - values[1], values[3] - values[2]
    if max(low_gap, high_gap) <= limit || min(low_gap, high_gap) > limit
        return nothing
    end
    return vectors[:, high_gap > low_gap ? 3 : 1], max(low_gap, high_gap)
end

# 고정 면이 축 방향으로 잡는 힘: 볼트 전체를 축 방향으로 1만큼 옮길 때의 절점 힘.
axial_support_force(problem::SolidProblem, axis) = problem.penalty_stiffness * repeat(collect(axis), problem.mesh.node_count)

# 볼트를 축 방향으로 잡는 자리들의 축 좌표 (m).
function held_positions(problem::SolidProblem, pairs, part, axis)
    positions_m = Float64[]
    for pair in pairs
        if part ∉ (pair.part_a, pair.part_b)
            continue
        end
        for patch in pair.patches, (x, normal) in zip(patch.points, patch.normals)
            if pair.kind == :bonded || abs(dot3(normal, axis)) > BEARING_COSINE
                push!(positions_m, dot3(x, axis))
            end
        end
    end
    support_force = axial_support_force(problem, axis)
    coordinates = node_coordinates(problem.mesh)
    for node in 1:problem.mesh.node_count
        if any(!=(0), view(support_force, (3 * node - 2):(3 * node)))
            push!(positions_m, dot3((coordinates[node, 1], coordinates[node, 2], coordinates[node, 3]), axis))
        end
    end
    return positions_m
end

function widest_gap_middle(name, held_m)
    sorted_m = sort(held_m)
    gaps_m = diff(sorted_m)
    if isempty(gaps_m) || maximum(gaps_m) <= 0
        throw(ArgumentError("bolt $(repr(name)): it must be held at two places along its axis (head and nut or thread)"))
    end
    k = argmax(gaps_m)
    return (sorted_m[k] + sorted_m[k + 1]) / 2
end

# 고정 면이 있는 요소를 자르면 δ가 고정 면의 변위에 섞인다.
function check_section(name, problem::SolidProblem, section::BoltSection)
    mesh = problem.mesh
    support_force = axial_support_force(problem, section.axis)
    coordinates = node_coordinates(mesh)
    for (element, dofs) in zip(mesh.active_elements, problem.element_dofs)
        if all(==(0), view(support_force, dofs))
            continue
        end
        sides = [is_pulled_side(section, (coordinates[node, 1], coordinates[node, 2], coordinates[node, 3])) for node in element_nodes(mesh, element)]
        if !allequal(sides)
            throw(ArgumentError("bolt $(repr(name)): the section passes through a fixed support"))
        end
    end
end

# 조인 쪽 절점만 축 방향으로 1만큼 옮긴 변위.
function pulled_side_motion(problem::SolidProblem, section::BoltSection)
    coordinates = node_coordinates(problem.mesh)
    motion = zeros(dof_count(problem))
    for node in 1:problem.mesh.node_count
        if is_pulled_side(section, (coordinates[node, 1], coordinates[node, 2], coordinates[node, 3]))
            motion[(3 * node - 2):(3 * node)] .= section.axis
        end
    end
    return motion
end

# 볼트의 고정 면이 만드는 선형 항 (`ContactSystem`의 G와 C). 고정의 에너지 ½ (v − δ m)ᵀ K_pen (v − δ m)에서 나온다.
function bolt_terms(parts, numberings, maps, bolts::Vector{BoltSection})
    size_u = 3 * sum(numbering -> numbering.node_count, numberings)
    couplings = zeros(size_u, length(bolts))
    stiffness = zeros(length(bolts), length(bolts))
    for (bolt, section) in enumerate(bolts)
        problem = parts[section.part].problem
        motion = pulled_side_motion(problem, section)
        pull = problem.penalty_stiffness * motion
        free_map = maps[section.part]
        couplings[dof_range(numberings[section.part]), bolt] = free_map === nothing ? -pull : -(transpose(free_map) * pull)
        stiffness[bolt, bolt] = dot(motion, pull)
    end
    return couplings, stiffness
end

# 조인 쪽에 주는 하중의 축 방향 합 (N).
pulled_side_load(problem::SolidProblem, section::BoltSection) =
    dot(pulled_side_motion(problem, section), problem.external_force .+ problem.penalty_force)
