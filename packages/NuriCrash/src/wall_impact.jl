# 부품 하나나 여러 개가 벽에 부딪히거나 서로 부딪히는 문제다. 각관과 STEP 부품이 같은 형을 쓴다.

"""
    CrashPart(name, mesh, material, speed_m_s, element_size_m)

부품 하나다. 처음에 −z 방향으로 `speed_m_s`로 움직인다. 운동 에너지는 ρ V v² / 2다.
"""
struct CrashPart
    name::String
    mesh::CrashMesh
    material::PowerLawPlastic
    speed_m_s::Float64
    element_size_m::Float64
end

"""
    PartTie(main, secondary, nodes, main_nodes, search_distance_m)

붙은 두 부품이다. `secondary` 부품의 절점 `nodes` (문제 전체의 번호)는 `main` 부품의 면에 붙어 함께 움직인다: u_s = Σ N_i u_i.
`main_nodes`는 `main` 부품에서 맞닿은 절점이다. 붙은 자리에서는 접촉 힘을 계산하지 않는다.
`search_distance_m`은 붙일 면을 찾는 거리다.
"""
struct PartTie
    main::Int
    secondary::Int
    nodes::Vector{Int}
    main_nodes::Vector{Int}
    search_distance_m::Float64
end

"""
    WallImpact

부품이 −z 방향으로 날아가 강체 벽 (z = 0)이나 다른 부품에 부딪힌다. 처음 운동 에너지는 E₀ = Σ m v² / 2다.
`box_tube_impact`, `part_impact`, `assembly_impact`로 만든다.

- `parts`: `CrashPart` 목록. 절점은 부품 순서대로 이어서 번호를 매긴다 (`node_offsets`).
- `ties`: 붙은 부품 쌍 (`PartTie`). 붙지 않은 부품은 서로 밀고 미끄러진다.
- `has_wall`: 벽이 있는지. 벽이 있으면 가장 낮은 절점이 z = 0에 있다.
- `mass_kg`, `mass_nodes`: 단 질량 M과 그것을 단 절점. 이 절점은 강체로 묶이고 z 방향으로만 움직인다. 없으면 0과 빈 목록이다.
- `friction`: 벽과 부품 사이, 부품끼리의 마찰 계수.
- `end_time_s`, `continue_until_stopped`: 첫 구간을 끝낼 시각. 참이면 멈출 때까지 같은 길이의 구간을 이어 푼다 (벽이 있을 때만).
- `frame_count`: 첫 구간에서 저장할 장면 수.
- `length_m`: 충돌 방향의 전체 길이.
- `theory_force_N`: 이론식의 평균 힘 (각관만). 없으면 `nothing`.
"""
struct WallImpact
    parts::Vector{CrashPart}
    ties::Vector{PartTie}
    has_wall::Bool
    mass_kg::Float64
    mass_nodes::Vector{Int}
    friction::Float64
    end_time_s::Float64
    continue_until_stopped::Bool
    frame_count::Int
    length_m::Float64
    theory_force_N::Union{Nothing, Float64}
end

function check_positive(; values...)
    for (name, value) in values
        if !isfinite(value) || value <= 0
            throw(ArgumentError("$(name) must be positive and finite, got $(value)"))
        end
    end
end

function check_impact_options(friction, frame_count)
    if friction < 0
        throw(ArgumentError("friction must not be negative"))
    end
    if frame_count < 1
        throw(ArgumentError("frame_count must be at least 1"))
    end
end

"""
    box_tube_impact(; width_m, height_m, length_m, thickness_m, material, mass_kg, speed_m_s, element_size_m, end_time_s, ...) -> WallImpact

뒤 끝에 질량을 단 각관이 축 방향으로 벽에 부딪히는 문제다. E₀ = (M + ρ t A) v² / 2.

# 인자
- `width_m`, `height_m`, `length_m`, `thickness_m`: x 폭, y 폭 (판 가운데 면 기준), 길이, 판 두께.
- `friction` (기본 0.2), `frame_count` (기본 30), `continue_until_stopped` (기본 거짓).
- `imperfection_m`: 앞 끝에 넣는 처음 휨 (기본 두께의 0.2배). 접히는 자리를 정한다.
"""
function box_tube_impact(; width_m, height_m, length_m, thickness_m, material, mass_kg, speed_m_s, element_size_m,
                         end_time_s, friction=0.2, imperfection_m=0.2 * thickness_m, frame_count=30,
                         continue_until_stopped=false)
    check_positive(width=width_m, height=height_m, length=length_m, thickness=thickness_m, mass=mass_kg,
                   speed=speed_m_s, element_size=element_size_m, end_time=end_time_s)
    check_impact_options(friction, frame_count)
    if thickness_m > min(width_m, height_m) / 5
        throw(ArgumentError("thickness must be at most 1/5 of the smaller width; thicker walls need solid elements"))
    end
    if element_size_m > min(width_m, height_m) / 3
        throw(ArgumentError("element_size must be at most 1/3 of the smaller width; coarser walls cannot fold"))
    end
    if imperfection_m < 0
        throw(ArgumentError("imperfection must not be negative"))
    end
    # 휨은 접힘 하나의 길이 안에 넣는다. 짧은 관에서는 관 길이를 넘지 않게 한다.
    mean_width_m = (width_m + height_m) / 2
    fold_length_m = min(box_tube_fold_length(mean_width_m, thickness_m), length_m)
    mesh = box_tube_mesh(width_m, height_m, length_m, element_size_m, thickness_m;
                         imperfection_m=imperfection_m, fold_length_m=fold_length_m)
    rear_nodes = findall(z -> z > length_m * (1 - 1e-9), mesh.nodes_m[3, :])
    theory_force_N = box_tube_mean_crush_force(mean_flow_stress(material), mean_width_m, thickness_m)
    tube = CrashPart("tube", mesh, material, speed_m_s, element_size_m)
    return WallImpact([tube], PartTie[], true, mass_kg, rear_nodes, friction, end_time_s, continue_until_stopped,
                      frame_count, length_m, theory_force_N)
end

"""
    part_impact(mesh, material; direction, speed_m_s, element_size_m, end_time_s, imperfection_m=0, fold_length_m=0, ...) -> WallImpact

부품 하나가 `direction`으로 날아가 그 방향에 수직인 벽에 부딪히는 문제다. E₀ = (M + ρ V) v² / 2.
나머지 인자는 `assembly_impact`와 같다.
"""
function part_impact(mesh::CrashMesh, material::PowerLawPlastic; speed_m_s, element_size_m, imperfection_m=0.0,
                     fold_length_m=0.0, options...)
    part = CrashPart("part", mesh, material, speed_m_s, element_size_m)
    return assembly_impact([part]; imperfections=[(imperfection_m, fold_length_m)], options...)
end

"""
    assembly_impact(parts; direction, end_time_s, bonded_pairs=[], has_wall=true, ...) -> WallImpact

부품들이 `direction`으로 날아가 그 방향에 수직인 벽이나 서로에게 부딪히는 문제다. E₀ = M v² / 2 + Σ ρ V v² / 2.
`direction`이 −z가 되도록 격자를 돌리고, 가장 앞의 절점이 z = 0에 오게 옮긴다.

# 인자
- `bonded_pairs`: 붙은 부품 번호 쌍의 목록. 맞닿은 절점을 찾지 못하면 `ArgumentError`.
- `mass_kg`, `mass_nodes`: 단 질량과 절점 (문제 전체의 번호).
- `imperfections`: 부품마다 (처음 휨, 휘는 길이) (m). 셸의 z < 휘는 길이인 곳에만 넣는다 (`front_imperfection`).
- `friction` (기본 0.2), `frame_count` (기본 30), `continue_until_stopped` (기본 거짓).
"""
function assembly_impact(parts::Vector{CrashPart}; direction, end_time_s, bonded_pairs=Tuple{Int, Int}[], has_wall=true,
                         mass_kg=0.0, mass_nodes=Int[], imperfections=fill((0.0, 0.0), length(parts)), friction=0.2,
                         frame_count=30, continue_until_stopped=false)
    check_positive(end_time=end_time_s)
    check_impact_options(friction, frame_count)
    if isempty(parts) || length(parts) > PART_LIMIT
        throw(ArgumentError("a crash problem needs 1 to $(PART_LIMIT) parts, got $(length(parts))"))
    end
    for part in parts
        check_positive(element_size=part.element_size_m)
        if !isfinite(part.speed_m_s)
            throw(ArgumentError("the speed of part $(repr(part.name)) must be finite"))
        end
    end
    if all(part -> part.speed_m_s == 0, parts)
        throw(ArgumentError("at least one part must move"))
    end
    if !has_wall && continue_until_stopped
        throw(ArgumentError("without a wall the parts do not stop; give the end time"))
    end
    if mass_kg < 0
        throw(ArgumentError("mass must not be negative"))
    end
    if (mass_kg > 0) != !isempty(mass_nodes)
        throw(ArgumentError("a mass needs the nodes that carry it, and the nodes need a mass"))
    end

    for (a, b) in bonded_pairs
        if parts[a].speed_m_s != parts[b].speed_m_s
            throw(ArgumentError("bonded parts $(repr(parts[a].name)) and $(repr(parts[b].name)) must have the same speed"))
        end
    end

    rotation = wall_frame_rotation(direction)
    turned = [rotation * part.mesh.nodes_m for part in parts]
    lowest_m = minimum(nodes_m -> minimum(nodes_m[3, :]), turned)
    moved = CrashPart[]
    for (part, nodes_m, (imperfection_m, fold_length_m)) in zip(parts, turned, imperfections)
        if imperfection_m < 0 || (imperfection_m > 0 && fold_length_m <= 0)
            throw(ArgumentError("imperfection must not be negative, and it needs a positive fold_length_m"))
        end
        nodes_m[3, :] .-= lowest_m
        mesh = front_imperfection(with_nodes(part.mesh, nodes_m), imperfection_m, fold_length_m)
        push!(moved, CrashPart(part.name, mesh, part.material, part.speed_m_s, part.element_size_m))
    end
    offsets = node_offsets(moved)
    ties = [find_tie(moved, offsets, a, b, mass_nodes) for (a, b) in bonded_pairs]
    length_m = maximum(part -> maximum(part.mesh.nodes_m[3, :]), moved)
    return WallImpact(moved, ties, has_wall, mass_kg, collect(Int, mass_nodes), friction, end_time_s,
                      continue_until_stopped, frame_count, length_m, nothing)
end

# 입력 파일의 번호 규칙이 허용하는 부품 수
const PART_LIMIT = 99

"""
    wall_frame_rotation(direction) -> 3 × 3 행렬

충돌 방향을 −z로 돌리는 회전 R이다: R d / |d| = (0, 0, −1), RᵀR = I, det R = 1. d = (0, 0, −1)이면 R = I다.
"""
function wall_frame_rotation(direction)
    length_of_direction = sqrt(sum(abs2, direction))
    if length(direction) != 3 || !isfinite(length_of_direction) || length_of_direction == 0
        throw(ArgumentError("direction must be a nonzero vector of 3 numbers, got $(direction)"))
    end
    up = -collect(Float64, direction) ./ length_of_direction
    # up과 가장 덜 나란한 좌표축에서 up 성분을 빼서 첫 축을 만든다.
    axis = zeros(3)
    axis[argmin(abs.(up))] = 1.0
    first_axis = axis - sum(axis .* up) .* up
    first_axis ./= sqrt(sum(abs2, first_axis))
    second_axis = cross_product(up, first_axis)
    return permutedims(hcat(first_axis, second_axis, up))
end

# 부품마다, 앞 부품들의 절점 수의 합. 부품 k의 절점 n은 문제 전체에서 offsets[k] + n이다.
node_offsets(parts::Vector{CrashPart}) = cumsum([0; [node_count(part.mesh) for part in parts]])[1:end-1]

total_node_count(problem::WallImpact) = sum(part -> node_count(part.mesh), problem.parts)
total_element_count(problem::WallImpact) = sum(part -> element_count(part.mesh), problem.parts)

part_mass(part::CrashPart) = part.material.density_kg_m3 * material_volume(part.mesh)

# 단 질량이 움직이는 속도: 질량을 단 절점이 있는 부품의 속도
function attached_mass_speed(problem::WallImpact)
    if isempty(problem.mass_nodes)
        return 0.0
    end
    owner = searchsortedlast(node_offsets(problem.parts), first(problem.mass_nodes) - 1)
    return problem.parts[owner].speed_m_s
end

# 가장 빠른 부품의 속도 (m/s). 멈췄는지 볼 때 기준으로 쓴다.
impact_speed(problem::WallImpact) = maximum(part -> abs(part.speed_m_s), problem.parts)

"""
    impact_mass(problem) -> kg

전체 질량 M + Σ ρ V다.
"""
impact_mass(problem::WallImpact) = problem.mass_kg + sum(part_mass, problem.parts)

"""
    initial_kinetic_energy(problem) -> J

E₀ = M v² / 2 + Σ ρ V v² / 2다.
"""
function initial_kinetic_energy(problem::WallImpact)
    attached_J = problem.mass_kg * attached_mass_speed(problem)^2 / 2
    return attached_J + sum(part -> part_mass(part) * part.speed_m_s^2 / 2, problem.parts)
end

# 찌그러짐을 재는 절점: 단 질량의 중심 절점 (격자 뒤에 덧붙임), 없으면 벽에서 가장 먼 절점.
function tracked_node(problem::WallImpact)
    if !isempty(problem.mass_nodes)
        return total_node_count(problem) + 1
    end
    return argmax(reduce(vcat, [part.mesh.nodes_m[3, :] for part in problem.parts]))
end

# 부품이 짧아진 길이를 재는 두 절점 (문제 전체의 번호): 충돌 방향으로 가장 앞과 가장 뒤.
function end_nodes(problem::WallImpact, number::Integer)
    offset = node_offsets(problem.parts)[number]
    heights_m = problem.parts[number].mesh.nodes_m[3, :]
    return offset + argmin(heights_m), offset + argmax(heights_m)
end
