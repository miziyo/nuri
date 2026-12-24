# 부품을 자른 단면에 걸리는 힘과 모멘트. 보나 볼트의 축력, 전단력, 굽힘 모멘트를 읽을 때 쓴다.

"""
    SectionForces

평면으로 자른 단면 하나에 걸리는 힘. 단면 위의 응력 σ를 적분한 값이다 (n은 단면의 법선, c는 단면의 넓이 중심):

    F = ∫ σ n dA,   M = ∫ (x − c) × σ n dA.

n 쪽의 재료가 반대쪽을 당기는 힘이다. 그래서 단면을 당기면 `normal_force_n`이 양수다.

- `name`, `position_m` (케이스에 적은 평면 위의 점), `normal`.
- `area_m2`, `center_m`: 단면의 넓이와 넓이 중심 (변형 전).
- `force_n`, `moment_n_m`: F (N)와 M (N m).
- `normal_force_n`: F · n. `shear_force_n`: F에서 법선 몫을 뺀 크기.
- `torsion_n_m`: M · n. `bending_n_m`: M에서 법선 몫을 뺀 크기.
- `piece_count`: 평면이 부품을 자른 조각의 수. `is_whole`: 모든 조각을 더했는지 (아니면 점에 가장 가까운 조각 하나).
"""
struct SectionForces
    name::String
    position_m::Point3
    normal::Point3
    area_m2::Float64
    center_m::Point3
    force_n::Point3
    moment_n_m::Point3
    piece_count::Int
    is_whole::Bool
end

function Base.getproperty(section::SectionForces, name::Symbol)
    if name == :normal_force_n
        return dot3(section.force_n, section.normal)
    elseif name == :shear_force_n
        return norm3(sub3(section.force_n, scale3(section.normal, section.normal_force_n)))
    elseif name == :torsion_n_m
        return dot3(section.moment_n_m, section.normal)
    elseif name == :bending_n_m
        return norm3(sub3(section.moment_n_m, scale3(section.normal, section.torsion_n_m)))
    end
    return getfield(section, name)
end

# 접촉면의 조각 하나 (넓이 `area_m2`, 법선 `normal`)에 걸린 힘. `position`은 `mesh.active_elements`의 자리, `shape_values`는 그 점의 N (27)이다.
struct PointLoad
    position::Int
    shape_values::Vector{Float64}
    force_n::Point3
    area_m2::Float64
    normal::Point3
end

# 단면의 넓이를 재는 평면 격자: 요소 한 변을 이만큼 나누고, 한 방향의 칸 수는 한도를 넘지 않게 한다.
const SECTION_CELLS_PER_ELEMENT = 16
const LARGEST_SECTION_GRID = 1500

# 단면의 작은 조각들. `pieces`는 조각마다 붙어 있는 덩어리의 번호다.
struct SectionCells
    centers::Vector{Point3}
    areas_m2::Vector{Float64}
    pieces::Vector{Int}
end

"""
    section_cells(shape, position, normal, size_m) -> SectionCells

평면과 형상이 겹친 자리를 한 변 `size_m`의 정사각형 격자로 나눈다. 형상의 경계는 칸 안에서 부호 거리가 1차식이라고 보고 자른다.
서로 이어진 칸은 같은 덩어리다.
"""
function section_cells(shape::Shape, position::Point3, normal::Point3, size_m::Real)
    across, aside = plane_axes(normal)
    box = bounding_box(shape)
    corners = [sub3((x, y, z), position) for x in (box.lo[1], box.hi[1]), y in (box.lo[2], box.hi[2]), z in (box.lo[3], box.hi[3])]
    ranges = map((across, aside)) do direction
        places = [dot3(corner, direction) for corner in corners]
        return minimum(places) - size_m, maximum(places) + size_m
    end
    size_m = max(size_m, maximum(last(range) - first(range) for range in ranges) / LARGEST_SECTION_GRID)
    counts = [ceil(Int, (last(range) - first(range)) / size_m) for range in ranges]
    place(u, v) = add3(position, add3(scale3(across, u), scale3(aside, v)))
    corner_u(i) = ranges[1][1] + (i - 1) * size_m
    corner_v(j) = ranges[2][1] + (j - 1) * size_m
    accelerated = NuriGrid3D.accelerate_shape(shape)
    distances = Matrix{Float64}(undef, counts[1] + 1, counts[2] + 1)
    Threads.@threads for j in axes(distances, 2)
        for i in axes(distances, 1)
            distances[i, j] = signed_distance(accelerated, place(corner_u(i), corner_v(j)))
        end
    end
    cells = SectionCells(Point3[], Float64[], Int[])
    number_of = zeros(Int, counts...)
    links = Int[]
    for j in 1:counts[2], i in 1:counts[1]
        values = (distances[i, j], distances[i + 1, j], distances[i + 1, j + 1], distances[i, j + 1])
        if minimum(values) >= 0
            continue
        end
        square = ((corner_u(i), corner_v(j)), (corner_u(i + 1), corner_v(j)), (corner_u(i + 1), corner_v(j + 1)), (corner_u(i), corner_v(j + 1)))
        area_m2, u, v = inside_part(square, values)
        if area_m2 <= 0
            continue
        end
        push!(cells.centers, place(u, v))
        push!(cells.areas_m2, area_m2)
        push!(links, length(links) + 1)
        number_of[i, j] = length(links)
        if i > 1 && number_of[i - 1, j] > 0 && min(values[1], values[4]) < 0
            join_groups!(links, number_of[i, j], number_of[i - 1, j])
        end
        if j > 1 && number_of[i, j - 1] > 0 && min(values[1], values[2]) < 0
            join_groups!(links, number_of[i, j], number_of[i, j - 1])
        end
    end
    append!(cells.pieces, [group_root!(links, number) for number in eachindex(links)])
    return cells
end

# 법선에 수직인 두 단위 벡터. (첫째, 둘째, 법선)은 오른손 좌표다.
function plane_axes(normal::Point3)
    start = abs(normal[1]) < 0.9 ? (1.0, 0.0, 0.0) : (0.0, 1.0, 0.0)
    across = unit_axis(sub3(start, scale3(normal, dot3(start, normal))))
    return across, cross3(normal, across)
end

# 정사각형에서 부호 거리가 음수인 부분의 넓이와 중심. 정사각형을 가운데 점과 네 변의 삼각형으로 나눠 자른다.
function inside_part(square, values)
    middle, middle_value = (sum(first, square) / 4, sum(last, square) / 4), sum(values) / 4
    area, moment_u, moment_v = 0.0, 0.0, 0.0
    for k in 1:4
        next = mod1(k + 1, 4)
        polygon = clipped_polygon((square[k], square[next], middle), (values[k], values[next], middle_value))
        for m in 2:(length(polygon) - 1)
            (u1, v1), (u2, v2), (u3, v3) = polygon[1], polygon[m], polygon[m + 1]
            part = ((u2 - u1) * (v3 - v1) - (u3 - u1) * (v2 - v1)) / 2
            area += part
            moment_u += part * (u1 + u2 + u3) / 3
            moment_v += part * (v1 + v2 + v3) / 3
        end
    end
    return area > 0 ? (area, moment_u / area, moment_v / area) : (0.0, 0.0, 0.0)
end

# 꼭짓점의 값이 음수인 쪽만 남긴 다각형
function clipped_polygon(corners, values)
    kept = Tuple{Float64, Float64}[]
    for k in eachindex(corners)
        next = mod1(k + 1, length(corners))
        if values[k] < 0
            push!(kept, corners[k])
        end
        if (values[k] < 0) != (values[next] < 0)
            share = values[k] / (values[k] - values[next])
            push!(kept, corners[k] .+ share .* (corners[next] .- corners[k]))
        end
    end
    return kept
end

# 이어진 것끼리 묶는 표 (union-find). `links[k]`는 k와 같은 묶음의 다른 번호이고, 자기 자신이면 묶음의 대표다.
function group_root!(links::Vector{Int}, number::Integer)
    while links[number] != number
        links[number] = links[links[number]]
        number = links[number]
    end
    return number
end

join_groups!(links::Vector{Int}, first_number::Integer, second_number::Integer) =
    links[group_root!(links, first_number)] = group_root!(links, second_number)

"""
    section_forces(solution, position, normal; name="", all_pieces=false, load_factor=1, point_loads=PointLoad[]) -> SectionForces

점 `position`을 지나고 법선이 `normal`인 평면의 단면에 걸리는 힘 (`SectionForces`).
평면이 부품을 여러 조각으로 자르면 `position`에 가장 가까운 조각만 본다. `all_pieces=true`면 모두 더한다.

단면 위의 응력을 바로 적분하지 않고 평형식을 쓴다. ψ를 평면에서 n 쪽의 절점은 1, 반대쪽은 0인 장이라고 하면,
시험 함수 ψ e로 쓴 평형식에서 ψ가 변하는 요소 (평면이 지나는 요소)만 남는다:

    F · e = Σ_요소 ∫ P : ∇(ψ e) dV − ∫ (ψ − H) t · e.

P는 제1 피올라 응력 (선형이면 σ), H는 평면의 n 쪽에서 1인 계단 함수, t는 그 요소들에 걸린 표면력, 체적력, 고정의 반력이다.
해가 이 평형식을 정확히 만족하므로, F는 한쪽에 준 하중과 요소 크기에 관계없이 맞는다. 모멘트는 ψ (x − c) × e로 같은 방법을 쓴다.

큰 변형이면 평면은 변형 전의 자리로 자르고, 모멘트는 변형한 단면의 중심 둘레로 잰다. F의 방향은 고정된 좌표의 방향이고 `normal`은 변형 전의 법선이다.
`load_factor`는 해를 구한 하중의 배율이다. `point_loads`는 문제에 적지 않은 힘 (다른 부품이 미는 힘, `contact_point_loads`)이다.
"""
function section_forces(solution::SolidSolution, position, normal; name::AbstractString="", all_pieces::Bool=false, load_factor::Real=1.0,
                        point_loads::Vector{PointLoad}=PointLoad[])
    problem = solution.problem
    mesh = problem.mesh
    origin, direction = point3(position), unit_axis(normal)
    cells = section_cells(mesh.shape, origin, direction, mesh.element_size_m / SECTION_CELLS_PER_ELEMENT)
    if isempty(cells.centers)
        throw(ArgumentError("section $(name): the plane through $(origin) does not cut the part"))
    end
    crossed, step_values = crossed_elements(mesh, origin, direction)
    element_pieces, pieces = pieces_of_elements(mesh, cells, crossed, direction)
    piece_count = length(unique(pieces))
    if all_pieces
        chosen_cells, chosen = collect(eachindex(pieces)), crossed
    else
        nearest = pieces[argmin([norm3(sub3(center, origin)) for center in cells.centers])]
        chosen_cells = findall(==(nearest), pieces)
        chosen = crossed[element_pieces .== nearest]
    end
    areas = cells.areas_m2[chosen_cells]
    average(values) = scale3(reduce(add3, scale3.(values, areas)), 1 / sum(areas))
    center = average(cells.centers[chosen_cells])
    # 큰 변형이면 팔을 변형한 자리로 잰다. 작은 변형이면 변형 전의 자리로 잰다.
    moved_center = solution.nonlinear ? add3(center, average([displacement_near(solution, x, direction) for x in cells.centers[chosen_cells]])) : center
    force, moment = weighted_equilibrium(solution, chosen, step_values, origin, direction, moved_center, load_factor, point_loads)
    return SectionForces(name, origin, direction, sum(areas), center, force, moment, piece_count, all_pieces || piece_count == 1)
end

# 평면이 지나는 요소 (`mesh.active_elements`의 자리)와 절점의 ψ. 걸린 절점의 ψ는 큰 요소의 절점에서 이어 온다.
function crossed_elements(mesh::SolidMesh, origin::Point3, normal::Point3)
    coordinates = node_coordinates(mesh)
    is_ahead(node) = dot3(sub3((coordinates[node, 1], coordinates[node, 2], coordinates[node, 3]), origin), normal) >= 0
    step_values = [sum(weight * is_ahead(master) for (master, weight) in get(mesh.hanging_nodes, node, ((node, 1.0),))) for node in 1:mesh.node_count]
    # 이어 온 값에는 반올림 오차가 있다.
    crossed = filter(eachindex(mesh.active_elements)) do position
        lowest, highest = extrema(step_values[node] for node in element_nodes(mesh, mesh.active_elements[position]))
        return highest - lowest > 1e-9
    end
    return crossed, step_values
end

# 평면이 지나는 요소마다 가장 가까운 단면 덩어리. 한 요소에 두 덩어리가 있으면 힘을 나눌 수 없으므로 한 덩어리로 본다.
function pieces_of_elements(mesh::SolidMesh, cells::SectionCells, crossed::Vector{Int}, normal::Point3)
    position_of = Dict(mesh.active_elements[position] => position for position in crossed)
    links = collect(1:maximum(cells.pieces))
    piece_in = Dict{Int, Int}()
    nudge = scale3(normal, 1e-6 * smallest_element_size(mesh))
    for (center, piece) in zip(cells.centers, cells.pieces), x in (add3(center, nudge), sub3(center, nudge))
        position = get(position_of, element_containing(mesh, x), 0)
        if position > 0
            join_groups!(links, piece, get!(piece_in, position, piece))
        end
    end
    pieces = [group_root!(links, piece) for piece in cells.pieces]
    element_pieces = map(crossed) do position
        if haskey(piece_in, position)
            return group_root!(links, piece_in[position])
        end
        middle = reference_to_physical(mesh, mesh.active_elements[position], (0.0, 0.0, 0.0))
        return pieces[argmin([norm3(sub3(center, middle)) for center in cells.centers])]
    end
    return element_pieces, pieces
end

# 단면 위 점의 변위. 점이 요소의 경계에 있으면 어느 쪽 요소나 값이 같다.
function displacement_near(solution::SolidSolution, x::Point3, normal::Point3)
    mesh = solution.problem.mesh
    reach_m = 1e-6 * smallest_element_size(mesh)
    for shift in (0.0, reach_m, -reach_m)
        place = add3(x, scale3(normal, shift))
        element = element_containing(mesh, place)
        if element > 0 && element in mesh.active_elements
            values = q2_values(physical_to_reference(mesh, element, place))
            return point3(transpose(element_displacement_matrix(solution.u, element_dof_list(mesh, element))) * collect(values))
        end
    end
    return (0.0, 0.0, 0.0)
end

# 가운데가 평면에서 `distance_m`만큼 앞에 있고 반폭이 `half_width_m`인 조각에서, 평면 앞쪽에 있는 비율.
function ahead_share(distance_m::Real, half_width_m::Real)
    if abs(distance_m) >= half_width_m
        return distance_m >= 0 ? 1.0 : 0.0
    end
    return 0.5 + distance_m / (2 * half_width_m)
end

# 넓이 A, 법선 m인 정사각형 조각의 n 방향 반폭 √|A|/2 · |n − (n·m) m|. 잘린 요소의 적분 무게는 조금 음수일 수 있다.
patch_half_width_m(area_m2, patch_normal::Point3, normal::Point3) =
    sqrt(abs(area_m2)) / 2 * norm3(sub3(normal, scale3(patch_normal, dot3(normal, patch_normal))))

# 평면이 지나는 요소에서 모은 (F, M). 식은 `section_forces`에 있다.
function weighted_equilibrium(solution::SolidSolution, crossed, step_values, origin::Point3, normal::Point3, center::Point3, load_factor::Real,
                              point_loads::Vector{PointLoad})
    problem = solution.problem
    mesh = problem.mesh
    coordinates = node_coordinates(mesh)
    arm_at(x, motion) = sub3(solution.nonlinear ? add3(x, motion) : x, center)
    node_position(node) = (coordinates[node, 1], coordinates[node, 2], coordinates[node, 3])
    node_motion(node) = (solution.u[3 * node - 2], solution.u[3 * node - 1], solution.u[3 * node])
    # 걸린 절점의 팔 ψ (x − c)도 큰 요소의 절점에서 이어 온다.
    free_arm(node) = scale3(arm_at(node_position(node), node_motion(node)), step_values[node])
    function step_arm(node)
        masters = get(mesh.hanging_nodes, node, nothing)
        return masters === nothing ? free_arm(node) : reduce(add3, [scale3(free_arm(master), weight) for (master, weight) in masters])
    end

    read_stress = stress_reader(solution)
    force, moment = (0.0, 0.0, 0.0), (0.0, 0.0, 0.0)
    slots = Dict(position => slot for (slot, position) in enumerate(crossed))
    element_steps = [[step_values[node] for node in element_nodes(mesh, mesh.active_elements[position])] for position in crossed]
    element_arms = [[step_arm(node) for node in element_nodes(mesh, mesh.active_elements[position])] for position in crossed]
    # 힘 t (N)가 걸린 점에서 (ψ − H) t를 뺀다. `half_width_m`은 그 점이 맡은 조각의 법선 방향 반폭이다.
    # 평면이 조각을 가르면 H는 앞쪽에 있는 비율이다. 0이나 1로 끊으면 조각 하나만큼의 힘이 틀린다.
    function subtract_load!(slot, values, x, load_n, half_width_m)
        step = sum(values .* element_steps[slot])
        arm = reduce(add3, scale3.(element_arms[slot], values))
        share = ahead_share(dot3(sub3(x, origin), normal), half_width_m)
        if share > 0
            step -= share
            motion = transpose(element_displacement_matrix(solution.u, problem.element_dofs[crossed[slot]])) * values
            arm = sub3(arm, scale3(arm_at(x, point3(motion)), share))
        end
        force = sub3(force, scale3(load_n, step))
        moment = sub3(moment, cross3(arm, load_n))
        return nothing
    end

    loads = problem.loads
    for (slot, position) in enumerate(crossed)
        element = mesh.active_elements[position]
        rule = problem.rules[position]
        displacement = element_displacement_matrix(solution.u, problem.element_dofs[position])
        for (reference, gradients, values, weight_m3) in zip(rule.reference_points, rule.shape_gradients, rule.shape_values, rule.weights_m3)
            x = reference_to_physical(mesh, element, reference)
            stress, _ = read_stress(position, gradients, x)
            if solution.nonlinear
                deformation = I + displacement_gradient(displacement, gradients)
                stress = det(deformation) * stress * transpose(inv(deformation))
            end
            nodal = weight_m3 .* (gradients * transpose(stress))
            for a in 1:Q2_NODE_COUNT
                node_force = (nodal[a, 1], nodal[a, 2], nodal[a, 3])
                force = add3(force, scale3(node_force, element_steps[slot][a]))
                moment = add3(moment, cross3(element_arms[slot][a], node_force))
            end
            if problem.material.density_kg_m3 > 0
                acceleration = add3(loads.gravity_m_s2, centrifugal_acceleration(loads.rotation, x))
                subtract_load!(slot, values, x, scale3(acceleration, load_factor * problem.material.density_kg_m3 * weight_m3), cbrt(abs(weight_m3)) / 2)
            end
        end
    end
    function on_crossed(visit, face)
        places = quadrature_places(mesh, face)
        for point in eachindex(face.weights_m2)
            slot = get(slots, face.element_positions[point], 0)
            if slot > 0
                visit(slot, point, places[point])
            end
        end
    end
    for load in loads.surface
        on_crossed(load.face) do slot, point, x
            subtract_load!(slot, load.face.shape_values[point], x, scale3(load.traction_pa[point], load_factor * load.face.weights_m2[point]),
                           patch_half_width_m(load.face.weights_m2[point], load.face.normals[point], normal))
        end
    end
    for support in problem.supports
        on_crossed(support.face) do slot, point, x
            position = crossed[slot]
            values = support.face.shape_values[point]
            motion = point3(transpose(element_displacement_matrix(solution.u, problem.element_dofs[position])) * values)
            miss = sub3(motion, scale3(support.displacement_m, load_factor))
            held = support.along_normal ? scale3(support.face.normals[point], dot3(support.face.normals[point], miss)) :
                   ntuple(i -> i in support.components ? miss[i] : 0.0, 3)
            penalty = support_penalty(support.face.selector, loads.penalty_factor, problem.material.youngs_modulus_pa, element_size(mesh, mesh.active_elements[position]))
            subtract_load!(slot, values, x, scale3(held, -penalty * support.face.weights_m2[point]),
                           patch_half_width_m(support.face.weights_m2[point], support.face.normals[point], normal))
        end
    end
    for load in point_loads
        slot = get(slots, load.position, 0)
        if slot > 0
            x = reduce(add3, [scale3(node_position(node), value) for (node, value) in zip(element_nodes(mesh, mesh.active_elements[load.position]), load.shape_values)])
            subtract_load!(slot, load.shape_values, x, load.force_n, patch_half_width_m(load.area_m2, load.normal, normal))
        end
    end
    return force, moment
end

const SECTION_PIECES = ("nearest", "all")

# `[[section]]` 표의 단면들. `name`, `position`, `normal`, `pieces` (`"nearest"` 또는 `"all"`)를 읽는다.
function case_sections(solution::SolidSolution, entries, load_factor::Real=1.0, point_loads::Vector{PointLoad}=PointLoad[])
    return map(enumerate(entries)) do (index, entry)
        name = get(entry, "name", "section $(index)")
        for key in ("position", "normal")
            if !haskey(entry, key)
                throw(ArgumentError("section $(repr(name)) needs `$(key)`"))
            end
        end
        pieces = get(entry, "pieces", "nearest")
        if pieces ∉ SECTION_PIECES
            throw(ArgumentError("section $(repr(name)): pieces must be one of $(SECTION_PIECES), got $(repr(pieces))"))
        end
        return section_forces(solution, entry["position"], entry["normal"]; name=name, all_pieces=pieces == "all", load_factor=load_factor, point_loads=point_loads)
    end
end

# 평면이 부품을 여러 조각으로 잘랐는데 하나만 더했으면 알린다.
function record_sections!(log::NuriCore.DecisionLog, sections::Vector{SectionForces})
    for section in sections
        if !section.is_whole
            push!(log, NuriCore.SettingDecision("section.$(section.name).pieces", "nearest", :auto,
                "평면이 부품을 $(section.piece_count)조각으로 자름. 적은 점에 가장 가까운 조각만 봄. 모두 더하려면 pieces = \"all\""))
        end
    end
    return log
end

function section_forces_text(section::SectionForces)
    number(value) = string(round(value; sigdigits=6))
    return "Section $(section.name): area $(number(section.area_m2)) m^2, center $(point_text_m(section.center_m)) m, " *
           "normal force $(number(section.normal_force_n)) N, shear $(number(section.shear_force_n)) N, " *
           "bending $(number(section.bending_n_m)) N m, torsion $(number(section.torsion_n_m)) N m, " *
           "force ($(join(number.(section.force_n), ", "))) N, moment ($(join(number.(section.moment_n_m), ", "))) N m"
end
