# 여러 부품의 접촉: 부품마다 배경 격자를 따로 두고, 맞닿은 표면에서 서로 파고들지 않게 한다 (작은 변형, 마찰 없음).
# 접촉 (떨어질 수 있음)과 붙임 (떨어지지 않음) 두 가지가 있다.

"""
    SolidPart(name, problem)

조립품의 부품 하나. `problem`은 그 부품만의 `SolidProblem`이다 (고정이 없어도 된다: `allow_free=true`).
"""
struct SolidPart
    name::String
    problem::SolidProblem
end

"""
    ContactPatch

부품 A의 요소 하나와 부품 B의 요소 하나가 만나는 표면 조각의 적분점.

- `position_a`, `position_b`: `mesh.active_elements`에서의 위치.
- `points`: A 표면의 점 x. `normals`: A에서 B로 향하는 단위 법선 n.
- `gaps_m`: 처음 틈 g₀ (m). 음수면 처음부터 겹친 길이 (억지 끼움)다.
- `weights_m2`: 넓이 가중치. `values_a`, `values_b`: 점마다 모양 함수 N (27 × 점).
"""
struct ContactPatch
    position_a::Int
    position_b::Int
    points::Vector{Point3}
    normals::Vector{Point3}
    gaps_m::Vector{Float64}
    weights_m2::Vector{Float64}
    values_a::Matrix{Float64}
    values_b::Matrix{Float64}
end

ContactPatch(position_a, position_b, points::Vector) =
    ContactPatch(position_a, position_b, [p.x for p in points], [p.normal for p in points], [p.gap_m for p in points],
                 [p.weight_m2 for p in points], reduce(hcat, [p.values_a for p in points]), reduce(hcat, [p.values_b for p in points]))

const CONTACT_KINDS = (:frictionless, :bonded)

"""
    ContactPair

부품 `part_a`와 `part_b` (번호)의 접촉. `kind`는 `:frictionless` (밀기만 함, 떨어질 수 있음) 또는 `:bonded` (붙어 있음)다.
`stiffness_pa_m`은 벌칙 강성 ε (Pa/m)이다.
"""
struct ContactPair
    part_a::Int
    part_b::Int
    kind::Symbol
    stiffness_pa_m::Float64
    patches::Vector{ContactPatch}
end

contact_area(pair::ContactPair) = sum(patch -> sum(patch.weights_m2), pair.patches; init=0.0)

# 벌칙 강성 ε = 계수 × (무른 쪽 E) / (요소 크기). 파고든 깊이는 (p / E) h / 계수다.
# 떨어질 수 있는 접촉: 계수가 크면 접촉 경계 근처의 압력이 흔들린다 (공과 판에서 100이면 최대 압력이 이론의 1.6배, 20이면 1% 안).
# 붙임: 계수가 작으면 이음매가 무르다 (이은 외팔보의 처짐 오차: 100이면 5e-4, 1000이면 4e-5~4e-4).
const CONTACT_PENALTY_FACTORS = Dict(:frictionless => 20.0, :bonded => 1000.0)
# 두 표면의 바깥 법선이 이보다 덜 마주 보면 (약 45°) 접촉으로 보지 않는다.
const FACING_COSINE = 0.7
# 자른 면의 법선과 거리의 기울기가 이보다 가까우면 같은 면의 법선으로 본다.
const SAME_FACE_COSINE = 0.9
# 접촉 표면을 자를 때 요소를 나누는 깊이. 가장 작은 부분 칸은 h/2다.
const CONTACT_SUBDIVISION_DEPTH = 1

"""
    find_contact(parts, a, b; kind=:frictionless, search_distance_m, gap_tolerance_m=0, penalty_factor=nothing, allow_empty=false)
        -> ContactPair

부품 a와 b의 마주 보는 표면을 찾는다. 요소가 작은 부품의 표면에 적분점을 놓는다 (그 부품이 `part_a`가 된다).

A의 표면 점 x마다 A의 바깥 법선 n을 따라 B의 표면까지 잰 거리가 처음 틈 g₀이고 (B 안에 있으면 음수), 짝이 되는 B의 점은 y = x + g₀ n이다.
|g₀| ≤ `search_distance_m`이고 두 표면이 마주 보는 점만 쓴다. |g₀| ≤ `gap_tolerance_m`이면 0으로 본다
(CAD 좌표의 반올림이 만든 가짜 틈을 없앤다). STEP 표면은 삼각형이 아니라 CAD 곡면에서 잰다 (`exact_surface_plane`).
마주 보는 표면이 없으면 오류를 내고, `allow_empty=true`면 조각이 없는 접촉을 돌려준다. `penalty_factor`의 기본값은 종류마다 다르다 (`CONTACT_PENALTY_FACTORS`).
"""
function find_contact(parts::Vector{SolidPart}, a::Integer, b::Integer; kind::Symbol=:frictionless,
                      search_distance_m::Real, gap_tolerance_m::Real=0.0, penalty_factor::Union{Nothing, Real}=nothing, allow_empty::Bool=false)
    if kind ∉ CONTACT_KINDS
        throw(ArgumentError("contact kind must be one of $(CONTACT_KINDS), got $(repr(kind))"))
    end
    if a == b
        throw(ArgumentError("contact needs two different parts"))
    end
    if smallest_element_size(parts[b].problem.mesh) < smallest_element_size(parts[a].problem.mesh)
        a, b = b, a
    end
    mesh_a = parts[a].problem.mesh
    mesh_b = parts[b].problem.mesh
    locator_b = FieldLocator(parts[b].problem)
    region = shape_region(mesh_a)
    box_b = expand_box(bounding_box(mesh_b.shape), search_distance_m)
    # A의 요소마다 (B의 요소 위치 → 점 목록)
    found = Vector{Vector{ContactPatch}}(undef, length(mesh_a.active_elements))
    Threads.@threads :greedy for position in eachindex(found)
        found[position] = contact_patches(mesh_a, position, region, locator_b, box_b, Float64(search_distance_m), Float64(gap_tolerance_m))
    end
    patches = reduce(vcat, found)
    if isempty(patches) && !allow_empty
        throw(ArgumentError("parts $(repr(parts[a].name)) and $(repr(parts[b].name)) have no facing surfaces within $(search_distance_m) m"))
    end
    softness(part) = part.problem.material.youngs_modulus_pa / smallest_element_size(part.problem.mesh)
    factor = penalty_factor === nothing ? CONTACT_PENALTY_FACTORS[kind] : Float64(penalty_factor)
    stiffness_pa_m = factor * min(softness(parts[a]), softness(parts[b]))
    return ContactPair(a, b, kind, stiffness_pa_m, patches)
end

function contact_patches(mesh_a, position, region, locator_b, box_b, search_distance_m, gap_tolerance_m)
    mesh_b = locator_b.problem.mesh
    element = mesh_a.active_elements[position]
    h = element_size(mesh_a, element)
    corner = element_lower_corner(mesh_a, element)
    if any(axis -> corner[axis] > box_b.hi[axis] || corner[axis] + h < box_b.lo[axis], 1:3)
        return ContactPatch[]
    end
    center = map(x -> x + h / 2, corner)
    if signed_distance(mesh_b.shape, center) > search_distance_m + sqrt(3) / 2 * h
        return ContactPatch[]
    end
    cut = NuriGrid3D.element_quadrature(region, corner, h; subdivisions=CONTACT_SUBDIVISION_DEPTH)
    step_m = FACE_SIDE_FRACTION * smallest_element_size(mesh_b)
    points_of = Dict{Int, Vector{NamedTuple{(:x, :normal, :gap_m, :weight_m2, :values_a, :values_b),
                                            Tuple{Point3, Point3, Float64, Float64, Vector{Float64}, Vector{Float64}}}}}()
    for (xi, weight_m2, outward) in zip(cut.surface_points, cut.surface_weights, cut.surface_normals)
        flat = add3(corner, scale3(xi, h))
        x, normal = point_on_surface(mesh_a.shape, flat, outward, h, step_m)
        gap_m = gap_along(mesh_b.shape, x, normal, search_distance_m, step_m)
        if gap_m === nothing
            continue
        end
        gap_m += exact_surface_shift(mesh_b.shape, add3(x, scale3(normal, gap_m)), normal)
        on_b = add3(x, scale3(normal, gap_m))
        # B의 표면에서 아주 조금 안쪽의 점으로 요소를 찾는다.
        position_b = locate_position(locator_b, add3(on_b, scale3(normal, step_m)))
        if position_b == 0
            continue
        end
        push!(get!(() -> valtype(points_of)(), points_of, position_b),
              (x=x, normal=normal, gap_m=abs(gap_m) <= gap_tolerance_m ? 0.0 : gap_m, weight_m2=weight_m2,
               values_a=shape_values_at(mesh_a, element, x), values_b=shape_values_at(mesh_b, mesh_b.active_elements[position_b], on_b)))
    end
    return [ContactPatch(position, position_b, points_of[position_b]) for position_b in sort!(collect(keys(points_of)))]
end

# 자른 면은 평면 조각이라 굽은 표면에서 조금 벗어난다. 진짜 표면의 점과 그 바깥 법선을 돌려준다.
function point_on_surface(shape, flat, outward, h, step_m)
    depth_m = gap_along(shape, flat, scale3(outward, -1.0), h, step_m)
    x = depth_m === nothing ? flat : sub3(flat, scale3(outward, depth_m))
    plane = exact_surface_plane(shape, x, outward)
    if plane !== nothing && dot3(plane[2], outward) > SAME_FACE_COSINE
        return add3(x, scale3(outward, dot3(sub3(plane[1], x), plane[2]) / dot3(outward, plane[2]))), plane[2]
    end
    smooth_normal = surface_normal(shape, x, step_m)
    # 모서리 바로 옆에서는 두 면의 법선이 섞이므로 자른 면의 법선을 그대로 쓴다.
    return x, dot3(smooth_normal, outward) > SAME_FACE_COSINE ? smooth_normal : outward
end

# 삼각형 표면의 점 y에서 B의 CAD 곡면까지 n을 따라 잰 거리 (B의 바깥 법선은 −n 쪽이다). CAD 곡면이 없으면 0.
# 삼각형의 오차 δ는 압력을 ε δ만큼 흔든다. 강철에서 δ = 0.5 µm면 수백 MPa다.
function exact_surface_shift(shape_b, y, normal)
    plane = exact_surface_plane(shape_b, y, scale3(normal, -1.0))
    if plane === nothing || dot3(plane[2], normal) > -FACING_COSINE
        return 0.0
    end
    return dot3(sub3(plane[1], y), plane[2]) / dot3(normal, plane[2])
end

# B의 표면을 찾아 앞으로 가는 걸음의 최대 수. 45°로 마주 보면 걸음마다 남은 거리가 0.3배가 되므로 약 20걸음이면 닿는다.
const MAX_MARCH_STEPS = 100

# 점 x에서 법선 n을 따라 B의 표면까지의 거리 g (B 안에 있으면 음수). |g| > `limit_m`이거나 B의 표면이 마주 보지 않으면 `nothing`.
# 가장 가까운 점이 아니라 A의 법선을 따라 잰다. 겹친 모서리 근처에서는 가장 가까운 점이 옆면에 있을 수 있기 때문이다.
function gap_along(shape_b, x, normal, limit_m, step_m)
    distance_at(t) = signed_distance(shape_b, add3(x, scale3(normal, t)))
    start = distance_at(0.0)
    if abs(start) > limit_m
        return nothing
    end
    precision_m = 1e-3 * step_m
    if abs(start) <= precision_m
        gap_m = 0.0
    elseif start < 0
        # B 안: 표면 밖이 나올 때까지 걸음을 두 배씩 늘려 뒤로 간다.
        outside = start
        while distance_at(outside) < 0
            outside *= 2
            if outside < -2 * limit_m
                return nothing
            end
        end
        gap_m = surface_crossing(distance_at, outside, 0.0, distance_at(outside), start, precision_m)
    else
        # B 밖: 거리만큼 앞으로 가는 것을 되풀이한다. 표면을 지나치지 않는다.
        gap_m = start
        for _ in 1:MAX_MARCH_STEPS
            remaining = distance_at(gap_m)
            if gap_m > limit_m || remaining <= precision_m
                break
            end
            gap_m += remaining
        end
        # 표면과 거의 나란히 가면 끝내 닿지 않는다.
        if distance_at(gap_m) > precision_m
            return nothing
        end
    end
    # 표면 바로 앞에서 잰 거리의 변화가 두 면이 마주 보는 각의 코사인이다.
    if abs(gap_m) > limit_m || distance_at(gap_m - step_m) < FACING_COSINE * step_m
        return nothing
    end
    return gap_m
end

function shape_values_at(mesh::SolidMesh, element, x)
    reference = physical_to_reference(mesh, element, x)
    return q2_shape(reference[1], reference[2], reference[3], element_size(mesh, element))[1]
end

# 조각 하나의 식을 걸린 절점이 없는 번호로 쓴 것. 행마다 g = gaps + rows · û (틈 또는 벌어진 변위의 한 성분)다.
struct ContactRows
    nodes::Vector{Int}
    rows::Matrix{Float64}
    gaps_m::Vector{Float64}
    # 벌칙 강성 × 넓이 (N/m)
    springs::Vector{Float64}
    is_bonded::Bool
end

# 부품 하나의 번호: 걸린 절점을 없앤 절점 번호에 앞 부품들의 절점 수를 더해 전체 번호를 만든다.
struct PartNumbering
    element_nodes_of::Vector{Vector{Int}}
    couplings::Vector{Union{Nothing, Matrix{Float64}}}
    node_offset::Int
    node_count::Int
end

dof_range(numbering::PartNumbering) = (3 * numbering.node_offset + 1):(3 * (numbering.node_offset + numbering.node_count))

function part_numberings(parts::Vector{SolidPart})
    numberings = PartNumbering[]
    offset = 0
    for part in parts
        element_nodes_of, couplings, count = free_element_nodes(part.problem.mesh)
        push!(numberings, PartNumbering([nodes .+ offset for nodes in element_nodes_of], couplings, offset, count))
        offset += count
    end
    return numberings
end

function contact_rows(pair::ContactPair, numberings::Vector{PartNumbering})
    return [patch_rows(pair, patch, numberings[pair.part_a], numberings[pair.part_b]) for patch in pair.patches]
end

function patch_rows(pair::ContactPair, patch::ContactPatch, numbering_a::PartNumbering, numbering_b::PartNumbering)
    is_bonded = pair.kind == :bonded
    # 접촉은 법선 한 방향, 붙임은 x, y, z 세 방향의 벌어진 변위 u_B − u_A를 본다.
    directions(point) = is_bonded ? ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)) : (patch.normals[point],)
    rows_per_point = is_bonded ? 3 : 1
    point_count = length(patch.points)
    full_a = zeros(rows_per_point * point_count, 3 * Q2_NODE_COUNT)
    full_b = zeros(rows_per_point * point_count, 3 * Q2_NODE_COUNT)
    gaps_m = zeros(rows_per_point * point_count)
    springs = zeros(rows_per_point * point_count)
    for point in 1:point_count, (k, direction) in enumerate(directions(point))
        row = rows_per_point * (point - 1) + k
        for a in 1:Q2_NODE_COUNT, i in 1:3
            full_a[row, 3 * (a - 1) + i] = -patch.values_a[a, point] * direction[i]
            full_b[row, 3 * (a - 1) + i] = patch.values_b[a, point] * direction[i]
        end
        gaps_m[row] = is_bonded ? 0.0 : patch.gaps_m[point]
        springs[row] = pair.stiffness_pa_m * patch.weights_m2[point]
    end
    coupled(full, numbering, position) =
        numbering.couplings[position] === nothing ? full : full * numbering.couplings[position]
    rows = hcat(coupled(full_a, numbering_a, patch.position_a), coupled(full_b, numbering_b, patch.position_b))
    nodes = vcat(numbering_a.element_nodes_of[patch.position_a], numbering_b.element_nodes_of[patch.position_b])
    return ContactRows(nodes, rows, gaps_m, springs, is_bonded)
end

patch_dofs(contact::ContactRows) = [3 * (node - 1) + i for node in contact.nodes for i in 1:3]

"""
    ContactSummary

접촉 하나의 결과.

- `pair`: 접촉. `pressures_pa`: 조각마다, 점마다의 접촉 압력 (밀면 양수. 붙임이면 당기는 자리에서 음수).
- `force_n`: A가 B를 미는 힘의 합.
- `area_m2`: 밀고 있는 넓이. `max_pressure_pa`, `max_tension_pa`: 가장 큰 미는 압력과 당기는 응력.
- `max_penetration_m`: 벌칙법이 남긴 가장 깊은 파고듦.
"""
struct ContactSummary
    pair::ContactPair
    pressures_pa::Vector{Vector{Float64}}
    force_n::Point3
    area_m2::Float64
    max_pressure_pa::Float64
    max_tension_pa::Float64
    max_penetration_m::Float64
end

"""
    ContactSolution

- `solutions`: 부품마다의 해 (`SolidSolution`). 응력과 변위는 이 해로 잰다.
- `contacts`: 접촉마다의 결과.
- `spring_force_ratio`: 부품마다, 떠다니지 않게 잡아 둔 약한 스프링이 받은 힘 (또는 모멘트 / 가장 긴 변) / 전체 하중. 크면 부품이 떨어져 나간 것이다.
- `iterations`: 뉴턴 반복 수.
"""
struct ContactSolution
    parts::Vector{SolidPart}
    solutions::Vector{SolidSolution}
    contacts::Vector{ContactSummary}
    spring_force_ratio::Vector{Float64}
    iterations::Int
end

# 약한 스프링의 세기 (단위 부피마다 E / L²의 비율). 접촉이 막지 않는 방향으로 부품이 움직여도 풀이가 되게 한다.
const WEAK_SPRING_RATIO = 1e-7

"""
    solve_contact(parts, pairs; solver=MultifrontalLDLT(), max_iterations=60, tolerance=1e-9) -> ContactSolution

작은 변형의 접촉 평형을 푼다. 전체 에너지

    Π(u) = Σ_부품 (½ uᵀ K u − fᵀ u) + Σ_접촉 ½ ∫ ε ⟨−g⟩² dA + Σ_붙임 ½ ∫ ε |u_B − u_A|² dA,
    g = g₀ + (u_B − u_A) · n

를 가장 작게 하는 u를 찾는다. ⟨x⟩ = max(x, 0)이고 접촉 압력은 p = ε ⟨−g⟩다.
Π는 아래로 볼록하므로 해가 하나다. 뉴턴 반복마다 밀고 있는 점만 강성에 넣고, 그 방향에서 Π가 가장 작은 곳까지 움직인다.
"""
function solve_contact(parts::Vector{SolidPart}, pairs::Vector{ContactPair}; solver::AbstractLinearSolver=MultifrontalLDLT(),
                       max_iterations::Integer=60, tolerance::Real=1e-9)
    numberings = part_numberings(parts)
    node_count = sum(numbering -> numbering.node_count, numberings)
    contacts = [contact_rows(pair, numberings) for pair in pairs]
    all_rows = reduce(vcat, contacts; init=ContactRows[])
    # 행렬의 자리: 부품의 요소와, 접촉이 잇는 두 요소의 절점 묶음
    groups = vcat(reduce(vcat, [numbering.element_nodes_of for numbering in numberings]), [rows.nodes for rows in all_rows])
    base = stiffness_pattern(groups, node_count)
    springs = [weak_springs(part) for part in parts]
    maps = [free_dof_map(part.problem) for part in parts]
    part_stiffness = [assemble_reduced(part.problem, zeros(dof_count(part.problem)), false, free_map)[1]
                      for (part, free_map) in zip(parts, maps)]
    add_sparse_entries!(base, blockdiag(part_stiffness...))
    add_sparse_entries!(base, blockdiag(springs...))
    force = zeros(3 * node_count)
    for (part, free_map, numbering) in zip(parts, maps, numberings)
        applied = part.problem.external_force .+ part.problem.penalty_force
        force[dof_range(numbering)] = free_map === nothing ? applied : transpose(free_map) * applied
    end

    u = zeros(3 * node_count)
    iterations = 0
    converged = false
    active = [rows.gaps_m .<= 0 for rows in all_rows]
    while !converged && iterations < max_iterations
        iterations += 1
        # 지금 밀고 있는 점으로 뉴턴 방향을 구한다: K_c d = −∇Π (u가 두 번째부터 같은 점들의 정확한 해로 간다).
        tangent = SparseMatrixCSC(size(base)..., base.colptr, rowvals(base), copy(nonzeros(base)))
        rhs = force .- base * u
        for (rows, is_active) in zip(all_rows, active)
            chosen = findall(is_active .| rows.is_bonded)
            if isempty(chosen)
                continue
            end
            weighted = rows.springs[chosen] .* rows.rows[chosen, :]
            add_element_stiffness!(tangent, rows.nodes, transpose(rows.rows[chosen, :]) * weighted)
            dofs = patch_dofs(rows)
            gaps = rows.gaps_m[chosen] .+ rows.rows[chosen, :] * u[dofs]
            view(rhs, dofs) .-= transpose(weighted) * gaps
        end
        direction = solve_factored(factorize_stiffness(solver, tangent), rhs)
        step = energy_minimizing_step(base, force, all_rows, u, direction)
        u .+= step .* direction
        next_active = [rows.gaps_m .+ rows.rows * u[patch_dofs(rows)] .< 0 for rows in all_rows]
        # 밀고 있는 점이 그대로이고 끝까지 움직였으면 정확한 해다.
        converged = (next_active == active && step == 1) || norm(step .* direction) <= tolerance * norm(u)
        active = next_active
    end
    if !converged
        throw(ErrorException("contact iteration did not converge in $(max_iterations) steps"))
    end
    return contact_solution(parts, pairs, numberings, maps, contacts, springs, force, u, iterations)
end

# 부품을 약하게 잡는 스프링: 단위 부피마다 WEAK_SPRING_RATIO E / L². 질량 행렬과 같은 모양이다.
function weak_springs(part::SolidPart)
    problem = part.problem
    longest_m = maximum(box_extent(bounding_box(problem.mesh.shape)))
    return assemble_volume_matrix(problem, WEAK_SPRING_RATIO * problem.material.youngs_modulus_pa / longest_m^2)
end

# Π(u + s d)를 가장 작게 하는 s ∈ (0, 1]. 기울기 Π'(s)는 늘어나기만 하는 꺾은선이라서 이분법으로 0을 찾는다.
# s = 1에서도 기울기가 0 이하 (반올림 오차 안)이면 1을 돌려준다.
function energy_minimizing_step(base, force, all_rows, u, direction)
    linear_slope = dot(direction, base * u .- force)
    linear_curvature = dot(direction, base * direction)
    local_parts = map(all_rows) do rows
        dofs = patch_dofs(rows)
        return rows, rows.gaps_m .+ rows.rows * u[dofs], rows.rows * direction[dofs]
    end
    function slope(s)
        total = linear_slope + s * linear_curvature
        for (rows, gaps, changes) in local_parts, k in eachindex(gaps)
            gap = gaps[k] + s * changes[k]
            if gap < 0 || rows.is_bonded
                total += rows.springs[k] * gap * changes[k]
            end
        end
        return total
    end
    initial_slope = slope(0.0)
    if slope(1.0) <= 1e-9 * abs(initial_slope)
        return 1.0
    end
    low, high = 0.0, 1.0
    for _ in 1:60
        middle = (low + high) / 2
        if slope(middle) > 0
            high = middle
        else
            low = middle
        end
    end
    return (low + high) / 2
end

function contact_solution(parts, pairs, numberings, maps, contacts, springs, force, u, iterations)
    solutions = SolidSolution[]
    spring_forces = Float64[]
    for (part, numbering, free_map, spring) in zip(parts, numberings, maps, springs)
        reduced = u[dof_range(numbering)]
        push!(solutions, SolidSolution(part.problem, free_map === nothing ? reduced : free_map * reduced, false, 1, iterations))
        pull = spring * reduced
        push!(spring_forces, resultant_size(part, pull))
    end
    summaries = [contact_summary(pair, rows, u) for (pair, rows) in zip(pairs, contacts)]
    # 힘의 기준: 하중, 접촉력, 정해진 변위가 만드는 힘 가운데 가장 큰 것. 서로 지워지는 힘도 세도록 크기를 더한다.
    applied_n = maximum(part -> sum(norm, eachcol(reshape(part.problem.external_force, 3, :))), parts)
    pressed_n = maximum(summary -> total_contact_force(summary), summaries; init=0.0)
    scale = max(applied_n, pressed_n, maximum(prescribed_force_scale, parts), floatmin())
    return ContactSolution(parts, solutions, summaries, spring_forces ./ scale, iterations)
end

# 자유 절점의 힘이 만드는 합력과, 상자 중심에 대한 모멘트 / 가장 긴 변 가운데 큰 값 (N).
# 부품이 제자리에서 돌기만 하면 합력은 0이고 모멘트만 남는다.
function resultant_size(part::SolidPart, nodal_force)
    mesh = part.problem.mesh
    box = bounding_box(mesh.shape)
    center = scale3(add3(box.lo, box.hi), 0.5)
    coordinates = node_coordinates(mesh)
    total = (0.0, 0.0, 0.0)
    moment = (0.0, 0.0, 0.0)
    free_nodes = Iterators.filter(node -> !haskey(mesh.hanging_nodes, node), 1:mesh.node_count)
    for (k, node) in enumerate(free_nodes)
        force = (nodal_force[3 * k - 2], nodal_force[3 * k - 1], nodal_force[3 * k])
        arm = sub3((coordinates[node, 1], coordinates[node, 2], coordinates[node, 3]), center)
        total = add3(total, force)
        moment = add3(moment, cross3(arm, force))
    end
    return max(norm3(total), norm3(moment) / maximum(box_extent(box)))
end

# 접촉면이 주고받는 힘의 크기를 더한 값 ∫ |p| dA (N).
total_contact_force(summary::ContactSummary) =
    sum(sum(abs.(pressures) .* patch.weights_m2) for (patch, pressures) in zip(summary.pair.patches, summary.pressures_pa); init=0.0)

# 정해진 변위 d가 만드는 힘의 아주 작은 어림 (E L d / 1000). 고정한 채 옮기기만 한 부품을 빠져나갔다고 보지 않게 한다.
function prescribed_force_scale(part::SolidPart)
    moved_m = maximum(support -> norm3(support.displacement_m), part.problem.supports; init=0.0)
    return 1e-3 * part.problem.material.youngs_modulus_pa * maximum(box_extent(bounding_box(part.problem.mesh.shape))) * moved_m
end

function contact_summary(pair::ContactPair, all_rows::Vector{ContactRows}, u)
    pressures = Vector{Float64}[]
    force_n = (0.0, 0.0, 0.0)
    area_m2 = 0.0
    penetration_m = 0.0
    for (patch, rows) in zip(pair.patches, all_rows)
        gaps = rows.gaps_m .+ rows.rows * u[patch_dofs(rows)]
        patch_pressures = zeros(length(patch.points))
        for point in eachindex(patch.points)
            normal = patch.normals[point]
            if rows.is_bonded
                jump = (gaps[3 * point - 2], gaps[3 * point - 1], gaps[3 * point])
                patch_pressures[point] = -pair.stiffness_pa_m * dot3(jump, normal)
                traction = scale3(jump, -pair.stiffness_pa_m)
            else
                patch_pressures[point] = pair.stiffness_pa_m * max(-gaps[point], 0.0)
                traction = scale3(normal, patch_pressures[point])
            end
            force_n = add3(force_n, scale3(traction, patch.weights_m2[point]))
            if patch_pressures[point] > 0
                area_m2 += patch.weights_m2[point]
                penetration_m = max(penetration_m, patch_pressures[point] / pair.stiffness_pa_m)
            end
        end
        push!(pressures, patch_pressures)
    end
    return ContactSummary(pair, pressures, force_n, area_m2, maximum(maximum, pressures; init=0.0),
                          -minimum(minimum, pressures; init=0.0), penetration_m)
end
