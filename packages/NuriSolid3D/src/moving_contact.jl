# 부품이 많이 휘거나 미끄러지는 접촉 (큰 변형). 뉴턴 반복마다 변형한 자리에서 접촉을 다시 찾는다.
# 작은 변형의 접촉 (`contact.jl`)은 처음 자리에서 마주 보던 점끼리만 민다.

"""
    MovingContact(part_a, part_b, stiffness_pa_m)

부품이 많이 움직여도 되는 마찰 없는 접촉. A의 표면 점이 B의 어느 표면에나 닿을 수 있다. `moving_contact`가 만든다.
"""
struct MovingContact
    part_a::Int
    part_b::Int
    stiffness_pa_m::Float64
end

"""
    moving_contact(parts, a, b; penalty_factor=20) -> MovingContact

요소가 작은 부품의 표면에 적분점을 놓는다 (그 부품이 `part_a`가 된다). 벌칙 강성은 ε = `penalty_factor` × min(E_a / h_a, E_b / h_b)다.
"""
function moving_contact(parts::Vector{SolidPart}, a::Integer, b::Integer; penalty_factor::Real=CONTACT_PENALTY_FACTORS[:frictionless])
    if a == b
        throw(ArgumentError("contact needs two different parts"))
    end
    if !isfinite(penalty_factor) || penalty_factor <= 0
        throw(ArgumentError("penalty_factor must be positive, got $(penalty_factor)"))
    end
    size_m(part) = smallest_element_size(parts[part].problem.mesh)
    if size_m(b) < size_m(a)
        a, b = b, a
    end
    softness(part) = parts[part].problem.material.youngs_modulus_pa / size_m(part)
    return MovingContact(a, b, penalty_factor * min(softness(a), softness(b)))
end

# 요소의 한 변을 이만큼 나눈 칸마다 표면 점을 하나씩 둔다. 접촉 자리가 옮겨 다니므로 처음 자리의 접촉보다 점을 촘촘히 둔다.
# 점이 성기면 굽은 면이 점 사이에 빠져서 평형 자리가 여럿 생긴다.
const SURFACE_POINTS_PER_SIDE = 6
# 자를 때는 요소를 이만큼 나눈다 (조각마다 가우스 점 2 × 2개).
const SURFACE_CUTS_PER_SIDE = SURFACE_POINTS_PER_SIDE ÷ 2

# 부품의 표면 점들 (변형하기 전의 자리).
struct SurfacePoints
    locator::FieldLocator
    positions::Vector{Int}          # `mesh.active_elements`에서의 위치
    points::Vector{Point3}
    normals::Vector{Point3}         # 바깥 단위 법선
    weights_m2::Vector{Float64}
    values::Vector{Vector{Float64}}     # 모양 함수 N (27)
    gradients::Vector{Matrix{Float64}}  # ∂N/∂X (27 × 3)
    size_m::Float64                 # 가장 작은 요소의 크기
end

function SurfacePoints(part::SolidPart)
    mesh = part.problem.mesh
    region = shape_region(mesh)
    size_m = smallest_element_size(mesh)
    step_m = FACE_SIDE_FRACTION * size_m
    found = Vector{Vector{Tuple{Point3, Point3, Float64}}}(undef, length(mesh.active_elements))
    Threads.@threads :greedy for position in eachindex(found)
        element = mesh.active_elements[position]
        h = element_size(mesh, element)
        corner = element_lower_corner(mesh, element)
        found[position] = element_surface_points(mesh, region, corner, h, step_m)
    end
    surface = SurfacePoints(FieldLocator(part.problem), Int[], Point3[], Point3[], Float64[], Vector{Float64}[], Matrix{Float64}[], size_m)
    for (position, points) in enumerate(found), (x, normal, weight_m2) in points
        values, gradients = shape_at(mesh, position, x)
        push!(surface.positions, position)
        push!(surface.points, x)
        push!(surface.normals, normal)
        push!(surface.weights_m2, weight_m2)
        push!(surface.values, values)
        push!(surface.gradients, gradients)
    end
    return surface
end

# 요소 하나의 표면 점 (자리, 바깥 법선, 넓이). 칸 하나에 든 조각은 법선이 비슷하면 하나로 합친다.
# 굽은 면을 자르면 아주 작은 조각이 많이 나오므로 그대로 쓰면 접촉을 찾는 시간이 길다.
function element_surface_points(mesh::SolidMesh, region, corner, h, step_m)
    pieces = Dict{NTuple{4, Int}, Tuple{Point3, Point3, Float64}}()
    part_m = h / SURFACE_CUTS_PER_SIDE
    for index in Iterators.product(ntuple(_ -> 0:(SURFACE_CUTS_PER_SIDE - 1), 3)...)
        part_corner = add3(corner, Float64.(index) .* part_m)
        if abs(signed_distance(mesh.shape, map(x -> x + part_m / 2, part_corner))) > part_m
            continue
        end
        cut = NuriGrid3D.element_quadrature(region, part_corner, part_m; subdivisions=CONTACT_SUBDIVISION_DEPTH)
        for (xi, weight_m2, outward) in zip(cut.surface_points, cut.surface_weights, cut.surface_normals)
            place = add3(part_corner, scale3(xi, part_m))
            cell = cell_of(sub3(place, corner), h / SURFACE_POINTS_PER_SIDE)
            # 한 칸에 두 면이 들면 (모서리) 가장 큰 법선 성분의 방향으로 나눈다.
            axis = argmax(abs.(outward))
            key = (cell..., axis * (outward[axis] > 0 ? 1 : -1))
            sum_x, sum_n, sum_w = get(pieces, key, ((0.0, 0.0, 0.0), (0.0, 0.0, 0.0), 0.0))
            pieces[key] = (add3(sum_x, scale3(place, weight_m2)), add3(sum_n, scale3(outward, weight_m2)), sum_w + weight_m2)
        end
    end
    return map(sort!(collect(keys(pieces)))) do key
        sum_x, sum_n, weight_m2 = pieces[key]
        x, normal = point_on_surface(mesh.shape, scale3(sum_x, 1 / weight_m2), scale3(sum_n, 1 / norm3(sum_n)), h, step_m)
        return x, normal, weight_m2
    end
end

function shape_at(mesh::SolidMesh, position::Integer, x)
    element = mesh.active_elements[position]
    return q2_shape(physical_to_reference(mesh, element, x)..., element_size(mesh, element))
end

element_displacements(surface::SurfacePoints, u, position) = element_displacement_matrix(u, surface.locator.problem.element_dofs[position])

# Σ_a N_a v_a
function weighted_sum(values::AbstractVector, element_values::AbstractMatrix)
    return ntuple(i -> dot(values, view(element_values, :, i)), 3)
end

# 변형 기울기 F = I + ∂u/∂X의 역행렬 F⁻¹. 점마다 여러 번 부르므로 여인수로 바로 구한다: F⁻¹_ji = cof(F)_ij / det F.
function inverse_deformation(gradients::Matrix{Float64}, element_values::Matrix{Float64})
    f = ntuple(3) do i
        return ntuple(3) do j
            total = i == j ? 1.0 : 0.0
            for node in 1:Q2_NODE_COUNT
                total += element_values[node, i] * gradients[node, j]
            end
            return total
        end
    end
    cofactors = (cross3(f[2], f[3]), cross3(f[3], f[1]), cross3(f[1], f[2]))
    determinant = dot3(f[1], cofactors[1])
    return [cofactors[i][j] / determinant for j in 1:3, i in 1:3]
end

matrix_product(matrix, vector::Point3) = ntuple(i -> matrix[i, 1] * vector[1] + matrix[i, 2] * vector[2] + matrix[i, 3] * vector[3], 3)
transposed_product(matrix, vector::Point3) = ntuple(i -> matrix[1, i] * vector[1] + matrix[2, i] * vector[2] + matrix[3, i] * vector[3], 3)

# 변형한 표면의 바깥 단위 법선: F⁻ᵀ N / |F⁻ᵀ N|.
function moved_normal(inverse, normal::Point3)
    moved = transposed_product(inverse, normal)
    return scale3(moved, 1 / norm3(moved))
end

# 변형한 표면: 점의 자리 x = X + u(X)와, 표면 점이 있는 요소의 변위.
struct MovedSurface
    surface::SurfacePoints
    points::Vector{Point3}
    element_values::Dict{Int, Matrix{Float64}}
end

function MovedSurface(surface::SurfacePoints, u)
    element_values = Dict(position => element_displacements(surface, u, position) for position in unique(surface.positions))
    points = similar(surface.points)
    Threads.@threads for k in eachindex(points)
        points[k] = add3(surface.points[k], weighted_sum(surface.values[k], element_values[surface.positions[k]]))
    end
    return MovedSurface(surface, points, element_values)
end

# 변형한 표면의 k번 점의 바깥 법선.
function normal_at(moved::MovedSurface, k)
    surface = moved.surface
    return moved_normal(inverse_deformation(surface.gradients[k], moved.element_values[surface.positions[k]]), surface.normals[k])
end

# X 근처의 표면 점과 바깥 법선 (변형하기 전). `direction`은 그 면의 어림 법선이다.
function nearest_surface_plane(shape, x, direction, step_m)
    plane = exact_surface_plane(shape, x, direction)
    if plane === nothing
        normal = surface_normal(shape, x, step_m)
        return sub3(x, scale3(normal, signed_distance(shape, x))), normal
    end
    return sub3(x, scale3(plane[2], dot3(sub3(x, plane[1]), plane[2]))), plane[2]
end

"""
    SurfaceContact

A의 표면 점 하나와, 변형한 B의 표면에서 그 점에 가장 가까운 점.

- `point_a`: A의 점 번호. `position_b`: B의 요소. `point_b`, `outward_b`: B의 점과 바깥 법선 (변형하기 전).
- `gap_m`: 틈 g = (x_A − y_B) · n. `normal`: 변형한 B의 바깥 법선 n.
- `values_b`: B의 모양 함수. `slopes_b`: 변형한 자리에 대한 기울기 ∂N/∂y (27 × 3).
- `curvature`: n이 표면을 따라 바뀌는 비율 ∂n/∂y (3 × 3, 대칭).
"""
struct SurfaceContact
    point_a::Int
    position_b::Int
    point_b::Point3
    outward_b::Point3
    gap_m::Float64
    normal::Point3
    values_b::Vector{Float64}
    slopes_b::Matrix{Float64}
    curvature::Matrix{Float64}
end

const PROJECTION_ITERATIONS = 25
# 가장 가까운 점을 찾는 반복을 멈추는 거리 / 요소 크기.
const PROJECTION_TOLERANCE = 1e-10
# 요소의 경계에서는 법선이 조금 꺾여서 반복이 멈추지 않을 수 있다. 이만큼 가까우면 그대로 쓴다.
const LOOSE_PROJECTION_TOLERANCE = 1e-3

# 변형한 B의 표면에서 x에 가장 가까운 점: x − y(Y)가 법선과 나란하고 Y가 표면에 있는 자리를 찾는다. 없으면 `nothing`.
# 반복마다 x − y의 접선 성분을 F⁻¹로 처음 자리에 옮겨서 Y를 고치고, 다시 표면에 올린다.
function closest_point(surface::SurfacePoints, u, x::Point3, start::Integer)
    mesh = surface.locator.problem.mesh
    step_m = FACE_SIDE_FRACTION * surface.size_m
    point, outward = surface.points[start], surface.normals[start]
    position = surface.positions[start]
    for iteration in 1:PROJECTION_ITERATIONS
        element_values = element_displacements(surface, u, position)
        values, gradients = shape_at(mesh, position, point)
        inverse = inverse_deformation(gradients, element_values)
        normal = moved_normal(inverse, outward)
        away = sub3(x, add3(point, weighted_sum(values, element_values)))
        gap_m = dot3(away, normal)
        aside = sub3(away, scale3(normal, gap_m))
        tolerance = iteration == PROJECTION_ITERATIONS ? LOOSE_PROJECTION_TOLERANCE : PROJECTION_TOLERANCE
        if norm3(aside) <= tolerance * surface.size_m
            return (; position, point, outward, gap_m, normal, values, gradients, inverse, element_values)
        end
        move = matrix_product(inverse, aside)
        # 한 번에 요소 하나보다 멀리 가지 않는다.
        move = scale3(move, min(1.0, surface.size_m / norm3(move)))
        point, outward = nearest_surface_plane(mesh.shape, add3(point, move), outward, step_m)
        found = locate_position(surface.locator, sub3(point, scale3(outward, step_m)))
        if found == 0
            return nothing
        end
        position = found
    end
    return nothing
end

# 법선이 변형한 표면을 따라 바뀌는 비율 ∂n/∂y. 접선 두 방향으로 조금 옮긴 자리의 법선을 뺀다. 요소의 경계를 넘지 않도록 같은 요소의 식을 쓴다.
const CURVATURE_STEP = 1e-3

function surface_curvature(surface::SurfacePoints, foot)
    mesh = surface.locator.problem.mesh
    step_m = CURVATURE_STEP * surface.size_m
    function normal_after(shift)
        moved = add3(foot.point, matrix_product(foot.inverse, shift))
        point, outward = nearest_surface_plane(mesh.shape, moved, foot.outward, FACE_SIDE_FRACTION * surface.size_m)
        # 날카로운 모서리를 넘었으면 이 면의 법선이 아니다.
        if dot3(outward, foot.outward) < SAME_FACE_COSINE
            outward = foot.outward
        end
        return moved_normal(inverse_deformation(shape_at(mesh, foot.position, point)[2], foot.element_values), outward)
    end
    curvature = zeros(3, 3)
    for tangent in row_directions(:friction, foot.normal)[2:3]
        change = sub3(normal_after(scale3(tangent, step_m)), normal_after(scale3(tangent, -step_m)))
        change = sub3(change, scale3(foot.normal, dot3(change, foot.normal)))
        for j in 1:3, i in 1:3
            curvature[i, j] += change[i] * tangent[j] / (2 * step_m)
        end
    end
    return (curvature .+ transpose(curvature)) ./ 2
end

"""
    find_moving_contacts(a, b, u_a, u_b; reach_m, with_curvature=true) -> Vector{SurfaceContact}

변위가 `u_a`, `u_b`일 때 틈이 `reach_m`보다 작은 A의 점들. B의 표면 점들을 칸으로 나눠, 마주 보는 가장 가까운 점에서 `closest_point`를 시작한다.
B의 요소보다 깊이 파고든 점은 찾지 못한다. 그래서 풀이가 한 번에 그만큼 움직이지 않게 한다 (`safe_step`).
"""
function find_moving_contacts(a::SurfacePoints, b::SurfacePoints, u_a, u_b; reach_m::Real, with_curvature::Bool=true)
    moved_a, moved_b = MovedSurface(a, u_a), MovedSurface(b, u_b)
    cell_m = b.size_m
    cells = point_cells(moved_b.points, cell_m)
    # 법선은 상대 부품에 가까운 점에서만 구한다. 대부분의 점은 멀리 있다.
    around_b = with_neighbors(keys(cells))
    near_a = [k for (k, point) in enumerate(moved_a.points) if cell_of(point, cell_m) in around_b]
    around_a = with_neighbors(Set(cell_of(moved_a.points[k], cell_m) for k in near_a))
    normals_b = fill((0.0, 0.0, 0.0), length(moved_b.points))
    Threads.@threads :greedy for k in eachindex(normals_b)
        if cell_of(moved_b.points[k], cell_m) in around_a
            normals_b[k] = normal_at(moved_b, k)
        end
    end
    found = Vector{Union{Nothing, SurfaceContact}}(nothing, length(near_a))
    Threads.@threads :greedy for index in eachindex(near_a)
        k = near_a[index]
        x, normal_a = moved_a.points[k], normal_at(moved_a, k)
        start = nearest_facing(cells, cell_m, moved_b.points, normals_b, x, normal_a)
        if start == 0 || is_clearly_apart(sub3(x, moved_b.points[start]), normals_b[start], reach_m + NEAREST_POINT_MARGIN * cell_m)
            continue
        end
        foot = closest_point(b, u_b, x, start)
        if foot === nothing || foot.gap_m > reach_m || foot.gap_m < -cell_m || dot3(foot.normal, normal_a) > -FACING_COSINE
            continue
        end
        curvature = with_curvature && foot.gap_m < 0 ? surface_curvature(b, foot) : zeros(3, 3)
        found[index] = SurfaceContact(k, foot.position, foot.point, foot.outward, foot.gap_m, foot.normal, foot.values,
                                  foot.gradients * foot.inverse, curvature)
    end
    return SurfaceContact[contact for contact in found if contact !== nothing]
end

# B의 표면 점은 요소의 1/SURFACE_POINTS_PER_SIDE 간격이므로, 가장 가까운 점까지의 거리는 틈보다 이만큼 (요소 크기에 대한 비율)까지만 길다.
const NEAREST_POINT_MARGIN = 2 / SURFACE_POINTS_PER_SIDE

is_clearly_apart(away, normal, distance_m) = dot3(away, normal) > 0 && norm3(away) > distance_m

# 칸마다 그 안에 든 점의 번호.
function point_cells(points, cell_m)
    cells = Dict{NTuple{3, Int}, Vector{Int}}()
    for (k, point) in enumerate(points)
        push!(get!(() -> Int[], cells, cell_of(point, cell_m)), k)
    end
    return cells
end

# 칸들과 그 둘레의 칸.
with_neighbors(cells) = Set(cell .+ shift for cell in cells for shift in Iterators.product(-1:1, -1:1, -1:1))

# 둘레의 칸에서 x에 가장 가깝고 마주 보는 점의 번호. 없으면 0.
function nearest_facing(cells, cell_m, points, normals, x, normal)
    center = cell_of(x, cell_m)
    best, best_distance = 0, Inf
    for shift in Iterators.product(-1:1, -1:1, -1:1), k in get(cells, center .+ shift, ())
        distance_m = norm3(sub3(points[k], x))
        if distance_m < best_distance && dot3(normals[k], normal) < -FACING_COSINE
            best, best_distance = k, distance_m
        end
    end
    return best
end

"""
    ContactBlock

요소 쌍 하나의 접촉을 지금 자리에서 편 것 (걸린 절점을 없앤 번호). `rows`의 행마다 g ≈ g₀ + r · Δu, r = ∂g/∂u다.

`bending`은 접촉력의 방향과 자리가 바뀌는 효과 Σ ε w g δ²g다 (g < 0인 점만). e = δu_A(X) − δu_B(Y), P = I − n nᵀ, G = ∂δu_B/∂y라 하면

    δ²g = eᵀ P (∂n/∂y) P e − 2 (Gᵀ n) · P e

이고, 틈의 크기만 한 항은 접촉점에서 아주 작으므로 뺐다.
"""
struct ContactBlock
    rows::ContactRows
    bending::Matrix{Float64}
end

function contact_block(stiffness_pa_m, a::SurfacePoints, contacts, numbering_a::PartNumbering, numbering_b::PartNumbering)
    position_a, position_b = a.positions[first(contacts).point_a], first(contacts).position_b
    side = 3 * Q2_NODE_COUNT
    coupling(numbering, position) = numbering.couplings[position] === nothing ? Matrix{Float64}(I, side, side) : numbering.couplings[position]
    coupling_a, coupling_b = coupling(numbering_a, position_a), coupling(numbering_b, position_b)
    reduced(matrix) = hcat(matrix[:, 1:side] * coupling_a, matrix[:, (side + 1):end] * coupling_b)
    rows = zeros(length(contacts), 2 * side)
    for (k, contact) in enumerate(contacts), node in 1:Q2_NODE_COUNT, i in 1:3
        rows[k, 3 * (node - 1) + i] = a.values[contact.point_a][node] * contact.normal[i]
        rows[k, side + 3 * (node - 1) + i] = -contact.values_b[node] * contact.normal[i]
    end
    springs = [stiffness_pa_m * a.weights_m2[contact.point_a] for contact in contacts]
    nodes = vcat(numbering_a.element_nodes_of[position_a], numbering_b.element_nodes_of[position_b])
    linear = ContactRows(nodes, reduced(rows), [contact.gap_m for contact in contacts], springs, :frictionless, 0.0, zeros(length(contacts), 0))
    pressed = findall(contact -> contact.gap_m < 0, contacts)
    apart = zeros(3 * length(pressed), 2 * side)    # P e
    turned = zeros(3 * length(pressed), 2 * side)   # ε w g (½ (∂n/∂y) P e − P Gᵀ n)
    for (k, number) in enumerate(pressed)
        contact = contacts[number]
        n = contact.normal
        scale = springs[number] * contact.gap_m
        values_a = a.values[contact.point_a]
        for node in 1:Q2_NODE_COUNT, i in 1:3
            column_a, column_b = 3 * (node - 1) + i, side + 3 * (node - 1) + i
            slope_n = sum(j -> contact.slopes_b[node, j] * n[j], 1:3)
            for j in 1:3
                projection = (i == j) - n[i] * n[j]
                row = 3 * (k - 1) + j
                apart[row, column_a] = values_a[node] * projection
                apart[row, column_b] = -contact.values_b[node] * projection
                turned[row, column_a] = scale / 2 * values_a[node] * contact.curvature[j, i]
                turned[row, column_b] = -scale / 2 * contact.values_b[node] * contact.curvature[j, i] -
                                        scale * (contact.slopes_b[node, j] - slope_n * n[j]) * n[i]
            end
        end
    end
    crossed = transpose(reduced(apart)) * reduced(turned)
    return ContactBlock(linear, crossed .+ transpose(crossed))
end

# 풀이가 다루는 것: 부품, 접촉, 부품마다의 번호. `ties`는 부품마다 `cut_ties`의 강성이고 `tied_nodes`는 묶인 절점들이다.
struct MovingSystem
    parts::Vector{SolidPart}
    contacts::Vector{MovingContact}
    surfaces::Dict{Int, SurfacePoints}
    numberings::Vector{PartNumbering}
    maps::Vector{Union{Nothing, SparseMatrixCSC{Float64, Int}}}
    springs::Vector{SparseMatrixCSC{Float64, Int}}
    ties::Vector{SparseMatrixCSC{Float64, Int}}
    tied_nodes::Vector{Vector{Int}}
    bonded_rows::Vector{ContactRows}
end

part_displacement(system::MovingSystem, state, part) =
    system.maps[part] === nothing ? state[dof_range(system.numberings[part])] : system.maps[part] * state[dof_range(system.numberings[part])]

# 접촉마다 지금 자리에서 찾은 점들. `reach_ratio`는 B의 요소 크기에 대한 비율이다.
function contacts_at(system::MovingSystem, state; reach_ratio=CONNECTED_GAP_RATIO, with_curvature=true)
    return map(system.contacts) do contact
        a, b = system.surfaces[contact.part_a], system.surfaces[contact.part_b]
        return find_moving_contacts(a, b, part_displacement(system, state, contact.part_a), part_displacement(system, state, contact.part_b);
                                    reach_m=reach_ratio * b.size_m, with_curvature=with_curvature)
    end
end

# 틈이 이보다 좁은 점은 이번 반복에서 닿을 수 있는 점으로 넣는다 (B의 요소 크기에 대한 비율).
const CONNECTED_GAP_RATIO = 0.25

function contact_blocks(system::MovingSystem, found)
    groups = Tuple{MovingContact, Vector{SurfaceContact}}[]
    for (contact, points) in zip(system.contacts, found)
        positions = system.surfaces[contact.part_a].positions
        of_pair = Dict{NTuple{2, Int}, Vector{SurfaceContact}}()
        for point in points
            push!(get!(() -> SurfaceContact[], of_pair, (positions[point.point_a], point.position_b)), point)
        end
        for key in sort!(collect(keys(of_pair)))
            push!(groups, (contact, of_pair[key]))
        end
    end
    blocks = Vector{ContactBlock}(undef, length(groups))
    with_blas_threads(1) do
        Threads.@threads :greedy for k in eachindex(groups)
            contact, points = groups[k]
            blocks[k] = contact_block(contact.stiffness_pa_m, system.surfaces[contact.part_a], points,
                                      system.numberings[contact.part_a], system.numberings[contact.part_b])
        end
    end
    return blocks
end

free_part(map, force) = map === nothing ? force : transpose(map) * force

# 부품과 스프링만의 잔차 Σ_부품 (f_int − λ f_ext). `internal`은 부품마다의 내력이다. 접촉과 붙임의 힘은 들어 있지 않다.
function parts_residual(system::MovingSystem, state, load_factor, internal)
    residual = zeros(length(state))
    for (number, part) in enumerate(system.parts)
        range = dof_range(system.numberings[number])
        residual[range] = free_part(system.maps[number], internal[number] .- load_factor .* part.problem.external_force) .+
                          system.springs[number] * state[range] .+ system.ties[number] * state[range]
    end
    return residual
end

# 막대처럼 정해진 변위도 하중과 함께 λ배로 늘린다: 벌칙 항의 f_pen은 λ를 곱해서 쓴다.
prescribed_change(problem::SolidProblem, load_factor) = (1 - load_factor) .* problem.penalty_force

# 표면이 한 번에 움직여도 되는 거리 / 요소 크기. 이 간격으로 접촉을 확인한다.
const SAFE_MOVE_RATIO = 0.25
# 새로 파고든 깊이가 이보다 크면 (요소 크기에 대한 비율) 거기서 멈춘다.
const NEW_PENETRATION_RATIO = 0.01

const TOUCH_BISECTIONS = 5

# 변위를 `direction`으로 바꿀 때, 표면이 서로 뚫고 지나가지 않는 가장 큰 비율 s ∈ (0, 1].
function safe_step(system::MovingSystem, state, direction)
    if isempty(system.contacts)
        return 1.0
    end
    size_m = minimum(surface -> surface.size_m, values(system.surfaces))
    before = Dict(part => MovedSurface(surface, part_displacement(system, state, part)).points for (part, surface) in system.surfaces)
    moves = Dict(part => sub3.(MovedSurface(surface, part_displacement(system, direction, part)).points, surface.points) for (part, surface) in system.surfaces)
    move_m = maximum(part_moves -> maximum(norm3, part_moves), values(moves))
    if move_m <= SAFE_MOVE_RATIO * size_m
        return 1.0
    end
    # 가장 긴 부품의 길이보다 멀리 움직이지도 않는다.
    longest = min(1.0, longest_side(system.parts) / move_m)
    # 지나가는 자리가 상대 부품이 지나가는 상자와 겹치는 점만 본다.
    near = map(system.contacts) do contact
        a, b = contact.part_a, contact.part_b
        swept_a, swept_b = swept_boxes(before[a], moves[a], longest, size_m), swept_boxes(before[b], moves[b], longest, size_m)
        return chosen_points(system.surfaces[a], swept_a, joined_box(swept_b)), chosen_points(system.surfaces[b], swept_b, joined_box(swept_a))
    end
    function depth_at(s)
        trial = state .+ s .* direction
        return maximum(zip(system.contacts, near)) do (contact, (a, b))
            points = find_moving_contacts(a, b, part_displacement(system, trial, contact.part_a), part_displacement(system, trial, contact.part_b);
                                          reach_m=0.0, with_curvature=false)
            return maximum(point -> -point.gap_m, points; init=0.0)
        end
    end
    count = ceil(Int, longest * move_m / (SAFE_MOVE_RATIO * size_m))
    allowed_m = depth_at(0.0) + NEW_PENETRATION_RATIO * size_m
    for k in 1:count
        if depth_at(longest * k / count) > allowed_m
            # 막 닿은 자리를 이분법으로 찾는다. 조금 파고든 쪽을 써야 그 점이 다음 반복에서 민다.
            low, high = longest * (k - 1) / count, longest * k / count
            for _ in 1:TOUCH_BISECTIONS
                middle = (low + high) / 2
                if depth_at(middle) > allowed_m
                    high = middle
                else
                    low = middle
                end
            end
            return high
        end
    end
    return longest
end

longest_side(parts::Vector{SolidPart}) = maximum(part -> maximum(box_extent(bounding_box(part.problem.mesh.shape))), parts)

largest_node_move(direction) = maximum(k -> norm(view(direction, (3 * k - 2):(3 * k))), 1:(length(direction) ÷ 3))

# 점마다 처음 자리와 `ratio`만큼 움직인 자리를 담는 상자. `margin_m`만큼 넓힌다.
swept_boxes(points, moves, ratio, margin_m) = map(points, moves) do x, move
    moved = add3(x, scale3(move, ratio))
    return min.(x, moved) .- margin_m, max.(x, moved) .+ margin_m
end

joined_box(boxes) = (reduce((a, b) -> min.(a, b), first.(boxes)), reduce((a, b) -> max.(a, b), last.(boxes)))

# 상자가 `box`와 겹치는 표면 점만 고른 표면.
function chosen_points(surface::SurfacePoints, boxes, box)
    chosen = findall(((lo, hi),) -> all(lo .<= box[2]) && all(hi .>= box[1]), boxes)
    pick(values) = values[chosen]
    return SurfacePoints(surface.locator, pick(surface.positions), pick(surface.points), pick(surface.normals), pick(surface.weights_m2),
                         pick(surface.values), pick(surface.gradients), surface.size_m)
end

# 전체 접선 강성의 자리와 소거 순서. 새로운 요소 쌍이 가까워지면 다시 정한다.
mutable struct MovingPattern{S <: AbstractLinearSolver}
    const solver::S
    groups::Set{Vector{Int}}
    matrix::SparseMatrixCSC{Float64, Int}
    tangent_solver::Union{Nothing, TangentSolver}
end

MovingPattern(solver::AbstractLinearSolver) = MovingPattern(solver, Set{Vector{Int}}(), spzeros(0, 0), nothing)

# 접촉의 스프링을 뺀 접선 강성: 부품, 약한 스프링, 접촉력의 방향이 바뀌는 효과.
function fill_tangent!(pattern::MovingPattern, system::MovingSystem, part_stiffness, blocks; with_bending::Bool=true)
    groups = Set(rows.nodes for rows in [[block.rows for block in blocks]; system.bonded_rows])
    if pattern.tangent_solver === nothing || !issubset(groups, pattern.groups)
        base_groups = reduce(vcat, [numbering.element_nodes_of for numbering in system.numberings])
        pattern.groups = groups
        pattern.matrix = stiffness_pattern([base_groups; system.tied_nodes; collect(groups)], sum(numbering -> numbering.node_count, system.numberings))
        pattern.tangent_solver = TangentSolver(pattern.solver, elimination_plan(pattern.solver, pattern.matrix), nothing)
    end
    fill!(nonzeros(pattern.matrix), 0.0)
    add_sparse_entries!(pattern.matrix, blockdiag(part_stiffness...))
    add_sparse_entries!(pattern.matrix, blockdiag(system.springs...))
    add_sparse_entries!(pattern.matrix, blockdiag(system.ties...))
    if with_bending
        for block in blocks
            add_element_stiffness!(pattern.matrix, block.rows.nodes, block.bending)
        end
    end
    return pattern
end

# 지금 자리에서 편 문제의 변위 변화 Δu: 부품은 접선 강성으로, 틈은 g₀ + r · Δu로 두고 작은 변형의 접촉을 푼다 (`minimize_contact_energy!`).
# 어느 점이 미는지를 그 안에서 정하므로, 강성을 다시 만들 때마다 닿은 점이 모두 떨어졌다 붙었다 하지 않는다.
# 접선 강성이 양의 정부호가 아니어서 풀 수 없으면 `nothing`이다. 굽은 면에 놓인 점은 접촉력 때문에 옆으로 굴러 내리려 하므로
# (`ContactBlock`의 `bending`) 그럴 수 있다. 그때는 그 항을 빼고 다시 푼다.
function moving_direction(pattern::MovingPattern, system::MovingSystem, residual, blocks, state)
    size_u = length(residual)
    bonded = map(system.bonded_rows) do rows
        return ContactRows(rows.nodes, rows.rows, gaps_at(rows, state), rows.springs, rows.kind, rows.friction_coefficient, rows.shifts)
    end
    linear = ContactSystem(pattern.matrix, zeros(size_u, 0), zeros(0, 0), [[block.rows for block in blocks]; bonded])
    direction = zeros(size_u)
    limits_n = [zeros(0) for _ in linear.rows]
    try
        minimize_contact_energy!(direction, linear, -residual, false, limits_n, pattern.tangent_solver, 60, 1e-8; direction_tolerance=EXACT_DIRECTION_TOLERANCE)
    catch failure
        # 특이 행렬은 factorize_stiffness가 ArgumentError로, 줄어들지 않는 에너지는 ErrorException으로 알린다.
        if failure isa Union{ArgumentError, ErrorException}
            pattern.tangent_solver.last_factored = nothing
            return nothing
        end
        rethrow()
    end
    return all(isfinite, direction) ? direction : nothing
end

# 하중 한 걸음의 첫 어림이 움직여도 되는 거리 / 가장 긴 부품의 길이. 더 멀면 뉴턴 반복이 엉뚱한 자리를 헤매기 쉽다.
const FIRST_MOVE_RATIO = 0.2
# 첫 어림의 거리가 하중에 꼭 비례하지는 않으므로 한 번에 이보다 작게 줄이지 않는다.
const SMALLEST_STEP_CUT = 0.05
# 한 걸음이 풀리면 다음 걸음을 이만큼 늘린다. 너무 길면 첫 어림이 다시 줄인다.
const STEP_GROWTH = 2.0

"""
    solve_moving_contact(parts, contacts; bonded=ContactPair[], load_factors=[1.0], solver=MultifrontalLDLT(), max_iterations=15,
                         residual_tolerance=1e-6, max_cuts=12) -> ContactHistory

부품이 많이 휘거나 미끄러지는 접촉의 평형을 큰 변형으로 푼다 (St. Venant–Kirchhoff, `solve_large_deformation`과 같은 식):

    r(u) = f_int(u) − λ f_ext + Σ_접촉 ∫ ε min(g, 0) ∂g/∂u dA = 0,   g(X) = (x_A(X) − y) · n

y는 변형한 B의 표면에서 x_A에 가장 가까운 점, n은 그 자리의 바깥 법선이다. 뉴턴 반복마다 y를 다시 찾으므로 접촉 자리가 얼마든지 옮겨 갈 수 있다.
dA는 변형하기 전의 넓이다. `bonded`는 붙어 있는 접촉 (`find_contact`의 `kind=:bonded`)이다.

하중과 정해진 변위에 `load_factors`의 값을 차례로 곱한다. 한 걸음의 첫 어림 (선형 해)이 가장 긴 부품의 $(FIRST_MOVE_RATIO)배보다 멀리 움직이면
그만큼 하중을 나눈다. `max_iterations`번 안에 수렴하지 않아도 반으로 나눈다 (`max_cuts`번까지).
뉴턴 반복마다 지금 자리에서 편 접촉 문제를 끝까지 풀고 (`moving_direction`), 표면이 서로 뚫고 지나가지 않는 만큼만 움직인다 (`safe_step`).
수렴: ‖r‖ ≤ tol (‖λ f_ext‖ + ‖받침의 반력‖ + ‖접촉력‖). 마찰과 볼트는 다루지 않는다.
"""
function solve_moving_contact(parts::Vector{SolidPart}, contacts::Vector{MovingContact}; bonded::Vector{ContactPair}=ContactPair[],
                              load_factors::AbstractVector{<:Real}=[1.0], solver::AbstractLinearSolver=MultifrontalLDLT(),
                              max_iterations::Integer=15, residual_tolerance::Real=1e-6, max_cuts::Integer=12)
    if isempty(load_factors) || !all(isfinite, load_factors)
        throw(ArgumentError("load_factors needs at least one finite number, got $(load_factors)"))
    end
    if any(pair -> pair.kind != :bonded, bonded)
        throw(ArgumentError("bonded takes only contacts of kind :bonded"))
    end
    numberings = part_numberings(parts)
    ties = [cut_ties(part.problem, numbering) for (part, numbering) in zip(parts, numberings)]
    used = unique(part for contact in contacts for part in (contact.part_a, contact.part_b))
    bonded_rows = [contact_rows(pair, numberings) for pair in bonded]
    system = MovingSystem(parts, contacts, Dict(part => SurfacePoints(parts[part]) for part in used), numberings,
                          [free_dof_map(part.problem) for part in parts], [weak_springs(part) for part in parts],
                          first.(ties), reduce(vcat, last.(ties)),
                          reduce(vcat, bonded_rows; init=ContactRows[]))
    state = zeros(sum(length ∘ dof_range, numberings))
    steps = ContactSolution[]
    reached, step_size = 0.0, 1.0
    cuts = 0
    for factor in load_factors
        iterations, step_count = 0, 0
        start = reached
        progress = 0.0
        while progress < 1
            next = min(1.0, progress + step_size)
            next = 1 - next < 1e-9 ? 1.0 : next
            target = start + next * (factor - start)
            trial, used_iterations, shorter = with_blas_threads(Threads.nthreads()) do
                equilibrium(system, state, target, solver, max_iterations, residual_tolerance)
            end
            iterations += used_iterations
            if trial === nothing && shorter < 1
                step_size = (next - progress) * shorter
                continue
            elseif trial === nothing
                cuts += 1
                if cuts > max_cuts
                    throw(ErrorException("moving contact did not converge at load factor $(target) after $(max_cuts) step cuts"))
                end
                step_size = (next - progress) / 2
                continue
            end
            state, progress = trial, next
            step_count += 1
            step_size = min(1.0, STEP_GROWTH * step_size)
        end
        reached = Float64(factor)
        push!(steps, moving_solution(system, bonded, bonded_rows, reached, state, step_count, iterations))
    end
    return ContactHistory(steps, Float64.(load_factors), BoltSection[], Float64[], [Float64[] for _ in steps])
end

# 부품에 작용하는 힘의 크기: 하중, 온도, 받침의 반력. 정해진 변위의 f_pen은 그 자체로는 아주 크므로 (벌칙 강성 × 변위) 반력 K_pen u − λ f_pen만 센다.
function acting_force_size(system::MovingSystem, state, load_factor)
    return sum(enumerate(system.parts)) do (number, part)
        problem = part.problem
        reaction = problem.penalty_stiffness * part_displacement(system, state, number) .- load_factor .* problem.penalty_force
        rounding = ROUNDING_FORCE_RATIO * norm(problem.penalty_force)
        return abs(load_factor) * (norm(problem.external_force) + norm(problem.thermal_force)) + norm(reaction) + rounding
    end
end

# f_pen의 이 비율은 언제나 힘의 크기에 넣는다. 수렴 한도를 곱하면 약 1e-14로, f_pen을 더하고 뺄 때 남는 반올림 오차의 크기다.
const ROUNDING_FORCE_RATIO = 1e-8

# 하중 배율 `target`의 평형을 `state`에서 시작해 찾는다. (상태 또는 `nothing`, 반복 수, 하중 걸음을 줄일 비율)을 돌려준다.
# 비율이 1보다 작으면 첫 어림이 너무 멀리 움직여서 풀지 않은 것이다.
function equilibrium(system::MovingSystem, state, target, solver, max_iterations, tolerance)
    state = copy(state)
    change = zeros(length(state))
    pattern = MovingPattern(solver)
    for iteration in 1:max_iterations
        assembled = map(eachindex(system.parts)) do number
            problem = system.parts[number].problem
            stiffness, force = assemble_after_change(problem, part_displacement(system, state, number), part_displacement(system, change, number),
                                                     system.maps[number]; load_factor=target)
            return stiffness, force .+ prescribed_change(problem, target)
        end
        blocks = contact_blocks(system, contacts_at(system, state))
        residual = parts_residual(system, state, target, last.(assembled))
        total = copy(residual)
        contact_size = 0.0
        for rows in [[block.rows for block in blocks]; system.bonded_rows]
            gaps = rows.kind == :bonded ? gaps_at(rows, state) : rows.gaps_m
            force = transpose(rows.rows) * row_forces(rows, gaps, nothing)
            contact_size += norm(force)
            view(total, patch_dofs(rows)) .+= force
        end
        size_now = norm(total)
        if !isfinite(size_now)
            return nothing, iteration, 1.0
        elseif size_now <= tolerance * max(acting_force_size(system, state, target) + contact_size, floatmin())
            return state, iteration - 1, 1.0
        end
        direction = nothing
        for with_bending in (true, false)
            fill_tangent!(pattern, system, first.(assembled), blocks; with_bending=with_bending)
            direction = moving_direction(pattern, system, residual, blocks, state)
            if direction !== nothing
                break
            end
        end
        if direction === nothing
            return nothing, iteration, 1.0
        end
        ratio = FIRST_MOVE_RATIO * longest_side(system.parts) / largest_node_move(direction)
        if iteration == 1 && ratio < 0.99
            return nothing, iteration, max(ratio, SMALLEST_STEP_CUT)
        end
        change = safe_step(system, state, direction) .* direction
        state .+= change
    end
    return nothing, max_iterations, 1.0
end

# 마지막 자리의 접촉을 `ContactSummary`로 정리한다: 처음 틈을 조정해서 `contact_summary`가 지금의 틈 g를 그대로 읽게 한다.
function moving_solution(system::MovingSystem, bonded, bonded_rows, load_factor, state, load_steps, iterations)
    solutions = [SolidSolution(part.problem, part_displacement(system, state, number), true, load_steps, iterations)
                 for (number, part) in enumerate(system.parts)]
    summaries = [contact_summary(pair, rows, state) for (pair, rows) in zip(bonded, bonded_rows)]
    for (contact, points) in zip(system.contacts, contacts_at(system, state; with_curvature=false))
        push!(summaries, moving_summary(system, contact, points, state))
    end
    pulls = [resultant_size(part, system.springs[number] * state[dof_range(system.numberings[number])]) for (number, part) in enumerate(system.parts)]
    return ContactSolution(system.parts, solutions, summaries, pulls ./ force_scale(system.parts, summaries, load_factor), iterations)
end

function moving_summary(system::MovingSystem, contact::MovingContact, points, state)
    surface = system.surfaces[contact.part_a]
    of_pair = Dict{NTuple{2, Int}, Vector{SurfaceContact}}()
    for point in points
        push!(get!(() -> SurfaceContact[], of_pair, (surface.positions[point.point_a], point.position_b)), point)
    end
    patches = ContactPatch[]
    all_rows = ContactRows[]
    for key in sort!(collect(keys(of_pair)))
        members = of_pair[key]
        chosen = [member.point_a for member in members]
        # A에서 B로 향하는 방향은 B의 바깥 법선의 반대다.
        patch = ContactPatch(key..., surface.points[chosen], [scale3(member.normal, -1.0) for member in members], [member.gap_m for member in members],
                             surface.weights_m2[chosen], reduce(hcat, surface.values[chosen]), reduce(hcat, [member.values_b for member in members]),
                             surface.normals[chosen], [member.point_b for member in members], [member.outward_b for member in members])
        push!(patches, patch)
    end
    pair = ContactPair(contact.part_a, contact.part_b, :frictionless, contact.stiffness_pa_m, 0.0, patches)
    for rows in contact_rows(pair, system.numberings)
        rows.gaps_m .-= gap_changes(rows, state)
        push!(all_rows, rows)
    end
    return contact_summary(pair, all_rows, state)
end
