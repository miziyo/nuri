# STEP 입체 (B-rep)를 닫힌 삼각형 표면으로 바꾸고 부호 거리 도형으로 쓴다.
# 면마다 바탕 곡면을 남겨 두어, 세분화가 정확한 곡률과 진짜 모서리를 안다.

"""
    StepFace(id, surface, same_normal, name)

STEP 면 하나. `id`는 파일의 기록 번호, `name`은 파일에 적힌 이름 (없으면 빈 글자), `same_normal`은 바깥 법선이 S_u × S_v와 같은 쪽인지다.
"""
struct StepFace
    id::Int
    surface::StepSurface
    same_normal::Bool
    name::String
end

"""
    StepSolid

STEP 입체 하나. 거리는 `mesh` (닫힌 삼각형 표면, 곡면과의 차이는 `tolerance_m` 이하)로 구한다.

- `faces`: 바탕 곡면을 가진 면 목록.
- `triangle_face`, `triangle_parameters`: 삼각형마다 면 번호와 꼭짓점의 (u, v).
- `name`: 파일에 적힌 입체 이름.
"""
struct StepSolid <: Shape
    name::String
    mesh::TriangleMesh
    faces::Vector{StepFace}
    triangle_face::Vector{Int}
    triangle_parameters::Vector{NTuple{3, Point2}}
    tolerance_m::Float64
end

"""
    signed_distance(solid::StepSolid, x)

φ(x) = ±min_t |x − p_t(x)|. 삼각형 표면까지의 거리이므로 참값과의 차이는 `tolerance_m` 수준이다.
"""
signed_distance(solid::StepSolid, x) = signed_distance(solid.mesh, x)
bounding_box(solid::StepSolid) = bounding_box(solid.mesh)
enclosed_volume(solid::StepSolid) = enclosed_volume(solid.mesh)
surface_area(solid::StepSolid) = surface_area(solid.mesh)

# 삼각형 위의 점에서 바탕 곡면의 (u, v): 무게중심 좌표로 보간한다.
function parameters_on_triangle(solid::StepSolid, triangle_index::Int, point::Point3)
    triangle = solid.mesh.triangles[triangle_index]
    a = solid.mesh.vertices[triangle[1]]
    ab = sub3(solid.mesh.vertices[triangle[2]], a)
    ac = sub3(solid.mesh.vertices[triangle[3]], a)
    weight_b, weight_c = least_squares_step(ab, ac, sub3(point, a))
    uv = solid.triangle_parameters[triangle_index]
    return uv[1] .+ weight_b .* (uv[2] .- uv[1]) .+ weight_c .* (uv[3] .- uv[1])
end

# x에서 tolerance_m 안에 있는 면마다 가장 가까운 삼각형과 점을 모은다.
function near_faces(solid::StepSolid, x, tolerance_m::Real)
    nearest = Dict{Int, Tuple{Float64, Int, Point3}}()
    # 삼각형 표면 자체가 tolerance만큼 어긋날 수 있어 그만큼 넓게 본다.
    radius = tolerance_m + solid.tolerance_m
    visit_near_triangles(solid.mesh.tree, solid.mesh.vertices, solid.mesh.triangles, point3(x), radius) do triangle, point, squared
        face = solid.triangle_face[triangle]
        if !haskey(nearest, face) || squared < nearest[face][1]
            nearest[face] = (squared, triangle, point)
        end
    end
    return nearest
end

# 두 면의 법선이 이 각보다 작게 꺾이면 한 조각으로 본다 (나뉜 원기둥, 접하는 필렛).
const SMOOTH_JOINT_COSINE = cosd(15.0)

"""
    surface_patch_count(solid::StepSolid, x, tolerance_m)

`x` 근처의 매끄러운 조각 수. CAD는 원기둥을 두 면으로 나누고 필렛을 평면에 접하게 붙이므로,
법선이 15° 안으로 같은 면들은 한 조각으로 센다.
"""
function surface_patch_count(solid::StepSolid, x, tolerance_m::Real)
    normals = Point3[]
    for (face_index, (_, triangle, point)) in near_faces(solid, x, tolerance_m)
        face = solid.faces[face_index]
        normal = surface_normal(face.surface, parameters_on_triangle(solid, triangle, point)...)
        if norm3(normal) <= 0
            continue
        end
        if !face.same_normal
            normal = scale3(normal, -1.0)
        end
        if !any(other -> dot3(other, normal) >= SMOOTH_JOINT_COSINE, normals)
            push!(normals, normal)
        end
    end
    return length(normals)
end

"""
    patch_curvature(solid::StepSolid, x, tolerance_m)

`x` 근처 면들의 바탕 곡면 곡률 |κ₁ + κ₂| 가운데 가장 큰 값 (1/m). 삼각형이 아니라 곡면 식으로 구한다.
"""
function patch_curvature(solid::StepSolid, x, tolerance_m::Real)
    largest = 0.0
    for (face_index, (_, triangle, point)) in near_faces(solid, x, tolerance_m)
        surface = solid.faces[face_index].surface
        largest = max(largest, surface_curvature(surface, parameters_on_triangle(solid, triangle, point)...))
    end
    return largest
end

# --- 위상 → 삼각형 --------------------------------------------------------------

# 곡면 모형이 닫혀 있지 않다. 허용 오차를 줄여도 닫히지 않으므로 다시 하지 않는다.
struct OpenSurfaceError <: Exception
    message::String
end

Base.showerror(io::IO, error::OpenSurfaceError) = print(io, "OpenSurfaceError: ", error.message)

# 입체 하나를 만드는 동안의 상태. 모서리 꺾은선은 한 번만 만들어 이웃 면이 같이 쓴다.
struct SolidBuilder
    file::StepFile
    units::StepUnits
    tolerance_m::Float64
    vertices::MeshVertices
    vertex_ids::Dict{Int, Int}
    merged_vertices::Dict{NTuple{3, Int}, Int}
    merge_distance_m::Float64
    edge_polylines::Dict{Int, Vector{Int}}
    polylines_between::Dict{NTuple{2, Int}, Vector{Vector{Int}}}
end

# 꼭짓점을 합치는 거리 (크기에 대한 비율). 곡면 모형은 면마다 꼭짓점을 따로 적어 어긋남이 더 크다.
const VERTEX_MERGE_RATIO = 1e-7
const SURFACE_MERGE_RATIO = 1e-5

function SolidBuilder(file::StepFile, units::StepUnits, tolerance_m::Float64, merge_distance_m::Float64)
    return SolidBuilder(file, units, tolerance_m, MeshVertices(Point3[]), Dict{Int, Int}(), Dict{NTuple{3, Int}, Int}(),
                        merge_distance_m, Dict{Int, Vector{Int}}(), Dict{NTuple{2, Int}, Vector{Vector{Int}}}())
end

# 같은 자리의 꼭짓점은 하나로 합친다 (면마다 꼭짓점을 따로 적는 파일이 있다).
function merged_vertex!(builder::SolidBuilder, point::Point3)
    key = ntuple(axis -> round(Int, point[axis] / builder.merge_distance_m), 3)
    for shift_x in -1:1, shift_y in -1:1, shift_z in -1:1
        found = get(builder.merged_vertices, key .+ (shift_x, shift_y, shift_z), 0)
        if found != 0 && norm3(sub3(builder.vertices.points[found], point)) <= builder.merge_distance_m
            return found
        end
    end
    vertex = add_vertex!(builder.vertices, point)
    builder.merged_vertices[key] = vertex
    return vertex
end

function vertex_index!(builder::SolidBuilder, reference::StepReference)
    return get!(builder.vertex_ids, reference.id) do
        record = main_record(builder.file, reference)
        merged_vertex!(builder, read_point(builder.file, builder.units, record.arguments[end]))
    end
end

"""
    edge_polyline!(builder, reference) -> Vector{Int}

EDGE_CURVE의 꼭짓점 번호 꺾은선 (시작 꼭짓점 → 끝 꼭짓점). 같은 두 꼭짓점 사이에 같은 모양의 꺾은선이 이미 있으면
그것을 쓴다 (면마다 모서리를 따로 적는 파일도 닫힌 표면이 되게).
"""
function edge_polyline!(builder::SolidBuilder, reference::StepReference)
    if haskey(builder.edge_polylines, reference.id)
        return builder.edge_polylines[reference.id]
    end
    record = find_record(step_records(builder.file, reference), "EDGE_CURVE")
    if record === nothing
        unsupported_entity("edge", reference, step_records(builder.file, reference))
    end
    first_vertex = vertex_index!(builder, record.arguments[2])
    last_vertex = vertex_index!(builder, record.arguments[3])
    curve = curve_through(read_curve(builder.file, builder.units, record.arguments[4]), builder.vertices.points[first_vertex])
    same_sense = is_true(record.arguments[5])
    # 곡선 방향이 모서리와 반대면 거꾸로 만든 뒤 뒤집는다.
    from = same_sense ? first_vertex : last_vertex
    to = same_sense ? last_vertex : first_vertex
    points = curve_polyline(curve, builder.vertices.points[from], builder.vertices.points[to], from == to, builder.tolerance_m)
    if !same_sense
        reverse!(points)
    end
    polyline = find_same_polyline(builder, first_vertex, last_vertex, points)
    if polyline === nothing
        inner = [add_vertex!(builder.vertices, point) for point in points[2:(end - 1)]]
        polyline = length(points) == 1 ? [first_vertex] : vcat(first_vertex, inner, last_vertex)
        push!(get!(builder.polylines_between, minmax(first_vertex, last_vertex), Vector{Int}[]), polyline)
    end
    builder.edge_polylines[reference.id] = polyline
    return polyline
end

# 간격 띄운 곡선을 반대쪽으로 쓰는 파일이 있다. 모서리의 꼭짓점이 놓인 쪽을 고른다.
curve_through(curve::StepCurve, point::Point3) = curve
function curve_through(curve::OffsetCurve, point::Point3)
    opposite = OffsetCurve(curve.base, -curve.distance_m, curve.reference_direction)
    miss(candidate) = norm3(sub3(curve_point(candidate, curve_parameter(candidate, point)), point))
    return miss(opposite) < miss(curve) ? opposite : curve
end

function find_same_polyline(builder::SolidBuilder, first_vertex::Int, last_vertex::Int, points::Vector{Point3})
    candidates = get(builder.polylines_between, minmax(first_vertex, last_vertex), nothing)
    if candidates === nothing || length(points) < 2
        return nothing
    end
    # 모서리 길이의 1/4 자리를 본다: 원처럼 닫힌 곡선도 도는 방향까지 구별된다.
    probe = points[1 + max(1, (length(points) - 1) ÷ 4)]
    limit = 2 * builder.tolerance_m
    for candidate in candidates
        for polyline in (candidate, reverse(candidate))
            if polyline[1] != first_vertex || polyline[end] != last_vertex
                continue
            end
            positions = builder.vertices.points[polyline]
            quarter = positions[1 + max(1, (length(positions) - 1) ÷ 4)]
            same_shape = distance_to_polyline(probe, positions) <= limit && distance_to_polyline(quarter, points) <= limit
            middle = points[1 + (length(points) - 1) ÷ 2]
            same_direction = norm3(sub3(quarter, probe)) <= norm3(sub3(positions[end - max(1, (length(positions) - 1) ÷ 4)], probe)) || length(points) == 2
            if same_shape && same_direction && distance_to_polyline(middle, positions) <= limit
                return polyline
            end
        end
    end
    return nothing
end

distance_to_polyline(p::Point3, points) =
    minimum(distance_to_segment(p, points[index], points[index + 1]) for index in 1:(length(points) - 1))

# 고리 하나를 (모서리 번호, 방향) 목록과 꺾은선으로 읽는다.
struct LoopEdge
    edge_id::Int
    forward::Bool
    polyline::Vector{Int}
end

function read_loop_edges!(builder::SolidBuilder, reference::StepReference, keep_direction::Bool)
    record = main_record(builder.file, reference)
    edges = LoopEdge[]
    if record.name == "VERTEX_LOOP"
        # 원뿔 꼭짓점이나 구의 한 점. 경계 길이가 없으므로 버린다 (특이점은 곡면이 안다).
        return edges
    elseif record.name == "POLY_LOOP"
        corners = [merged_vertex!(builder, read_point(builder.file, builder.units, point)) for point in record.arguments[2]]
        for index in eachindex(corners)
            following = corners[mod1(index + 1, length(corners))]
            if corners[index] != following
                push!(edges, LoopEdge(0, true, [corners[index], following]))
            end
        end
    elseif record.name == "EDGE_LOOP"
        for oriented in record.arguments[2]
            oriented_record = main_record(builder.file, oriented)
            edge = oriented_record.arguments[4]
            forward = is_true(oriented_record.arguments[5])
            polyline = edge_polyline!(builder, edge)
            push!(edges, LoopEdge(edge.id, forward, forward ? polyline : reverse(polyline)))
        end
    else
        unsupported_entity("loop", reference, [record])
    end
    if !keep_direction
        edges = [LoopEdge(edge.edge_id, !edge.forward, reverse(edge.polyline)) for edge in reverse(edges)]
    end
    return edges
end

"""
    remove_seams(loops) -> Vector{Vector{Int}}

같은 면이 양쪽 방향으로 두 번 쓰는 모서리 (이음선)를 빼고 남은 모서리를 다시 고리로 잇는다.
이음선에 닿으면 짝이 되는 모서리의 다음으로 건너간다. 원기둥 옆면은 원 두 개, 온전한 구는 고리 없음이 된다.
"""
function remove_seams(loops::Vector{Vector{LoopEdge}})
    edges = LoopEdge[]
    following = Int[]
    for loop in loops
        start = length(edges)
        for position in eachindex(loop)
            push!(edges, loop[position])
            push!(following, start + mod1(position + 1, length(loop)))
        end
    end
    mate = zeros(Int, length(edges))
    for first in eachindex(edges)
        for second in (first + 1):length(edges)
            if edges[first].edge_id != 0 && mate[first] == 0 && mate[second] == 0 &&
               edges[first].edge_id == edges[second].edge_id && edges[first].forward != edges[second].forward
                mate[first] = second
                mate[second] = first
            end
        end
    end
    visited = falses(length(edges))
    result = Vector{Int}[]
    for start in eachindex(edges)
        if visited[start] || mate[start] != 0
            continue
        end
        vertices = Int[]
        current = start
        while !visited[current]
            visited[current] = true
            append!(vertices, edges[current].polyline[1:(end - 1)])
            current = following[current]
            hops = 0
            while mate[current] != 0
                current = following[mate[current]]
                hops += 1
                if hops > 2 * length(edges)
                    throw(FaceMeshError("face boundary cannot be reconnected after removing seams"))
                end
            end
        end
        # 이어진 같은 번호를 합친다.
        compact = [vertices[index] for index in eachindex(vertices) if vertices[index] != vertices[mod1(index + 1, length(vertices))]]
        if length(compact) >= 3
            push!(result, compact)
        end
    end
    return result
end

# 면의 경계에 쓰인 모서리의 (번호, 방향). 두 번 쓰는 이음선은 뺀다.
function boundary_uses(file::StepFile, face::StepReference)
    uses = Tuple{Int, Bool}[]
    for bound in main_record(file, face).arguments[2]
        bound_record = main_record(file, bound)
        loop = main_record(file, bound_record.arguments[2])
        if loop.name == "EDGE_LOOP"
            for oriented in loop.arguments[2]
                record = main_record(file, oriented)
                push!(uses, (record.arguments[4].id, is_true(record.arguments[5]) == is_true(bound_record.arguments[3])))
            end
        end
    end
    return filter(use -> count(other -> other[1] == use[1], uses) == 1, uses)
end

"""
    turned_faces(file, faces) -> Set{Int}

경계의 방향이 이웃과 어긋나게 적힌 면의 번호. 이웃한 두 면은 같이 쓰는 모서리를 서로 반대 방향으로 지나야 한다.
OpenCASCADE는 축의 밑동을 빙 두른 오목한 둥글기의 경계를 거꾸로 적는다. 그대로 읽으면 원환면의 반대쪽을 면으로 본다.
이어진 면을 두 편으로 나누고, 수가 적은 편을 거꾸로 적힌 것으로 본다. 수가 같으면 고치지 않는다.
"""
function turned_faces(file::StepFile, faces)
    plain = [face for face in faces if main_record(file, face).name in ("ADVANCED_FACE", "FACE_SURFACE")]
    users = Dict{Int, Vector{Tuple{Int, Bool}}}()
    for (index, face) in enumerate(plain), (edge, forward) in boundary_uses(file, face)
        push!(get!(users, edge, Tuple{Int, Bool}[]), (index, forward))
    end
    neighbors = [Tuple{Int, Bool}[] for _ in plain]
    for pair in values(users)
        if length(pair) == 2
            (a, forward_a), (b, forward_b) = pair
            push!(neighbors[a], (b, forward_a == forward_b))
            push!(neighbors[b], (a, forward_a == forward_b))
        end
    end
    side = zeros(Int, length(plain))
    turned = Set{Int}()
    for start in eachindex(plain)
        if side[start] != 0
            continue
        end
        side[start] = 1
        group = [start]
        for current in group, (other, conflict) in neighbors[current]
            if side[other] == 0
                side[other] = conflict ? -side[current] : side[current]
                push!(group, other)
            end
        end
        odd = filter(index -> side[index] == -1, group)
        if 2 * length(odd) > length(group)
            odd = setdiff(group, odd)
        elseif 2 * length(odd) == length(group)
            continue
        end
        union!(turned, [plain[index].id for index in odd])
    end
    return turned
end

function read_face!(builder::SolidBuilder, reference::StepReference; is_turned::Bool=false)
    file = builder.file
    record = main_record(file, reference)
    if record.name == "ORIENTED_FACE"
        face, triangles = read_face!(builder, record.arguments[end - 1])
        if is_true(record.arguments[end])
            return face, triangles
        end
        return StepFace(face.id, face.surface, !face.same_normal, face.name), triangles
    end
    # 'NONE'은 이름이 없다는 뜻으로 쓰는 CAD가 있다.
    name = record.arguments[1] isa AbstractString && record.arguments[1] != "NONE" ? String(record.arguments[1]) : ""
    loops = Vector{LoopEdge}[]
    bounds = record.arguments[2]
    if record.name in ("ADVANCED_FACE", "FACE_SURFACE")
        surface, surface_sense = read_surface(file, builder.units, record.arguments[3])
        same_normal = is_true(record.arguments[4]) == surface_sense
    elseif record.name == "FACE"
        # 평면 다각형 면 (FACETED_BREP): 평면은 첫 고리의 넓이 벡터로 정한다.
        first_bound = main_record(file, bounds[1])
        corners = [builder.vertices.points[edge.polyline[1]] for edge in read_loop_edges!(builder, first_bound.arguments[2], is_true(first_bound.arguments[3]))]
        surface = PlaneSurface(AxisFrame(corners[1], polygon_normal(corners), nothing))
        same_normal = true
    else
        unsupported_entity("face", reference, [record])
    end
    for bound in bounds
        bound_record = main_record(file, bound)
        # 자연 법선 쪽에서 볼 때 면이 왼쪽에 오도록, 면 방향이 반대면 고리도 뒤집는다.
        keep_direction = (is_true(bound_record.arguments[3]) == same_normal) != is_turned
        push!(loops, read_loop_edges!(builder, bound_record.arguments[2], keep_direction))
    end
    boundary = remove_seams(loops)
    if isempty(boundary) && any(!isempty, loops) && !is_closed_surface(surface)
        # 모든 고리가 허용 오차보다 작게 줄어든 면은 넓이가 없다.
        return StepFace(reference.id, surface, same_normal, name), FaceTriangles(surface, NTuple{3, Int}[], NTuple{3, Point2}[])
    end
    triangles = try
        mesh_face(surface, boundary, builder.vertices, builder.tolerance_m)
    catch error
        if error isa FaceMeshError
            throw(FaceMeshError("face #$(reference.id): $(error.message)"))
        end
        rethrow()
    end
    return StepFace(reference.id, triangles.surface, same_normal, name), triangles
end

function is_closed_surface(surface::StepSurface)
    period_u, period_v = surface_periods(surface)
    return (period_u > 0 && period_v > 0) || length(surface_poles(surface)) == 2
end

function polygon_normal(corners::Vector{Point3})
    total = (0.0, 0.0, 0.0)
    for index in 2:(length(corners) - 1)
        total = add3(total, cross3(sub3(corners[index], corners[1]), sub3(corners[index + 1], corners[1])))
    end
    return total
end

"""
    count_open_edges(triangles) -> Int

닫힌 표면이면 방향 있는 변 (a, b)마다 (b, a)가 같은 수만큼 있다. 짝이 없는 변의 수를 센다.
"""
function count_open_edges(triangles::Vector{NTuple{3, Int}})
    balance = Dict{NTuple{2, Int}, Int}()
    for triangle in triangles
        for index in 1:3
            a = triangle[index]
            b = triangle[next_corner(index)]
            key = minmax(a, b)
            balance[key] = get(balance, key, 0) + (a < b ? 1 : -1)
        end
    end
    return count(!=(0), values(balance))
end

# 껍질 하나의 면 목록. ORIENTED_CLOSED_SHELL의 방향은 부피 부호로 다시 정하므로 보지 않는다.
function shell_faces(file::StepFile, reference::StepReference)
    record = main_record(file, reference)
    if record.name in ("ORIENTED_CLOSED_SHELL", "ORIENTED_OPEN_SHELL")
        return shell_faces(file, record.arguments[3])
    elseif record.name in ("CLOSED_SHELL", "OPEN_SHELL", "CONNECTED_FACE_SET")
        return record.arguments[2]
    end
    unsupported_entity("shell", reference, [record])
end

# 입체 기록의 (바깥 껍질, 속 빈 껍질들)
function solid_shells(file::StepFile, reference::StepReference)
    records = step_records(file, reference)
    voids = find_record(records, "BREP_WITH_VOIDS")
    record = voids === nothing ? records[1] : voids
    if voids !== nothing && length(voids.arguments) >= 3
        return [record.arguments[2], record.arguments[3]...]
    elseif record.name in ("MANIFOLD_SOLID_BREP", "FACETED_BREP")
        return [record.arguments[2]]
    end
    # 복합 기록: 바깥 껍질은 MANIFOLD_SOLID_BREP, 속 빈 껍질은 BREP_WITH_VOIDS에 있다.
    manifold = find_record(records, "MANIFOLD_SOLID_BREP")
    if manifold === nothing
        unsupported_entity("solid", reference, records)
    end
    return vcat(manifold.arguments[end], voids === nothing ? Any[] : voids.arguments[end])
end

function build_shell!(builder::SolidBuilder, shell::StepReference)
    faces = StepFace[]
    triangles = NTuple{3, Int}[]
    parameters = NTuple{3, Point2}[]
    triangle_face = Int[]
    face_references = shell_faces(builder.file, shell)
    turned = turned_faces(builder.file, face_references)
    for face_reference in face_references
        face, face_triangles = read_face!(builder, face_reference; is_turned=face_reference.id in turned)
        push!(faces, face)
        for index in eachindex(face_triangles.triangles)
            triangle = face_triangles.triangles[index]
            uv = face_triangles.parameters[index]
            if !face.same_normal
                triangle = (triangle[1], triangle[3], triangle[2])
                uv = (uv[1], uv[3], uv[2])
            end
            push!(triangles, triangle)
            push!(parameters, uv)
            push!(triangle_face, length(faces))
        end
    end
    return faces, triangles, parameters, triangle_face
end

const TOLERANCE_RETRIES = 4

"""
    build_step_solid(file, units, references, name, tolerance_m, tolerance_ratio) -> StepSolid

입체 하나를 만든다. `tolerance_m`이 `nothing`이면 허용 오차는 `tolerance_ratio` × 상자 대각선이다. 면의 경계 꺾은선이 서로 만나면 (아주 좁은 면) 허용 오차를 1/4로 줄여 다시 한다.
만든 표면이 닫혀 있지 않으면 `ArgumentError`를 던진다: 닫히지 않으면 안과 밖을 정할 수 없다.
`references`는 입체 기록 하나 또는 함께 입체를 이루는 곡면 모형들이다. 곡면 모형이 닫혀 있지 않으면 `OpenSurfaceError`를 던진다.
"""
function build_step_solid(file::StepFile, units::StepUnits, references::Vector{StepReference}, name::AbstractString,
                          tolerance_m::Union{Nothing, Float64}, tolerance_ratio::Float64)
    size_m = solid_size(file, units, references)
    used_tolerance = tolerance_m === nothing ? tolerance_ratio * size_m : tolerance_m
    last_error = nothing
    for _ in 0:TOLERANCE_RETRIES
        try
            if main_record(file, references[1]).name in SURFACE_MODEL_TYPES
                return build_surface_once(file, units, references, name, used_tolerance, size_m)
            end
            return build_solid_once(file, units, references[1], name, used_tolerance, size_m)
        catch error
            if error isa FaceMeshError
                last_error = error
                used_tolerance /= 4
            else
                rethrow()
            end
        end
    end
    throw(ArgumentError("STEP solid #$(references[1].id) could not be converted: $(last_error.message)"))
end

function build_solid_once(file, units, reference, name, tolerance_m, size_m)
    builder = SolidBuilder(file, units, tolerance_m, VERTEX_MERGE_RATIO * size_m)
    faces = StepFace[]
    triangles = NTuple{3, Int}[]
    parameters = NTuple{3, Point2}[]
    triangle_face = Int[]
    for (shell_index, shell) in enumerate(solid_shells(file, reference))
        shell_data = build_shell!(builder, shell)
        shell_triangles = shell_data[2]
        open_edges = count_open_edges(shell_triangles)
        if open_edges > 0
            throw(FaceMeshError("the surface of shell #$(shell.id) is not closed ($(open_edges) open edges)"))
        end
        # 바깥 껍질은 부피가 양수, 속 빈 껍질은 음수가 되도록 방향을 맞춘다.
        volume = enclosed_volume(TriangleMesh(builder.vertices.points, shell_triangles))
        flip = (volume > 0) != (shell_index == 1)
        for index in eachindex(shell_triangles)
            triangle = shell_triangles[index]
            uv = shell_data[3][index]
            push!(triangles, flip ? (triangle[1], triangle[3], triangle[2]) : triangle)
            push!(parameters, flip ? (uv[1], uv[3], uv[2]) : uv)
            push!(triangle_face, shell_data[4][index] + length(faces))
        end
        for face in shell_data[1]
            push!(faces, flip ? StepFace(face.id, face.surface, !face.same_normal, face.name) : face)
        end
    end
    mesh = compact_mesh(builder.vertices.points, triangles)
    return StepSolid(String(name), mesh, faces, triangle_face, parameters, tolerance_m)
end

"""
    build_surface_once(file, units, references, name, tolerance_m, size_m) -> StepSolid

곡면 모형 (껍질 목록)으로 입체를 만든다. 껍질과 면의 방향 표시는 믿지 않는다.

1. 모든 면을 삼각형으로 나누고, 같은 자리의 모서리를 합친다.
2. 모서리로 이어진 덩어리마다 삼각형의 방향을 맞춘다. 짝 없는 변이 있으면 닫히지 않은 것이다.
3. 다른 덩어리 안에 홀수 번 들어 있는 덩어리는 속 빈 곳이다.
"""
function build_surface_once(file, units, references, name, tolerance_m, size_m)
    builder = SolidBuilder(file, units, tolerance_m, SURFACE_MERGE_RATIO * size_m)
    faces = StepFace[]
    triangles = NTuple{3, Int}[]
    parameters = NTuple{3, Point2}[]
    triangle_face = Int[]
    shells = reduce(vcat, collect(StepReference, main_record(file, reference).arguments[2]) for reference in references)
    for shell in shells
        shell_data = build_shell!(builder, shell)
        append!(triangle_face, shell_data[4] .+ length(faces))
        append!(faces, shell_data[1])
        append!(triangles, shell_data[2])
        append!(parameters, shell_data[3])
    end
    component, flipped = orient_surface(builder.vertices.points, triangles)
    pieces = [findall(==(number), component) for number in 1:maximum(component)]
    turn(index) = flipped[index] ? (triangles[index][1], triangles[index][3], triangles[index][2]) : triangles[index]
    meshes = [compact_mesh(builder.vertices.points, turn.(piece)) for piece in pieces]
    for (number, piece) in enumerate(pieces)
        probe = meshes[number].vertices[1]
        depth = count(other -> other != number && abs(winding_number(meshes[other], probe)) > 0.5, eachindex(meshes))
        if (enclosed_volume(meshes[number]) > 0) != iseven(depth)
            flipped[piece] .= .!flipped[piece]
        end
    end
    for index in findall(flipped)
        triangles[index] = turn(index)
        a, b, c = parameters[index]
        parameters[index] = (a, c, b)
    end
    # 면 하나의 삼각형은 모두 한 덩어리에 있으므로 방향도 같이 뒤집힌다.
    for number in unique(triangle_face[flipped])
        face = faces[number]
        faces[number] = StepFace(face.id, face.surface, !face.same_normal, face.name)
    end
    mesh = compact_mesh(builder.vertices.points, triangles)
    return StepSolid(String(name), mesh, faces, triangle_face, parameters, tolerance_m)
end

"""
    orient_surface(points, triangles) -> (component, flipped)

변으로 이어진 덩어리의 번호와, 이웃과 방향을 맞추려면 뒤집어야 하는 삼각형. 변마다 삼각형이 정확히 둘이어야 한다.
"""
function orient_surface(points::Vector{Point3}, triangles::Vector{NTuple{3, Int}})
    neighbors = Dict{NTuple{2, Int}, Vector{Int}}()
    for (index, triangle) in enumerate(triangles), corner in 1:3
        push!(get!(neighbors, minmax(triangle[corner], triangle[next_corner(corner)]), Int[]), index)
    end
    unpaired = [edge for (edge, users) in neighbors if length(users) != 2]
    if !isempty(unpaired)
        kind = any(edge -> length(neighbors[edge]) > 2, unpaired) ? "more than two faces meet" : "a face is missing or a gap is open"
        place = points[minimum(unpaired)[1]]
        throw(OpenSurfaceError("STEP surface model is not closed: $(kind) at $(length(unpaired)) mesh edges, for example near " *
                               "$(round.(place; sigdigits=4)) m; close the surface or export the part as a solid"))
    end
    component = zeros(Int, length(triangles))
    flipped = falses(length(triangles))
    has_directed_edge(triangle, a, b) = any(corner -> triangle[corner] == a && triangle[next_corner(corner)] == b, 1:3)
    for start in eachindex(triangles)
        if component[start] != 0
            continue
        end
        component[start] = maximum(component) + 1
        stack = [start]
        while !isempty(stack)
            current = pop!(stack)
            triangle = triangles[current]
            for corner in 1:3
                a, b = triangle[corner], triangle[next_corner(corner)]
                first_user, second_user = neighbors[minmax(a, b)]
                other = first_user == current ? second_user : first_user
                # 방향이 맞은 두 삼각형은 같은 변을 반대로 지난다.
                other_flipped = flipped[current] != has_directed_edge(triangles[other], a, b)
                if component[other] == 0
                    component[other] = component[start]
                    flipped[other] = other_flipped
                    push!(stack, other)
                elseif flipped[other] != other_flipped
                    throw(OpenSurfaceError("STEP surface model is one-sided (like a Moebius strip), so it has no inside"))
                end
            end
        end
    end
    return component, flipped
end

# 삼각형이 쓰는 꼭짓점만 남긴다. 쓰지 않는 꼭짓점이 상자를 키우지 않게 한다.
function compact_mesh(points::Vector{Point3}, triangles::Vector{NTuple{3, Int}})
    new_index = zeros(Int, length(points))
    kept = Point3[]
    renumbered = map(triangles) do triangle
        map(triangle) do vertex
            if new_index[vertex] == 0
                push!(kept, points[vertex])
                new_index[vertex] = length(kept)
            end
            new_index[vertex]
        end
    end
    return TriangleMesh(kept, renumbered)
end

# 허용 오차 자동값: 입체 상자 대각선의 1e-4배
const AUTO_TOLERANCE_RATIO = 1e-4

"""
    solid_size(file, units, references) -> Float64

입체 크기 (m): 꼭짓점과 굽은 모서리를 거칠게 나눈 점을 담는 상자의 대각선.
모서리가 없는 온전한 구와 원환은 반지름으로 잰다. 그래도 크기가 없으면 제어점으로 정한다.
자동 허용 오차와 꼭짓점 합치기 거리를 정하는 데 쓴다.
"""
function solid_size(file::StepFile, units::StepUnits, references::Vector{StepReference})
    points = Point3[]
    control_points = Point3[]
    largest_extent = 0.0
    visited = Set{Int}()
    stack = copy(references)
    while !isempty(stack)
        current = pop!(stack)
        if current.id in visited
            continue
        end
        push!(visited, current.id)
        for record in step_records(file, current)
            if record.name == "PCURVE"
                continue
            elseif record.name == "VERTEX_POINT"
                push!(points, read_point(file, units, record.arguments[end]))
            elseif record.name == "POLY_LOOP"
                append!(points, [read_point(file, units, point) for point in record.arguments[2]])
            elseif record.name == "EDGE_CURVE"
                append!(points, coarse_edge_points(file, units, record))
            elseif record.name == "CARTESIAN_POINT"
                push!(control_points, read_point(file, units, current))
            elseif record.name in ("ADVANCED_FACE", "FACE_SURFACE")
                largest_extent = max(largest_extent, edgeless_face_extent(file, units, record))
            end
            collect_references!(stack, record.arguments)
        end
    end
    size_m = max(points_diagonal(points), largest_extent)
    if size_m <= 0
        size_m = points_diagonal(control_points)
    end
    if size_m <= 0
        throw(ArgumentError("STEP solid #$(references[1].id) has zero size"))
    end
    return size_m
end

# 모서리 고리가 없는 면 (온전한 구, 원환)의 지름. 다른 면은 0이다.
function edgeless_face_extent(file::StepFile, units::StepUnits, face::StepRecord)
    for bound in face.arguments[2]
        loop = main_record(file, main_record(file, bound).arguments[2])
        if loop.name != "VERTEX_LOOP"
            return 0.0
        end
    end
    surface = main_record(file, face.arguments[3])
    if surface.name == "SPHERICAL_SURFACE"
        return 2 * step_number(surface.arguments[3]) * units.length_m
    elseif surface.name in ("TOROIDAL_SURFACE", "DEGENERATE_TOROIDAL_SURFACE")
        return 2 * (step_number(surface.arguments[3]) + step_number(surface.arguments[4])) * units.length_m
    end
    return 0.0
end

function points_diagonal(points::Vector{Point3})
    if isempty(points)
        return 0.0
    end
    lo = reduce((a, b) -> min.(a, b), points)
    hi = reduce((a, b) -> max.(a, b), points)
    return norm3(sub3(hi, lo))
end

# 굽은 모서리를 거칠게 나눈 점들. 직선은 꼭짓점으로 충분하다.
function coarse_edge_points(file::StepFile, units::StepUnits, edge::StepRecord)
    curve = read_curve(file, units, edge.arguments[4])
    if curve isa LineCurve
        return Point3[]
    end
    first_point = read_point(file, units, main_record(file, edge.arguments[2]).arguments[end])
    last_point = read_point(file, units, main_record(file, edge.arguments[3]).arguments[end])
    if !is_true(edge.arguments[5])
        first_point, last_point = last_point, first_point
    end
    return curve_polyline(curve, first_point, last_point, edge.arguments[2] == edge.arguments[3], Inf)
end

function collect_references!(stack::Vector{StepReference}, values)
    for value in values
        if value isa StepReference
            push!(stack, value)
        elseif value isa Vector
            collect_references!(stack, value)
        end
    end
    return nothing
end
