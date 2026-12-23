# STEP·STL 형상의 면에 번호를 매긴다. 사용자는 좌표 대신 면 번호나 이름으로 경계 조건을 줄 자리를 고른다.

"""
    BoundaryFace

번호가 붙은 면 하나.

- `number`: 1부터 센 번호. 같은 파일이면 언제나 같다.
- `solid`, `name`: 파일에 적힌 입체 이름과 면 이름 (없으면 빈 글자).
- `kind`: `"plane"`, `"cylinder"`, `"cone"`, `"sphere"`, `"torus"`, `"spline"`, `"revolution"`, `"extrusion"`, `"offset"`, STL의 굽은 조각은 `"curved"`.
- `area_m2`, `center`: 넓이와 넓이 중심.
- `direction`: 평면은 바깥 단위 법선, 원기둥·원뿔·원환은 축. 없으면 `nothing`.
- `radius_m`: 원기둥, 구, 원환 (작은 반지름)의 반지름. 없으면 `nothing`.
- `is_hole`: 원기둥에서 바깥 법선이 축을 향하면 (구멍이면) 참.
- `axis_point`: 축이 있는 곡면 (원기둥, 원뿔, 원환 등)의 축 위에 있는 점. 없으면 `nothing`.
"""
struct BoundaryFace
    number::Int
    solid::String
    name::String
    kind::String
    area_m2::Float64
    center::Point3
    direction::Union{Nothing, Point3}
    radius_m::Union{Nothing, Float64}
    is_hole::Bool
    axis_point::Union{Nothing, Point3}
end

"""
    FaceCatalog

형상의 번호 붙은 면 전체.

- `faces`: 면 목록 (`faces[n].number == n`).
- `vertices`, `triangles`, `triangle_face`: 모든 면의 삼각형 (바깥 법선 방향)과 면 번호.
- `other_shapes`: 면 번호가 없는 기본 도형. STEP에 기본 도형을 더하거나 뺀 형상에 생긴다.
"""
struct FaceCatalog
    shape::Shape
    faces::Vector{BoundaryFace}
    vertices::Vector{Point3}
    triangles::Vector{NTuple{3, Int}}
    triangle_face::Vector{Int}
    other_shapes::Vector{Shape}
end

FaceCatalog(shape::Shape) = FaceCatalog(shape, BoundaryFace[], Point3[], NTuple{3, Int}[], Int[], Shape[])

"""
    boundary_faces(shape) -> FaceCatalog

형상 안의 STEP 입체와 STL 표면을 차례로 보며 면에 번호를 매긴다.

- STEP: 입체 순서, 그 안에서 파일의 면 순서.
- STL: 법선이 15° 안으로 꺾이는 이웃 삼각형 묶음이 면 하나다 (`patched_surface`).
"""
function boundary_faces(shape::Shape)
    catalog = FaceCatalog(shape)
    collect_faces!(catalog, shape, (0.0, 0.0, 0.0), false)
    if isempty(catalog.faces)
        throw(ArgumentError("face numbers need a STEP or STL geometry"))
    end
    return catalog
end

# `flipped`는 형상에서 뺀 도형일 때 참이다: 그 표면의 바깥 법선은 반대다.
function collect_faces!(catalog::FaceCatalog, shape::Shape, offset::Point3, flipped::Bool)
    push!(catalog.other_shapes, offset == (0.0, 0.0, 0.0) ? shape : Translated(shape, offset))
    return catalog
end

collect_faces!(catalog::FaceCatalog, shape::Translated, offset::Point3, flipped::Bool) =
    collect_faces!(catalog, shape.shape, add3(offset, shape.offset), flipped)

function collect_faces!(catalog::FaceCatalog, shape::Union{ShapeUnion, ShapeIntersection}, offset::Point3, flipped::Bool)
    for part in shape.shapes
        collect_faces!(catalog, part, offset, flipped)
    end
    return catalog
end

function collect_faces!(catalog::FaceCatalog, shape::ShapeDifference, offset::Point3, flipped::Bool)
    collect_faces!(catalog, shape.base, offset, flipped)
    return collect_faces!(catalog, shape.removed, offset, !flipped)
end

function collect_faces!(catalog::FaceCatalog, shape::StepSolid, offset::Point3, flipped::Bool)
    motion = RigidMotion(IDENTITY_MOTION.columns, offset)
    return add_step_faces!(catalog, shape, motion, flipped)
end

function collect_faces!(catalog::FaceCatalog, shape::PlacedSolid, offset::Point3, flipped::Bool)
    motion = RigidMotion(shape.motion.columns, add3(shape.motion.offset, offset))
    return add_step_faces!(catalog, shape.solid, motion, flipped)
end

function add_step_faces!(catalog::FaceCatalog, solid::StepSolid, motion::RigidMotion, flipped::Bool)
    vertices = [move_point(motion, vertex) for vertex in solid.mesh.vertices]
    first_number = length(catalog.faces)
    add_triangles!(catalog, vertices, solid.mesh.triangles, solid.triangle_face .+ first_number, flipped != is_mirrored(motion))
    measures = face_measures(catalog, first_number + 1, first_number + length(solid.faces))
    scale = norm3(motion.columns[1])
    for (index, face) in enumerate(solid.faces)
        area, center, area_vector = measures[index]
        kind, axis_origin, axis, radius = surface_summary(face.surface)
        direction = axis === nothing ? nothing : scale3(rotate_vector(motion, axis), 1 / scale)
        is_hole = false
        if kind == "plane"
            direction = norm3(area_vector) > 0 ? scale3(area_vector, 1 / norm3(area_vector)) : direction
        elseif kind == "cylinder"
            is_hole = points_to_axis(catalog, first_number + index, move_point(motion, axis_origin), direction)
        end
        push!(catalog.faces, BoundaryFace(first_number + index, solid.name, face.name, kind, area, center, direction,
                                          radius === nothing ? nothing : scale * radius, is_hole,
                                          kind == "plane" || axis === nothing ? nothing : move_point(motion, axis_origin)))
    end
    return catalog
end

function collect_faces!(catalog::FaceCatalog, shape::TriangleMesh, offset::Point3, flipped::Bool)
    surface = patched_surface(shape)
    vertices = [add3(vertex, offset) for vertex in shape.vertices]
    first_number = length(catalog.faces)
    add_triangles!(catalog, vertices, shape.triangles, surface.triangle_patch .+ first_number, flipped)
    measures = face_measures(catalog, first_number + 1, first_number + length(surface.patches))
    for (index, patch) in enumerate(surface.patches)
        area, center, _ = measures[index]
        direction = patch.is_plane ? scale3(patch.normal, flipped ? -1.0 : 1.0) : nothing
        push!(catalog.faces, BoundaryFace(first_number + index, "", "", patch.is_plane ? "plane" : "curved", area, center,
                                          direction, nothing, false, nothing))
    end
    return catalog
end

function add_triangles!(catalog::FaceCatalog, vertices, triangles, numbers, flipped::Bool)
    shift = length(catalog.vertices)
    append!(catalog.vertices, vertices)
    for (triangle, number) in zip(triangles, numbers)
        a, b, c = triangle .+ shift
        push!(catalog.triangles, flipped ? (a, c, b) : (a, b, c))
        push!(catalog.triangle_face, number)
    end
    return catalog
end

# 면마다 (넓이, 넓이 중심, 넓이 벡터 Σ A n)
function face_measures(catalog::FaceCatalog, first_number::Int, last_number::Int)
    count = last_number - first_number + 1
    areas = zeros(count)
    moments = fill((0.0, 0.0, 0.0), count)
    vectors = fill((0.0, 0.0, 0.0), count)
    for (triangle, number) in zip(catalog.triangles, catalog.triangle_face)
        if number < first_number || number > last_number
            continue
        end
        a, b, c = map(vertex -> catalog.vertices[vertex], triangle)
        vector = scale3(cross3(sub3(b, a), sub3(c, a)), 0.5)
        index = number - first_number + 1
        areas[index] += norm3(vector)
        moments[index] = add3(moments[index], scale3(add3(add3(a, b), c), norm3(vector) / 3))
        vectors[index] = add3(vectors[index], vector)
    end
    return [(areas[index], areas[index] > 0 ? scale3(moments[index], 1 / areas[index]) : (0.0, 0.0, 0.0), vectors[index])
            for index in 1:count]
end

# 면의 바깥 법선이 축 쪽을 향하는지: Σ (넓이 벡터)·(축에서 삼각형 중심까지의 반지름 벡터) < 0
function points_to_axis(catalog::FaceCatalog, number::Int, origin::Point3, axis::Point3)
    total = 0.0
    for (triangle, face) in zip(catalog.triangles, catalog.triangle_face)
        if face == number
            a, b, c = map(vertex -> catalog.vertices[vertex], triangle)
            from_axis = sub3(scale3(add3(add3(a, b), c), 1 / 3), origin)
            radial = sub3(from_axis, scale3(axis, dot3(from_axis, axis)))
            total += dot3(cross3(sub3(b, a), sub3(c, a)), radial)
        end
    end
    return total < 0
end

# 바탕 곡면의 (종류, 축 위의 점, 축 방향, 반지름)
surface_summary(surface::PlaneSurface) = ("plane", surface.frame.origin, surface.frame.z, nothing)
surface_summary(surface::ConeSurface) =
    surface.slope == 0 ? ("cylinder", surface.frame.origin, surface.frame.z, surface.radius_m) :
                         ("cone", surface.frame.origin, surface.frame.z, nothing)
surface_summary(surface::SphereSurface) = ("sphere", surface.frame.origin, nothing, surface.radius_m)
surface_summary(surface::TorusSurface) = ("torus", surface.frame.origin, surface.frame.z, surface.minor_radius_m)
surface_summary(::BSplineSurface) = ("spline", nothing, nothing, nothing)
surface_summary(::ExtrusionSurface) = ("extrusion", nothing, nothing, nothing)
surface_summary(surface::RevolutionSurface) = ("revolution", surface.frame.origin, surface.frame.z, nothing)
surface_summary(::OffsetSurface) = ("offset", nothing, nothing, nothing)
surface_summary(surface::RotatedParameters) = surface_summary(surface.base)

"""
    face_table(catalog) -> String

면 목록을 사람이 읽는 표로 만든다. 길이는 mm, 넓이는 mm²다.
"""
function face_table(catalog::FaceCatalog)
    lines = ["Faces: $(length(catalog.faces)) (lengths in mm)",
             join([lpad("No.", 5), rpad("kind", 14), lpad("area", 11), rpad("  center", 32), "direction, radius, name"], " ")]
    last_solid = ""
    for face in catalog.faces
        if face.solid != last_solid
            push!(lines, "[$(face.solid)]")
            last_solid = face.solid
        end
        notes = String[]
        if face.direction !== nothing
            label = face.kind == "plane" ? "normal" : "axis"
            push!(notes, label * " " * point_text(face.direction))
        end
        if face.radius_m !== nothing
            push!(notes, "R " * number_text(1e3 * face.radius_m))
        end
        if !isempty(face.name)
            push!(notes, repr(face.name))
        end
        push!(lines, join([lpad(face.number, 5), rpad(face_kind_text(face), 14), lpad(number_text(1e6 * face.area_m2), 11),
                           rpad("  " * point_text(scale3(face.center, 1e3)), 32), join(notes, ", ")], " "))
    end
    return join(lines, "\n")
end

face_kind_text(face::BoundaryFace) = face.is_hole ? face.kind * " hole" : face.kind

function number_text(value::Real)
    rounded = round(value; sigdigits=5)
    # 반올림 오차로 남은 작은 값과 −0은 0으로 보인다.
    return abs(rounded) < 1e-9 ? "0" : (isinteger(rounded) && abs(rounded) < 1e6 ? string(Int(rounded)) : string(rounded))
end

point_text(point) = "(" * join(number_text.(point), ", ") * ")"

"""
    face_numbers(catalog, selection) -> Vector{Int}

면 번호나 면 이름 (글자)의 목록을 번호 목록으로 바꾼다. 이름이 같은 면은 모두 고른다.
"""
function face_numbers(catalog::FaceCatalog, selection)
    entries = selection isa AbstractVector ? selection : [selection]
    if isempty(entries)
        throw(ArgumentError("faces must list at least one face number or name"))
    end
    hint = "run `nuri.jl faces <file>` to list the faces"
    numbers = Int[]
    for entry in entries
        if entry isa AbstractString
            found = [face.number for face in catalog.faces if !isempty(entry) && face.name == entry]
            if isempty(found)
                throw(ArgumentError("no face is named $(repr(entry)); $(hint)"))
            end
            append!(numbers, found)
        elseif entry isa Integer && !(entry isa Bool)
            if entry < 1 || entry > length(catalog.faces)
                throw(ArgumentError("face $(entry) does not exist (1 to $(length(catalog.faces))); $(hint)"))
            end
            push!(numbers, entry)
        else
            throw(ArgumentError("faces must be face numbers or names, got $(repr(entry))"))
        end
    end
    return unique(numbers)
end

"""
    faces_text(catalog, numbers) -> String

고른 면을 한 줄로 설명한다 (판단 기록용).
"""
function faces_text(catalog::FaceCatalog, numbers)
    counts = Dict{String, Int}()
    for number in numbers
        kind = face_kind_text(catalog.faces[number])
        counts[kind] = get(counts, kind, 0) + 1
    end
    kinds = join(["$(kind) $(counts[kind])개" for kind in sort!(collect(keys(counts)))], ", ")
    area_mm2 = 1e6 * sum(catalog.faces[number].area_m2 for number in numbers)
    return "$(kinds), 넓이 합 $(number_text(area_mm2)) mm²"
end

"""
    FaceRegion(catalog, selection)

고른 면 F 위의 점을 담는 영역. 표면 위에서 φ(x) = d(x, F) − d(x, 나머지 면)이다.
F 위에서는 음수이고 크기는 F의 가장자리까지의 거리다. 경계 조건 영역으로 쓰면 면의 가장자리에서 정확히 나뉜다.
나머지 면에는 번호가 없는 기본 도형의 표면도 들어간다. 표면에서 먼 점에서는 부호 거리가 아니다.
"""
struct FaceRegion <: Shape
    catalog::FaceCatalog
    numbers::Vector{Int}
    selected::TriangleMesh
    others::Union{Nothing, TriangleMesh}
end

function FaceRegion(catalog::FaceCatalog, selection)
    numbers = face_numbers(catalog, selection)
    is_selected = falses(length(catalog.faces))
    is_selected[numbers] .= true
    chosen = [is_selected[face] for face in catalog.triangle_face]
    if !any(chosen)
        throw(ArgumentError("faces $(numbers) have no area"))
    end
    others = all(chosen) ? nothing : compact_mesh(catalog.vertices, catalog.triangles[.!chosen])
    return FaceRegion(catalog, numbers, compact_mesh(catalog.vertices, catalog.triangles[chosen]), others)
end

surface_distance(mesh::TriangleMesh, x::Point3) = sqrt(closest_triangle(mesh.tree, mesh.vertices, mesh.triangles, x)[3])

# 표면까지의 거리와, 가장 가까운 삼각형이 놓인 평면까지의 거리
function surface_and_plane_distance(mesh::TriangleMesh, x::Point3)
    triangle, _, squared = closest_triangle(mesh.tree, mesh.vertices, mesh.triangles, x)
    a, b, c = map(vertex -> mesh.vertices[vertex], mesh.triangles[triangle])
    normal = cross3(sub3(b, a), sub3(c, a))
    length_m2 = norm3(normal)
    return sqrt(squared), length_m2 > 0 ? abs(dot3(sub3(x, a), normal)) / length_m2 : 0.0
end

function signed_distance(region::FaceRegion, x)
    point = point3(x)
    distance, plane_distance = surface_and_plane_distance(region.selected, point)
    distance_to_others, other_plane_distance = region.others === nothing ? (Inf, Inf) : surface_and_plane_distance(region.others, point)
    # 삼각형 표면에서 조금 벗어난 점은 두 면의 공통 모서리가 가장 가까워서 두 거리가 같을 수 있다.
    # 이때는 점이 놓인 평면으로 정한다 (예: 구멍 가장자리의 현과 원호 사이에 있는 윗면 점은 윗면이다).
    if abs(distance - distance_to_others) <= 1e-9 * distance
        distance, distance_to_others = plane_distance, other_plane_distance
    end
    for shape in region.catalog.other_shapes
        distance_to_others = min(distance_to_others, abs(signed_distance(shape, point)))
    end
    return distance - distance_to_others
end

bounding_box(region::FaceRegion) = bounding_box(region.selected)

"""
    FaceNeighborhood(region)

고른 면까지의 거리 φ(x) = d(x, F) ≥ 0. 면 근처의 특징을 보호하는 데 쓴다.
"""
struct FaceNeighborhood <: Shape
    region::FaceRegion
end

signed_distance(shape::FaceNeighborhood, x) = surface_distance(shape.region.selected, point3(x))
bounding_box(shape::FaceNeighborhood) = bounding_box(shape.region)
