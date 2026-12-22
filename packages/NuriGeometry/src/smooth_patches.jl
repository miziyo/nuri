# 닫힌 삼각형 표면을 매끄러운 조각 (면)으로 나눈다. 조각마다 가장자리 너머로 이어지는 부호 거리를 준다.
# 잘린 칸 적분은 조각마다 따로 잘라 뾰족한 모서리를 깎지 않는다.

"""
    SmoothPatch

표면의 매끄러운 조각 하나.

- `is_plane`: 평면이면 참. 그때 ψ(x) = n·x − d이고 `flatness_m`은 꼭짓점이 평면에서 벗어난 최대 거리다.
- `mesh`, `vertex_normals`: 조각의 삼각형과 꼭짓점 단위 바깥 법선 (각도 가중 평균).
"""
struct SmoothPatch
    is_plane::Bool
    normal::Point3
    offset_m::Float64
    flatness_m::Float64
    mesh::TriangleMesh
    vertex_normals::Vector{Point3}
end

"""
    PatchedSurface

닫힌 삼각형 표면 `mesh`와 매끄러운 조각 `patches`. `triangle_patch[t]`는 삼각형 t의 조각 번호다.
"""
struct PatchedSurface
    mesh::TriangleMesh
    patches::Vector{SmoothPatch}
    triangle_patch::Vector{Int}
end

# 꼭짓점이 모두 이 비율 × 형상 크기 안에서 한 평면에 있으면 평면으로 본다 (이진 STL의 단정밀도 반올림을 받아들인다).
const PLANE_FLATNESS_RATIO = 2e-7

"""
    patch_distance(patch::SmoothPatch, x) -> Float64

조각의 부호 거리 ψ(x) = n(p)·(x − p) (안 음수). p는 조각에서 x에 가장 가까운 점, n(p)은 꼭짓점 법선을 보간한 단위 법선이다.
조각 가장자리 밖에서는 가장자리의 접평면으로 이어진다. 평면이면 n·x − d로 정확하다.
"""
function patch_distance(patch::SmoothPatch, x)
    point = point3(x)
    if patch.is_plane
        return dot3(patch.normal, point) - patch.offset_m
    end
    mesh = patch.mesh
    triangle_index, nearest, _ = closest_triangle(mesh.tree, mesh.vertices, mesh.triangles, point)
    triangle = mesh.triangles[triangle_index]
    a, b, c = map(vertex -> mesh.vertices[vertex], triangle)
    # 무게중심 좌표: 맞은편 작은 삼각형의 넓이 비율
    weights = (norm3(cross3(sub3(b, nearest), sub3(c, nearest))),
               norm3(cross3(sub3(c, nearest), sub3(a, nearest))),
               norm3(cross3(sub3(a, nearest), sub3(b, nearest))))
    normal = (0.0, 0.0, 0.0)
    for corner in 1:3
        normal = add3(normal, scale3(patch.vertex_normals[triangle[corner]], weights[corner]))
    end
    normal_length = norm3(normal)
    if normal_length <= 0
        normal = cross3(sub3(b, a), sub3(c, a))
        normal_length = norm3(normal)
    end
    return dot3(normal, sub3(point, nearest)) / normal_length
end

function SmoothPatch(vertices::Vector{Point3}, triangles::Vector{NTuple{3, Int}}, size_m::Float64)
    mesh = compact_mesh(vertices, triangles)
    normals = fill((0.0, 0.0, 0.0), length(mesh.vertices))
    area_vector = (0.0, 0.0, 0.0)
    for triangle in mesh.triangles
        corners = map(vertex -> mesh.vertices[vertex], triangle)
        triangle_vector = cross3(sub3(corners[2], corners[1]), sub3(corners[3], corners[1]))
        area_vector = add3(area_vector, triangle_vector)
        if norm3(triangle_vector) <= 0
            continue
        end
        unit_normal = scale3(triangle_vector, 1 / norm3(triangle_vector))
        for corner in 1:3
            to_next = sub3(corners[mod1(corner + 1, 3)], corners[corner])
            to_last = sub3(corners[mod1(corner + 2, 3)], corners[corner])
            angle = atan(norm3(cross3(to_next, to_last)), dot3(to_next, to_last))
            normals[triangle[corner]] = add3(normals[triangle[corner]], scale3(unit_normal, angle))
        end
    end
    normals = [norm3(normal) > 0 ? scale3(normal, 1 / norm3(normal)) : normal for normal in normals]
    if norm3(area_vector) <= 0
        return SmoothPatch(false, (0.0, 0.0, 0.0), 0.0, Inf, mesh, normals)
    end
    plane_normal = scale3(area_vector, 1 / norm3(area_vector))
    heights = [dot3(plane_normal, vertex) for vertex in mesh.vertices]
    lowest, highest = extrema(heights)
    offset = (lowest + highest) / 2
    flatness = (highest - lowest) / 2
    # 얇게 접힌 조각을 평면으로 보지 않도록, 넓이 벡터의 크기가 넓이의 합과 같은지도 본다.
    is_plane = flatness <= PLANE_FLATNESS_RATIO * size_m && norm3(area_vector) / 2 >= (1 - 1e-6) * surface_area(mesh)
    return SmoothPatch(is_plane, plane_normal, offset, flatness, mesh, normals)
end

# 번호표가 같은 삼각형을 조각 하나로 묶는다.
function patched_by_labels(mesh::TriangleMesh, labels::Vector{Int})
    size_m = norm3(sub3(mesh.box.hi, mesh.box.lo))
    patch_of_label = Dict{Int, Int}()
    members = Vector{NTuple{3, Int}}[]
    triangle_patch = zeros(Int, length(labels))
    for (triangle, label) in enumerate(labels)
        patch = get!(patch_of_label, label) do
            push!(members, NTuple{3, Int}[])
            length(members)
        end
        push!(members[patch], mesh.triangles[triangle])
        triangle_patch[triangle] = patch
    end
    patches = [SmoothPatch(mesh.vertices, triangles, size_m) for triangles in members]
    return PatchedSurface(mesh, patches, triangle_patch)
end

"""
    patched_surface(shape) -> PatchedSurface

삼각형 표면을 가진 도형 (STL, STEP)의 매끄러운 조각.

- STEP: CAD 면 하나가 조각 하나다.
- STL: 법선이 15° 안으로 꺾이는 이웃 삼각형을 한 조각으로 묶는다.
"""
patched_surface(solid::StepSolid) = patched_by_labels(solid.mesh, solid.triangle_face)

function patched_surface(placed::PlacedSolid)
    solid = placed.solid
    vertices = Point3[move_point(placed.motion, vertex) for vertex in solid.mesh.vertices]
    return patched_by_labels(TriangleMesh(vertices, solid.mesh.triangles), solid.triangle_face)
end

function patched_surface(shape::Translated)
    surface = patched_surface(shape.shape)
    vertices = Point3[add3(vertex, shape.offset) for vertex in surface.mesh.vertices]
    return patched_by_labels(TriangleMesh(vertices, surface.mesh.triangles), surface.triangle_patch)
end

function patched_surface(mesh::TriangleMesh)
    normals = map(mesh.triangles) do triangle
        a, b, c = map(vertex -> mesh.vertices[vertex], triangle)
        normal = cross3(sub3(b, a), sub3(c, a))
        norm3(normal) > 0 ? scale3(normal, 1 / norm3(normal)) : normal
    end
    parent = collect(eachindex(mesh.triangles))
    function root_of(triangle)
        while parent[triangle] != triangle
            parent[triangle] = parent[parent[triangle]]
            triangle = parent[triangle]
        end
        return triangle
    end
    edge_triangle = Dict{NTuple{2, Int}, Int}()
    for (index, triangle) in enumerate(mesh.triangles)
        for corner in 1:3
            edge = minmax(triangle[corner], triangle[mod1(corner + 1, 3)])
            neighbor = get!(edge_triangle, edge, index)
            if neighbor != index && dot3(normals[neighbor], normals[index]) >= SMOOTH_JOINT_COSINE
                parent[root_of(index)] = root_of(neighbor)
            end
        end
    end
    return patched_by_labels(mesh, [root_of(triangle) for triangle in eachindex(mesh.triangles)])
end
