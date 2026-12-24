# 이론 응력이 무한대인 자리를 찾는다: 완전히 고정한 면의 가장자리와 둥글기가 없는 오목한 모서리.
# 그 둘레의 정한 거리 안은 최대 응력에서 뺀다.

"""
    ExcludedStress

최대 응력에서 뺀 자리.
- `description`: 자리의 설명 ("고정 면 1", "둥글기가 없는 오목한 모서리").
- `stress_pa`, `point`: 빼기 직전 격자에서 그 자리의 최대 von Mises 응력과 위치. 요소를 줄이면 더 커지는 값이다.
"""
struct ExcludedStress
    description::String
    stress_pa::Float64
    point::Point3
end

"""
    StressExclusion(shape, distance_m)

최대 응력에서 뺄 영역. 처음에는 비어 있고, `solve_stress_refined`가 자리를 찾을 때마다 넓힌다.

- `distance_m`: 뺀 자리에서 이 거리 안의 응력은 세지 않는다.
- `faces`: 뺀 고정 면. `sharp_corners`가 참이면 형상의 오목한 날카로운 모서리 전체를 뺀다.
- `corner_segments`: 삼각형 표면 (STL, STEP)의 오목한 모서리 선분 (`concave_edges`). 그 밖의 형상은 `nothing`이다.
- `corner_points`: 그 밖의 형상에서 모서리 위의 점. 필요한 곳만 칸 (변 `distance_m` / 2)마다 찾아 저장한다.
"""
mutable struct StressExclusion
    shape::Shape
    distance_m::Float64
    faces::Vector{SurfaceSelector}
    sharp_corners::Bool
    spots::Vector{ExcludedStress}
    corner_segments::Union{Nothing, Vector{NTuple{2, Point3}}}
    corner_points::Dict{NTuple{3, Int}, Vector{Point3}}
end

function StressExclusion(shape::Shape, distance_m::Real)
    if distance_m <= 0
        throw(ArgumentError("singular distance must be positive, got $(distance_m)"))
    end
    return StressExclusion(shape, Float64(distance_m), SurfaceSelector[], false, ExcludedStress[],
                           concave_edges(shape), Dict{NTuple{3, Int}, Vector{Point3}}())
end

"""
    automatic_singular_distance(shape) -> (distance_m, reason)

min(가장 얇은 변 / 2, 가장 긴 변 / 20). 요소 크기와 무관하게 형상으로 정한다. 그래야 요소를 줄일 때 최대 응력이 한 값으로 모인다.
"""
function automatic_singular_distance(shape::Shape)
    extent = box_extent(bounding_box(shape))
    distance_m = min(minimum(extent) / 2, maximum(extent) / 20)
    return distance_m, "가장 얇은 변의 1/2과 가장 긴 변의 1/20 가운데 작은 값. 응력이 무한대인 자리에서 이 거리 안은 최대 응력에서 뺌"
end

"""
    is_excluded(exclusion, point; distance_m=exclusion.distance_m) -> Bool

점이 뺀 자리에서 `distance_m` 안이면 참.
"""
function is_excluded(exclusion::StressExclusion, point::Point3; distance_m::Real=exclusion.distance_m)
    if any(face -> face_distance(face, point) <= distance_m, exclusion.faces)
        return true
    end
    return exclusion.sharp_corners && near_sharp_corner(exclusion, point, distance_m)
end

# 고른 면까지의 거리 (m). 평면은 `region` 상자 안의 부분까지의 거리다.
function face_distance(selector::FaceSelector, point::Point3)
    gaps = ntuple(3) do axis
        if axis == selector.axis
            return point[axis] - selector.value_m
        elseif selector.region === nothing
            return 0.0
        end
        return max(selector.region.lo[axis] - point[axis], point[axis] - selector.region.hi[axis], 0.0)
    end
    return norm3(gaps)
end

face_distance(selector::CadFaceSelector, point::Point3) = signed_distance(FaceNeighborhood(selector.region), point)

"""
    restrains_tangent(support) -> Bool

면에 나란한 변위를 잡는 고정이면 참. 이런 면은 가장자리의 응력이 무한대일 수 있다.
법선 방향만 잡은 평면 (대칭면)의 가장자리는 응력이 유한하고, 진짜 최대 응력이 그곳에 있을 수 있으므로 빼지 않는다.
"""
function restrains_tangent(support::FixedSupport)
    if support.along_normal
        return false
    end
    return any(normal -> any(component -> abs(normal[component]) < 0.99, support.components), support.face.normals)
end

# 모서리를 찾는 칸의 크기는 distance_m / 2이고, 칸마다 작은 칸 CORNER_LEAVES³개에서 표면 점을 하나씩 찾는다.
const CORNER_LEAVES = 8
# 옆 칸에 걸친 모서리도 찾도록 칸 둘레로 더 보는 작은 칸 수
const CORNER_MARGIN = 2
# 두 면의 바깥 법선 사이 각이 약 25°보다 작으면 날카로운 모서리로 보지 않는다.
const SMOOTH_NORMAL_COSINE = 0.9
# 모서리에서 distance_m의 이 비율만큼 떨어진 곳까지 두 면이 평평해야 한다. 이보다 큰 둥글기는 모서리가 아니다.
const CORNER_CHECK_FRACTIONS = (1 / 16, 1 / 64)

# 점에서 `distance_m` 안에 오목한 날카로운 모서리가 있으면 참.
function near_sharp_corner(exclusion::StressExclusion, point::Point3, distance_m::Real)
    if exclusion.corner_segments !== nothing
        return any(segment -> segment_distance(segment, point) <= distance_m, exclusion.corner_segments)
    end
    cell_m = exclusion.distance_m / 2
    lower = map(x -> floor(Int, (x - distance_m) / cell_m), point)
    upper = map(x -> floor(Int, (x + distance_m) / cell_m), point)
    for k in lower[3]:upper[3], j in lower[2]:upper[2], i in lower[1]:upper[1]
        corners = get!(() -> sharp_corner_points(exclusion.shape, (i, j, k), cell_m), exclusion.corner_points, (i, j, k))
        if any(corner -> norm3(sub3(corner, point)) <= distance_m, corners)
            return true
        end
    end
    return false
end

# 날카로운 모서리의 양 끝과 오목한지
const SharpEdge = @NamedTuple{segment::NTuple{2, Point3}, is_concave::Bool}

"""
    concave_edges(shape) -> Union{Nothing, Vector{NTuple{2, Point3}}}

삼각형 표면에서 오목하고 날카로운 모서리의 양 끝 (`sharp_edges`).
삼각형 표면이 아닌 형상은 `nothing`이고, 이때는 `sharp_corner_points`로 찾는다.
"""
concave_edges(shape::Shape) = nothing
concave_edges(shape::Union{StepSolid, PlacedSolid, TriangleMesh}) = [edge.segment for edge in sharp_edges(shape) if edge.is_concave]

"""
    sharp_edges(shape) -> Vector{SharpEdge}

삼각형 표면의 날카로운 모서리 (이웃한 두 삼각형의 법선 사이 각이 약 25°보다 큰 변)의 양 끝과 오목한지. 삼각형 표면이 아닌 형상은 빈 목록이다.
"""
sharp_edges(shape::Shape) = SharpEdge[]
sharp_edges(solid::StepSolid) = sharp_edges(solid.mesh)
sharp_edges(placed::PlacedSolid) =
    [SharpEdge((map(point -> move_point(placed.motion, point), edge.segment), edge.is_concave)) for edge in sharp_edges(placed.solid)]

function sharp_edges(mesh::TriangleMesh)
    edges = SharpEdge[]
    neighbors = Dict{NTuple{2, Int}, Int}()
    vertex(triangle, corner) = mesh.vertices[mesh.triangles[triangle][corner]]
    function normal_of(triangle)
        a, b, c = vertex(triangle, 1), vertex(triangle, 2), vertex(triangle, 3)
        normal = cross3(sub3(b, a), sub3(c, a))
        size = norm3(normal)
        return size > 0 ? scale3(normal, 1 / size) : normal
    end
    for (triangle, corners) in enumerate(mesh.triangles), corner in 1:3
        first_vertex, second_vertex = corners[corner], corners[mod1(corner + 1, 3)]
        key = minmax(first_vertex, second_vertex)
        other = pop!(neighbors, key, 0)
        if other == 0
            neighbors[key] = triangle
            continue
        end
        normal, other_normal = normal_of(triangle), normal_of(other)
        if norm3(normal) == 0 || norm3(other_normal) == 0 || dot3(normal, other_normal) > SMOOTH_NORMAL_COSINE
            continue
        end
        # 이웃 삼각형의 맞은편 꼭짓점이 이 삼각형 평면의 바깥쪽에 있으면 오목하다.
        opposite = only(filter(v -> v ∉ key, collect(mesh.triangles[other])))
        is_concave = dot3(sub3(mesh.vertices[opposite], mesh.vertices[first_vertex]), normal) > 0
        push!(edges, SharpEdge(((mesh.vertices[first_vertex], mesh.vertices[second_vertex]), is_concave)))
    end
    return edges
end

function segment_distance((a, b), point)
    along = sub3(b, a)
    t = clamp(dot3(sub3(point, a), along) / dot3(along, along), 0.0, 1.0)
    return norm3(sub3(point, add3(a, scale3(along, t))))
end

"""
    sharp_corner_points(shape, cell, cell_m) -> Vector{Point3}

칸 (`cell` × `cell_m`에서 시작)과 그 둘레에 있는 오목한 날카로운 모서리 위의 점들.

1. 작은 칸마다 표면 점과 바깥 법선을 하나씩 구한다.
2. 가까운 두 점 A, B의 법선이 다르고 서로 상대 면의 바깥쪽에 있으면 (오목), 두 접평면이 만나는 선에서 모서리 후보를 얻는다.
3. `sharp_corner_near`로 후보 바로 옆에서도 두 면이 그대로인지 확인한다. 둥근 모서리는 여기서 빠진다.

형상 거리의 부호와 표면 근처의 기울기만 쓴다. 기본 도형과 그 합·차·교집합에 쓴다.
"""
function sharp_corner_points(shape::Shape, cell::NTuple{3, Int}, cell_m::Real)
    leaf_m = cell_m / CORNER_LEAVES
    samples = Tuple{Point3, Point3}[]
    corner_of(i, j, k) = (cell[1] * cell_m + i * leaf_m, cell[2] * cell_m + j * leaf_m, cell[3] * cell_m + k * leaf_m)
    block = 4
    blocks = -CORNER_MARGIN:block:(CORNER_LEAVES + CORNER_MARGIN - 1)
    for k0 in blocks, j0 in blocks, i0 in blocks
        if !may_cross_surface(shape, corner_of(i0, j0, k0), block * leaf_m)
            continue
        end
        for k in k0:(k0 + block - 1), j in j0:(j0 + block - 1), i in i0:(i0 + block - 1)
            point = surface_point_in_cube(shape, corner_of(i, j, k), leaf_m)
            if point !== nothing
                push!(samples, (point, surface_normal(shape, point, 1e-3 * leaf_m)))
            end
        end
    end
    corners = Point3[]
    for b in eachindex(samples), a in 1:(b - 1)
        point_a, normal_a = samples[a]
        point_b, normal_b = samples[b]
        if dot3(normal_a, normal_b) > SMOOTH_NORMAL_COSINE
            continue
        end
        gap = sub3(point_b, point_a)
        if norm3(gap) > 4 * leaf_m || dot3(gap, normal_a) <= 0 || dot3(gap, normal_b) >= 0
            continue
        end
        candidate = plane_crossing(point_a, normal_a, point_b, normal_b)
        if candidate === nothing || any(corner -> norm3(sub3(corner, candidate)) < 2 * leaf_m, corners)
            continue
        end
        corner = sharp_corner_near(shape, candidate, normal_a, normal_b, 2 * cell_m)
        if corner !== nothing
            push!(corners, corner)
        end
    end
    return corners
end

# 거리 함수는 두 점 사이 거리보다 많이 바뀌지 않는다. 가운데 값이 반대각선보다 크면 표면이 지나지 않는다.
function may_cross_surface(shape, lower, size_m)
    center = map(x -> x + size_m / 2, lower)
    return abs(signed_distance(shape, center)) <= sqrt(3) / 2 * size_m
end

# 정육면체의 중심과 꼭짓점을 잇는 선이 표면을 지나는 점. 없으면 `nothing`.
function surface_point_in_cube(shape, lower, size_m)
    if !may_cross_surface(shape, lower, size_m)
        return nothing
    end
    center = map(x -> x + size_m / 2, lower)
    center_distance = signed_distance(shape, center)
    for dk in 0:1, dj in 0:1, di in 0:1
        vertex = (lower[1] + di * size_m, lower[2] + dj * size_m, lower[3] + dk * size_m)
        vertex_distance = signed_distance(shape, vertex)
        if (vertex_distance < 0) != (center_distance < 0)
            along(t) = add3(center, scale3(sub3(vertex, center), t))
            return along(surface_crossing(t -> signed_distance(shape, along(t)), 0.0, 1.0, center_distance, vertex_distance, 1e-6 * size_m))
        end
    end
    return nothing
end

# 표면 점의 바깥 법선: 형상 거리의 중앙 차분.
function surface_normal(shape, point, step_m)
    gradient = ntuple(3) do axis
        shift = ntuple(i -> i == axis ? step_m : 0.0, 3)
        return signed_distance(shape, add3(point, shift)) - signed_distance(shape, sub3(point, shift))
    end
    size = norm3(gradient)
    return size > 0 ? scale3(gradient, 1 / size) : gradient
end

# 두 평면이 만나는 선에서 A, B의 가운데에 가장 가까운 점. 평면이 거의 나란하면 `nothing`.
function plane_crossing(point_a, normal_a, point_b, normal_b)
    cosine = dot3(normal_a, normal_b)
    if 1 - cosine^2 < 1e-3
        return nothing
    end
    middle = scale3(add3(point_a, point_b), 0.5)
    offset_a = dot3(sub3(point_a, middle), normal_a)
    offset_b = dot3(sub3(point_b, middle), normal_b)
    along_a = (offset_a - cosine * offset_b) / (1 - cosine^2)
    along_b = (offset_b - cosine * offset_a) / (1 - cosine^2)
    return add3(middle, add3(scale3(normal_a, along_a), scale3(normal_b, along_b)))
end

# 후보에서 두 면을 따라 거리 ρ만큼 간 점이 표면 위이고 법선이 여전히 다르면 날카로운 모서리다.
# ρ를 줄이며 모서리 자리를 고친다. 둥근 모서리 (반지름 ≫ ρ)에서는 그 점이 표면에서 벗어나거나 법선이 같아진다.
function sharp_corner_near(shape, corner, normal_a, normal_b, distance_m)
    for fraction in CORNER_CHECK_FRACTIONS
        reach_m = fraction * distance_m
        # 오목한 모서리에서 면 A는 면 B의 바깥 법선 쪽으로 뻗는다.
        cosine = dot3(normal_a, normal_b)
        toward_a = sub3(normal_b, scale3(normal_a, cosine))
        toward_b = sub3(normal_a, scale3(normal_b, cosine))
        point_a = wall_point(shape, add3(corner, scale3(toward_a, reach_m / norm3(toward_a))), normal_a, reach_m)
        point_b = wall_point(shape, add3(corner, scale3(toward_b, reach_m / norm3(toward_b))), normal_b, reach_m)
        if point_a === nothing || point_b === nothing
            return nothing
        end
        normal_a = surface_normal(shape, point_a, 1e-3 * reach_m)
        normal_b = surface_normal(shape, point_b, 1e-3 * reach_m)
        if dot3(normal_a, normal_b) > SMOOTH_NORMAL_COSINE
            return nothing
        end
        corner = plane_crossing(point_a, normal_a, point_b, normal_b)
        if corner === nothing || norm3(sub3(corner, point_a)) > 2 * reach_m
            return nothing
        end
    end
    return corner
end

# 점을 법선 방향으로 옮겨 표면에 놓는다. 표면이 0.3 reach보다 멀면 `nothing`.
function wall_point(shape, point, normal, reach_m)
    distance_m = signed_distance(shape, point)
    if abs(distance_m) > 0.3 * reach_m
        return nothing
    end
    return sub3(point, scale3(normal, distance_m))
end
