# STL 삼각형 표면을 읽어 부호 거리 도형으로 쓴다.
# 거리는 가장 가까운 삼각형까지의 거리다. 부호는 가장 가까운 점의 법선으로 정한다. 표면이 닫히지 않았거나 겹치면 일반화 감김수로 정한다.

"""
    TriangleMesh(vertices, triangles)

닫힌 삼각형 표면. `vertices`는 꼭짓점 좌표 (m), `triangles`는 꼭짓점 번호 세 개의 목록이다.
`normals`는 안팎을 정하는 법선이다. 틈이 있거나 스스로 겹친 표면이면 `nothing`이다.
"""
struct TriangleMesh <: Shape
    vertices::Vector{Point3}
    triangles::Vector{NTuple{3, Int}}
    box::BoundingBox
    tree::TriangleTree
    normals::Union{Nothing, SurfaceNormals}
    function TriangleMesh(vertices::Vector{Point3}, triangles::Vector{NTuple{3, Int}})
        if isempty(triangles)
            throw(ArgumentError("triangle mesh needs at least one triangle"))
        end
        for triangle in triangles
            for vertex_index in triangle
                if vertex_index < 1 || vertex_index > length(vertices)
                    throw(ArgumentError("triangle vertex index $(vertex_index) is out of range 1:$(length(vertices))"))
                end
            end
        end
        lo = vertices[1]
        hi = vertices[1]
        for vertex in vertices
            lo = min.(lo, vertex)
            hi = max.(hi, vertex)
        end
        tree = TriangleTree(vertices, triangles)
        normals = surface_normals(vertices, triangles)
        if normals !== nothing && !encloses_once(tree, vertices, triangles, normals)
            normals = nothing
        end
        return new(vertices, triangles, BoundingBox(lo, hi), tree, normals)
    end
end

bounding_box(shape::TriangleMesh) = shape.box

"""
    read_stl(path; scale=1.0) -> TriangleMesh

ASCII 또는 이진 STL 파일을 읽는다. 좌표에 `scale`을 곱해 m로 바꾼다 (예: mm 파일은 1e-3).
같은 좌표의 꼭짓점은 하나로 합친다.
"""
function read_stl(path::AbstractString; scale::Real=1.0)
    if isnan(scale) || scale <= 0
        throw(ArgumentError("STL scale must be positive, got $(scale)"))
    end
    bytes = read(path)
    corners = is_binary_stl(bytes) ? binary_stl_corners(bytes) : ascii_stl_corners(String(bytes))
    if isempty(corners) || length(corners) % 3 != 0
        throw(ArgumentError("STL file $(repr(path)) has no complete triangles"))
    end
    vertices = Point3[]
    index_of = Dict{Point3, Int}()
    triangles = NTuple{3, Int}[]
    for first_corner in 1:3:length(corners)
        indices = ntuple(3) do offset
            corner = scale3(corners[first_corner + offset - 1], scale)
            get!(index_of, corner) do
                push!(vertices, corner)
                length(vertices)
            end
        end
        push!(triangles, indices)
    end
    return TriangleMesh(vertices, triangles)
end

function is_binary_stl(bytes::Vector{UInt8})
    if length(bytes) < 84
        return false
    end
    triangle_count = reinterpret(UInt32, bytes[81:84])[1]
    return length(bytes) == 84 + 50 * Int(triangle_count)
end

function binary_stl_corners(bytes::Vector{UInt8})
    triangle_count = Int(reinterpret(UInt32, bytes[81:84])[1])
    corners = Point3[]
    for triangle_index in 0:(triangle_count - 1)
        # 삼각형 하나는 법선 12바이트, 꼭짓점 36바이트, 속성 2바이트다.
        start = 84 + 50 * triangle_index + 12
        values = reinterpret(Float32, bytes[(start + 1):(start + 36)])
        for corner_index in 0:2
            base = 3 * corner_index
            push!(corners, (Float64(values[base + 1]), Float64(values[base + 2]), Float64(values[base + 3])))
        end
    end
    return corners
end

function ascii_stl_corners(text::String)
    corners = Point3[]
    for line in eachline(IOBuffer(text))
        words = split(strip(line))
        if length(words) == 4 && words[1] == "vertex"
            push!(corners, point3(parse.(Float64, words[2:4])))
        end
    end
    return corners
end

"""
    write_stl(path, mesh)

삼각형 표면을 ASCII STL로 쓴다 (시험과 내보내기용).
"""
function write_stl(path::AbstractString, mesh::TriangleMesh)
    open(path, "w") do io
        println(io, "solid nuri")
        for triangle in mesh.triangles
            a = mesh.vertices[triangle[1]]
            b = mesh.vertices[triangle[2]]
            c = mesh.vertices[triangle[3]]
            normal = cross3(sub3(b, a), sub3(c, a))
            normal = scale3(normal, 1 / max(norm3(normal), floatmin(Float64)))
            println(io, "facet normal ", normal[1], " ", normal[2], " ", normal[3])
            println(io, "outer loop")
            for corner in (a, b, c)
                println(io, "vertex ", corner[1], " ", corner[2], " ", corner[3])
            end
            println(io, "endloop")
            println(io, "endfacet")
        end
        println(io, "endsolid nuri")
    end
    return nothing
end

"""
    closest_point_on_triangle(x, a, b, c) -> Point3

삼각형 abc 위에서 x에 가장 가까운 점. 무게중심 영역 판정 (Ericson, Real-Time Collision Detection 5.1.5).
"""
closest_point_on_triangle(x::Point3, a::Point3, b::Point3, c::Point3) = closest_feature_on_triangle(x, a, b, c)[1]

# 가장 가까운 점과 그 자리의 번호: 0은 안쪽, 1~3은 꼭짓점 a, b, c, 4~6은 모서리 ab, bc, ca
function closest_feature_on_triangle(x::Point3, a::Point3, b::Point3, c::Point3)
    ab = sub3(b, a)
    ac = sub3(c, a)
    ax = sub3(x, a)
    d1 = dot3(ab, ax)
    d2 = dot3(ac, ax)
    if d1 <= 0 && d2 <= 0
        return a, 1
    end
    bx = sub3(x, b)
    d3 = dot3(ab, bx)
    d4 = dot3(ac, bx)
    if d3 >= 0 && d4 <= d3
        return b, 2
    end
    edge_ab = d1 * d4 - d3 * d2
    if edge_ab <= 0 && d1 >= 0 && d3 <= 0
        return add3(a, scale3(ab, d1 / (d1 - d3))), 4
    end
    cx = sub3(x, c)
    d5 = dot3(ab, cx)
    d6 = dot3(ac, cx)
    if d6 >= 0 && d5 <= d6
        return c, 3
    end
    edge_ac = d5 * d2 - d1 * d6
    if edge_ac <= 0 && d2 >= 0 && d6 <= 0
        return add3(a, scale3(ac, d2 / (d2 - d6))), 6
    end
    edge_bc = d3 * d6 - d5 * d4
    if edge_bc <= 0 && (d4 - d3) >= 0 && (d5 - d6) >= 0
        weight = (d4 - d3) / ((d4 - d3) + (d5 - d6))
        return add3(b, scale3(sub3(c, b), weight)), 5
    end
    # 삼각형 안쪽 영역
    denominator = 1 / (edge_bc + edge_ac + edge_ab)
    weight_b = edge_ac * denominator
    weight_c = edge_ab * denominator
    return add3(a, add3(scale3(ab, weight_b), scale3(ac, weight_c))), 0
end

"""
    winding_number(mesh, x) -> Float64

일반화 감김수 w(x) = (1/4π) Σ Ω_t(x). Ω_t는 삼각형 t가 x에서 보이는 부호 있는 입체각이다
(Van Oosterom–Strackee 식: tan(Ω/2) = a·(b×c) / (|a||b||c| + (a·b)|c| + (b·c)|a| + (c·a)|b|)).
닫힌 표면 안에서 1, 밖에서 0이다.
"""
function winding_number(mesh::TriangleMesh, x)
    point = point3(x)
    total_solid_angle = 0.0
    for triangle in mesh.triangles
        total_solid_angle += solid_angle(mesh.vertices[triangle[1]], mesh.vertices[triangle[2]], mesh.vertices[triangle[3]], point)
    end
    return total_solid_angle / (4 * pi)
end

"""
    fast_winding_number(mesh, x) -> Float64

상자 트리로 근사한 감김수 (Barill 외 2018의 1차 식). 먼 가지의 입체각 합은 쌍극자 N·(c − x)/|c − x|³로 바꾼다.
안·밖 판정 (문턱 1/2)에 쓴다. 정확한 값은 `winding_number`다.
"""
fast_winding_number(mesh::TriangleMesh, x) = solid_angle_of_node(mesh.tree, mesh.vertices, mesh.triangles, point3(x), 1) / (4 * pi)

"""
    signed_distance(mesh::TriangleMesh, x)

φ(x) = ±min_t |x − p_t(x)|. p_t는 삼각형 t 위의 가장 가까운 점이다.
가장 가까운 점의 법선 n과 (x − p)·n < 0이면 안 (음수)이다. 모서리와 꼭짓점에서는 둘레 삼각형의 법선을 더해 쓴다
(`SurfaceNormals`). 닫히지 않았거나 겹친 표면에서는 감김수가 1/2보다 크면 안이다.
상자 트리로 가까운 삼각형만 본다 (평균 O(log 삼각형 수)).
"""
function signed_distance(mesh::TriangleMesh, x)
    point = point3(x)
    number, closest, closest_squared = closest_triangle(mesh.tree, mesh.vertices, mesh.triangles, point)
    distance = sqrt(closest_squared)
    normals = mesh.normals
    if normals === nothing
        is_inside = fast_winding_number(mesh, point) > 0.5
    else
        a, b, c = mesh.triangles[number]
        feature = closest_feature_on_triangle(point, mesh.vertices[a], mesh.vertices[b], mesh.vertices[c])[2]
        is_inside = dot3(sub3(point, closest), normal_at_closest(normals, mesh.triangles, number, feature)) < 0
    end
    return is_inside ? -distance : distance
end

"""
    enclosed_volume(mesh) -> Float64

닫힌 삼각형 표면이 둘러싼 부피 (m³). 발산 정리: V = (1/6) Σ_t a·(b × c).
"""
enclosed_volume(mesh::TriangleMesh) = signed_volume(mesh.vertices, mesh.triangles)

# 상자 트리를 만들지 않고 부피만 잰다. 삼각형이 안쪽을 보면 음수다.
function signed_volume(vertices::Vector{Point3}, triangles::Vector{NTuple{3, Int}})
    # 원점을 첫 꼭짓점으로 옮겨 반올림 오차를 줄인다.
    origin = vertices[1]
    total = 0.0
    for triangle in triangles
        a = sub3(vertices[triangle[1]], origin)
        b = sub3(vertices[triangle[2]], origin)
        c = sub3(vertices[triangle[3]], origin)
        total += dot3(a, cross3(b, c))
    end
    return total / 6
end

"""
    surface_area(mesh) -> Float64

삼각형 표면의 넓이 (m²). A = Σ_t |(b − a) × (c − a)| / 2.
"""
function surface_area(mesh::TriangleMesh)
    total = 0.0
    for triangle in mesh.triangles
        a = mesh.vertices[triangle[1]]
        b = mesh.vertices[triangle[2]]
        c = mesh.vertices[triangle[3]]
        total += norm3(cross3(sub3(b, a), sub3(c, a))) / 2
    end
    return total
end

"""
    box_triangle_mesh(center, size) -> TriangleMesh

직육면체의 삼각형 표면 (12개, 바깥 방향 법선). 시험과 예제용이다.
"""
function box_triangle_mesh(center, size)
    middle = point3(center)
    half = scale3(point3(size), 0.5)
    vertices = Point3[]
    for corner_z in (-1, 1)
        for corner_y in (-1, 1)
            for corner_x in (-1, 1)
                push!(vertices, add3(middle, (corner_x * half[1], corner_y * half[2], corner_z * half[3])))
            end
        end
    end
    # 꼭짓점 번호: 1 + (x>0) + 2(y>0) + 4(z>0). 각 면을 바깥에서 볼 때 반시계 방향이다.
    triangles = NTuple{3, Int}[
        (1, 3, 2), (2, 3, 4),   # z = −
        (5, 6, 7), (6, 8, 7),   # z = +
        (1, 2, 5), (2, 6, 5),   # y = −
        (3, 7, 4), (4, 7, 8),   # y = +
        (1, 5, 3), (3, 5, 7),   # x = −
        (2, 4, 6), (4, 8, 6),   # x = +
    ]
    return TriangleMesh(vertices, triangles)
end
