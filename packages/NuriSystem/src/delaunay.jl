# 점 삽입으로 들로네 단체를 만들고 면의 소유 관계로 볼록 껍질을 찾는다.

struct DelaunayFacet{Dimension}
    vertices::NTuple{Dimension, Int}
    simplex::Int
    normal::NTuple{Dimension, Float64}
    offset::Float64
end

struct DelaunayMesh{Dimension, VertexCount}
    simplices::Vector{NTuple{VertexCount, Int}}
    neighbors::Matrix{Int}
    facets::Vector{DelaunayFacet{Dimension}}
    hull_vertices::Vector{Int}
    volumes::Vector{Float64}
    diameter::Float64
end

function delaunay_difference(point::NTuple{Dimension}, origin) where {Dimension}
    return ntuple(axis -> point[axis] - origin[axis], Val(Dimension))
end

function delaunay_dot(left::NTuple{Dimension}, right) where {Dimension}
    total = left[1] * right[1]
    for axis in 2:Dimension
        total += left[axis] * right[axis]
    end
    return total
end

function delaunay_cross(left, right)
    return (left[2] * right[3] - left[3] * right[2],
        left[3] * right[1] - left[1] * right[3],
        left[1] * right[2] - left[2] * right[1])
end

function delaunay_det(rows::NTuple{2, NTuple{2, T}}) where {T}
    first_row, second_row = rows
    return first_row[1] * second_row[2] - first_row[2] * second_row[1]
end

function delaunay_det(rows::NTuple{3, NTuple{3, T}}) where {T}
    return delaunay_dot(rows[1], delaunay_cross(rows[2], rows[3]))
end

function delaunay_det(rows::NTuple{4, NTuple{4, T}}) where {T}
    # 제곱 거리 열을 따라 3×3 소행렬식으로 전개한다.
    coordinates = map(row -> (row[1], row[2], row[3]), rows)
    first_row, second_row, third_row, fourth_row = coordinates
    return -rows[1][4] * delaunay_det((second_row, third_row, fourth_row)) +
        rows[2][4] * delaunay_det((first_row, third_row, fourth_row)) -
        rows[3][4] * delaunay_det((first_row, second_row, fourth_row)) +
        rows[4][4] * delaunay_det((first_row, second_row, third_row))
end

function delaunay_predicate_rows(vertices, origin, lifted)
    return map(vertices) do vertex
        delta = delaunay_difference(vertex, origin)
        if lifted
            return (delta..., delaunay_dot(delta, delta))
        end
        return delta
    end
end

function delaunay_predicate_sign(vertices, origin, lifted)
    rows = delaunay_predicate_rows(vertices, origin, lifted)
    determinant = delaunay_det(rows)

    # 열 크기의 곱으로 반올림 오차를 가늠하고, 0에 가까우면 입력 좌표의 정확한 부호를 구한다.
    scale = 1.0
    for column in eachindex(rows)
        scale *= maximum(row -> abs(row[column]), rows)
    end
    if abs(determinant) > 256 * eps(Float64) * scale
        return Int(sign(determinant))
    end
    exact_vertices = map(vertex -> map(Rational{BigInt}, vertex), vertices)
    exact_origin = map(Rational{BigInt}, origin)
    exact_rows = delaunay_predicate_rows(exact_vertices, exact_origin, lifted)
    return Int(sign(delaunay_det(exact_rows)))
end

function delaunay_oriented(points, simplex::NTuple{VertexCount, Int}) where {VertexCount}
    origin = points[simplex[1]]
    vertices = ntuple(i -> points[simplex[i + 1]], Val(VertexCount - 1))
    orientation = delaunay_predicate_sign(vertices, origin, false)
    if orientation == 0
        return nothing
    elseif orientation < 0
        return (simplex[2], simplex[1], simplex[3:end]...)
    end
    return simplex
end

function delaunay_in_sphere(points, simplex::NTuple{VertexCount, Int}, point) where {VertexCount}
    vertices = map(vertex -> points[vertex], simplex)
    # 양의 방향으로 놓인 단체에서 내부의 행렬식 부호는 2D에서 +, 3D에서 −다.
    inside_sign = isodd(VertexCount) ? 1 : -1
    sign_at_point = delaunay_predicate_sign(vertices, point, true)
    if sign_at_point == 0 && VertexCount == 3
        return delaunay_tie_inside(vertices, point)
    end
    return sign_at_point == inside_sign
end

"""
    delaunay_tie_inside(triangle, point) -> Bool

네 점이 한 원 위에 있으면 (예: 격자의 직사각형) 삼각형을 나누는 방법이 둘이다. 좌표를 (x, y) 차례로 견주어 큰 점일수록
원 밖으로 더 밀어 하나를 고른다 (Devillers와 Teillaud의 기호 섭동, CGAL의 규칙). 점을 넣는 차례가 달라도 결과가 같다.
Simscape는 칸마다 다르게 고른다. CompressorMapWithScatteredLookup에서 알 수 있는 7칸 가운데 5칸이 이 규칙과 같다.
`triangle`은 반시계 방향이다. 직사각형에서는 (x 최대, y 최대)인 점과 (x 최소, y 최소)인 점을 잇지 않는다.
"""
function delaunay_tie_inside(triangle, point)
    orientation(a, b, c) = delaunay_predicate_sign((b, c), a, false)
    a, b, c = triangle
    for largest in sort([a, b, c, point]; rev=true)
        if largest == point
            return false
        end
        side = largest == c ? orientation(a, b, point) : largest == b ? orientation(a, point, c) :
            orientation(point, b, c)
        if side != 0
            return side > 0
        end
    end
    return false
end

function delaunay_face(simplex::NTuple{VertexCount, Int}, opposite) where {VertexCount}
    vertices = ntuple(i -> simplex[i < opposite ? i : i + 1], Val(VertexCount - 1))
    return sort(vertices)
end

function delaunay_insert!(simplices, points, point_index, ::Val{Dimension}) where {Dimension}
    face_counts = Dict{NTuple{Dimension, Int}, Int}()
    filter!(simplices) do simplex
        if !delaunay_in_sphere(points, simplex, points[point_index])
            return true
        end
        # 두 번 나타난 면은 지운 영역 내부에 있고 한 번 나타난 면만 경계에 있다.
        for opposite in eachindex(simplex)
            face = delaunay_face(simplex, opposite)
            face_counts[face] = get(face_counts, face, 0) + 1
        end
        return false
    end
    for face in sort!(collect(keys(face_counts)))
        if face_counts[face] == 1
            simplex = delaunay_oriented(points, (face..., point_index))
            if simplex !== nothing
                push!(simplices, simplex)
            end
        end
    end
    return nothing
end

function delaunay_simplices(points::Vector{NTuple{Dimension, Float64}}, diameter) where {Dimension}
    N = length(points)
    # 각 축 방향으로 뻗은 큰 단체가 첫 자료점 주위의 전체 점 집합을 감싼다.
    radius = 1e4 * diameter
    origin = first(points)
    enclosure = copy(points)
    for vertex in 0:Dimension
        point = ntuple(Val(Dimension)) do axis
            offset = axis == vertex ? (2 * Dimension + 1) * radius : -radius
            return origin[axis] + offset
        end
        push!(enclosure, point)
    end
    initial = ntuple(i -> N + i, Val(Dimension + 1))
    simplices = [initial]
    for i in eachindex(points)
        delaunay_insert!(simplices, enclosure, i, Val(Dimension))
    end
    filter!(simplex -> maximum(simplex) <= N, simplices)
    sort!(simplices; by=sort)
    return simplices
end

function delaunay_facet_normal(points, face::NTuple{2, Int})
    edge = delaunay_difference(points[face[2]], points[face[1]])
    return (edge[2], -edge[1])
end

function delaunay_facet_normal(points, face::NTuple{3, Int})
    origin = points[face[1]]
    first_edge = delaunay_difference(points[face[2]], origin)
    second_edge = delaunay_difference(points[face[3]], origin)
    return delaunay_cross(first_edge, second_edge)
end

function delaunay_boundary_facet(points, face, simplex, opposite, diameter)
    origin = points[face[1]]
    normal = delaunay_facet_normal(points, face)
    normal_length = hypot(normal...)
    interior = delaunay_difference(points[opposite], origin)
    if iszero(normal_length)
        throw(ArgumentError("scattered lookup table points are not in general position"))
    end
    if delaunay_dot(normal, interior) > 0
        normal_length = -normal_length
    end
    unit_normal = map(component -> component / normal_length, normal)
    offset = delaunay_dot(unit_normal, origin)
    for point in points
        distance = delaunay_dot(unit_normal, delaunay_difference(point, origin))
        if distance > 1e-12 * diameter
            throw(ArgumentError("scattered lookup table points are not in general position"))
        end
    end
    return DelaunayFacet(face, simplex, unit_normal, offset)
end

function delaunay_faces(points::Vector{NTuple{Dimension, Float64}},
        simplices::Vector{NTuple{VertexCount, Int}}, diameter) where {Dimension, VertexCount}
    owners = Dict{NTuple{Dimension, Int}, Tuple{Int, Int}}()
    neighbors = zeros(Int, VertexCount, length(simplices))
    for (simplex_index, simplex) in enumerate(simplices)
        for opposite in eachindex(simplex)
            face = delaunay_face(simplex, opposite)
            owner, owner_opposite = get(owners, face, (0, 0))
            if owner == 0
                owners[face] = (simplex_index, opposite)
            elseif neighbors[owner_opposite, owner] == 0
                neighbors[opposite, simplex_index] = owner
                neighbors[owner_opposite, owner] = simplex_index
            else
                throw(ArgumentError("scattered lookup table points are not in general position"))
            end
        end
    end
    facets = DelaunayFacet{Dimension}[]
    for face in sort!(collect(keys(owners)))
        simplex, opposite = owners[face]
        if neighbors[opposite, simplex] == 0
            vertex = simplices[simplex][opposite]
            push!(facets, delaunay_boundary_facet(points, face, simplex, vertex, diameter))
        end
    end
    return neighbors, facets
end

function delaunay_hull_vertices(facets::Vector{DelaunayFacet{Dimension}}, N) where {Dimension}
    normals = [NTuple{Dimension, Float64}[] for i in 1:N]
    for facet in facets
        for vertex in facet.vertices
            directions = normals[vertex]
            # 같은 평면을 여러 경계 단체가 나누어도 법선은 한 번만 센다.
            if all(normal -> hypot(delaunay_difference(normal, facet.normal)...) > 1e-12, directions)
                push!(directions, facet.normal)
            end
        end
    end

    vertices = Int[]
    for (vertex, directions) in enumerate(normals)
        basis = NTuple{Dimension, Float64}[]
        for direction in directions
            # 직교 투영으로 독립인 법선 방향을 센다.
            residual = direction
            for unit in basis
                projection = delaunay_dot(unit, residual)
                residual = ntuple(axis -> residual[axis] - projection * unit[axis], Val(Dimension))
            end
            residual_length = hypot(residual...)
            if residual_length > 1e-12
                push!(basis, map(component -> component / residual_length, residual))
            end
            if length(basis) == Dimension
                push!(vertices, vertex)
                break
            end
        end
    end
    return vertices
end

function delaunay_mesh(points::Vector{NTuple{Dimension, Float64}}) where {Dimension}
    diameter = 0.0
    for (i, point) in enumerate(points)
        for previous_index in 1:(i - 1)
            diameter = max(diameter, hypot(delaunay_difference(point, points[previous_index])...))
        end
    end
    simplices = delaunay_simplices(points, diameter)
    if isempty(simplices)
        throw(ArgumentError("scattered lookup table points must span all $Dimension dimensions"))
    end
    volumes = Float64[]
    for simplex in simplices
        origin = points[simplex[1]]
        edges = ntuple(i -> delaunay_difference(points[simplex[i + 1]], origin), Val(Dimension))
        volume = abs(delaunay_det(edges)) / factorial(Dimension)
        if iszero(volume)
            throw(ArgumentError("scattered lookup table points are not in general position"))
        end
        push!(volumes, volume)
    end
    neighbors, facets = delaunay_faces(points, simplices, diameter)
    vertices = delaunay_hull_vertices(facets, length(points))
    return DelaunayMesh(simplices, neighbors, facets, vertices, volumes, diameter)
end
