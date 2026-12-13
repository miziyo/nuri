# 산포 조회 표는 걸음 동안 단체 또는 가장 가까운 껍질 꼭짓점을 고정한다.

struct ScatteredPlane{Dimension, VertexCount}
    barycentric_gradients::NTuple{VertexCount, NTuple{Dimension, Float64}}
    gradient::NTuple{Dimension, Float64}
    offset::Float64
end

"""
    ScatteredLookupTable(coordinates, values; extrapolation=:linear)

2~3개의 스칼라 입력 u와 스칼라 출력 y를 갖는 산포 조회 표를 만든다.
입출력은 같은 SI 단위 또는 무차원이다. `coordinates`는 축마다 점 좌표를
나열한 실수 벡터의 튜플 또는 벡터이며, `values[i]`는 점 pᵢ의 표 값 fᵢ다.

들로네 단체 안에서는 Σλᵢ = 1, u = Σλᵢ pᵢ인 무게중심 좌표로
y = Σλᵢ fᵢ = gₛ·u + cₛ를 계산한다. 볼록 껍질 밖에서는 가장 가까운
껍질 꼭짓점 v를 쓰며 거리 동률이면 점 번호가 작은 쪽을 고른다.
`:nearest`의 출력은 fᵥ, `:linear`의 출력은 fᵥ + Gᵥ·(u − pᵥ)다.
Gᵥ = Σₛ |Vₛ| gₛ / Σₛ |Vₛ|는 v에 붙은 단체들의 넓이 또는 부피 가중 평균이다.

모드는 양의 단체 번호 s 또는 음의 껍질 꼭짓점 목록 번호 −j다.
단체 안에서는 min λᵢ를, 밖에서는 max_F(n_F·u − d_F)와 다른 껍질
꼭짓점까지의 거리 제곱 차이의 최솟값을 감시한다. 감시 값이 하강 교차하면
모드를 바꾼다. 시작 모드는 시작 직후의 탐침 입력에서 찾는다.
"""
struct ScatteredLookupTable{Dimension, VertexCount} <: Block
    points::Vector{NTuple{Dimension, Float64}}
    values::Vector{Float64}
    extrapolation::Symbol
    mesh::DelaunayMesh{Dimension, VertexCount}
    planes::Vector{ScatteredPlane{Dimension, VertexCount}}
    vertex_gradients::Vector{NTuple{Dimension, Float64}}

    function ScatteredLookupTable(coordinates, values; extrapolation=:linear)
        if !isa(coordinates, Union{Tuple, AbstractVector})
            throw(ArgumentError("scattered lookup table coordinates must be a tuple or vector of real vectors"))
        end
        dimension = length(coordinates)
        if dimension ∉ (2, 3)
            throw(ArgumentError("scattered lookup table must have two or three axes"))
        end
        if extrapolation !== :linear && extrapolation !== :nearest
            throw(ArgumentError("invalid scattered lookup table extrapolation: $extrapolation"))
        end
        if !isa(values, AbstractVector)
            throw(ArgumentError("scattered lookup table values must be a real vector"))
        end
        N = length(values)
        if N < dimension + 1
            throw(ArgumentError("scattered lookup table requires at least $(dimension + 1) points"))
        end
        for coordinate in coordinates
            if !isa(coordinate, AbstractVector) || length(coordinate) != N
                throw(ArgumentError("scattered lookup table coordinate vectors must match the values length"))
            end
        end

        axes_values = map(coordinate -> map(lookup_finite_value, collect(coordinate)), Tuple(coordinates))
        table_values = map(lookup_finite_value, collect(values))
        points = [map(axis -> axis[i], axes_values) for i in 1:N]
        # 부호 있는 0은 집합에서 같은 좌표가 되도록 먼저 정규화한다.
        for i in eachindex(points)
            points[i] = map(component -> component + 0.0, points[i])
        end
        if length(Set(points)) != N
            throw(ArgumentError("scattered lookup table points must be distinct"))
        end
        mesh = delaunay_mesh(points)
        planes = [scattered_plane(points, table_values, simplex) for simplex in mesh.simplices]
        vertex_gradients = scattered_vertex_gradients(mesh, planes)
        return new{dimension, dimension + 1}(points, table_values, extrapolation, mesh, planes, vertex_gradients)
    end
end

function scattered_barycentric_gradients(edges::NTuple{2})
    first_edge, second_edge = edges
    scale = delaunay_det(edges)
    return ((second_edge[2] / scale, -second_edge[1] / scale),
        (-first_edge[2] / scale, first_edge[1] / scale))
end

function scattered_barycentric_gradients(edges::NTuple{3})
    first_edge, second_edge, third_edge = edges
    scale = delaunay_det(edges)
    return (map(component -> component / scale, delaunay_cross(second_edge, third_edge)),
        map(component -> component / scale, delaunay_cross(third_edge, first_edge)),
        map(component -> component / scale, delaunay_cross(first_edge, second_edge)))
end

function scattered_plane(points::Vector{NTuple{Dimension, Float64}}, values,
        simplex::NTuple{VertexCount, Int}) where {Dimension, VertexCount}
    # 원점을 첫 꼭짓점으로 옮긴 뒤 변 행렬의 역행렬로 λ₂,…,λ_K를 구한다.
    origin = points[simplex[1]]
    edges = ntuple(i -> delaunay_difference(points[simplex[i + 1]], origin), Val(Dimension))
    edge_gradients = scattered_barycentric_gradients(edges)
    first_gradient = ntuple(axis -> -sum(gradient -> gradient[axis], edge_gradients), Val(Dimension))
    barycentric_gradients = (first_gradient, edge_gradients...)

    # y = f₁ + Σᵢ₌₂ λᵢ (fᵢ − f₁)를 원래 좌표의 평면 계수로 바꾼다.
    differences = ntuple(i -> values[simplex[i + 1]] - values[simplex[1]], Val(Dimension))
    gradient = ntuple(Val(Dimension)) do axis
        return sum(i -> differences[i] * edge_gradients[i][axis], 1:Dimension)
    end
    offset = values[simplex[1]] - delaunay_dot(gradient, origin)
    return ScatteredPlane(barycentric_gradients, gradient, offset)
end

function scattered_vertex_gradients(mesh::DelaunayMesh{Dimension}, planes) where {Dimension}
    return map(mesh.hull_vertices) do vertex
        # 꼭짓점에 붙은 단체들의 기울기를 넓이 또는 부피로 가중한다.
        weighted = ntuple(axis -> 0.0, Val(Dimension))
        total_volume = 0.0
        for (i, simplex) in enumerate(mesh.simplices)
            if vertex in simplex
                volume = mesh.volumes[i]
                gradient = planes[i].gradient
                weighted = ntuple(axis -> weighted[axis] + volume * gradient[axis], Val(Dimension))
                total_volume += volume
            end
        end
        return map(component -> component / total_volume, weighted)
    end
end

n_inputs(::ScatteredLookupTable{Dimension}) where {Dimension} = Dimension
n_outputs(::ScatteredLookupTable) = 1
has_direct_feedthrough(::ScatteredLookupTable) = true
n_events(::ScatteredLookupTable) = 2
event_directions(::ScatteredLookupTable) = [-1, -1]
event_terminal(::ScatteredLookupTable) = [true, true]
simulation_internal_state(::ScatteredLookupTable) = Ref(1)

const SCATTERED_MODE_TOLERANCE = 1e-10

function scattered_minimum_weight(block, simplex, u)
    # 첫 꼭짓점에서 λ₁ = 1이고 나머지는 0이다. delta는 u의 반대 방향이다.
    origin = block.points[block.mesh.simplices[simplex][1]]
    delta = delaunay_difference(origin, u)
    gradients = block.planes[simplex].barycentric_gradients
    smallest = 1.0 - delaunay_dot(gradients[1], delta)
    opposite = 1
    for i in 2:length(gradients)
        weight = -delaunay_dot(gradients[i], delta)
        if weight < smallest
            smallest = weight
            opposite = i
        end
    end
    return smallest, opposite
end

function scattered_vertex_distance_squared(block, vertex_index, u)
    vertex = block.mesh.hull_vertices[vertex_index]
    delta = delaunay_difference(block.points[vertex], u)
    return delaunay_dot(delta, delta)
end

function scattered_nearest_vertex(block, u, excluded=0)
    nearest = 0
    distance_squared = Inf
    # 꼭짓점은 자료 번호 순서이므로 거리가 같으면 먼저 본 점을 유지한다.
    for i in eachindex(block.mesh.hull_vertices)
        if i != excluded
            candidate = scattered_vertex_distance_squared(block, i, u)
            if nearest == 0 || candidate < distance_squared
                nearest = i
                distance_squared = candidate
            end
        end
    end
    return nearest, distance_squared
end

function scattered_hull_distance(block, u)
    distance = -Inf
    owner = 0
    for facet in block.mesh.facets
        candidate = delaunay_dot(facet.normal, u) - facet.offset
        if candidate > distance
            distance = candidate
            owner = facet.simplex
        end
    end
    return distance, owner
end

function scattered_locate(block, u)
    best_simplex = 0
    best_weight = -Inf
    for simplex in eachindex(block.mesh.simplices)
        weight, _ = scattered_minimum_weight(block, simplex, u)
        if weight > best_weight
            best_weight = weight
            best_simplex = simplex
        end
    end
    if best_weight >= -SCATTERED_MODE_TOLERANCE
        return best_simplex
    end
    nearest, _ = scattered_nearest_vertex(block, u)
    return -nearest
end

function scattered_value(block, mode, u)
    if mode > 0
        plane = block.planes[mode]
        return delaunay_dot(plane.gradient, u) + plane.offset
    end
    vertex_index = -mode
    vertex = block.mesh.hull_vertices[vertex_index]
    value = block.values[vertex]
    if block.extrapolation === :linear
        delta = delaunay_difference(block.points[vertex], u)
        value -= delaunay_dot(block.vertex_gradients[vertex_index], delta)
    end
    return value
end

function outputs!(y, block::ScatteredLookupTable, x, u, t)
    y[1] = scattered_value(block, scattered_locate(block, u), u)
    return nothing
end

function simulation_output!(y, block::ScatteredLookupTable, x, u, t, mode::Ref{Int}, workspace)
    y[1] = scattered_value(block, mode[], u)
    return nothing
end

function event_values!(guards, block::ScatteredLookupTable, x, u, t, mode::Ref{Int})
    if mode[] > 0
        guards[1], _ = scattered_minimum_weight(block, mode[], u)
        guards[2] = 1.0
    else
        vertex_index = -mode[]
        guards[1], _ = scattered_hull_distance(block, u)
        _, other_distance = scattered_nearest_vertex(block, u, vertex_index)
        guards[2] = other_distance - scattered_vertex_distance_squared(block, vertex_index, u)
    end
    return nothing
end

function apply_event!(x, block::ScatteredLookupTable, u, t, index, mode::Ref{Int})
    if mode[] > 0
        _, opposite = scattered_minimum_weight(block, mode[], u)
        neighbor = block.mesh.neighbors[opposite, mode[]]
        if neighbor == 0
            nearest, _ = scattered_nearest_vertex(block, u)
            mode[] = -nearest
        else
            mode[] = neighbor
        end
    elseif index == 1
        _, owner = scattered_hull_distance(block, u)
        mode[] = owner
    else
        nearest, _ = scattered_nearest_vertex(block, u, -mode[])
        mode[] = -nearest
    end
    return nothing
end

function refresh_mode!(mode::Ref{Int}, block::ScatteredLookupTable, x, u, t)
    if mode[] > 0
        weight, _ = scattered_minimum_weight(block, mode[], u)
        valid = weight >= -SCATTERED_MODE_TOLERANCE
    else
        vertex_index = -mode[]
        distance, _ = scattered_hull_distance(block, u)
        _, other_distance = scattered_nearest_vertex(block, u, vertex_index)
        margin = other_distance - scattered_vertex_distance_squared(block, vertex_index, u)
        L = block.mesh.diameter
        valid = distance >= -SCATTERED_MODE_TOLERANCE * L &&
            margin >= -SCATTERED_MODE_TOLERANCE * L^2
    end
    # 사건 직후 경계 위에 있는 입력의 반올림 오차 때문에 모드가 되돌아가는 것을 막는다.
    if !valid
        mode[] = scattered_locate(block, u)
    end
    return nothing
end

function start_mode!(mode::Ref{Int}, block::ScatteredLookupTable, x, u, t, x_probe, u_probe, t_probe)
    mode[] = scattered_locate(block, u_probe)
    return nothing
end
