# 모서리 (꺾은선)와 점에 주는 고정과 힘의 적분점이다. 면의 적분점 (`FaceQuadrature`)과 같은 틀에 담는다.
# 이론에서는 선이나 점에 준 힘과 고정 둘레의 응력이 무한대다. 변위와 멀리 떨어진 곳의 응력을 볼 때 쓴다.

"""
    EdgeSelector(points)
    EdgeSelector(first_point, last_point)

형상 표면의 선분이나, 점 여러 개를 차례로 잇는 꺾은선을 고른다. 굽은 모서리는 꺾은선으로 가깝게 만든다. 적분 가중치는 길이 (m)다.
"""
struct EdgeSelector <: SurfaceSelector
    points::Vector{Point3}
    function EdgeSelector(points)
        places = [point3(point) for point in points]
        if length(places) < 2 || any(((first_point, last_point),) -> first_point == last_point, edge_segments(places))
            throw(ArgumentError("an edge needs two or more points, and neighbors must differ; got $(places)"))
        end
        return new(places)
    end
end

EdgeSelector(first_point, last_point) = EdgeSelector([first_point, last_point])

edge_segments(points::Vector{Point3}) = zip(points[1:end-1], points[2:end])

"""
    PointSelector(point)

형상 표면의 점 하나를 고른다. 적분 가중치는 1이다.
"""
struct PointSelector <: SurfaceSelector
    point::Point3
end

support_penalty(::EdgeSelector, penalty_factor, youngs_modulus_pa, h) = penalty_factor * youngs_modulus_pa
support_penalty(::PointSelector, penalty_factor, youngs_modulus_pa, h) = penalty_factor * youngs_modulus_pa * h

face_distance(selector::EdgeSelector, point::Point3) = minimum(segment -> segment_distance(segment, point), edge_segments(selector.points))
face_distance(selector::PointSelector, point::Point3) = norm3(sub3(point, selector.point))
on_face(selector::Union{EdgeSelector, PointSelector}, point, tolerance_m::Real) = face_distance(selector, point3(point)) <= tolerance_m

# 모서리 조각마다의 가우스 점 수. 축에 나란한 모서리에서 N_a N_b (4차)를 정확히 적분한다.
const EDGE_GAUSS_COUNT = 5
# 고른 선분이 형상 표면에서 이보다 멀면 (요소 크기의 비율) 잘못 적은 것으로 본다.
const EDGE_SURFACE_TOLERANCE = 1e-2

"""
    face_quadrature(mesh, selector::EdgeSelector) -> FaceQuadrature

선분마다 가장 작은 요소의 격자 면에서 자르고, 조각마다 가우스 점을 놓는다. 법선은 0이다.
"""
function face_quadrature(mesh::SolidMesh, selector::EdgeSelector)
    gauss_points, gauss_weights = gauss_legendre(EDGE_GAUSS_COUNT)
    places = Point3[]
    weights = Float64[]
    for (first_point, last_point) in edge_segments(selector.points)
        direction = sub3(last_point, first_point)
        cuts = grid_cuts(mesh, first_point, direction)
        for (start, stop) in zip(cuts[1:end-1], cuts[2:end])
            if stop - start <= 1e-12
                continue
            end
            for (gauss_point, gauss_weight) in zip(gauss_points, gauss_weights)
                fraction = start + (stop - start) * (gauss_point + 1) / 2
                push!(places, add3(first_point, scale3(direction, fraction)))
                push!(weights, gauss_weight * (stop - start) / 2 * norm3(direction))
            end
        end
    end
    return place_quadrature(mesh, selector, places, weights)
end

# 선분 p + s d (0 ≤ s ≤ 1)가 가장 작은 요소의 격자 면과 만나는 s. 두 끝을 넣어 크기순으로 돌려준다.
function grid_cuts(mesh::SolidMesh, first_point::Point3, direction::Point3)
    h = smallest_element_size(mesh)
    cuts = [0.0, 1.0]
    for axis in 1:3
        if abs(direction[axis]) <= 1e-12 * norm3(direction)
            continue
        end
        ends = minmax(first_point[axis], first_point[axis] + direction[axis])
        for index in ceil(Int, (ends[1] - mesh.origin[axis]) / h):floor(Int, (ends[2] - mesh.origin[axis]) / h)
            push!(cuts, clamp((mesh.origin[axis] + index * h - first_point[axis]) / direction[axis], 0.0, 1.0))
        end
    end
    return sort!(cuts)
end

face_quadrature(mesh::SolidMesh, selector::PointSelector) = place_quadrature(mesh, selector, [selector.point], [1.0])

# 주어진 자리마다 그 자리를 담은 요소에서 모양 함수를 잰다.
function place_quadrature(mesh::SolidMesh, selector::SurfaceSelector, places, weights)
    position_of = Dict(element => position for (position, element) in enumerate(mesh.active_elements))
    result = FaceQuadrature(Int[], Float64[], Point3[], Vector{Float64}[], selector)
    for (place, weight) in zip(places, weights)
        positions = touching_positions(mesh, position_of, place, 1e-6)
        if isempty(positions)
            # 꺾은선은 굽은 면에서 조금 떠 있어서, 재료가 없어 쓰지 않는 요소에 들어갈 수 있다. 옆의 쓰이는 요소를 찾는다.
            positions = touching_positions(mesh, position_of, place, EDGE_SURFACE_TOLERANCE)
        end
        if isempty(positions) || abs(signed_distance(mesh.shape, place)) > EDGE_SURFACE_TOLERANCE * smallest_element_size(mesh)
            throw(ArgumentError("point $(place) of the chosen edge or point is not on the surface of the shape"))
        end
        position = argmax(candidate -> mesh.volume_fraction[mesh.active_elements[candidate]], positions)
        reference = physical_to_reference(mesh, mesh.active_elements[position], place)
        push!(result.element_positions, position)
        push!(result.weights_m2, weight)
        push!(result.normals, (0.0, 0.0, 0.0))
        push!(result.shape_values, collect(q2_values(map(value -> clamp(value, -1.0, 1.0), reference))))
    end
    return result
end

# 점을 담거나 점에서 요소 크기의 `reach`배 안에 있는 쓰이는 요소들의 위치 (`mesh.active_elements` 순서).
function touching_positions(mesh::SolidMesh, position_of::Dict{Int, Int}, point::Point3, reach::Real)
    nudge_m = reach * smallest_element_size(mesh)
    positions = Int[]
    for k in (-1, 1), j in (-1, 1), i in (-1, 1)
        moved = ntuple(axis -> clamp(point[axis] + (i, j, k)[axis] * nudge_m, mesh.origin[axis],
                                     mesh.origin[axis] + (mesh.dims[axis] - 1e-9) * mesh.element_size_m), 3)
        position = get(position_of, element_containing(mesh, moved), 0)
        if position > 0
            push!(positions, position)
        end
    end
    return unique!(positions)
end
