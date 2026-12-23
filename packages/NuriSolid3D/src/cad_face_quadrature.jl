# STEP·STL 면 번호로 고른 표면의 적분점이다. 굽은 면과 기울어진 면에도 고정, 힘, 압력을 줄 수 있다.
# CAD 면의 삼각형을 배경 요소로 자르고, 조각마다 가우스 점을 놓는다.

"""
    CadFaceSelector(catalog, faces)

STEP·STL 형상의 면을 번호나 이름으로 고른다. `catalog`는 `boundary_faces(shape)`다.
"""
struct CadFaceSelector <: SurfaceSelector
    region::FaceRegion
end

CadFaceSelector(catalog::FaceCatalog, faces) = CadFaceSelector(FaceRegion(catalog, faces))

function on_face(selector::CadFaceSelector, point, tolerance_m::Real)
    return signed_distance(FaceNeighborhood(selector.region), point) <= tolerance_m
end

# 삼각형을 요소로 자를 때 형상 안쪽으로 옮기는 거리 / h. 요소 경계에 놓인 면을 형상 쪽 요소에 준다.
const FACE_SHIFT_FRACTION = 1e-7
# 표면 판정에서 삼각형 앞뒤로 보는 거리 / h
const FACE_SIDE_FRACTION = 1e-6

"""
    face_quadrature(mesh, selector::CadFaceSelector; max_depth=6, is_untouched=false) -> FaceQuadrature

고른 면의 삼각형을 요소마다 잘라 적분점을 놓는다. 넓이와 법선은 삼각형의 것이다.

- 풀 형상에 남아 있는 부분만 쓴다. 점 p의 바로 뒤 p − δn이 형상 안이고 바로 앞 p + δn이 밖이어야 한다.
  일부만 남은 조각은 `max_depth`번까지 4개로 나눈다.
- `is_untouched`: 풀 형상이 CAD 형상에서 작은 특징만 지운 것이고, 지운 특징이 고른 면에 닿지 않으면 참이다. 그러면 면이 그대로 남아 있으므로
  CAD 형상을 그대로 푸는 것처럼 조각을 확인하지 않는다 (확인은 요소를 나눈 격자에서 풀이보다 오래 걸린다).
- 큰 조각은 총차수 8까지 정확한 규칙을 쓴다 (평면에서 벌칙 항 N_a N_b가 정확함). 작은 조각은 낮은 차수를 쓴다.
"""
function face_quadrature(mesh::SolidMesh, selector::CadFaceSelector; max_depth::Integer=6, is_untouched::Bool=false)
    # 형상 안쪽으로 옮기는 거리와 앞뒤를 보는 거리는 가장 작은 요소에 맞춘다.
    h = smallest_element_size(mesh)
    result = FaceQuadrature(Int[], Float64[], Point3[], Vector{Float64}[], selector)
    position_of = zeros(Int, length(mesh.state))
    for (position, element) in enumerate(mesh.active_elements)
        position_of[element] = position
    end
    catalog = selector.region.catalog
    # 형상이 STEP·STL 하나뿐이면 조각이 작은 구멍을 품을 수 없으므로 미리 나누지 않는다.
    whole_surface = (is_untouched || mesh.shape === catalog.shape) && catalog.shape isa Union{StepSolid, PlacedSolid, TriangleMesh}
    first_size_m = whole_surface ? Inf : h / 8
    if whole_surface && !(catalog.shape isa TriangleMesh)
        # STEP 입체 하나의 닫힌 표면은 모두 형상의 경계다. 조각마다 앞뒤를 확인하지 않는다 (`nothing`).
        first_size_m = nothing
    end
    chosen = Set(selector.region.numbers)
    for (triangle, number) in zip(catalog.triangles, catalog.triangle_face)
        is_chosen = number in chosen
        if !is_chosen
            continue
        end
        points = map(vertex -> catalog.vertices[vertex], triangle)
        area_vector = cross3(sub3(points[2], points[1]), sub3(points[3], points[1]))
        if norm3(area_vector) <= 0
            continue
        end
        normal = scale3(area_vector, 1 / norm3(area_vector))
        shift = scale3(normal, FACE_SHIFT_FRACTION * h)
        add_cad_triangle!(result, mesh, position_of, map(point -> sub3(point, shift), points), shift, normal, first_size_m, max_depth)
    end
    if isempty(result.weights_m2)
        throw(ArgumentError("faces $(selector.region.numbers) are not on the boundary of the solved shape"))
    end
    return result
end

# 옮긴 삼각형을 지나는 요소마다 자른다.
function add_cad_triangle!(result::FaceQuadrature, mesh::SolidMesh, position_of, points, shift, normal, first_size_m, max_depth)
    lo = ntuple(axis -> minimum(p -> p[axis], points), 3)
    hi = ntuple(axis -> maximum(p -> p[axis], points), 3)
    for_each_element_in_box(mesh, lo, hi) do crossed_element
        key = mesh.elements[crossed_element]
        indices = (key.i, key.j, key.k)
        h = element_size(mesh, crossed_element)
        is_grid_end = any(axis -> indices[axis] == 0 || indices[axis] == mesh.dims[axis] * 2^key.level - 1, 1:3)
        if !is_grid_end && triangle_misses_cube(points, normal, reference_to_physical(mesh, crossed_element, (0.0, 0.0, 0.0)), h)
            return
        end
        polygon = collect(Point3, points)
        for axis in 1:3
            # 격자 끝 요소는 바깥쪽을 자르지 않는다: 반올림으로 상자 밖에 놓인 점도 센다.
            if indices[axis] > 0
                polygon = clip_polygon(polygon, axis, mesh.origin[axis] + indices[axis] * h, 1.0)
            end
            if indices[axis] < mesh.dims[axis] * 2^key.level - 1
                polygon = clip_polygon(polygon, axis, mesh.origin[axis] + (indices[axis] + 1) * h, -1.0)
            end
        end
        if length(polygon) < 3
            return
        end
        element = nearest_active_element(mesh, position_of, crossed_element, polygon)
        if element == 0
            return
        end
        for index in 2:(length(polygon) - 1)
            piece = (polygon[1], polygon[index], polygon[index + 1])
            add_surface_piece!(result, mesh, element, position_of[element], piece, shift, normal, first_size_m, max_depth)
        end
    end
    return result
end

# 삼각형이 정육면체 (중심, 변 h) 밖이 확실하면 참. 삼각형의 평면과 세 변의 옆 평면 가운데 하나가 둘을 가르는지 본다.
function triangle_misses_cube(points, normal, center, h)
    # 방향 n으로 본 정육면체 반폭은 h (|n₁| + |n₂| + |n₃|) / 2다. 반올림 오차만큼 넉넉하게 본다.
    half_width(direction) = 0.5000001 * h * (abs(direction[1]) + abs(direction[2]) + abs(direction[3]))
    if abs(dot3(normal, sub3(center, points[1]))) > half_width(normal)
        return true
    end
    for index in 1:3
        edge = sub3(points[mod1(index + 1, 3)], points[index])
        outward = cross3(edge, normal)
        if dot3(outward, sub3(center, points[index])) > half_width(outward)
            return true
        end
    end
    return false
end

# 다각형에서 side·(x_axis − value) ≥ 0인 부분
function clip_polygon(polygon::Vector{Point3}, axis::Int, value::Float64, side::Float64)
    clipped = Point3[]
    for index in eachindex(polygon)
        current = polygon[index]
        next = polygon[mod1(index + 1, length(polygon))]
        current_value = side * (current[axis] - value)
        next_value = side * (next[axis] - value)
        if current_value >= 0
            push!(clipped, current)
        end
        if (current_value > 0 && next_value < 0) || (current_value < 0 && next_value > 0)
            push!(clipped, add3(current, scale3(sub3(next, current), current_value / (current_value - next_value))))
        end
    end
    return clipped
end

# 조각이 놓인 요소. 형상이 요소를 아주 조금만 지나 풀이에서 빠진 요소이면, 조각에 가장 가까운 이웃 요소를 쓴다
# (그 요소의 모양 함수를 조금 밖까지 늘려 쓴다). 이웃에도 없으면 0.
function nearest_active_element(mesh::SolidMesh, position_of, element, polygon)
    if position_of[element] > 0
        return element
    end
    center = scale3(reduce(add3, polygon), 1 / length(polygon))
    best_element = 0
    best_distance = Inf
    corner = element_lower_corner(mesh, element)
    h = element_size(mesh, element)
    half = (h / 2, h / 2, h / 2)
    for_each_element_in_box(mesh, sub3(corner, half), add3(corner, scale3(half, 3))) do candidate
        if position_of[candidate] == 0
            return
        end
        distance = maximum(abs, physical_to_reference(mesh, candidate, center))
        if distance < best_distance
            best_element, best_distance = candidate, distance
        end
    end
    return best_element
end

function add_surface_piece!(result::FaceQuadrature, mesh::SolidMesh, element, position, piece, shift, normal, first_size_m, depth)
    size_m = max(norm3(sub3(piece[2], piece[1])), norm3(sub3(piece[3], piece[2])), norm3(sub3(piece[1], piece[3])))
    if first_size_m === nothing
        state = :surface
    else
        state = size_m > first_size_m ? :mixed : surface_state(mesh, piece, shift, normal)
    end
    if state == :outside
        return result
    end
    if state == :mixed && depth > 0
        a, b, c = piece
        ab, bc, ca = midpoint3(a, b), midpoint3(b, c), midpoint3(c, a)
        for part in ((a, ab, ca), (ab, b, bc), (ca, bc, c), (ab, bc, ca))
            add_surface_piece!(result, mesh, element, position, part, shift, normal, first_size_m, depth - 1)
        end
        return result
    end
    # 가장 깊은 조각은 중심으로 정한다.
    if state == :mixed
        is_boundary = is_surface_point(mesh, triangle_point(piece, 1 / 3, 1 / 3), shift, normal)
        if !is_boundary
            return result
        end
    end
    h = element_size(mesh, element)
    order = size_m > h / 2 ? 5 : (size_m > h / 5 ? 3 : 2)
    nodes, weights = gauss_legendre(order)
    double_area = norm3(cross3(sub3(piece[2], piece[1]), sub3(piece[3], piece[1])))
    for j in 1:order
        for i in 1:order
            # 사각형을 삼각형으로 접는 규칙: s = u, t = v (1 − u), dA = 2A (1 − u) du dv
            u = (nodes[i] + 1) / 2
            v = (nodes[j] + 1) / 2
            weight = double_area * (1 - u) * weights[i] * weights[j] / 4
            if weight <= 0
                continue
            end
            point = add3(triangle_point(piece, u, v * (1 - u)), shift)
            values = collect(q2_values(physical_to_reference(mesh, element, point)))
            push!(result.element_positions, position)
            push!(result.weights_m2, weight)
            push!(result.normals, normal)
            push!(result.shape_values, values)
        end
    end
    return result
end

midpoint3(a, b) = scale3(add3(a, b), 0.5)

triangle_point(piece, s, t) = add3(piece[1], add3(scale3(sub3(piece[2], piece[1]), s), scale3(sub3(piece[3], piece[1]), t)))

# 조각 안의 점 네 개로 본 상태: 모두 표면이면 :surface, 모두 아니면 :outside, 섞이면 :mixed.
function surface_state(mesh::SolidMesh, piece, shift, normal)
    first_side = is_surface_point(mesh, triangle_point(piece, 1 / 3, 1 / 3), shift, normal)
    for (s, t) in ((0.02, 0.02), (0.96, 0.02), (0.02, 0.96))
        if is_surface_point(mesh, triangle_point(piece, s, t), shift, normal) != first_side
            return :mixed
        end
    end
    return first_side ? :surface : :outside
end

function is_surface_point(mesh::SolidMesh, shifted_point, shift, normal)
    point = add3(shifted_point, shift)
    step = scale3(normal, FACE_SIDE_FRACTION * smallest_element_size(mesh))
    return signed_distance(mesh.shape, sub3(point, step)) <= 0 && signed_distance(mesh.shape, add3(point, step)) > 0
end
