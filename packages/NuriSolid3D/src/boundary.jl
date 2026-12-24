# 면 위의 경계 조건이다: 고정 (벌칙법), 면 힘 (전체 힘, 표면력, 압력), 그리고 체적력 (중력).
# 배경 격자는 형상 면에 맞지 않으므로, 면 적분점은 평면 위에서 형상 거리로 찾는다.

"""
    SurfaceSelector

경계 조건을 줄 면을 고르는 방법. `FaceSelector` (좌표축에 수직인 평면) 또는 `CadFaceSelector` (STEP·STL 면 번호).
"""
abstract type SurfaceSelector end

"""
    FaceSelector(axis, value_m; region=nothing)

평면 x_axis = value 위에 있는 형상의 경계면을 고른다. `axis` ∈ 1:3.
`region`(BoundingBox)이 있으면 그 상자 안의 점만 쓴다.
평면 위 점 p가 경계면이려면 p − δeₐ와 p + δeₐ 가운데 하나만 형상 안이어야 한다 (δ = 10⁻⁶ h).
"""
struct FaceSelector <: SurfaceSelector
    axis::Int
    value_m::Float64
    region::Union{Nothing, BoundingBox}
end

function FaceSelector(axis::Integer, value_m::Real; region=nothing)
    if axis < 1 || axis > 3
        throw(ArgumentError("face axis must be 1, 2 or 3, got $(axis)"))
    end
    return FaceSelector(Int(axis), Float64(value_m), region)
end

"""
    bounding_face(shape, name) -> FaceSelector

경계 상자의 면 이름 (`"x_min"`, `"x_max"`, `"y_min"`, `"y_max"`, `"z_min"`, `"z_max"`)으로 평면을 고른다.
"""
function bounding_face(shape::Shape, name::AbstractString)
    names = ("x_min", "x_max", "y_min", "y_max", "z_min", "z_max")
    position = findfirst(==(name), names)
    if position === nothing
        throw(ArgumentError("face must be one of $(names), got $(repr(name))"))
    end
    axis = (position + 1) ÷ 2
    box = bounding_box(shape)
    value = isodd(position) ? box.lo[axis] : box.hi[axis]
    return FaceSelector(axis, value)
end

"""
    FaceQuadrature

면 적분점. `element_positions`는 `mesh.active_elements`에서의 위치, `weights_m2`는 면적 가중치,
`normals`는 바깥 법선, `shape_values`는 점마다 N (27), `selector`는 면을 고른 방법이다.
"""
struct FaceQuadrature
    element_positions::Vector{Int}
    weights_m2::Vector{Float64}
    normals::Vector{Point3}
    shape_values::Vector{Vector{Float64}}
    selector::SurfaceSelector
end

face_area(face::FaceQuadrature) = sum(face.weights_m2; init=0.0)

"""
    on_face(selector, point, tolerance_m) -> Bool

점이 고른 평면에서 `tolerance_m` 안이고 (상자가 있으면) 상자 안이면 참.
"""
function on_face(selector::FaceSelector, point, tolerance_m::Real)
    if abs(point[selector.axis] - selector.value_m) > tolerance_m
        return false
    end
    return inside_region(selector.region, point)
end

function inside_region(region, point)
    if region === nothing
        return true
    end
    for axis in 1:3
        if point[axis] < region.lo[axis] || point[axis] > region.hi[axis]
            return false
        end
    end
    return true
end

# 평면 위 점 p의 경계면 판정: +1 (형상이 + 쪽), −1 (형상이 − 쪽), 0 (경계면 아님).
function face_side(mesh::SolidMesh, axis::Integer, point, nudge_m)
    minus_point = (point[1] - (axis == 1 ? nudge_m : 0.0), point[2] - (axis == 2 ? nudge_m : 0.0), point[3] - (axis == 3 ? nudge_m : 0.0))
    plus_point = (point[1] + (axis == 1 ? nudge_m : 0.0), point[2] + (axis == 2 ? nudge_m : 0.0), point[3] + (axis == 3 ? nudge_m : 0.0))
    inside_minus = signed_distance(mesh.shape, minus_point) <= 0
    inside_plus = signed_distance(mesh.shape, plus_point) <= 0
    if inside_minus == inside_plus
        return 0
    end
    return inside_plus ? 1 : -1
end

# 요소 단면의 기준 좌표 (u, v) ∈ [−1, 1]²와 법선 방향 기준 좌표로 3차원 기준 좌표를 만든다.
function face_reference(axis, tangent_axes, normal_reference, u, v)
    reference = [0.0, 0.0, 0.0]
    reference[axis] = normal_reference
    reference[tangent_axes[1]] = u
    reference[tangent_axes[2]] = v
    return (reference[1], reference[2], reference[3])
end

# 단면의 작은 사각형 [u₀, u₀ + span] × [v₀, v₀ + span]을 재귀로 나눠 경계면 점 (u, v, 넓이 가중치, 형상 쪽)을 모은다.
# 네 꼭짓점과 중심의 판정이 같으면 2×2 가우스, 가장 깊은 단계에서는 중점 하나, 그 밖에는 4개로 나눈다.
function collect_face_points!(points, context, u0, v0, span, depth)
    mesh, element, axis, tangent_axes, normal_reference, nudge_m, max_depth = context
    h = element_size(mesh, element)
    side_at(u, v) = face_side(mesh, axis, reference_to_physical(mesh, element, face_reference(axis, tangent_axes, normal_reference, u, v)), nudge_m)
    sides = (side_at(u0, v0), side_at(u0 + span, v0), side_at(u0, v0 + span), side_at(u0 + span, v0 + span),
             side_at(u0 + span / 2, v0 + span / 2))
    if all(==(sides[1]), sides)
        if sides[1] == 0
            return points
        end
        gauss_points, gauss_weights = gauss_legendre(2)
        for j in 1:2
            for i in 1:2
                u = u0 + span * (gauss_points[i] + 1) / 2
                v = v0 + span * (gauss_points[j] + 1) / 2
                push!(points, (u, v, gauss_weights[i] * gauss_weights[j] * (span / 2)^2 * (h / 2)^2, sides[1]))
            end
        end
        return points
    end
    if depth == max_depth
        if sides[5] != 0
            push!(points, (u0 + span / 2, v0 + span / 2, span^2 * (h / 2)^2, sides[5]))
        end
        return points
    end
    half_span = span / 2
    for dv in 0:1
        for du in 0:1
            collect_face_points!(points, context, u0 + du * half_span, v0 + dv * half_span, half_span, depth + 1)
        end
    end
    return points
end

"""
    face_quadrature(mesh, selector; subdivisions=8, max_depth=6) -> FaceQuadrature

평면과 만나는 요소마다 요소 단면 [−1, 1]²를 `subdivisions`² 사각형으로 나누고, 경계면의 가장자리를 지나는
사각형은 `max_depth`번 더 4개로 나눈다 (가장자리 위치 오차 ≤ h / (subdivisions 2^max_depth)).
평면 위 점 p는 p ± δeₐ 가운데 하나만 형상 안일 때 경계면이다. 형상 쪽 방향 s = ±1이면 바깥 법선 n = −s eₐ다.
평면이 요소 경계에 놓이면 형상 쪽 요소 하나만 센다.

모은 점은 형상 쪽 방향마다 5×5 가우스 위치로 맞춘다 (모멘트 맞춤, `fitted_quadrature`와 같은 방법):
w_q = Σ_f w_f ℓ_i(u_f) ℓ_j(v_f). 벌칙 항 N_a N_b (성분마다 4차)를 잘게 나눈 적분과 같게 적분한다.
"""
function face_quadrature(mesh::SolidMesh, selector::FaceSelector; subdivisions::Integer=8, max_depth::Integer=6)
    axis = selector.axis
    tangent_axes = axis == 1 ? (2, 3) : (axis == 2 ? (1, 3) : (1, 2))
    span = 2 / subdivisions
    fitting_count = length(FITTING_NODES)
    result = FaceQuadrature(Int[], Float64[], Point3[], Vector{Float64}[], selector)
    # 평면과 만나는 요소
    positions = Int[]
    for (position, element) in enumerate(mesh.active_elements)
        h = element_size(mesh, element)
        lower = element_lower_corner(mesh, element)[axis]
        if lower - 1e-9 * h <= selector.value_m <= lower + h + 1e-9 * h
            push!(positions, position)
        end
    end
    # 경계면 점 찾기 (형상까지의 거리 계산이 대부분)는 요소마다 따로 할 수 있다.
    points_of = Vector{Vector{Tuple{Float64, Float64, Float64, Int}}}(undef, length(positions))
    Threads.@threads :greedy for k in eachindex(positions)
        element = mesh.active_elements[positions[k]]
        h = element_size(mesh, element)
        normal_reference = clamp(2 * (selector.value_m - element_lower_corner(mesh, element)[axis]) / h - 1, -1.0, 1.0)
        context = (mesh, element, axis, tangent_axes, normal_reference, 1e-6 * h, max_depth)
        points = Tuple{Float64, Float64, Float64, Int}[]
        for sub_v in 0:(subdivisions - 1), sub_u in 0:(subdivisions - 1)
            collect_face_points!(points, context, -1 + span * sub_u, -1 + span * sub_v, span, 0)
        end
        points_of[k] = points
    end
    for (position, points) in zip(positions, points_of)
        element = mesh.active_elements[position]
        h = element_size(mesh, element)
        tolerance_m = 1e-9 * h
        lower = element_lower_corner(mesh, element)[axis]
        upper = lower + h
        on_lower_face = abs(selector.value_m - lower) <= tolerance_m
        on_upper_face = abs(selector.value_m - upper) <= tolerance_m
        normal_reference = clamp(2 * (selector.value_m - lower) / h - 1, -1.0, 1.0)
        for body_side in (-1, 1)
            # 요소 경계의 평면: 형상이 이 요소 쪽에 있을 때만 센다.
            if on_lower_face && body_side < 0
                continue
            end
            if on_upper_face && body_side > 0
                continue
            end
            fitted_weights = zeros(fitting_count, fitting_count)
            found = false
            for (u, v, weight, side) in points
                if side != body_side
                    continue
                end
                if !inside_region(selector.region, reference_to_physical(mesh, element, face_reference(axis, tangent_axes, normal_reference, u, v)))
                    continue
                end
                found = true
                basis_u = lagrange_basis_values(FITTING_NODES, u)
                basis_v = lagrange_basis_values(FITTING_NODES, v)
                for j in 1:fitting_count
                    for i in 1:fitting_count
                        fitted_weights[i, j] += weight * basis_u[i] * basis_v[j]
                    end
                end
            end
            if !found
                continue
            end
            normal = (axis == 1 ? -body_side : 0, axis == 2 ? -body_side : 0, axis == 3 ? -body_side : 0)
            for j in 1:fitting_count
                for i in 1:fitting_count
                    reference = face_reference(axis, tangent_axes, normal_reference, FITTING_NODES[i], FITTING_NODES[j])
                    values = collect(q2_values(reference))
                    push!(result.element_positions, position)
                    push!(result.weights_m2, fitted_weights[i, j])
                    push!(result.normals, (Float64(normal[1]), Float64(normal[2]), Float64(normal[3])))
                    push!(result.shape_values, values)
                end
            end
        end
    end
    if isempty(result.weights_m2)
        throw(ArgumentError("face selector (axis $(axis), value $(selector.value_m) m) does not touch the shape boundary"))
    end
    return result
end

"""
    FixedSupport(face, components, displacement_m)
    normal_support(mesh, face; displacement_m=(0, 0, 0))

면 위 변위 성분 `components` (1:3의 부분집합)를 `displacement_m`으로 고정한다. 벌칙법으로 넣는다:

    Π_pen = (β/2) ∫_Γ Σ_{i ∈ components} (uᵢ − gᵢ)² dA,   β = (벌칙 계수) E / h.

`normal_support`는 면의 법선 방향만 고정하고 면을 따라서는 미끄러지게 둔다 (`along_normal`이 참, `components`는 빈 목록):

    Π_pen = (β/2) ∫_Γ (n · (u − g))² dA.

기울어진 대칭면, 구멍을 채운 핀 (구멍의 반지름 방향만 잡음)에 쓴다.
STEP의 굽은 면에서는 n을 삼각형이 아니라 CAD 곡면에서 얻는다 (`exact_surface_plane`). 삼각형의 법선은 원의 중심을 지나지 않아서 핀 둘레의 회전을 막는다.
"""
struct FixedSupport
    face::FaceQuadrature
    components::Vector{Int}
    displacement_m::Point3
    along_normal::Bool
end

FixedSupport(face::FaceQuadrature, components, displacement_m) = FixedSupport(face, components, displacement_m, false)

function normal_support(mesh::SolidMesh, face::FaceQuadrature; displacement_m=(0.0, 0.0, 0.0))
    if any(normal -> norm3(normal) == 0, face.normals)
        throw(ArgumentError("a normal support needs a face; an edge or a point has no normal"))
    end
    normals = map(quadrature_places(mesh, face), face.normals) do place, normal
        plane = exact_surface_plane(mesh.shape, place, normal)
        return plane === nothing ? normal : plane[2]
    end
    curved = FaceQuadrature(face.element_positions, face.weights_m2, normals, face.shape_values, face.selector)
    return FixedSupport(curved, Int[], point3(displacement_m), true)
end

"""
    SurfaceLoad(face, traction_pa)

면에 표면력 t (Pa)를 준다. `traction_pa`는 벡터 하나 (면 전체에 일정) 또는 적분점마다의 벡터 목록이다.
방향은 변형 전 상태로 고정한다 (보존 하중, dead load).
`surface_load_from_force`와 `surface_load_from_pressure`로 전체 힘과 압력을 표면력으로 바꾼다.
"""
struct SurfaceLoad
    face::FaceQuadrature
    traction_pa::Vector{Point3}
end

SurfaceLoad(face::FaceQuadrature, traction_pa::Point3) = SurfaceLoad(face, fill(traction_pa, length(face.weights_m2)))

"""
    surface_load_from_force(face, force_n) -> SurfaceLoad

전체 힘 F를 면에 고르게 나눈다: t = F / A.
"""
function surface_load_from_force(face::FaceQuadrature, force_n)
    return SurfaceLoad(face, scale3(point3(force_n), 1 / face_area(face)))
end

"""
    surface_load_from_pressure(face, pressure_pa) -> SurfaceLoad

면을 미는 압력 p > 0: t = −p n. n은 적분점마다의 바깥 법선이다.
"""
function surface_load_from_pressure(face::FaceQuadrature, pressure_pa::Real)
    if any(normal -> norm3(normal) == 0, face.normals)
        throw(ArgumentError("a pressure needs a face; an edge or a point has no normal"))
    end
    return SurfaceLoad(face, [scale3(normal, -Float64(pressure_pa)) for normal in face.normals])
end

"""
    surface_load_from_torque(mesh, face, torque_n_m; center=nothing) -> SurfaceLoad

면에 토크 (모멘트) M을 준다. 점 c에서 잰 거리 r = x − c에 비례하는 표면력을 쓴다:

    t = ω × r,   ω = J⁻¹ M,   J = ∫_Γ (|r|² I − r rᵀ) dA.

J는 넓이의 관성 텐서라서 합 모멘트가 정확히 M이다. `center`를 비우면 면의 넓이 중심을 쓰고, 그러면 합력은 0이다.
축에 수직인 끝 면이면 비틀림은 원둘레 방향, 굽힘은 보 이론처럼 높이에 비례하는 법선 방향의 힘이 된다.
"""
function surface_load_from_torque(mesh::SolidMesh, face::FaceQuadrature, torque_n_m; center=nothing)
    points = quadrature_places(mesh, face)
    middle = center === nothing ? scale3(reduce(add3, scale3.(points, face.weights_m2)), 1 / face_area(face)) : point3(center)
    inertia = zeros(3, 3)
    for (point, weight) in zip(points, face.weights_m2)
        arm = collect(sub3(point, middle))
        inertia .+= weight .* (dot(arm, arm) * Matrix{Float64}(I, 3, 3) .- arm * transpose(arm))
    end
    if cond(inertia) > 1e10
        throw(ArgumentError("the chosen place is a point or a straight line, so it cannot carry a torque"))
    end
    rate = point3(inertia \ collect(Float64, torque_n_m))
    return SurfaceLoad(face, [cross3(rate, sub3(point, middle)) for point in points])
end

# 적분점마다의 자리 x = Σ_a N_a X_a (m).
function quadrature_places(mesh::SolidMesh, face::FaceQuadrature)
    coordinates = node_coordinates(mesh)
    return map(face.element_positions, face.shape_values) do position, values
        place = (0.0, 0.0, 0.0)
        for (a, node) in enumerate(element_nodes(mesh, mesh.active_elements[position]))
            place = add3(place, scale3((coordinates[node, 1], coordinates[node, 2], coordinates[node, 3]), values[a]))
        end
        return place
    end
end

# 고정의 벌칙 계수 β. 면은 넓이 (m²), 모서리는 길이 (m), 점은 1로 적분하므로 단위를 맞춘다.
support_penalty(::SurfaceSelector, penalty_factor, youngs_modulus_pa, h) = penalty_factor * youngs_modulus_pa / h
