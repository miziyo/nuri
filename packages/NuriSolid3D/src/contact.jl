# 여러 부품의 접촉: 부품마다 배경 격자를 따로 두고, 맞닿은 표면에서 서로 파고들지 않게 한다 (작은 변형).
# 마찰 없는 접촉, 마찰 있는 접촉 (둘 다 떨어질 수 있음), 붙임 (떨어지지 않음) 세 가지가 있다.

"""
    SolidPart(name, problem)

조립품의 부품 하나. `problem`은 그 부품만의 `SolidProblem`이다 (고정이 없어도 된다: `allow_free=true`).
"""
struct SolidPart
    name::String
    problem::SolidProblem
end

"""
    ContactPatch

부품 A의 요소 하나와 부품 B의 요소 하나가 만나는 표면 조각의 적분점.

- `position_a`, `position_b`: `mesh.active_elements`에서의 위치.
- `points`: A 표면의 점 x. `normals`: A에서 B로 향하는 단위 법선 n.
- `gaps_m`: 처음 틈 g₀ (m). 음수면 처음부터 겹친 길이 (억지 끼움)다.
- `weights_m2`: 넓이 가중치. `values_a`, `values_b`: 점마다 모양 함수 N (27 × 점).
- `outward_a`, `points_b`, `outward_b`: 변형하기 전의 A의 바깥 법선, 짝이 되는 B의 표면 점과 바깥 법선. 많이 움직이는 접촉에서는 `normals`와 다르다.
"""
struct ContactPatch
    position_a::Int
    position_b::Int
    points::Vector{Point3}
    normals::Vector{Point3}
    gaps_m::Vector{Float64}
    weights_m2::Vector{Float64}
    values_a::Matrix{Float64}
    values_b::Matrix{Float64}
    outward_a::Vector{Point3}
    points_b::Vector{Point3}
    outward_b::Vector{Point3}
end

ContactPatch(position_a, position_b, points, normals, gaps_m, weights_m2, values_a, values_b) =
    ContactPatch(position_a, position_b, points, normals, gaps_m, weights_m2, values_a, values_b, normals,
                 [add3(x, scale3(n, gap_m)) for (x, n, gap_m) in zip(points, normals, gaps_m)], [scale3(n, -1.0) for n in normals])

ContactPatch(position_a, position_b, points::Vector) =
    ContactPatch(position_a, position_b, [p.x for p in points], [p.normal for p in points], [p.gap_m for p in points],
                 [p.weight_m2 for p in points], reduce(hcat, [p.values_a for p in points]), reduce(hcat, [p.values_b for p in points]))

const CONTACT_KINDS = (:frictionless, :friction, :bonded)

"""
    ContactPair

부품 `part_a`와 `part_b` (번호)의 접촉. `kind`는 `:frictionless` (밀기만 함, 떨어질 수 있음),
`:friction` (밀기와 쿨롱 마찰, 떨어질 수 있음), `:bonded` (붙어 있음) 가운데 하나다.
`stiffness_pa_m`은 벌칙 강성 ε (Pa/m), `friction_coefficient`는 마찰 계수 μ (`:friction`이 아니면 0)다.
"""
struct ContactPair
    part_a::Int
    part_b::Int
    kind::Symbol
    stiffness_pa_m::Float64
    friction_coefficient::Float64
    patches::Vector{ContactPatch}
end

contact_area(pair::ContactPair) = sum(patch -> sum(patch.weights_m2), pair.patches; init=0.0)

# 벌칙 강성 ε = 계수 × (무른 쪽 E) / (접촉면의 요소 크기). 파고든 깊이는 (p / E) h / 계수다.
# 떨어질 수 있는 접촉: 계수가 크면 접촉 경계 근처의 압력이 흔들린다 (공과 판에서 100이면 최대 압력이 이론의 1.6배, 20이면 1% 안).
# 붙임: 계수가 작으면 이음매가 무르다 (이은 외팔보의 처짐 오차: 100이면 5e-4, 1000이면 4e-5~4e-4).
const CONTACT_PENALTY_FACTORS = Dict(:frictionless => 20.0, :friction => 20.0, :bonded => 1000.0)
# 두 표면의 바깥 법선이 이보다 덜 마주 보면 (약 45°) 접촉으로 보지 않는다.
const FACING_COSINE = 0.7
# 자른 면의 법선과 거리의 기울기가 이보다 가까우면 같은 면의 법선으로 본다.
const SAME_FACE_COSINE = 0.9
# 접촉 표면을 자를 때 요소를 나누는 깊이. 가장 작은 부분 칸은 h/2다.
const CONTACT_SUBDIVISION_DEPTH = 1

"""
    find_contact(parts, a, b; kind=:frictionless, friction_coefficient=0, search_distance_m, overlap_distance_m=search_distance_m, gap_tolerance_m=0,
                 penalty_factor=nothing, allow_empty=false) -> ContactPair

부품 a와 b의 마주 보는 표면을 찾는다. 접촉면의 요소가 작은 부품의 표면에 적분점을 놓는다 (그 부품이 `part_a`가 된다).

A의 표면 점 x마다 A의 바깥 법선 n을 따라 B의 표면까지 잰 거리가 처음 틈 g₀이고 (B 안에 있으면 음수), 짝이 되는 B의 점은 y = x + g₀ n이다.
−`overlap_distance_m` ≤ g₀ ≤ `search_distance_m`이고 두 표면이 마주 보는 점만 쓴다. |g₀| ≤ `gap_tolerance_m`이면 0으로 본다
(CAD 좌표의 반올림이 만든 가짜 틈을 없앤다). STEP 표면은 삼각형이 아니라 CAD 곡면에서 잰다 (`exact_surface_plane`).
마주 보는 표면이 없으면 오류를 내고, `allow_empty=true`면 조각이 없는 접촉을 돌려준다. `penalty_factor`의 기본값은 종류마다 다르다 (`CONTACT_PENALTY_FACTORS`).
`kind=:friction`이면 `friction_coefficient`를 0보다 크게 적는다.
"""
function find_contact(parts::Vector{SolidPart}, a::Integer, b::Integer; kind::Symbol=:frictionless,
                      friction_coefficient::Real=0.0, search_distance_m::Real, overlap_distance_m::Real=search_distance_m, gap_tolerance_m::Real=0.0,
                      penalty_factor::Union{Nothing, Real}=nothing, allow_empty::Bool=false)
    if kind ∉ CONTACT_KINDS
        throw(ArgumentError("contact kind must be one of $(CONTACT_KINDS), got $(repr(kind))"))
    end
    if (kind == :friction) != (friction_coefficient > 0) || !isfinite(friction_coefficient)
        throw(ArgumentError("friction_coefficient must be positive for kind=:friction and 0 for other kinds, got $(friction_coefficient) for $(repr(kind))"))
    end
    if a == b
        throw(ArgumentError("contact needs two different parts"))
    end
    function patches_between(a, b)
        mesh_a = parts[a].problem.mesh
        locator_b = FieldLocator(parts[b].problem)
        region = shape_region(mesh_a)
        box_b = expand_box(bounding_box(parts[b].problem.mesh.shape), max(search_distance_m, overlap_distance_m))
        # A의 요소마다 (B의 요소 위치 → 점 목록)
        found = Vector{Vector{ContactPatch}}(undef, length(mesh_a.active_elements))
        Threads.@threads :greedy for position in eachindex(found)
            found[position] = contact_patches(mesh_a, position, region, locator_b, box_b, Float64(search_distance_m), Float64(overlap_distance_m),
                                              Float64(gap_tolerance_m), kind)
        end
        return reduce(vcat, found)
    end
    if smallest_element_size(parts[b].problem.mesh) < smallest_element_size(parts[a].problem.mesh)
        a, b = b, a
    end
    patches = patches_between(a, b)
    # 다른 자리의 요소만 나눈 부품은 접촉면에서는 요소가 더 클 수 있다. 큰 쪽에 적분점을 놓으면 작은 요소가 덜 이어진다.
    if !isempty(patches) && touching_element_size(parts[b], patches, :position_b) < touching_element_size(parts[a], patches, :position_a)
        swapped = patches_between(b, a)
        if !isempty(swapped)
            a, b, patches = b, a, swapped
        end
    end
    if isempty(patches) && !allow_empty
        throw(ArgumentError("parts $(repr(parts[a].name)) and $(repr(parts[b].name)) have no facing surfaces within $(search_distance_m) m. " *
                            "For parts that touch only after they move, use geometric_nonlinearity = \"on\""))
    end
    if isempty(patches)
        return ContactPair(a, b, kind, 0.0, Float64(friction_coefficient), patches)
    end
    softness(part, side) = part.problem.material.youngs_modulus_pa / touching_element_size(part, patches, side)
    factor = penalty_factor === nothing ? CONTACT_PENALTY_FACTORS[kind] : Float64(penalty_factor)
    stiffness_pa_m = factor * min(softness(parts[a], :position_a), softness(parts[b], :position_b))
    return ContactPair(a, b, kind, stiffness_pa_m, Float64(friction_coefficient), patches)
end

# 접촉면에 닿은 요소 가운데 가장 작은 크기. `side`는 `:position_a` 또는 `:position_b`다.
function touching_element_size(part::SolidPart, patches::Vector{ContactPatch}, side::Symbol)
    mesh = part.problem.mesh
    return minimum(patch -> element_size(mesh, mesh.active_elements[getfield(patch, side)]), patches)
end

# 격자 간격 h뿐 아니라 멀리 옮긴 좌표의 끝자리도 고려한다.
# 두 좌표의 반올림과 뺄셈에는 좌표 크기의 2 ulp를 쓴다.
# 좌표 자체가 거칠면 격자 간격에 비해 무시할 수 있는 차이까지만 일치로 본다.
function box_roundoff_m(first_m, second_m, step_m)
    magnitude_m = max(abs(first_m), abs(second_m))
    tolerance_m = max(8 * eps(step_m), 2 * eps(magnitude_m))
    return min(tolerance_m, sqrt(eps(Float64)) * step_m)
end

# 두 접선 축에서 격자선과 면의 범위가 같으면 원래 적분점을 보존한다.
function matching_box_grid(mesh_a, mesh_b, box_a, box_b, tangents)
    step_m = mesh_b.element_size_m
    if mesh_a.element_size_m != step_m
        return false
    end
    for axis in tangents
        lower_error_m = box_roundoff_m(box_a.lo[axis], box_b.lo[axis], step_m)
        upper_error_m = box_roundoff_m(box_a.hi[axis], box_b.hi[axis], step_m)
        if abs(box_a.lo[axis] - box_b.lo[axis]) > lower_error_m || abs(box_a.hi[axis] - box_b.hi[axis]) > upper_error_m
            return false
        end
        offset_m = mesh_a.origin[axis] - mesh_b.origin[axis]
        origin_error_m = box_roundoff_m(mesh_a.origin[axis], mesh_b.origin[axis], step_m)
        if abs(rem(offset_m, step_m, RoundNearest)) > origin_error_m
            return false
        end
    end
    return true
end

# A 요소와 두 상자가 겹치는 구간을 B 요소 경계에서 나눈다. 길이 단위는 m다.
function contact_intervals(mesh_b, box_a, box_b, corner, size_m, axis)
    lower = max(corner[axis], box_a.lo[axis], box_b.lo[axis])
    upper = min(corner[axis] + size_m, box_a.hi[axis], box_b.hi[axis])
    if upper <= lower
        return Tuple{Float64, Float64}[]
    end
    origin = mesh_b.origin[axis]
    step_m = mesh_b.element_size_m
    first = floor(Int, (lower - origin) / step_m)
    last = ceil(Int, (upper - origin) / step_m) - 1
    intervals = Tuple{Float64, Float64}[]
    for i in first:last
        left = max(lower, origin + i * step_m)
        right = min(upper, origin + (i + 1) * step_m)
        if right - left > 8 * eps(step_m)
            push!(intervals, (left, right))
        end
    end
    return intervals
end

# 맞닿은 상자에서 B의 모양 함수는 B 요소 경계를 지날 때 식이 달라진다.
# 겹치는 직사각형마다 축별 4차인 Q2 모양 함수의 곱을 3×3 가우스 점으로 적분한다.
function box_contact_samples(cut, mesh_a, mesh_b, corner, size_m)
    original = zip(cut.surface_points, cut.surface_weights, cut.surface_normals)
    box_a = bounding_box(mesh_a.shape)
    box_b = bounding_box(mesh_b.shape)
    for axis in 1:3
        positive = abs(box_a.hi[axis] - box_b.lo[axis]) <= box_roundoff_m(box_a.hi[axis], box_b.lo[axis], size_m)
        if !positive && abs(box_a.lo[axis] - box_b.hi[axis]) > box_roundoff_m(box_a.lo[axis], box_b.hi[axis], size_m)
            continue
        end
        tangents = filter(!=(axis), (1, 2, 3))
        if matching_box_grid(mesh_a, mesh_b, box_a, box_b, tangents)
            return original
        end
        # 실제로 접촉면과 만나는 점만 바꾼다. 옆면은 원래 탐색에 맡긴다.
        direction = positive ? 1.0 : -1.0
        facing(outward) = direction * outward[axis] > SAME_FACE_COSINE
        if !any(facing, cut.surface_normals)
            continue
        end
        plane_m = positive ? box_a.hi[axis] : box_a.lo[axis]
        # 모서리에 걸쳐 잘린 비스듬한 삼각형도 같은 면의 일부일 수 있다.
        # 그 법선을 따라 접촉 평면으로 옮긴 점이 두 면 안에 들면 이미 직사각형에 포함됐다.
        function covered(sample)
            xi, _, outward = sample
            if facing(outward)
                return true
            end
            if direction * outward[axis] <= FACING_COSINE
                return false
            end
            flat = add3(corner, scale3(xi, size_m))
            distance_m = (plane_m - flat[axis]) / outward[axis]
            for tangent in tangents
                projected_m = flat[tangent] + distance_m * outward[tangent]
                lower_m = max(box_a.lo[tangent], box_b.lo[tangent])
                upper_m = min(box_a.hi[tangent], box_b.hi[tangent])
                if projected_m < lower_m || projected_m > upper_m
                    return false
                end
            end
            return true
        end
        samples = [sample for sample in original if !covered(sample)]
        normal = ntuple(i -> i == axis ? direction : 0.0, 3)
        horizontal = contact_intervals(mesh_b, box_a, box_b, corner, size_m, tangents[1])
        vertical = contact_intervals(mesh_b, box_a, box_b, corner, size_m, tangents[2])
        points, weights = gauss_legendre(3)
        for (left, right) in horizontal, (bottom, top) in vertical
            width_m = right - left
            height_m = top - bottom
            for i in eachindex(points), n in eachindex(points)
                x = left + width_m * (1 + points[i]) / 2
                y = bottom + height_m * (1 + points[n]) / 2
                point = ntuple(index -> index == axis ? plane_m : index == tangents[1] ? x : y, 3)
                xi = scale3(sub3(point, corner), 1 / size_m)
                weight_m2 = width_m * height_m * weights[i] * weights[n] / 4
                push!(samples, (xi, weight_m2, normal))
            end
        end
        return samples
    end
    return original
end

function contact_patches(mesh_a, position, region, locator_b, box_b, search_distance_m, overlap_distance_m, gap_tolerance_m, kind)
    mesh_b = locator_b.problem.mesh
    element = mesh_a.active_elements[position]
    h = element_size(mesh_a, element)
    corner = element_lower_corner(mesh_a, element)
    if any(axis -> corner[axis] > box_b.hi[axis] || corner[axis] + h < box_b.lo[axis], 1:3)
        return ContactPatch[]
    end
    center = map(x -> x + h / 2, corner)
    if signed_distance(mesh_b.shape, center) > search_distance_m + sqrt(3) / 2 * h
        return ContactPatch[]
    end
    cut = NuriGrid3D.element_quadrature(region, corner, h; subdivisions=CONTACT_SUBDIVISION_DEPTH)
    step_m = FACE_SIDE_FRACTION * smallest_element_size(mesh_b)
    limit_m = max(search_distance_m, overlap_distance_m)
    points_of = Dict{Int, Vector{NamedTuple{(:x, :normal, :gap_m, :weight_m2, :values_a, :values_b),
                                            Tuple{Point3, Point3, Float64, Float64, Vector{Float64}, Vector{Float64}}}}}()
    samples = zip(cut.surface_points, cut.surface_weights, cut.surface_normals)
    if kind != :friction && mesh_a.shape isa Box && mesh_b.shape isa Box && mesh_a.max_level == 0 && mesh_b.max_level == 0
        samples = box_contact_samples(cut, mesh_a, mesh_b, corner, h)
    end
    for (xi, weight_m2, outward) in samples
        flat = add3(corner, scale3(xi, h))
        x, normal = point_on_surface(mesh_a.shape, flat, outward, h, step_m)
        gap_m = gap_along(mesh_b.shape, x, normal, limit_m, step_m)
        if gap_m === nothing || !(-overlap_distance_m <= gap_m <= search_distance_m)
            continue
        end
        gap_m += exact_surface_shift(mesh_b.shape, add3(x, scale3(normal, gap_m)), normal)
        on_b = add3(x, scale3(normal, gap_m))
        # B의 표면에서 아주 조금 안쪽의 점으로 요소를 찾는다.
        position_b = locate_position(locator_b, add3(on_b, scale3(normal, step_m)))
        if position_b == 0
            continue
        end
        # 붙임은 B의 변위도 x에서 읽는다 (요소의 식을 틈만큼 늘린다). 그러면 틈이 있어도 함께 도는 물체에 힘이 생기지 않는다.
        joined = kind == :bonded ? x : on_b
        push!(get!(() -> valtype(points_of)(), points_of, position_b),
              (x=x, normal=normal, gap_m=abs(gap_m) <= gap_tolerance_m ? 0.0 : gap_m, weight_m2=weight_m2,
               values_a=shape_values_at(mesh_a, element, x), values_b=shape_values_at(mesh_b, mesh_b.active_elements[position_b], joined)))
    end
    return [ContactPatch(position, position_b, points_of[position_b]) for position_b in sort!(collect(keys(points_of)))]
end

# 자른 면은 평면 조각이라 굽은 표면에서 조금 벗어난다. 진짜 표면의 점과 그 바깥 법선을 돌려준다.
function point_on_surface(shape, flat, outward, h, step_m)
    depth_m = gap_along(shape, flat, scale3(outward, -1.0), h, step_m)
    # 요소보다 작은 둥글기에서는 자른 면이 표면을 크게 벗어나고 방향도 다르다. 그대로 두면 없는 겹침이 생기므로 가장 가까운 표면으로 옮긴다.
    x = depth_m === nothing ? sub3(flat, scale3(surface_normal(shape, flat, step_m), signed_distance(shape, flat))) : sub3(flat, scale3(outward, depth_m))
    plane = exact_surface_plane(shape, x, outward)
    if plane !== nothing
        cosine = dot3(outward, plane[2])
        # 자른 면과 방향이 비슷하면 그 법선을 따라, 아니면 곡면의 법선을 따라 옮긴다.
        along = cosine > SAME_FACE_COSINE ? scale3(outward, 1 / cosine) : plane[2]
        return add3(x, scale3(along, dot3(sub3(plane[1], x), plane[2]))), plane[2]
    end
    smooth_normal = surface_normal(shape, x, step_m)
    # 모서리 바로 옆에서는 두 면의 법선이 섞이므로 자른 면의 법선을 그대로 쓴다.
    return x, dot3(smooth_normal, outward) > SAME_FACE_COSINE ? smooth_normal : outward
end

# 삼각형 표면의 점 y에서 B의 CAD 곡면까지 n을 따라 잰 거리 (B의 바깥 법선은 −n 쪽이다). CAD 곡면이 없으면 0.
# 삼각형의 오차 δ는 압력을 ε δ만큼 흔든다. 강철에서 δ = 0.5 µm면 수백 MPa다.
function exact_surface_shift(shape_b, y, normal)
    plane = exact_surface_plane(shape_b, y, scale3(normal, -1.0))
    if plane === nothing || dot3(plane[2], normal) > -FACING_COSINE
        return 0.0
    end
    return dot3(sub3(plane[1], y), plane[2]) / dot3(normal, plane[2])
end

# B의 표면을 찾아 앞으로 가는 걸음의 최대 수. 45°로 마주 보면 걸음마다 남은 거리가 0.3배가 되므로 약 20걸음이면 닿는다.
const MAX_MARCH_STEPS = 100

# 점 x에서 법선 n을 따라 B의 표면까지의 거리 g (B 안에 있으면 음수). |g| > `limit_m`이거나 B의 표면이 마주 보지 않으면 `nothing`.
# 가장 가까운 점이 아니라 A의 법선을 따라 잰다. 겹친 모서리 근처에서는 가장 가까운 점이 옆면에 있을 수 있기 때문이다.
function gap_along(shape_b, x, normal, limit_m, step_m)
    distance_at(t) = signed_distance(shape_b, add3(x, scale3(normal, t)))
    start = distance_at(0.0)
    if abs(start) > limit_m
        return nothing
    end
    precision_m = 1e-3 * step_m
    if abs(start) <= precision_m
        gap_m = 0.0
    elseif start < 0
        # B 안: 표면 밖이 나올 때까지 걸음을 두 배씩 늘려 뒤로 간다.
        outside = start
        while distance_at(outside) < 0
            outside *= 2
            if outside < -2 * limit_m
                return nothing
            end
        end
        gap_m = surface_crossing(distance_at, outside, 0.0, distance_at(outside), start, precision_m)
    else
        # B 밖: 거리만큼 앞으로 가는 것을 되풀이한다. 표면을 지나치지 않는다.
        gap_m = start
        for _ in 1:MAX_MARCH_STEPS
            remaining = distance_at(gap_m)
            if gap_m > limit_m || remaining <= precision_m
                break
            end
            gap_m += remaining
        end
        # 표면과 거의 나란히 가면 끝내 닿지 않는다.
        if distance_at(gap_m) > precision_m
            return nothing
        end
    end
    # 표면 바로 앞에서 잰 거리의 변화가 두 면이 마주 보는 각의 코사인이다.
    if abs(gap_m) > limit_m || distance_at(gap_m - step_m) < FACING_COSINE * step_m
        return nothing
    end
    return gap_m
end

function shape_values_at(mesh::SolidMesh, element, x)
    reference = physical_to_reference(mesh, element, x)
    return collect(q2_values(reference))
end

"""
    BoltSection(part, axis, position_m, force_n)

조일 볼트. `part`는 부품 번호, `axis`는 볼트 축의 단위 벡터 a, `position_m`은 자르는 면의 자리 (x · a, m),
`force_n`은 조이는 힘 (N, 당기는 쪽이 양수)이다. x · a > `position_m`인 쪽이 조인 쪽이다.

축과 자리를 찾으려면 `bolt_section`을 쓴다.
"""
struct BoltSection
    part::Int
    axis::Point3
    position_m::Float64
    force_n::Float64
end

is_pulled_side(section::BoltSection, x) = dot3(point3(x), section.axis) > section.position_m

# 조각 하나의 식을 걸린 절점이 없는 번호로 쓴 것. 행마다 g = gaps + rows · û + shifts · δ (틈 또는 벌어진 변위의 한 성분)다.
# δ는 볼트마다 조인 길이다 (`bolt.jl`).
struct ContactRows
    nodes::Vector{Int}
    rows::Matrix{Float64}
    gaps_m::Vector{Float64}
    # 벌칙 강성 × 넓이 (N/m)
    springs::Vector{Float64}
    kind::Symbol
    friction_coefficient::Float64
    # 볼트마다, 조인 길이 δ가 행의 틈을 바꾸는 비율 (행 × 볼트. 볼트가 없으면 열이 없다)
    shifts::Matrix{Float64}
end

# 적분점 하나의 행 수. 접촉은 법선 한 방향, 마찰은 법선과 접선 두 방향, 붙임은 x, y, z 세 방향을 본다.
rows_per_point(kind::Symbol) = kind == :frictionless ? 1 : 3
point_count(rows::ContactRows) = length(rows.gaps_m) ÷ rows_per_point(rows.kind)

function row_directions(kind::Symbol, normal::Point3)
    if kind == :bonded
        return ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
    elseif kind == :frictionless
        return (normal,)
    end
    axis = argmin(abs.(normal))
    along = cross3(normal, ntuple(i -> i == axis ? 1.0 : 0.0, 3))
    first_tangent = scale3(along, 1 / norm3(along))
    return (normal, first_tangent, cross3(normal, first_tangent))
end

# 부품 하나의 번호: 걸린 절점을 없앤 절점 번호에 앞 부품들의 절점 수를 더해 전체 번호를 만든다.
struct PartNumbering
    element_nodes_of::Vector{Vector{Int}}
    couplings::Vector{Union{Nothing, Matrix{Float64}}}
    node_offset::Int
    node_count::Int
end

dof_range(numbering::PartNumbering) = (3 * numbering.node_offset + 1):(3 * (numbering.node_offset + numbering.node_count))

function part_numberings(parts::Vector{SolidPart})
    numberings = PartNumbering[]
    offset = 0
    for part in parts
        element_nodes_of, couplings, count = free_element_nodes(part.problem.mesh)
        push!(numberings, PartNumbering([nodes .+ offset for nodes in element_nodes_of], couplings, offset, count))
        offset += count
    end
    return numberings
end

function contact_rows(pair::ContactPair, numberings::Vector{PartNumbering}, sections::Vector{BoltSection}=BoltSection[])
    return [patch_rows(pair, patch, numberings[pair.part_a], numberings[pair.part_b], sections) for patch in pair.patches]
end

function patch_rows(pair::ContactPair, patch::ContactPatch, numbering_a::PartNumbering, numbering_b::PartNumbering, sections::Vector{BoltSection})
    row_count = rows_per_point(pair.kind)
    full_a = zeros(row_count * length(patch.points), 3 * Q2_NODE_COUNT)
    full_b = zeros(row_count * length(patch.points), 3 * Q2_NODE_COUNT)
    gaps_m = zeros(row_count * length(patch.points))
    springs = zeros(row_count * length(patch.points))
    shifts = zeros(row_count * length(patch.points), length(sections))
    for point in eachindex(patch.points), (k, direction) in enumerate(row_directions(pair.kind, patch.normals[point]))
        row = row_count * (point - 1) + k
        for a in 1:Q2_NODE_COUNT, i in 1:3
            full_a[row, 3 * (a - 1) + i] = -patch.values_a[a, point] * direction[i]
            full_b[row, 3 * (a - 1) + i] = patch.values_b[a, point] * direction[i]
        end
        # 처음 틈은 법선 방향에만 있다. 붙임은 처음 틈을 그대로 둔 채 붙인다.
        gaps_m[row] = pair.kind != :bonded && k == 1 ? patch.gaps_m[point] : 0.0
        springs[row] = pair.stiffness_pa_m * patch.weights_m2[point]
        # 볼트의 조인 쪽은 축을 따라 −δ만큼 옮겨진다.
        for (bolt, section) in enumerate(sections)
            pull = is_pulled_side(section, patch.points[point]) ? dot3(section.axis, direction) : 0.0
            shifts[row, bolt] = pull * ((section.part == pair.part_a) - (section.part == pair.part_b))
        end
    end
    coupled(full, numbering, position) =
        numbering.couplings[position] === nothing ? full : full * numbering.couplings[position]
    rows = hcat(coupled(full_a, numbering_a, patch.position_a), coupled(full_b, numbering_b, patch.position_b))
    nodes = vcat(numbering_a.element_nodes_of[patch.position_a], numbering_b.element_nodes_of[patch.position_b])
    return ContactRows(nodes, rows, gaps_m, springs, pair.kind, pair.friction_coefficient, shifts)
end

patch_dofs(contact::ContactRows) = [3 * (node - 1) + i for node in contact.nodes for i in 1:3]
# `state`는 걸리지 않은 자유도의 변위 û 뒤에 볼트마다의 조인 길이 δ를 붙인 벡터다. `gap_changes`는 상태가 바뀔 때 틈이 바뀌는 양이다.
gap_changes(rows::ContactRows, state) =
    rows.rows * state[patch_dofs(rows)] .+ rows.shifts * state[(end - size(rows.shifts, 2) + 1):end]
gaps_at(rows::ContactRows, state) = rows.gaps_m .+ gap_changes(rows, state)
is_pressed(rows::ContactRows, gaps) = [gaps[rows_per_point(rows.kind) * (point - 1) + 1] < 0 for point in 1:point_count(rows)]

# 틈 g에서 행마다의 힘 ∂Π/∂g (N). `limits_n`은 점마다 마찰력의 한도다 (마찰이 아니면 쓰지 않는다).
# 마찰: 접선 스프링의 힘 k s가 한도 안이면 붙어 있고, 넘으면 크기가 한도인 채로 미끄러진다.
function row_forces(rows::ContactRows, gaps, limits_n)
    forces = rows.springs .* gaps
    if rows.kind == :bonded
        return forces
    end
    row_count = rows_per_point(rows.kind)
    for point in 1:point_count(rows)
        normal_row = row_count * (point - 1) + 1
        forces[normal_row] = min(forces[normal_row], 0.0)
        if rows.kind == :friction
            shear_n = hypot(forces[normal_row + 1], forces[normal_row + 2])
            if shear_n > limits_n[point]
                forces[normal_row + 1] *= limits_n[point] / shear_n
                forces[normal_row + 2] *= limits_n[point] / shear_n
            end
        end
    end
    return forces
end

# 힘의 변화율 D = ∂(힘)/∂g를 `matrix` (행이 `rows`와 같음)에 곱한 것. 한도가 정해져 있으면 D는 대칭이고 음이 아니다.
function weighted_rows(rows::ContactRows, matrix, gaps, pressed, limits_n)
    weighted = rows.springs .* matrix
    if rows.kind == :bonded
        return weighted
    end
    row_count = rows_per_point(rows.kind)
    for point in 1:point_count(rows)
        normal_row = row_count * (point - 1) + 1
        if !pressed[point]
            weighted[normal_row, :] .= 0.0
        end
        if rows.kind == :friction
            tangent_rows = (normal_row + 1):(normal_row + 2)
            slip = gaps[tangent_rows]
            slip_m = norm(slip)
            if limits_n[point] == 0
                weighted[tangent_rows, :] .= 0.0
            elseif rows.springs[normal_row] * slip_m > limits_n[point]
                across = [-slip[2], slip[1]] ./ slip_m
                weighted[tangent_rows, :] = (limits_n[point] / slip_m) .* across .* (transpose(across) * matrix[tangent_rows, :])
            end
        end
    end
    return weighted
end

# 점마다 마찰력의 한도 μ × 누르는 힘 (N).
friction_limits(rows::ContactRows, gaps) =
    [rows.friction_coefficient * max(-rows.springs[row] * gaps[row], 0.0) for row in 1:rows_per_point(rows.kind):length(gaps)]

"""
    ContactSummary

접촉 하나의 결과.

- `pair`: 접촉. `pressures_pa`: 조각마다, 점마다의 접촉 압력 (밀면 양수. 붙임이면 당기는 자리에서 음수).
- `force_n`: A가 B를 미는 힘의 합.
- `area_m2`: 밀고 있는 넓이. `max_pressure_pa`, `max_tension_pa`: 가장 큰 미는 압력과 당기는 응력.
- `max_penetration_m`: 벌칙법이 남긴 가장 깊은 파고듦.
- `shear_pa`: 조각마다, 점마다 A가 B를 끄는 접선 응력 벡터 (마찰 없는 접촉이면 0).
- `slipping_area_m2`, `max_slip_m`: 이 하중 단계에서 밀고 있으면서 미끄러지는 넓이와 가장 많이 미끄러진 길이 (마찰만. 아니면 0).
"""
struct ContactSummary
    pair::ContactPair
    pressures_pa::Vector{Vector{Float64}}
    force_n::Point3
    area_m2::Float64
    max_pressure_pa::Float64
    max_tension_pa::Float64
    max_penetration_m::Float64
    shear_pa::Vector{Vector{Point3}}
    slipping_area_m2::Float64
    max_slip_m::Float64
end

"""
    ContactSolution

- `solutions`: 부품마다의 해 (`SolidSolution`). 응력과 변위는 이 해로 잰다.
- `contacts`: 접촉마다의 결과.
- `spring_force_ratio`: 부품마다, 떠다니지 않게 잡아 둔 약한 스프링이 받은 힘 (또는 모멘트 / 가장 긴 변) / 전체 하중. 크면 부품이 떨어져 나간 것이다.
- `iterations`: 뉴턴 반복 수.
"""
struct ContactSolution
    parts::Vector{SolidPart}
    solutions::Vector{SolidSolution}
    contacts::Vector{ContactSummary}
    spring_force_ratio::Vector{Float64}
    iterations::Int
end

# 약한 스프링의 세기 (단위 부피마다 E / L²의 비율). 접촉이 막지 않는 방향으로 부품이 움직여도 풀이가 되게 한다.
const WEAK_SPRING_RATIO = 1e-7

"""
    solve_contact(parts, pairs; solver=MultifrontalLDLT(), max_iterations=60, max_friction_updates=100,
                  tolerance=1e-9, friction_tolerance=1e-5) -> ContactSolution

작은 변형의 접촉 평형을 푼다. 전체 에너지

    Π(u) = Σ_부품 (½ uᵀ K u − fᵀ u) + Σ_접촉 ½ ∫ ε ⟨−g⟩² dA + Σ_마찰 ∫ φ(|s|) dA + Σ_붙임 ½ ∫ ε |u_B − u_A|² dA,
    g = g₀ + (u_B − u_A) · n,   s = u_B − u_A의 접선 성분

를 가장 작게 하는 u를 찾는다. ⟨x⟩ = max(x, 0)이고 접촉 압력은 p = ε ⟨−g⟩다.
마찰 에너지의 기울기는 φ′(s) = min(ε s, τ)이고 τ = μ p다. τ를 고정하면 Π는 아래로 볼록하고 접선 강성은 대칭이다.
그래서 τ를 고정하고 뉴턴 반복으로 푼 뒤 τ = μ p로 바꾸는 것을 되풀이한다 (마찰 응력이 `friction_tolerance`만큼만 바뀔 때까지).
뉴턴 반복마다 밀고 있는 점만 강성에 넣고, 그 방향에서 Π가 가장 작은 곳까지 움직인다.

하중은 한 번에 준다. 볼트를 조인 뒤 하중을 주거나 하중을 되돌리려면 `solve_contact_history`를 쓴다.
"""
solve_contact(parts::Vector{SolidPart}, pairs::Vector{ContactPair}; options...) = last(solve_contact_history(parts, pairs; options...).steps)

"""
    ContactHistory

하중을 차례로 준 결과.

- `steps`: 단계마다의 해. 볼트가 있으면 첫 단계는 조이기만 한 상태다.
- `load_factors`: 단계마다 하중과 정해진 변위에 곱한 값 (조이는 단계는 0).
- `bolts`: 볼트. `shortenings_m`: 볼트마다 조인 길이 δ. `bolt_forces_n[k][j]`: k번 단계에서 볼트 j의 축력 (당기면 양수).
"""
struct ContactHistory
    steps::Vector{ContactSolution}
    load_factors::Vector{Float64}
    bolts::Vector{BoltSection}
    shortenings_m::Vector{Float64}
    bolt_forces_n::Vector{Vector{Float64}}
end

"""
    solve_contact_history(parts, pairs; bolts=BoltSection[], load_factors=[1.0], ...) -> ContactHistory

볼트를 조인 뒤 하중을 차례로 준다. 단계마다 `solve_contact`의 평형을 푼다.

1. 조이기 (볼트가 있을 때만): 하중 없이, 볼트마다 축력이 `force_n`이 되는 조인 길이 δ를 u와 함께 찾는다 (Π − Σ F δ를 가장 작게 한다).
2. 하중: δ를 고정하고 하중에 `load_factors`의 값을 차례로 곱해 준다. 볼트의 축력은 하중을 따라 바뀐다.

마찰은 앞 단계에서 미끄러진 자리에서 이어서 간다: 접선 스프링은 앞 단계가 끝났을 때의 마찰력을 그대로 지닌다.
한 단계 안에서는 하중이 곧게 늘어난다고 본다. 하중의 방향이 바뀌는 자리마다 단계를 나눈다.
나머지 설정은 `solve_contact`와 같다.
"""
function solve_contact_history(parts::Vector{SolidPart}, pairs::Vector{ContactPair}; bolts::Vector{BoltSection}=BoltSection[],
                               load_factors::AbstractVector{<:Real}=[1.0], solver::AbstractLinearSolver=MultifrontalLDLT(),
                               max_iterations::Integer=60, max_friction_updates::Integer=100, tolerance::Real=1e-9, friction_tolerance::Real=1e-5)
    if isempty(load_factors) || !all(isfinite, load_factors)
        throw(ArgumentError("load_factors needs at least one finite number, got $(load_factors)"))
    end
    numberings = part_numberings(parts)
    contacts = [contact_rows(pair, numberings, bolts) for pair in pairs]
    all_rows = reduce(vcat, contacts; init=ContactRows[])
    springs = [weak_springs(part) for part in parts]
    maps = [free_dof_map(part.problem) for part in parts]
    part_stiffness = [assemble_reduced(part.problem, zeros(dof_count(part.problem)), false, free_map)[1]
                      for (part, free_map) in zip(parts, maps)]
    base = coupled_matrix(numberings, all_rows, part_stiffness)
    add_sparse_entries!(base, blockdiag(springs...))
    system = ContactSystem(base, bolt_terms(parts, numberings, maps, bolts)..., all_rows)
    force = zeros(size(base, 1))
    for (part, free_map, numbering) in zip(parts, maps, numberings)
        applied = linear_load(part.problem)
        force[dof_range(numbering)] = free_map === nothing ? applied : transpose(free_map) * applied
    end
    bolt_loads_n = [pulled_side_load(parts[section.part].problem, section) for section in bolts]

    # 반복마다 값만 바뀌고 0이 아닌 자리는 그대로이므로 소거 순서는 한 번만 정한다.
    tangent_solver = TangentSolver(solver, elimination_plan(solver, base), nothing)
    state = zeros(size(base, 1) + length(bolts))
    # 처음에는 맞닿은 점이 미끄러지지 않는다고 보고 압력을 구한다.
    limits_n = [[gap_m <= 0 ? Inf : 0.0 for gap_m in rows.gaps_m[1:rows_per_point(rows.kind):end]] for rows in all_rows]
    steps = ContactSolution[]
    bolt_forces_n = Vector{Float64}[]
    factors = isempty(bolts) ? Float64.(load_factors) : [0.0; load_factors]
    for (number, factor) in enumerate(factors)
        is_tightening = number == 1 && !isempty(bolts)
        # 조일 때는 볼트의 축력이 정해지고, 그 뒤에는 조인 길이가 정해진다.
        full_force = [factor .* force; is_tightening ? [section.force_n for section in bolts] : zeros(length(bolts))]
        limits_n, iterations = with_blas_threads(Threads.nthreads()) do
            solve_load_step!(state, system, full_force, is_tightening, limits_n, tangent_solver,
                             max_iterations, max_friction_updates, tolerance, friction_tolerance)
        end
        push!(steps, contact_solution(parts, pairs, numberings, maps, contacts, springs, bolts, factor, state, iterations))
        push!(bolt_forces_n, bolt_forces(system, state, limits_n) .+ factor .* bolt_loads_n)
        carry_friction!(all_rows, state, limits_n)
    end
    return ContactHistory(steps, factors, bolts, state[(end - length(bolts) + 1):end], bolt_forces_n)
end

# 변위 û와 조인 길이 δ의 선형 항: Π_선형 = ½ ûᵀ K û + ûᵀ G δ + ½ δᵀ C δ. G와 C는 볼트의 고정 면에서만 나온다.
struct ContactSystem
    base::SparseMatrixCSC{Float64, Int}
    bolt_couplings::Matrix{Float64}
    bolt_stiffness::Matrix{Float64}
    rows::Vector{ContactRows}
end

function linear_product(system::ContactSystem, state)
    size_u = size(system.base, 1)
    u, shortenings = view(state, 1:size_u), view(state, (size_u + 1):length(state))
    return [symmetric_product(system.base, u) .+ system.bolt_couplings * shortenings;
            transpose(system.bolt_couplings) * u .+ system.bolt_stiffness * shortenings]
end

# 볼트마다 ∂Π/∂δ (하중 몫을 뺀 것). 평형에서 볼트의 축력이다.
function bolt_forces(system::ContactSystem, state, limits_n)
    size_u = size(system.base, 1)
    forces_n = linear_product(system, state)[(size_u + 1):end]
    for (rows, limits) in zip(system.rows, limits_n)
        forces_n .+= transpose(rows.shifts) * row_forces(rows, gaps_at(rows, state), limits)
    end
    return forces_n
end

# 접선 스프링이 지금의 마찰력만큼만 늘어나 있도록 스프링의 처음 자리를 옮긴다. 다음 단계의 마찰은 여기서 이어진다.
function carry_friction!(all_rows, state, limits_n)
    for (rows, limits) in zip(all_rows, limits_n)
        if rows.kind != :friction
            continue
        end
        gaps = gaps_at(rows, state)
        forces = row_forces(rows, gaps, limits)
        for row in eachindex(gaps)
            is_normal = (row - 1) % rows_per_point(rows.kind) == 0
            if !is_normal
                rows.gaps_m[row] += forces[row] / rows.springs[row] - gaps[row]
            end
        end
    end
end

# 하중 한 단계를 풀어 `state`를 바꾼다. (마찰력의 한도, 뉴턴 반복 수)를 돌려준다.
function solve_load_step!(state, system, force, bolts_are_free, limits_n, tangent_solver, max_iterations, max_friction_updates,
                          tolerance, friction_tolerance)
    has_friction = any(rows -> rows.kind == :friction, system.rows)
    # 마지막 한도에서는 한도의 오차보다 100배 정확하게 푼다. 그 전에는 한도가 틀린 만큼만 정확하면 된다.
    # 그렇게 해서 한도가 모이지 않으면 (약한 스프링만으로 미끄러지는 부품) 그 뒤로는 늘 정확하게 푼다.
    final_tolerance = has_friction ? max(tolerance, 0.01 * friction_tolerance) : tolerance
    newton_tolerance = has_friction ? LOOSEST_NEWTON_TOLERANCE : final_tolerance
    is_careful = !has_friction
    previous_change = Inf
    iterations = 0
    for _ in 1:(has_friction ? max_friction_updates : 1)
        iterations += minimize_contact_energy!(state, system, force, bolts_are_free, limits_n, tangent_solver, max_iterations, newton_tolerance;
                                               direction_tolerance=is_careful ? EXACT_DIRECTION_TOLERANCE : LOOSE_DIRECTION_TOLERANCE)
        if !has_friction
            return limits_n, iterations
        end
        next_limits_n = [friction_limits(rows, gaps_at(rows, state)) for rows in system.rows]
        # 한도가 바뀐 양 가운데 마찰력에 드러나는 만큼만 센다 (붙어 있는 점의 한도는 답을 바꾸지 않는다).
        changed_n = sum(zip(system.rows, limits_n, next_limits_n); init=0.0) do (rows, old, new)
            gaps = gaps_at(rows, state)
            return rows.kind == :friction ? sum(abs, row_forces(rows, gaps, old) .- row_forces(rows, gaps, new)) : 0.0
        end
        total_n = sum(sum, next_limits_n; init=0.0)
        limits_n = next_limits_n
        is_settled = changed_n <= friction_tolerance * total_n
        if is_settled && newton_tolerance == final_tolerance
            return limits_n, iterations
        end
        change = changed_n / total_n
        is_careful |= change > previous_change / 2
        previous_change = change
        newton_tolerance = is_settled || is_careful ? final_tolerance : clamp(0.1 * change, final_tolerance, max(final_tolerance, LOOSEST_NEWTON_TOLERANCE))
    end
    throw(ErrorException("friction forces did not settle in $(max_friction_updates) updates"))
end

# 마찰의 한도가 아직 틀릴 때 뉴턴 반복을 멈추는 상대 변화 가운데 가장 느슨한 값.
const LOOSEST_NEWTON_TOLERANCE = 1e-2

# 뉴턴 반복의 상대 변화가 이보다 작은데 더 줄지 않으면 반올림 오차에 닿은 것으로 본다.
const ROUNDOFF_CHANGE = 1e-6

# 이보다 조금 가야 Π가 가장 작다면 Π가 줄지 않는 방향이다. 접선 강성이 양의 정부호가 아닐 때 생긴다.
const SMALLEST_STEP = 1e-12

# 마찰력의 한도를 고정하고 Π를 가장 작게 하는 상태를 찾는다. `bolts_are_free`가 아니면 조인 길이는 그대로 둔다. 뉴턴 반복 수를 돌려준다.
function minimize_contact_energy!(state, system, force, bolts_are_free, limits_n, tangent_solver, max_iterations, tolerance; direction_tolerance)
    # 첫 반복에서는 막 닿은 점 (틈 0)도 미는 것으로 본다.
    pressed = [is_pressed(rows, gaps_at(rows, state) .- eps()) for rows in system.rows]
    previous_change = Inf
    has_friction = any(rows -> rows.kind == :friction, system.rows)
    for iteration in 1:max_iterations
        tangent = contact_tangent(system, state, pressed, limits_n)
        direction = solve_tangent!(tangent_solver, tangent, energy_descent(system, force, limits_n, state), bolts_are_free, direction_tolerance)
        step = energy_minimizing_step(system, force, limits_n, state, direction)
        state .+= step .* direction
        next_pressed = [is_pressed(rows, gaps_at(rows, state)) for rows in system.rows]
        # 마찰이 없으면, 밀고 있는 점이 그대로이고 끝까지 움직인 자리가 정확한 해다.
        is_exact = next_pressed == pressed && step == 1 && !has_friction
        change = norm(step .* direction) / norm(state)
        # 부품이 약한 스프링만으로 멀리 미끄러지면 반올림 오차 때문에 변화가 작은 값에서 더 줄지 않는다.
        is_stalled = change <= ROUNDOFF_CHANGE && change > previous_change / 2
        if is_exact || is_stalled || !(change > tolerance)
            return iteration
        elseif step < SMALLEST_STEP
            throw(ErrorException("contact iteration found no descent: the tangent stiffness is not positive definite"))
        end
        pressed = next_pressed
        previous_change = change
    end
    throw(ErrorException("contact iteration did not converge in $(max_iterations) steps"))
end

# −∂Π/∂(상태)
function energy_descent(system::ContactSystem, force, limits_n, state)
    descent = force .- linear_product(system, state)
    bolt_range = (size(system.base, 1) + 1):length(state)
    for (rows, limits) in zip(system.rows, limits_n)
        forces = row_forces(rows, gaps_at(rows, state), limits)
        view(descent, patch_dofs(rows)) .-= transpose(rows.rows) * forces
        view(descent, bolt_range) .-= transpose(rows.shifts) * forces
    end
    return descent
end

# Π의 두 번째 미분 [K G; Gᵀ C]: K는 변위, C는 볼트마다의 조인 길이의 몫이다.
struct ContactTangent
    stiffness::SparseMatrixCSC{Float64, Int}
    couplings::Matrix{Float64}
    bolt_stiffness::Matrix{Float64}
end

# 선형 항 + Σ_접촉 (행)ᵀ D (행)
function contact_tangent(system::ContactSystem, state, pressed, limits_n)
    base = system.base
    stiffness = SparseMatrixCSC(size(base)..., base.colptr, rowvals(base), copy(nonzeros(base)))
    couplings = copy(system.bolt_couplings)
    bolt_stiffness = copy(system.bolt_stiffness)
    # 접촉마다의 행렬 곱은 서로 무관하므로 나눠서 한다. 더하는 일은 차례로 한다.
    blocks = Vector{NTuple{3, Matrix{Float64}}}(undef, length(system.rows))
    with_blas_threads(1) do
        Threads.@threads :greedy for number in eachindex(blocks)
            rows = system.rows[number]
            gaps = gaps_at(rows, state)
            weighted = weighted_rows(rows, rows.rows, gaps, pressed[number], limits_n[number])
            weighted_shifts = weighted_rows(rows, rows.shifts, gaps, pressed[number], limits_n[number])
            # 힘을 내지 않는 점의 행은 모두 0이므로 곱하지 않는다. 대개 점의 절반이 넘는다.
            used = [row for row in axes(weighted, 1) if any(!=(0), view(weighted, row, :))]
            used_rows = transpose(rows.rows[used, :])
            blocks[number] = (used_rows * weighted[used, :], used_rows * weighted_shifts[used, :], transpose(rows.shifts) * weighted_shifts)
        end
    end
    # 스레드마다 다른 절점의 열만 고치므로 서로 부딪히지 않는다.
    Threads.@threads for part in 1:Threads.nthreads()
        for (rows, (block, _, _)) in zip(system.rows, blocks)
            add_element_stiffness!(stiffness, rows.nodes, block; column_part=(part, Threads.nthreads()))
        end
    end
    for (rows, (_, block_coupling, block_bolts)) in zip(system.rows, blocks)
        view(couplings, patch_dofs(rows), :) .+= block_coupling
        bolt_stiffness .+= block_bolts
    end
    return ContactTangent(stiffness, couplings, bolt_stiffness)
end

# 접선 강성 × `direction`. 조인 길이가 고정이면 그 성분은 0이다.
function tangent_product(tangent::ContactTangent, direction, bolts_are_free::Bool)
    size_u, bolt_count = size(tangent.couplings)
    u, shortenings = view(direction, 1:size_u), view(direction, (size_u + 1):length(direction))
    if !bolts_are_free
        return [symmetric_product(tangent.stiffness, u); zeros(bolt_count)]
    end
    return [symmetric_product(tangent.stiffness, u) .+ tangent.couplings * shortenings;
            transpose(tangent.couplings) * u .+ tangent.bolt_stiffness * shortenings]
end

# 대칭 희소 행렬 × 벡터. 행 대신 열을 쓰면 답의 성분마다 따로 셈할 수 있다.
function symmetric_product(matrix::SparseMatrixCSC, x)
    rows, entries = rowvals(matrix), nonzeros(matrix)
    product = zeros(size(matrix, 2))
    Threads.@threads for column in axes(matrix, 2)
        total = 0.0
        @inbounds @simd for entry in nzrange(matrix, column)
            total += entries[entry] * x[rows[entry]]
        end
        product[column] = total
    end
    return product
end

# 분해한 접선 강성: K의 분해, G, K⁻¹G, 조인 길이만 남긴 행렬 C − Gᵀ K⁻¹ G의 분해 (볼트가 없으면 쓰지 않는다).
struct FactoredTangent{F, C}
    factorization::F
    couplings::Matrix{Float64}
    from_bolts::Matrix{Float64}
    condensed::C
end

function factorize_tangent(solver::AbstractLinearSolver, plan, tangent::ContactTangent)
    factorization = factorize_stiffness(solver, tangent.stiffness, plan)
    couplings = tangent.couplings
    from_bolts = solve_factored(factorization, couplings)
    condensed = lu(tangent.bolt_stiffness .- transpose(couplings) * from_bolts; check=false)
    return FactoredTangent(factorization, couplings, from_bolts, condensed)
end

# [K G; Gᵀ C] [d_u; d_δ] = [r_u; r_δ]: d_δ를 먼저 구한다. 조인 길이가 고정이면 d_δ = 0이다.
function solve_factored(factored::FactoredTangent, rhs::Vector{Float64}, bolts_are_free::Bool)
    size_u, bolt_count = size(factored.couplings)
    from_force = solve_factored(factored.factorization, rhs[1:size_u])
    if !bolts_are_free
        return [from_force; zeros(bolt_count)]
    end
    shortenings = factored.condensed \ (rhs[(size_u + 1):end] .- transpose(factored.couplings) * from_force)
    return [from_force .- factored.from_bolts * shortenings; shortenings]
end

"""
    TangentSolver

접선 강성의 연립방정식을 되풀이해 푸는 도구. 마지막 분해 (`last_factored`)를 다음 풀이의 앞처리로 다시 쓴다.
"""
mutable struct TangentSolver{S <: AbstractLinearSolver, P}
    const solver::S
    const plan::P
    last_factored::Union{Nothing, FactoredTangent}
end

# 앞 분해로 이 횟수 안에 풀리지 않을 것 같으면 새로 분해한다. 분해 한 번은 켤레기울기 약 20~30번의 시간이다.
const MAX_REUSE_STEPS = 15
# 켤레기울기법을 멈추는 잔차의 크기 (처음과의 비율, 앞처리한 노름). 엄밀한 값은 직접 풀이의 반올림 오차와 비슷하다.
const EXACT_DIRECTION_TOLERANCE = 1e-11
# 느슨한 값은 다음 반복이 남은 오차를 줄일 때 쓴다.
const LOOSE_DIRECTION_TOLERANCE = 1e-4

# 접선 강성 × 방향 = `rhs`를 푼다. 뉴턴 반복 사이에는 접촉점의 강성만 바뀌므로,
# 앞 분해로 앞처리한 켤레기울기법이 대개 몇 번 만에 답에 닿는다. 닿지 않으면 새로 분해해서 푼다.
function solve_tangent!(solver::TangentSolver, tangent::ContactTangent, rhs, bolts_are_free::Bool, tolerance::Real)
    if solver.last_factored !== nothing
        direction = solve_with_old_factors(solver.last_factored, tangent, rhs, bolts_are_free, tolerance)
        if direction !== nothing
            return direction
        end
    end
    solver.last_factored = factorize_tangent(solver.solver, solver.plan, tangent)
    return solve_factored(solver.last_factored, rhs, bolts_are_free)
end

# 앞처리 켤레기울기법. 줄어드는 빠르기로 보아 `MAX_REUSE_STEPS` 안에 풀리지 않으면 `nothing`이다.
function solve_with_old_factors(factored::FactoredTangent, tangent::ContactTangent, rhs, bolts_are_free::Bool, tolerance::Real)
    direction = zeros(length(rhs))
    residual = copy(rhs)
    if !bolts_are_free
        residual[(size(tangent.couplings, 1) + 1):end] .= 0.0
    end
    corrected = solve_factored(factored, residual, bolts_are_free)
    search = copy(corrected)
    first_size = size_now = dot(residual, corrected)
    for step_count in 1:MAX_REUSE_STEPS
        product = tangent_product(tangent, search, bolts_are_free)
        curvature = dot(search, product)
        # 앞처리나 강성이 양이 아니면 (반올림 오차) 켤레기울기법을 쓸 수 없다.
        is_positive = size_now > 0 && curvature > 0
        if !is_positive
            return nothing
        end
        step = size_now / curvature
        direction .+= step .* search
        residual .-= step .* product
        corrected = solve_factored(factored, residual, bolts_are_free)
        size_next = dot(residual, corrected)
        reduction = sqrt(abs(size_next) / first_size)
        if reduction <= tolerance
            return direction
        end
        if step_count >= 4 && log(tolerance) / log(min(reduction, 0.99)) * step_count > MAX_REUSE_STEPS
            return nothing
        end
        search .= corrected .+ (size_next / size_now) .* search
        size_now = size_next
    end
    return nothing
end

# 부품을 약하게 잡는 스프링: 단위 부피마다 WEAK_SPRING_RATIO E / L². 질량 행렬과 같은 모양이다.
function weak_springs(part::SolidPart)
    problem = part.problem
    longest_m = maximum(box_extent(bounding_box(problem.mesh.shape)))
    return assemble_volume_matrix(problem, WEAK_SPRING_RATIO * problem.material.youngs_modulus_pa / longest_m^2)
end

# Π(상태 + s d)를 가장 작게 하는 s ∈ (0, 1]. 기울기 Π'(s)는 늘어나기만 하므로 이분법으로 0을 찾는다.
# s = 1에서도 기울기가 0 이하 (반올림 오차 안)이면 1을 돌려준다.
function energy_minimizing_step(system, force, limits_n, state, direction)
    linear_slope = dot(direction, linear_product(system, state) .- force)
    linear_curvature = dot(direction, linear_product(system, direction))
    local_parts = [(rows, limits, gaps_at(rows, state), gap_changes(rows, direction)) for (rows, limits) in zip(system.rows, limits_n)]
    function slope(s)
        total = linear_slope + s * linear_curvature
        for (rows, limits, gaps, changes) in local_parts
            total += dot(row_forces(rows, gaps .+ s .* changes, limits), changes)
        end
        return total
    end
    initial_slope = slope(0.0)
    if slope(1.0) <= 1e-9 * abs(initial_slope)
        return 1.0
    end
    low, high = 0.0, 1.0
    for _ in 1:60
        middle = (low + high) / 2
        if slope(middle) > 0
            high = middle
        else
            low = middle
        end
    end
    return (low + high) / 2
end

function contact_solution(parts, pairs, numberings, maps, contacts, springs, bolts, load_factor, state, iterations)
    solutions = SolidSolution[]
    spring_forces = Float64[]
    shortenings_m = state[(end - length(bolts) + 1):end]
    for (number, (part, numbering, free_map, spring)) in enumerate(zip(parts, numberings, maps, springs))
        reduced = state[dof_range(numbering)]
        tightenings = BoltTightening[BoltTightening(section.axis, section.position_m, shortening_m)
                                     for (section, shortening_m) in zip(bolts, shortenings_m) if section.part == number]
        push!(solutions, SolidSolution(part.problem, free_map === nothing ? reduced : free_map * reduced, false, 1, iterations, tightenings))
        pull = spring * reduced
        push!(spring_forces, resultant_size(part, pull))
    end
    summaries = [contact_summary(pair, rows, state) for (pair, rows) in zip(pairs, contacts)]
    return ContactSolution(parts, solutions, summaries, spring_forces ./ force_scale(parts, summaries, load_factor), iterations)
end

# 힘의 기준: 하중, 접촉력, 정해진 변위가 만드는 힘 가운데 가장 큰 것. 서로 지워지는 힘도 세도록 크기를 더한다.
function force_scale(parts::Vector{SolidPart}, summaries, load_factor)
    applied_n = abs(load_factor) * maximum(part -> sum(norm, eachcol(reshape(part.problem.external_force, 3, :))), parts)
    pressed_n = maximum(summary -> total_contact_force(summary), summaries; init=0.0)
    return max(applied_n, pressed_n, abs(load_factor) * maximum(prescribed_force_scale, parts), floatmin())
end

# 자유 절점의 힘이 만드는 합력과, 상자 중심에 대한 모멘트 / 가장 긴 변 가운데 큰 값 (N).
# 부품이 제자리에서 돌기만 하면 합력은 0이고 모멘트만 남는다.
function resultant_size(part::SolidPart, nodal_force)
    mesh = part.problem.mesh
    box = bounding_box(mesh.shape)
    center = scale3(add3(box.lo, box.hi), 0.5)
    coordinates = node_coordinates(mesh)
    total = (0.0, 0.0, 0.0)
    moment = (0.0, 0.0, 0.0)
    free_nodes = Iterators.filter(node -> !haskey(mesh.hanging_nodes, node), 1:mesh.node_count)
    for (k, node) in enumerate(free_nodes)
        force = (nodal_force[3 * k - 2], nodal_force[3 * k - 1], nodal_force[3 * k])
        arm = sub3((coordinates[node, 1], coordinates[node, 2], coordinates[node, 3]), center)
        total = add3(total, force)
        moment = add3(moment, cross3(arm, force))
    end
    return max(norm3(total), norm3(moment) / maximum(box_extent(box)))
end

# 접촉면이 주고받는 힘의 크기를 더한 값 ∫ |p| dA (N).
total_contact_force(summary::ContactSummary) =
    sum(sum(abs.(pressures) .* patch.weights_m2) for (patch, pressures) in zip(summary.pair.patches, summary.pressures_pa); init=0.0)

# 정해진 변위 d가 만드는 힘의 아주 작은 어림 (E L d / 1000). 고정한 채 옮기기만 한 부품을 빠져나갔다고 보지 않게 한다.
function prescribed_force_scale(part::SolidPart)
    moved_m = maximum(support -> norm3(support.displacement_m), part.problem.supports; init=0.0)
    return 1e-3 * part.problem.material.youngs_modulus_pa * maximum(box_extent(bounding_box(part.problem.mesh.shape))) * moved_m
end

function contact_summary(pair::ContactPair, all_rows::Vector{ContactRows}, state)
    pressures = Vector{Float64}[]
    shears = Vector{Point3}[]
    force_n = (0.0, 0.0, 0.0)
    area_m2 = 0.0
    slipping_area_m2 = 0.0
    max_slip_m = 0.0
    row_count = rows_per_point(pair.kind)
    for (patch, rows) in zip(pair.patches, all_rows)
        gaps = gaps_at(rows, state)
        limits_n = friction_limits(rows, gaps)
        forces = row_forces(rows, gaps, limits_n)
        patch_pressures = zeros(length(patch.points))
        patch_shears = fill((0.0, 0.0, 0.0), length(patch.points))
        for point in eachindex(patch.points)
            normal = patch.normals[point]
            weight_m2 = patch.weights_m2[point]
            point_rows = (row_count * (point - 1) + 1):(row_count * point)
            # A가 B를 미는 힘은 벌어진 변위를 되돌리는 쪽이다.
            traction = (0.0, 0.0, 0.0)
            for (row, direction) in zip(point_rows, row_directions(pair.kind, normal))
                traction = add3(traction, scale3(direction, -forces[row] / weight_m2))
            end
            pressure_pa = dot3(traction, normal)
            patch_pressures[point] = pressure_pa
            patch_shears[point] = sub3(traction, scale3(normal, pressure_pa))
            force_n = add3(force_n, scale3(traction, weight_m2))
            if pressure_pa > 0
                area_m2 += weight_m2
                if pair.kind == :friction
                    # 접선 스프링이 늘어난 만큼을 뺀 나머지가 미끄러진 길이다.
                    moved_m = hypot(gaps[point_rows[2]], gaps[point_rows[3]])
                    slip_m = moved_m - limits_n[point] / rows.springs[point_rows[1]]
                    if slip_m > 0
                        slipping_area_m2 += weight_m2
                        max_slip_m = max(max_slip_m, slip_m)
                    end
                end
            end
        end
        push!(pressures, patch_pressures)
        push!(shears, patch_shears)
    end
    max_pressure_pa = max(maximum(maximum, pressures; init=0.0), 0.0)
    return ContactSummary(pair, pressures, force_n, area_m2, max_pressure_pa, max(-minimum(minimum, pressures; init=0.0), 0.0),
                          max_pressure_pa / pair.stiffness_pa_m, shears, slipping_area_m2, max_slip_m)
end
