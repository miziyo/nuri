# 잘린 칸의 적분점: 형상 안 부피 Ω ∩ K와 경계 면 ∂Ω ∩ K 위의 점과 가중치를 만든다.
# 방법: 칸을 작은 칸으로 나누고, 경계가 지나는 작은 칸은 쿤(Kuhn) 사면체 6개로 나눈 뒤,
# 형상의 원자 (평면, 원기둥 옆면, 구 등)마다 꼭짓점 값의 1차 보간으로 사면체를 자른다 (`implicit_region.jl`).
# 경계 면은 평면 조각 (삼각형)이 된다. 평면 경계와 뾰족한 모서리는 정확하고,
# 곡면의 위치 오차는 O(h_sub²)이므로 1차 요소의 2차 정확도를 해치지 않는다.
# 열전도 (NuriHeat3D)와 구조 해석 (NuriSolid3D)이 함께 쓴다.

"""
    ElementQuadrature

칸 하나의 적분점. 점은 칸 기준 좌표 ξ ∈ [0, 1]³ (x = 아래 모서리 + h ξ)다.

- `volume_points`, `volume_weights`: 부피 적분점과 가중치 (m³). Σ w = |Ω ∩ K|.
- `surface_points`, `surface_weights`, `surface_normals`: 경계 면 적분점, 가중치 (m²), 바깥 단위 법선.
"""
struct ElementQuadrature
    volume_points::Vector{Point3}
    volume_weights::Vector{Float64}
    surface_points::Vector{Point3}
    surface_weights::Vector{Float64}
    surface_normals::Vector{Point3}
end

ElementQuadrature() = ElementQuadrature(Point3[], Float64[], Point3[], Float64[], Point3[])

"""
    volume_measure(quadrature) -> Float64

|Ω ∩ K| = Σ w (m³).
"""
volume_measure(quadrature::ElementQuadrature) = sum(quadrature.volume_weights; init=0.0)

"""
    surface_measure(quadrature) -> Float64

|∂Ω ∩ K| = Σ w (m²).
"""
surface_measure(quadrature::ElementQuadrature) = sum(quadrature.surface_weights; init=0.0)

# 원자 값이 이 비율 × 칸 크기 이하이면 0으로 본다 (반올림 오차 흡수).
const SNAP_FRACTION = 1e-10

# 2점 가우스 규칙 ([0, 1] 구간): 3차 다항식까지 정확하다.
const GAUSS_POINTS_UNIT = (0.5 - 0.5 / sqrt(3.0), 0.5 + 0.5 / sqrt(3.0))
const GAUSS_RULE_2 = (GAUSS_POINTS_UNIT, (0.5, 0.5))
# 3점 가우스 규칙 ([0, 1] 구간): 5차 다항식까지 정확하다.
const GAUSS_RULE_3 = ((0.5 - 0.5 * sqrt(0.6), 0.5, 0.5 + 0.5 * sqrt(0.6)), (5 / 18, 8 / 18, 5 / 18))

# 사면체 4점 규칙 (2차 다항식까지 정확): 무게중심 좌표 (a, b, b, b)와 그 순열, 가중치 V/4.
const TET_RULE_A = 0.5854101966249685
const TET_RULE_B = 0.1381966011250105

# 삼각형 6점 규칙 (Dunavant, 4차 다항식까지 정확). 평면 위에서 3선형 함수는 3차까지 되므로
# 니체 항 ∫ (∂v/∂n) T 같은 곱도 거의 정확하다. 무게중심 좌표 (a, b, b)의 순열과 가중치 (넓이 비율).
const TRIANGLE_RULE = (
    (0.108103018168070, 0.445948490915965, 0.223381589678011),
    (0.816847572980459, 0.091576213509771, 0.109951743655322),
)

# 쿤 분해: 정육면체 꼭짓점 (0,0,0)에서 (1,1,1)로 가는 축 순서마다 사면체 하나, 모두 6개. 꼭짓점 k는 앞의 축 k − 1개를 따라간 점이다.
const KUHN_TETRAHEDRA = map(((1, 2, 3), (1, 3, 2), (2, 1, 3), (2, 3, 1), (3, 1, 2), (3, 2, 1))) do axis_order
    ntuple(k -> ntuple(axis -> findfirst(==(axis), axis_order) < k ? 1.0 : 0.0, 3), 4)
end

"""
    element_quadrature(region, corner, h; subdivisions=1, with_surface=true, box_gauss=0) -> ElementQuadrature

칸 K (아래 모서리 `corner`, 변 `h`)와 형상 Ω의 적분점. `region`은 `ImplicitRegion` 또는 `Shape`다.

1. `cube_status`로 칸이 전부 안, 전부 밖, 경계가 지남 가운데 무엇인지 판단한다.
   전부 안이면 2×2×2 가우스 점을 쓰고, 칸 면과 겹치는 평면 경계가 있으면 그 면에 2×2 가우스 점을 둔다.
2. 경계가 지나면 칸을 8개로 나누고 작은 칸마다 같은 판단을 한다. `subdivisions`번까지 되풀이한다.
3. 끝까지 경계가 지나는 작은 칸은 쿤 사면체 6개로 나누고 `clip_by_formula`로 원자마다 자른다.
   마지막에 남은 경계 삼각형에서 진짜 경계인 부분 (`add_true_boundary_pieces!`)만 경계 적분점으로 쓴다.

`with_surface = false`이면 경계 적분점을 만들지 않는다 (부피만 필요할 때 빠르다).
`box_gauss`가 2나 3이면, 축에 나란한 평면만 지나는 칸은 더 나누지 않는다. 남는 부분이 상자이므로 방향마다 가우스 점 `box_gauss`개로 정확히 적분한다
(`axis_aligned_part`). 점이 적어 빠르지만, 적분점을 표면의 표본으로도 쓰는 계산 (접촉)에는 맞지 않는다.
"""
function element_quadrature(region::ImplicitRegion, corner::Point3, h::Float64; subdivisions::Integer=1,
                            partitions::Vector{<:ImplicitRegion}=ImplicitRegion[], with_surface::Bool=true, box_gauss::Integer=0)
    if box_gauss ∉ (0, 2, 3)
        throw(ArgumentError("box_gauss must be 0, 2 or 3, got $(box_gauss)"))
    end
    quadrature = ElementQuadrature()
    settings = (partitions=near_partitions(partitions, corner, h), corner=corner, h=h, with_surface=with_surface, box_gauss=Int(box_gauss))
    return add_divided_cube!(quadrature, region, settings, (0.0, 0.0, 0.0), 1.0, Int(subdivisions))
end

# 경계가 칸을 지날 수 있는 경계 조건 영역만 남긴다. |∇φ| ≤ 1이므로 중심에서 잰 거리가 대각선의 절반보다 크면 칸 전체가 한쪽에 있다.
function near_partitions(partitions::Vector{<:ImplicitRegion}, corner::Point3, h::Float64)
    center = add3(corner, (h / 2, h / 2, h / 2))
    reach_m = (1 + FRAGMENT_MARGIN) * sqrt(3.0) / 2 * h
    return filter(partition -> abs(signed_distance(partition.shape, center)) <= reach_m, partitions)
end

# 작은 칸을 `depth`번까지 나누며 적분점을 더한다.
function add_divided_cube!(quadrature::ElementQuadrature, region::ImplicitRegion, settings, sub_corner, sub_size::Float64, depth::Int)
    corner, h = settings.corner, settings.h
    local_region = localize_region(region, add3(corner, scale3(sub_corner, h)), h * sub_size)
    status, atom_status = add_cube_if_resolved!(quadrature, local_region, settings.partitions, corner, h, sub_corner, sub_size,
                                                settings.with_surface)
    if status != :mixed
        return quadrature
    end
    if settings.box_gauss > 0
        part = axis_aligned_part(local_region, simplify_formula(local_region.formula, atom_status), corner, h, sub_corner, sub_size)
        if part !== nothing
            return add_box_part!(quadrature, local_region, part, settings)
        end
    end
    if depth == 0
        formula = simplify_formula(local_region.formula, atom_status)
        return add_clipped_cube!(quadrature, local_region, formula, settings.partitions, corner, h, sub_corner, sub_size,
                                 settings.with_surface)
    end
    half_size = sub_size / 2
    child_region = holds_in_children(local_region) ? local_region : region
    for c in 0:1, b in 0:1, a in 0:1
        child_corner = (sub_corner[1] + a * half_size, sub_corner[2] + b * half_size, sub_corner[3] + c * half_size)
        add_divided_cube!(quadrature, child_region, settings, child_corner, half_size, depth - 1)
    end
    return quadrature
end

# 작은 칸 (기준 좌표 모서리 sub_corner, 변 sub_size)이 전부 안이면 적분점을 더하고 :inside,
# 전부 밖이면 :outside, 경계가 지나면 아무것도 더하지 않고 :mixed를 반환한다.
function add_cube_if_resolved!(quadrature, region, partitions, corner, h, sub_corner, sub_size, with_surface)
    cube_corner = add3(corner, scale3(sub_corner, h))
    status, touching_faces, atom_status = cube_status(region, cube_corner, h * sub_size)
    if status == :inside
        add_gauss_cube!(quadrature, sub_corner, sub_size, h)
        # 같은 면에 놓인 평면이 여럿이면 하나만 쓴다. `add_true_boundary_pieces!`가 그 자리의 모든 평면을 함께 본다.
        for (atom_id, axis, side) in (with_surface ? unique(face -> face[2:3], touching_faces) : ())
            # 이 면에 바깥에서 닿은 다른 입체가 있을 수 있으므로 논리식을 줄이지 않는다.
            add_gauss_face!(quadrature, region, region.formula, partitions, atom_id, axis, side,
                            corner, sub_corner, (sub_size, sub_size, sub_size), h)
        end
    end
    return status, atom_status
end

function element_quadrature(shape::Shape, corner::Point3, h::Float64; subdivisions::Integer=1)
    return element_quadrature(ImplicitRegion(shape), corner, h; subdivisions=subdivisions)
end

# 정육면체 꼭짓점 번호 1..8 → 오프셋 (0/1, 0/1, 0/1). x가 가장 빨리 바뀐다.
function cube_vertex_offset(vertex::Integer)
    bits = vertex - 1
    return (bits & 1, (bits >> 1) & 1, (bits >> 2) & 1)
end

function cube_vertex_number(offset)
    return 1 + offset[1] + 2 * offset[2] + 4 * offset[3]
end

"""
    cube_status(region, cube_corner, cube_size) -> (status, touching_faces, atom_status)

정육면체 (실제 좌표)와 형상의 관계를 3값 논리로 정한다.

- 평면 원자: 꼭짓점 8개의 값이 모두 < 0이면 안, 모두 ≥ 0이면 밖, 아니면 걸침.
  최댓값이 정확히 0이고 0인 꼭짓점 4개가 한 면을 이루면 "안"으로 보되 그 면을 `touching_faces`에 적는다
  (칸 면과 겹치는 경계. 칸 경계가 형상 경계와 맞는 상자에서 흔하다).
  반대로 최솟값이 0이고 0인 꼭짓점이 한 면을 이루면 "밖"이지만 그 면도 적는다. 상자를 파낸 자리에서는 이 면이 경계다.
- 다른 원자: |∇ψ| ≤ 1이므로 ψ(중심) < −(√3/2) a이면 안, > (√3/2) a이면 밖, 아니면 걸침.
- 논리식: 그리고는 하나라도 밖이면 밖, 모두 안이면 안. 또는는 하나라도 안이면 안, 모두 밖이면 밖. 나머지는 걸침.
"""
function cube_status(region::ImplicitRegion, cube_corner::Point3, cube_size::Float64)
    atom_status = Vector{Symbol}(undef, length(region.atoms))
    touching = Tuple{Int, Int, Int}[]
    for (atom_id, atom) in enumerate(region.atoms)
        atom_status[atom_id] = atom_cube_status!(touching, atom, atom_id, cube_corner, cube_size)
    end
    status = formula_status(region.formula, atom_status)
    if status != :inside
        return status, Tuple{Int, Int, Int}[], atom_status
    end
    return status, touching, atom_status
end

function atom_cube_status!(touching, atom::PlaneAtom, atom_id, cube_corner, cube_size)
    largest = -Inf
    smallest = Inf
    zero_count = 0
    # 값이 0인 꼭짓점들의 오프셋 합. 꼭짓점 4개가 한 면에 있으면 그 축의 합이 0 또는 4다.
    zero_offset_sum = (0, 0, 0)
    for vertex in 1:8
        offset = cube_vertex_offset(vertex)
        point = add3(cube_corner, scale3(Float64.(offset), cube_size))
        value = atom_value(atom, point)
        if abs(value) <= SNAP_FRACTION * cube_size
            value = 0.0
        end
        largest = max(largest, value)
        smallest = min(smallest, value)
        if value == 0.0
            zero_count += 1
            zero_offset_sum = zero_offset_sum .+ offset
        end
    end
    if largest < 0
        return :inside
    end
    if (largest == 0 || smallest == 0) && zero_count == 4
        for axis in 1:3
            if zero_offset_sum[axis] == 0 || zero_offset_sum[axis] == 4
                side = zero_offset_sum[axis] == 4 ? 1 : -1
                push!(touching, (atom_id, axis, side))
                return largest == 0 ? :touching : :touching_outside
            end
        end
    end
    return smallest >= 0 ? :outside : :mixed
end

atom_cube_status!(touching, atom::UnusedAtom, atom_id, cube_corner, cube_size) = :inside

function atom_cube_status!(touching, atom::ImplicitAtom, atom_id, cube_corner, cube_size)
    half_diagonal = sqrt(3.0) / 2 * cube_size
    center = add3(cube_corner, (cube_size / 2, cube_size / 2, cube_size / 2))
    value = atom_value(atom, center)
    if value < -half_diagonal
        return :inside
    end
    if value > half_diagonal
        return :outside
    end
    return :mixed
end

function formula_status(formula::FormulaAtom, atom_status)
    status = atom_status[formula.id]
    # 칸 면에 닿은 평면은 칸 안쪽에서 보면 안이거나 밖이다 (면 적분점은 따로 더한다).
    return status == :touching ? :inside : status == :touching_outside ? :outside : status
end

formula_status(formula::FormulaConstant, atom_status) = formula.value ? :inside : :outside

function formula_status(formula::FormulaSplit, atom_status)
    status = atom_status[formula.id]
    if status in (:outside, :touching_outside)
        return formula_status(formula.outside_part, atom_status)
    end
    inside_status = formula_status(formula.inside_part, atom_status)
    if status == :mixed && formula_status(formula.outside_part, atom_status) != inside_status
        return :mixed
    end
    return inside_status
end

function formula_status(formula::FormulaNot, atom_status)
    inner = formula_status(formula.part, atom_status)
    if inner == :inside
        return :outside
    elseif inner == :outside
        return :inside
    end
    return :mixed
end

function formula_status(formula::FormulaAnd, atom_status)
    result = :inside
    for part in formula.parts
        status = formula_status(part, atom_status)::Symbol
        if status == :outside
            return :outside
        elseif status == :mixed
            result = :mixed
        end
    end
    return result
end

function formula_status(formula::FormulaOr, atom_status)
    result = :outside
    for part in formula.parts
        status = formula_status(part, atom_status)::Symbol
        if status == :inside
            return :inside
        elseif status == :mixed
            result = :mixed
        end
    end
    return result
end

# 상자 (모서리 sub_corner, 변 sub_sizes)의 면과 겹친 평면 경계에 2×2 가우스 점을 더한다. 면의 일부만 경계이거나 경계 조건 영역이 면을 나누면 삼각형으로 자른다.
function add_gauss_face!(quadrature, region, formula, partitions, atom_id, axis, side, corner, sub_corner, sub_sizes, h)
    face_coordinate = side > 0 ? sub_corner[axis] + sub_sizes[axis] : sub_corner[axis]
    tangent_axes = axis == 1 ? (2, 3) : (axis == 2 ? (1, 3) : (1, 2))
    face_center = ntuple(index -> index == axis ? face_coordinate : sub_corner[index] + sub_sizes[index] / 2, 3)
    # 칸에서 밖으로 향하는 방향. 파낸 자리에서는 원자의 법선과 반대다.
    normal = ntuple(index -> index == axis ? Float64(side) : 0.0, 3)
    corners = ntuple(4) do number
        first = number == 2 || number == 3 ? sub_sizes[tangent_axes[1]] : 0.0
        second = number >= 3 ? sub_sizes[tangent_axes[2]] : 0.0
        ntuple(index -> index == axis ? face_coordinate :
                        (index == tangent_axes[1] ? sub_corner[index] + first : sub_corner[index] + second), 3)
    end
    to_physical = xi -> add3(corner, scale3(xi, h))
    largest_size = maximum(sub_sizes)
    snap_m = SNAP_FRACTION * h * largest_size
    halves = [ClipTriangle((corners[1], corners[2], corners[3]), atom_id, normal),
              ClipTriangle((corners[1], corners[3], corners[4]), atom_id, normal)]
    pieces = ClipTriangle[]
    side_values = AtomSides(region)
    for half in halves
        add_true_boundary_pieces!(pieces, side_values, region, formula, half, to_physical, snap_m)
    end
    if pieces != halves || partition_may_split(partitions, to_physical(face_center), map(to_physical, corners), h * largest_size, snap_m)
        for piece in pieces
            add_partitioned_triangle!(quadrature, partitions, piece.points, normal, corner, h, snap_m)
        end
        return quadrature
    end
    weight = h^2 * sub_sizes[tangent_axes[1]] * sub_sizes[tangent_axes[2]] / 4
    for second in GAUSS_POINTS_UNIT
        for first in GAUSS_POINTS_UNIT
            point = ntuple(3) do index
                if index == axis
                    face_coordinate
                elseif index == tangent_axes[1]
                    sub_corner[index] + first * sub_sizes[index]
                else
                    sub_corner[index] + second * sub_sizes[index]
                end
            end
            push!(quadrature.surface_points, point)
            push!(quadrature.surface_weights, weight)
            push!(quadrature.surface_normals, normal)
        end
    end
    return quadrature
end

# 기준 좌표의 작은 칸 (모서리 sub_corner, 변 sub_size) 전체에 2×2×2 가우스 점을 더한다.
# 가중치는 실제 부피 (h sub_size)³ / 8이다.
function add_gauss_cube!(quadrature::ElementQuadrature, sub_corner, sub_size::Float64, h::Float64)
    weight = (h * sub_size)^3 / 8
    for gz in GAUSS_POINTS_UNIT
        for gy in GAUSS_POINTS_UNIT
            for gx in GAUSS_POINTS_UNIT
                point = (sub_corner[1] + gx * sub_size, sub_corner[2] + gy * sub_size, sub_corner[3] + gz * sub_size)
                push!(quadrature.volume_points, point)
                push!(quadrature.volume_weights, weight)
            end
        end
    end
    return quadrature
end

# 잘린 사면체 조각과 그 경계 삼각형. 점은 칸 기준 좌표 ξ다.
const Tetrahedron = NTuple{4, Point3}

"""
    ClipTriangle

자르기로 생긴 경계 삼각형: 꼭짓점 (ξ), 만든 원자 번호, 남은 쪽에서 밖으로 향하는 단위 법선.
"""
struct ClipTriangle
    points::NTuple{3, Point3}
    atom_id::Int
    normal::Point3
end

# 경계가 지날 수 있는 작은 칸을 쿤 사면체 6개로 나눠 형상 논리식으로 자른다.
function add_clipped_cube!(quadrature::ElementQuadrature, region::ImplicitRegion, formula::ImplicitFormula, partitions,
                           corner::Point3, h::Float64,
                           sub_corner, sub_size::Float64, with_surface::Bool)
    tetrahedra = Tetrahedron[map(offset -> add3(sub_corner, scale3(offset, sub_size)), offsets) for offsets in KUHN_TETRAHEDRA]
    to_physical = xi -> add3(corner, scale3(xi, h))
    snap_m = SNAP_FRACTION * h * sub_size
    kept_tetrahedra, triangles = clip_by_formula(region, formula, true, tetrahedra, ClipTriangle[],
                                                 to_physical, snap_m)
    for tetrahedron in kept_tetrahedra
        add_tetrahedron!(quadrature, tetrahedron[1], tetrahedron[2], tetrahedron[3], tetrahedron[4], h)
    end
    if !with_surface
        return quadrature
    end
    pieces = ClipTriangle[]
    side_values = AtomSides(region)
    for triangle in triangles
        # 줄인 논리식에는 이 칸에 바깥에서 닿은 입체가 없으므로 온전한 논리식을 쓴다.
        add_true_boundary_pieces!(pieces, side_values, region, region.formula, triangle, to_physical, snap_m)
    end
    for piece in pieces
        add_partitioned_triangle!(quadrature, partitions, piece.points, piece.normal, corner, h, snap_m)
    end
    return quadrature
end

# 삼각형 하나를 볼 때 원자마다 적는 값. 삼각형마다 새로 만들지 않고 다시 쓴다.
struct AtomSides
    behind::Vector{Bool}
    ahead::Vector{Bool}
    is_crossing::Vector{Bool}
end

AtomSides(region::ImplicitRegion) = AtomSides(ntuple(_ -> zeros(Bool, length(region.atoms)), 3)...)

"""
    add_true_boundary_pieces!(pieces, sides, region, formula, triangle, to_physical, snap_m)

자르기로 생긴 삼각형에서 Ω의 진짜 경계인 부분을 `pieces`에 더한다. 삼각형 바로 뒤 (법선 반대쪽)의 논리식 A와 바로 앞의 논리식 B에서
(A 그리고 B 아님)인 곳이 경계다. 삼각형이 놓인 원자는 앞뒤 값이 다르고, 나머지 원자로 삼각형을 잘라 정확히 구한다.
오목한 모서리에서 삼각형의 일부만 경계일 때 넓이가 정확해진다. 맞닿은 두 입체의 접촉면 같은 내부 면은 빠진다.
"""
function add_true_boundary_pieces!(pieces::Vector{ClipTriangle}, sides::AtomSides, region::ImplicitRegion, formula::ImplicitFormula,
                                   triangle::ClipTriangle, to_physical, snap_m)
    points = map(to_physical, triangle.points)
    centroid = scale3(add3(add3(points[1], points[2]), points[3]), 1 / 3)
    # `clip_value`가 0 근처 값을 옮기므로 자른 점은 원자에서 문턱의 몇 배까지 벗어난다.
    contact_m = 10 * snap_m
    radius_m = maximum(point -> norm3(sub3(point, centroid)), points) + contact_m
    step = scale3(triangle.normal, SIDE_STEP_SNAPS * snap_m)
    behind, ahead, is_crossing = sides.behind, sides.ahead, sides.is_crossing
    for atom_id in eachindex(region.atoms)
        center_value = region_atom_value(region, atom_id, centroid)
        behind[atom_id] = ahead[atom_id] = center_value < 0
        is_crossing[atom_id] = false
        # |∇ψ| ≤ 1이므로 중심 값이 삼각형 반지름보다 크면 삼각형 전체가 한쪽에 있다. 나머지 (가까운 원자)만 자세히 본다.
        if atom_id != triangle.atom_id && abs(center_value) > radius_m
            continue
        end
        values = map(point -> region_atom_value(region, atom_id, point), points)
        if atom_id == triangle.atom_id || all(value -> abs(value) <= contact_m, values)
            # 굽은 원자의 삼각형은 0 등위면에서 조금 떨어져 있으므로 값의 부호가 아니라 늘어나는 방향을 본다.
            behind[atom_id] = region_atom_value(region, atom_id, sub3(centroid, step)) < region_atom_value(region, atom_id, add3(centroid, step))
            ahead[atom_id] = !behind[atom_id]
        elseif all(<=(contact_m), values)
            behind[atom_id] = ahead[atom_id] = true
        elseif all(>=(-contact_m), values)
            behind[atom_id] = ahead[atom_id] = false
        else
            is_crossing[atom_id] = true
        end
    end
    if !any(is_crossing)
        if formula_holds(formula, behind) && !formula_holds(formula, ahead)
            push!(pieces, triangle)
        end
        return pieces
    end
    status_of(is_inside, crosses) = crosses ? :mixed : (is_inside ? :inside : :outside)
    behind_formula = simplify_formula(formula, map(status_of, behind, is_crossing))
    ahead_formula = simplify_formula(formula, map(status_of, ahead, is_crossing))
    kept = clip_triangles_by_formula(region, behind_formula, true, [triangle], to_physical, snap_m)
    return append!(pieces, clip_triangles_by_formula(region, ahead_formula, false, kept, to_physical, snap_m))
end

# 삼각형 앞뒤를 볼 때 옮기는 거리: 반올림 문턱의 10⁶배 (칸 크기의 1e-4배)
const SIDE_STEP_SNAPS = 1e6

"""
    clip_by_formula(region, formula, sense, tetrahedra, triangles, to_physical, snap_m)
        -> (tetrahedra, triangles)

사면체 모음에서 논리식이 `sense` (참 또는 거짓)인 부분만 남긴다.

- 원자: ψ ≤ 0 (참) 또는 ψ ≥ 0 (거짓)으로 자른다 (`clip_by_atom`).
- 아니다: 뜻을 뒤집는다.
- 모두 참이어야 하는 경우 (그리고·참, 또는·거짓): 부분마다 차례로 자른다.
- 하나만 참이면 되는 경우 (또는·참, 그리고·거짓): 서로 겹치지 않게 나눈다.
  조각 i = (앞 부분이 모두 아님) ∩ (부분 i).
"""
function clip_by_formula(region, formula::FormulaAtom, sense::Bool, tetrahedra, triangles, to_physical, snap_m)
    return clip_by_atom(region.atoms[formula.id], formula.id, sense, tetrahedra, triangles, to_physical, snap_m)
end

function clip_by_formula(region, formula::FormulaConstant, sense::Bool, tetrahedra, triangles, to_physical, snap_m)
    if formula.value == sense
        return tetrahedra, triangles
    end
    return Tetrahedron[], ClipTriangle[]
end

# 나누기: 원자의 안쪽과 바깥쪽을 따로 자른 뒤 합친다.
function clip_by_formula(region, formula::FormulaSplit, sense::Bool, tetrahedra, triangles, to_physical, snap_m)
    kept_tetrahedra = Tetrahedron[]
    kept_triangles = ClipTriangle[]
    for (side, part) in ((true, formula.inside_part), (false, formula.outside_part))
        if part isa FormulaConstant && part.value != sense
            continue
        end
        side_tetrahedra, side_triangles = clip_by_atom(region.atoms[formula.id], formula.id, side, tetrahedra, triangles,
                                                       to_physical, snap_m)
        if isempty(side_tetrahedra)
            continue
        end
        part_tetrahedra, part_triangles = clip_by_formula(region, part, sense, side_tetrahedra, side_triangles,
                                                          to_physical, snap_m)
        append!(kept_tetrahedra, part_tetrahedra)
        append!(kept_triangles, part_triangles)
    end
    return kept_tetrahedra, kept_triangles
end

function clip_by_formula(region, formula::FormulaNot, sense::Bool, tetrahedra, triangles, to_physical, snap_m)
    return clip_by_formula(region, formula.part, !sense, tetrahedra, triangles, to_physical, snap_m)
end

function clip_by_formula(region, formula::Union{FormulaAnd, FormulaOr}, sense::Bool, tetrahedra, triangles,
                         to_physical, snap_m)
    conjunction = (formula isa FormulaAnd) == sense
    if conjunction
        for part in formula.parts
            if isempty(tetrahedra)
                break
            end
            tetrahedra, triangles = clip_by_formula(region, part, sense, tetrahedra, triangles, to_physical, snap_m)
        end
        return tetrahedra, triangles
    end
    kept_tetrahedra = Tetrahedron[]
    kept_triangles = ClipTriangle[]
    remaining_tetrahedra = tetrahedra
    remaining_triangles = triangles
    for (part_number, part) in enumerate(formula.parts)
        if isempty(remaining_tetrahedra)
            break
        end
        piece_tetrahedra, piece_triangles = clip_by_formula(region, part, sense, remaining_tetrahedra,
                                                            remaining_triangles, to_physical, snap_m)
        append!(kept_tetrahedra, piece_tetrahedra)
        append!(kept_triangles, piece_triangles)
        if part_number < length(formula.parts)
            remaining_tetrahedra, remaining_triangles = clip_by_formula(region, part, !sense, remaining_tetrahedra,
                                                                        remaining_triangles, to_physical, snap_m)
        end
    end
    return kept_tetrahedra, kept_triangles
end

# 꼭짓점의 자르기 값 v = ±ψ (남길 쪽이 v < 0).
# |ψ|가 반올림 수준 (칸 크기의 1e-10배 이하)이면 0으로 보고, 퇴화 조각을 막으려고 양쪽 모두에서 "밖"으로 둔다.
# 칸 면과 형상 면이 겹칠 때 좌표 반올림 때문에 경계가 사라지는 일을 막는다 (`atom_cube_status!`와 같은 규칙).
function clip_value(atom::ImplicitAtom, sense::Bool, point, to_physical, snap_m)
    value = atom_value(atom, to_physical(point))
    if abs(value) <= snap_m
        return snap_m
    end
    return sense ? value : -value
end

# 이웃한 사면체는 꼭짓점을 나눠 가진다. 최근에 구한 값 8개를 기억해 같은 점의 값을 다시 구하지 않는다.
struct RecentValues
    points::Vector{Point3}
    values::Vector{Float64}
end

const RECENT_COUNT = 8
RecentValues() = RecentValues(sizehint!(Point3[], RECENT_COUNT), sizehint!(Float64[], RECENT_COUNT))

# 평면과 원기둥은 값을 다시 구하는 편이 찾는 것보다 빠르다.
remembered_clip_value!(recent::RecentValues, atom::Union{PlaneAtom, CylinderSideAtom}, sense::Bool, point, to_physical, snap_m) =
    clip_value(atom, sense, point, to_physical, snap_m)

function remembered_clip_value!(recent::RecentValues, atom::ImplicitAtom, sense::Bool, point, to_physical, snap_m)
    for index in eachindex(recent.points)
        if recent.points[index] == point
            return recent.values[index]
        end
    end
    value = clip_value(atom, sense, point, to_physical, snap_m)::Float64
    if length(recent.points) == RECENT_COUNT
        popfirst!(recent.points)
        popfirst!(recent.values)
    end
    push!(recent.points, point)
    push!(recent.values, value)
    return value
end

"""
    clip_by_atom(atom, atom_id, sense, tetrahedra, triangles, to_physical, snap_m) -> (tetrahedra, triangles)

사면체와 경계 삼각형을 원자 하나로 자른다. 남는 쪽은 v = ±ψ < 0이다 (ψ는 꼭짓점 값의 1차 보간).

- 사면체: 음수 꼭짓점 4개면 그대로, 0개면 버림. 1개: 사면체 1개, 3개: 삼각기둥, 2개: 삼각기둥.
  잘린 면 (v = 0)은 새 경계 삼각형이 되고 법선은 ∇v 방향 (남는 쪽에서 밖)이다.
- 앞에서 생긴 경계 삼각형도 같은 v로 잘라 남는 쪽만 둔다.

모서리 교점은 x = xₐ + t (x_b − xₐ), t = vₐ / (vₐ − v_b)다.
"""
function clip_by_atom(atom::ImplicitAtom, atom_id::Int, sense::Bool, tetrahedra, triangles, to_physical, snap_m)
    kept_tetrahedra = Tetrahedron[]
    kept_triangles = ClipTriangle[]
    recent = RecentValues()
    for tetrahedron in tetrahedra
        values = map(point -> remembered_clip_value!(recent, atom, sense, point, to_physical, snap_m), tetrahedron)
        clip_tetrahedron!(kept_tetrahedra, kept_triangles, tetrahedron, values, atom_id)
    end
    clip_triangles_by_atom!(kept_triangles, atom, sense, triangles, to_physical, snap_m)
    return kept_tetrahedra, kept_triangles
end

# 꼭짓점 번호를 값이 음수인 것부터 늘어놓는다 (같은 쪽 안에서는 번호 순서). 배열을 만들지 않으려고 튜플을 쓴다.
function negative_first(values::NTuple{N, Float64}) where {N}
    negative_count = count(<(0), values)
    order = ntuple(Val(N)) do place
        remaining = place <= negative_count ? place : place - negative_count
        for vertex in 1:N
            if (values[vertex] < 0) == (place <= negative_count)
                remaining -= 1
                if remaining == 0
                    return vertex
                end
            end
        end
        return 0
    end
    return negative_count, order
end

function clip_tetrahedron!(kept_tetrahedra, kept_triangles, points::NTuple{4, Point3}, values::NTuple{4, Float64},
                           atom_id::Int)
    negative_count, order = negative_first(values)
    if negative_count == 0
        return nothing
    end
    if negative_count == 4
        push!(kept_tetrahedra, points)
        return nothing
    end
    gradient = linear_gradient(points, values)
    gradient_length = norm3(gradient)
    if gradient_length == 0
        # 부피가 0인 사면체 (앞선 자르기의 퇴화 조각): 적분에 기여하지 않으므로 버린다.
        return nothing
    end
    normal = scale3(gradient, 1 / gradient_length)
    if negative_count == 1
        a = order[1]
        crossings = map(b -> edge_crossing(points, values, a, b), (order[2], order[3], order[4]))
        push!(kept_tetrahedra, (points[a], crossings[1], crossings[2], crossings[3]))
        push!(kept_triangles, ClipTriangle(crossings, atom_id, normal))
    elseif negative_count == 3
        b = order[4]
        crossings = map(a -> edge_crossing(points, values, a, b), (order[1], order[2], order[3]))
        push_prism!(kept_tetrahedra, points[order[1]], points[order[2]], points[order[3]],
                    crossings[1], crossings[2], crossings[3])
        push!(kept_triangles, ClipTriangle(crossings, atom_id, normal))
    else
        a1, a2, b1, b2 = order
        p11 = edge_crossing(points, values, a1, b1)
        p12 = edge_crossing(points, values, a1, b2)
        p21 = edge_crossing(points, values, a2, b1)
        p22 = edge_crossing(points, values, a2, b2)
        # 삼각기둥: 아래 (a1, p11, p12), 위 (a2, p21, p22). 대응 a1↔a2, p11↔p21, p12↔p22.
        push_prism!(kept_tetrahedra, points[a1], p11, p12, points[a2], p21, p22)
        # 경계 사각형 p11 → p12 → p22 → p21
        push!(kept_triangles, ClipTriangle((p11, p12, p22), atom_id, normal))
        push!(kept_triangles, ClipTriangle((p11, p22, p21), atom_id, normal))
    end
    return nothing
end

# 경계 삼각형을 v < 0 쪽만 남긴다 (원자 번호와 법선은 그대로).
function clip_triangle!(kept_triangles, points::NTuple{3, Point3}, values::NTuple{3, Float64}, triangle::ClipTriangle)
    negative_count, order = negative_first(values)
    if negative_count == 0
        return nothing
    end
    if negative_count == 3
        push!(kept_triangles, triangle)
        return nothing
    end
    if negative_count == 1
        a = order[1]
        pb = edge_crossing(points, values, a, order[2])
        pc = edge_crossing(points, values, a, order[3])
        push!(kept_triangles, ClipTriangle((points[a], pb, pc), triangle.atom_id, triangle.normal))
    else
        a1, a2, b = order
        p1 = edge_crossing(points, values, a1, b)
        p2 = edge_crossing(points, values, a2, b)
        push!(kept_triangles, ClipTriangle((points[a1], points[a2], p2), triangle.atom_id, triangle.normal))
        push!(kept_triangles, ClipTriangle((points[a1], p2, p1), triangle.atom_id, triangle.normal))
    end
    return nothing
end

function edge_crossing(points, values, a::Integer, b::Integer)
    t = values[a] / (values[a] - values[b])
    return add3(points[a], scale3(sub3(points[b], points[a]), t))
end

# 사면체 위 1차 보간 v의 기울기 (기준 좌표 기준). 방향만 쓰므로 단위는 상관없다.
# 모서리 e₁, e₂, e₃와 값 차이 Δv_i에 대해 ∇v = (Δv₁ e₂×e₃ + Δv₂ e₃×e₁ + Δv₃ e₁×e₂) / det,
# det = e₁·(e₂×e₃). 부피가 0인 사면체는 (0, 0, 0)을 반환한다.
function linear_gradient(points::NTuple{4, Point3}, values::NTuple{4, Float64})
    edge1 = sub3(points[2], points[1])
    edge2 = sub3(points[3], points[1])
    edge3 = sub3(points[4], points[1])
    cross23 = cross3(edge2, edge3)
    cross31 = cross3(edge3, edge1)
    cross12 = cross3(edge1, edge2)
    determinant = dot3(edge1, cross23)
    if determinant == 0
        return (0.0, 0.0, 0.0)
    end
    gradient = add3(add3(scale3(cross23, values[2] - values[1]), scale3(cross31, values[3] - values[1])),
                    scale3(cross12, values[4] - values[1]))
    return scale3(gradient, 1 / determinant)
end

# 삼각기둥 (아래 A, B, C; 위 D, E, F; A↔D, B↔E, C↔F)을 사면체 3개로 나눈다.
function push_prism!(kept_tetrahedra, a, b, c, d, e, f)
    push!(kept_tetrahedra, (a, b, c, d))
    push!(kept_tetrahedra, (b, c, d, e))
    push!(kept_tetrahedra, (c, d, e, f))
    return nothing
end

function add_tetrahedron!(quadrature::ElementQuadrature, p1, p2, p3, p4, h::Float64)
    # 기준 좌표 부피 |det| / 6, 실제 부피는 h³을 곱한다.
    volume = abs(dot3(sub3(p2, p1), cross3(sub3(p3, p1), sub3(p4, p1)))) / 6 * h^3
    # 퇴화 조각 (부피가 칸 부피의 1e-14 미만)은 버린다.
    if volume <= 1e-14 * h^3
        return quadrature
    end
    vertices = (p1, p2, p3, p4)
    for heavy in 1:4
        point = (0.0, 0.0, 0.0)
        for vertex in 1:4
            coefficient = vertex == heavy ? TET_RULE_A : TET_RULE_B
            point = add3(point, scale3(vertices[vertex], coefficient))
        end
        push!(quadrature.volume_points, point)
        push!(quadrature.volume_weights, volume / 4)
    end
    return quadrature
end

# 경계 조건 영역 R의 경계가 크기 `size_m`인 조각 (중심 `center`, 꼭짓점 `corners`)을 나눌 수 있으면 참.
# |φ_R(중심)| > 크기이면 경계가 멀다. 가까우면 원자마다 조각 전체가 한쪽에 있는지 본다 (`whole_side`).
function partition_may_split(partitions, center, corners, size_m, snap_m)
    for partition in partitions
        if abs(signed_distance(partition.shape, center)) > size_m
            continue
        end
        atom_status = Symbol[whole_side(atom, center, corners, size_m, snap_m) for atom in partition.atoms]
        if formula_status(partition.formula, atom_status) == :mixed
            return true
        end
    end
    return false
end

# 조각 전체가 원자의 한쪽에 있는지. 평면은 꼭짓점만 보면 정확하다.
whole_side(atom::PlaneAtom, center, corners, size_m, snap_m) = atom_side(atom, corners, snap_m)

# 굽은 원자는 꼭짓점이 모두 밖이어도 가운데를 지날 수 있다. |∇ψ| ≤ 1이므로 중심 값이 조각 크기보다 클 때만 한쪽으로 본다.
function whole_side(atom::ImplicitAtom, center, corners, size_m, snap_m)
    value = atom_value(atom, center)
    if abs(value) <= size_m
        return :mixed
    end
    return value < 0 ? :inside : :outside
end

"""
    side_of_points(region, points, snap_m) -> Symbol

꼭짓점 `points` (실제 좌표)로 된 조각이 영역 안 (`:inside`), 밖 (`:outside`), 걸침 (`:mixed`) 가운데 무엇인지.
자르기는 꼭짓점 값만 보므로, 원자마다 꼭짓점이 모두 한쪽이면 그 원자로 자른 결과는 조각 전체이거나 없다.
값이 반올림 수준 (`snap_m` 이하)인 꼭짓점이 있으면 걸침으로 본다.
"""
function side_of_points(region::ImplicitRegion, points, snap_m)
    atom_status = Symbol[atom_side(atom, points, snap_m) for atom in region.atoms]
    return formula_status(region.formula, atom_status)::Symbol
end

function atom_side(atom::ImplicitAtom, points, snap_m)
    values = map(point -> atom_value(atom, point), points)
    if all(<(-snap_m), values)
        return :inside
    end
    return all(>(snap_m), values) ? :outside : :mixed
end

"""
    add_partitioned_triangle!(quadrature, partitions, points, normal, corner, h, snap_m)

경계 삼각형을 경계 조건 영역 (`partitions`)의 안과 밖으로 잘라 적분점을 더한다.
영역 경계가 칸 면 가운데를 지나도 영역 넓이가 정확해진다 (적분점 하나하나로 고르면 O(h) 오차).
"""
function add_partitioned_triangle!(quadrature::ElementQuadrature, partitions, points, normal, corner, h, snap_m)
    if isempty(partitions)
        return add_triangle!(quadrature, points[1], points[2], points[3], normal, h)
    end
    pieces = [ClipTriangle(points, 0, normal)]
    to_physical = xi -> add3(corner, scale3(xi, h))
    for partition in partitions
        new_pieces = ClipTriangle[]
        for piece in pieces
            centroid = scale3(add3(add3(piece.points[1], piece.points[2]), piece.points[3]), 1 / 3)
            size_m = h * max(norm3(sub3(piece.points[2], piece.points[1])), norm3(sub3(piece.points[3], piece.points[1])))
            if abs(signed_distance(partition.shape, to_physical(centroid))) > size_m
                push!(new_pieces, piece)
                continue
            end
            if all(point -> abs(signed_distance(partition.shape, to_physical(point))) <= 10 * snap_m, piece.points)
                # 꼭짓점이 모두 영역 경계에 있다: 1차 보간으로는 나눌 수 없으므로 통째로 둔다 (점마다 안·밖을 정한다).
                push!(new_pieces, piece)
                continue
            end
            if side_of_points(partition, map(to_physical, piece.points), snap_m) != :mixed
                push!(new_pieces, piece)
                continue
            end
            append!(new_pieces, clip_triangles_by_formula(partition, partition.formula, true, [piece], to_physical, snap_m))
            append!(new_pieces, clip_triangles_by_formula(partition, partition.formula, false, [piece], to_physical, snap_m))
        end
        pieces = new_pieces
    end
    for piece in pieces
        add_triangle!(quadrature, piece.points[1], piece.points[2], piece.points[3], piece.normal, h)
    end
    return quadrature
end

# 삼각형만 논리식으로 자른다 (`clip_by_formula`와 같은 규칙, 사면체 없음).
function clip_triangles_by_formula(region, formula::FormulaAtom, sense::Bool, triangles, to_physical, snap_m)
    return clip_triangles_by_atom!(ClipTriangle[], region.atoms[formula.id], sense, triangles, to_physical, snap_m)
end

# 삼각형을 원자 하나로 자른다. 원자의 타입이 여기서 정해지므로 반복문이 빠르다.
function clip_triangles_by_atom!(kept_triangles, atom::ImplicitAtom, sense::Bool, triangles, to_physical, snap_m)
    for triangle in triangles
        values = map(point -> clip_value(atom, sense, point, to_physical, snap_m), triangle.points)
        clip_triangle!(kept_triangles, triangle.points, values, triangle)
    end
    return kept_triangles
end

function clip_triangles_by_formula(region, formula::FormulaConstant, sense::Bool, triangles, to_physical, snap_m)
    return formula.value == sense ? triangles : ClipTriangle[]
end

function clip_triangles_by_formula(region, formula::FormulaSplit, sense::Bool, triangles, to_physical, snap_m)
    inside = clip_triangles_by_formula(region, FormulaAtom(formula.id), true, triangles, to_physical, snap_m)
    outside = clip_triangles_by_formula(region, FormulaAtom(formula.id), false, triangles, to_physical, snap_m)
    return vcat(clip_triangles_by_formula(region, formula.inside_part, sense, inside, to_physical, snap_m),
                clip_triangles_by_formula(region, formula.outside_part, sense, outside, to_physical, snap_m))
end

function clip_triangles_by_formula(region, formula::FormulaNot, sense::Bool, triangles, to_physical, snap_m)
    return clip_triangles_by_formula(region, formula.part, !sense, triangles, to_physical, snap_m)
end

function clip_triangles_by_formula(region, formula::Union{FormulaAnd, FormulaOr}, sense::Bool, triangles,
                                   to_physical, snap_m)
    conjunction = (formula isa FormulaAnd) == sense
    if conjunction
        for part in formula.parts
            if isempty(triangles)
                break
            end
            triangles = clip_triangles_by_formula(region, part, sense, triangles, to_physical, snap_m)
        end
        return triangles
    end
    kept = ClipTriangle[]
    remaining = triangles
    for (part_number, part) in enumerate(formula.parts)
        if isempty(remaining)
            break
        end
        append!(kept, clip_triangles_by_formula(region, part, sense, remaining, to_physical, snap_m))
        if part_number < length(formula.parts)
            remaining = clip_triangles_by_formula(region, part, !sense, remaining, to_physical, snap_m)
        end
    end
    return kept
end

function add_triangle!(quadrature::ElementQuadrature, p1, p2, p3, normal, h::Float64)
    # 기준 좌표 넓이 |(p2 − p1) × (p3 − p1)| / 2, 실제 넓이는 h²을 곱한다.
    area = norm3(cross3(sub3(p2, p1), sub3(p3, p1))) / 2 * h^2
    if area <= 1e-14 * h^2 || norm3(normal) == 0
        return quadrature
    end
    vertices = (p1, p2, p3)
    for (a, b, weight_fraction) in TRIANGLE_RULE
        for heavy in 1:3
            point = (0.0, 0.0, 0.0)
            for vertex in 1:3
                coefficient = vertex == heavy ? a : b
                point = add3(point, scale3(vertices[vertex], coefficient))
            end
            push!(quadrature.surface_points, point)
            push!(quadrature.surface_weights, area * weight_fraction)
            push!(quadrature.surface_normals, normal)
        end
    end
    return quadrature
end
