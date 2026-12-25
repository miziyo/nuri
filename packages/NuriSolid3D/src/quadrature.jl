# 요소 부피 적분점이다. 안 요소는 3×3×3 가우스, 경계 (잘린) 요소는 형상 경계로 정확히 잘라 적분한다.
# 형상 밖 부분은 작은 가중치 α를 곱해 남긴다 (유한 셀 방법의 가상 영역). 작은 조각 요소의 강성이 0에 가까워지는 것을 막는다.

# 형상 밖 부분의 가중치 α. 응력/영률 비가 α보다 훨씬 크면, 형상이 아주 조금 걸친 요소의 형상 밖 절점이 크게 움직인다.
# 그러면 큰 변형 접선 강성이 양의 정부호를 잃는다. 10⁻⁶에서는 100 MPa 강철 관에서 그랬고, 10⁻⁴에서는 1 GPa까지 괜찮았다.
const DEFAULT_FICTITIOUS_WEIGHT = 1e-4

# 잘린 요소를 나누는 깊이. 가장 작은 부분 칸은 h/4다. 평면 경계는 깊이와 무관하게 정확히 잘린다.
const DEFAULT_SUBDIVISION_DEPTH = 2

"""
    ElementQuadrature

요소 하나의 적분점 목록.

- `reference_points`: 기준 좌표 (ξ, η, ζ) ∈ [−1, 1]³.
- `weights_m3`: 물리 부피 가중치 (m³). 형상 밖 점은 이미 α를 곱했다.
- `is_physical`: 형상 안 점이면 참 (응력·변형률 지표는 이 점만 본다).
- `shape_values`, `shape_gradients`: 점마다 N (27)과 ∇N (27×3, 1/m).
"""
struct ElementQuadrature
    reference_points::Vector{NTuple{3, Float64}}
    weights_m3::Vector{Float64}
    is_physical::Vector{Bool}
    shape_values::Vector{Vector{Float64}}
    shape_gradients::Vector{Matrix{Float64}}
end

# 경계 요소를 잘게 나눈 임시 적분점 (기준 좌표와 α를 곱한 가중치).
struct FinePoints
    reference_points::Vector{NTuple{3, Float64}}
    weights_m3::Vector{Float64}
end

function add_point!(rule::FinePoints, reference, weight_m3, is_physical, element_size_m)
    push!(rule.reference_points, (Float64(reference[1]), Float64(reference[2]), Float64(reference[3])))
    push!(rule.weights_m3, weight_m3)
    return rule
end

function ElementQuadrature()
    return ElementQuadrature(NTuple{3, Float64}[], Float64[], Bool[], Vector{Float64}[], Matrix{Float64}[])
end

function add_point!(rule::ElementQuadrature, reference, weight_m3, is_physical, element_size_m)
    values, gradients = q2_shape(reference[1], reference[2], reference[3], element_size_m)
    push!(rule.reference_points, (Float64(reference[1]), Float64(reference[2]), Float64(reference[3])))
    push!(rule.weights_m3, weight_m3)
    push!(rule.is_physical, is_physical)
    push!(rule.shape_values, values)
    push!(rule.shape_gradients, gradients)
    return rule
end

# 요소 전체에 3×3×3 가우스 점을 놓고 가중치 w_i w_j w_k (h/2)³에 `factor`를 곱한다.
# `rule`은 ElementQuadrature 또는 잘게 나눈 임시 목록 (FinePoints)이다.
function add_gauss_box!(rule, mesh, element, factor=1.0)
    points, weights = gauss_legendre(3)
    h = element_size(mesh, element)
    for k in 1:3, j in 1:3, i in 1:3
        weight = weights[i] * weights[j] * weights[k] * (h / 2)^3 * factor
        add_point!(rule, (points[i], points[j], points[k]), weight, true, h)
    end
    return rule
end

# 형상을 원자와 논리식으로 나눈 것 (자르기 입력). 표본 거리는 상자 밖을 빨리 판단하게 바꾼다.
shape_region(mesh::SolidMesh) = ImplicitRegion(NuriGrid3D.accelerate_shape(mesh.shape))

# 요소 안 형상 부피 Ω ∩ K의 적분점. 형상 경계는 평면 조각으로 자른다 (`NuriGrid3D.element_quadrature`, 열전도와 같은 자르기).
# 점은 칸 기준 좌표 [0, 1]³로 나온다. 축에 나란한 평면만 지나는 부분 칸은 나누지 않고 가우스 점으로 정확히 적분한다.
function cut_element_volume(mesh, region::ImplicitRegion, element, subdivision_depth)
    corner = reference_to_physical(mesh, element, (-1.0, -1.0, -1.0))
    return NuriGrid3D.element_quadrature(region, corner, element_size(mesh, element); subdivisions=subdivision_depth, with_surface=false, box_gauss=3)
end

# 자른 부피의 적분점을 요소 기준 좌표 [−1, 1]³로 바꾸고, 가중치에 `factor`를 곱해 더한다.
function add_cut_volume!(rule, cut, factor, element_size_m)
    for (point, weight_m3) in zip(cut.volume_points, cut.volume_weights)
        reference = (2 * point[1] - 1, 2 * point[2] - 1, 2 * point[3] - 1)
        add_point!(rule, reference, weight_m3 * factor, true, element_size_m)
    end
    return rule
end

# 두 깊이의 부피 차이가 이 비율보다 크면 오차가 아직 부분 칸 크기의 제곱을 따르지 않는다고 본다
# (얇은 조각, 매끄럽지 않은 거리 함수). 그때는 한 단계씩, 많아야 MAX_EXTRA_DEPTH단계 더 나눈다.
const EXTRAPOLATION_VOLUME_CHANGE = 0.01
const MAX_EXTRA_DEPTH = 2

# 곡면을 평면 조각으로 바꾼 오차는 부분 칸 크기의 제곱에 비례한다. 두 깊이 d와 d − 1의 적분을 (4 I_d − I_{d−1}) / 3으로 섞어 없앤다.
# 끝까지 두 부피가 많이 다르면 가장 깊은 적분만 쓴다. 섞으면 부피가 음수가 될 수 있기 때문이다.
# 축에 나란한 평면만 지나는 요소는 남는 부분이 상자다. 방향마다 가우스 점 3개로 정확하므로 나누지 않는다.
function add_shape_part!(rule, mesh, region::ImplicitRegion, element, subdivision_depth, factor)
    h = element_size(mesh, element)
    corner = reference_to_physical(mesh, element, (-1.0, -1.0, -1.0))
    box = NuriGrid3D.box_quadrature(region, corner, h; box_gauss=3, with_surface=false)
    if box !== nothing
        return add_cut_volume!(rule, box, factor, h)
    end
    coarse = cut_element_volume(mesh, region, element, max(subdivision_depth - 1, 0))
    for depth in subdivision_depth:(subdivision_depth + MAX_EXTRA_DEPTH)
        fine = cut_element_volume(mesh, region, element, depth)
        fine_volume_m3 = NuriGrid3D.volume_measure(fine)
        if abs(fine_volume_m3 - NuriGrid3D.volume_measure(coarse)) <= EXTRAPOLATION_VOLUME_CHANGE * fine_volume_m3
            add_cut_volume!(rule, fine, 4 / 3 * factor, h)
            return add_cut_volume!(rule, coarse, -1 / 3 * factor, h)
        end
        coarse = fine
    end
    return add_cut_volume!(rule, coarse, factor, h)
end

# 1차원 라그랑주 기저 ℓ_m(ξ) = Π_{n≠m} (ξ − ξ_n)/(ξ_m − ξ_n) 값 (절점 `nodes`).
function lagrange_basis_values(nodes::NTuple{M, Float64}, xi::Float64) where {M}
    return ntuple(Val(M)) do m
        value = 1.0
        for n in 1:M
            if n != m
                value *= (xi - nodes[n]) / (nodes[m] - nodes[n])
            end
        end
        value
    end
end

# 5점 가우스–르장드르 절점 (1차원, [−1, 1]).
const FITTING_NODES = (-sqrt(5 + 2 * sqrt(10 / 7)) / 3, -sqrt(5 - 2 * sqrt(10 / 7)) / 3, 0.0,
                       sqrt(5 - 2 * sqrt(10 / 7)) / 3, sqrt(5 + 2 * sqrt(10 / 7)) / 3)

"""
    FittingPoints(element_size_m)

맞춤 규칙의 125점과 그 점의 N, ∇N. 크기가 같은 요소는 이 표를 함께 쓴다. 요소마다 따로 두면 약 120 KB씩 든다.
"""
struct FittingPoints
    reference_points::Vector{NTuple{3, Float64}}
    shape_values::Vector{Vector{Float64}}
    shape_gradients::Vector{Matrix{Float64}}
end

function FittingPoints(element_size_m::Real)
    points = [(x, y, z) for z in FITTING_NODES for y in FITTING_NODES for x in FITTING_NODES]
    shapes = [q2_shape(point[1], point[2], point[3], element_size_m) for point in points]
    return FittingPoints(points, map(first, shapes), map(last, shapes))
end

"""
    fitted_quadrature(mesh, element, fine, fitting) -> ElementQuadrature

잘게 나눈 적분점 (수백~수천 개)을 5×5×5 가우스 위치의 125점으로 줄인다 (모멘트 맞춤).
위치 x_q의 가중치는 그 점의 3차원 라그랑주 기저 L_q = ℓ_i(ξ) ℓ_j(η) ℓ_k(ζ)의 잘게 나눈 적분이다:

    w_q = Σ_f w_f L_q(ξ_f).

L_q는 성분마다 4차까지의 다항식을 정확히 보간하므로, 성분마다 4차 이하의 피적분 함수
(Q2 선형 강성 ∂N_a/∂xᵢ ∂N_b/∂xⱼ가 그렇다)는 잘게 나눈 적분과 같은 값을 얻는다. 가중치는 음수일 수 있다.
"""
function fitted_quadrature(mesh::SolidMesh, element::Integer, fine::FinePoints, fitting::FittingPoints)
    node_count_1d = length(FITTING_NODES)
    fitted_weights = zeros(node_count_1d, node_count_1d, node_count_1d)
    for (reference, weight) in zip(fine.reference_points, fine.weights_m3)
        basis_x = lagrange_basis_values(FITTING_NODES, reference[1])
        basis_y = lagrange_basis_values(FITTING_NODES, reference[2])
        basis_z = lagrange_basis_values(FITTING_NODES, reference[3])
        for k in 1:node_count_1d
            for j in 1:node_count_1d
                for i in 1:node_count_1d
                    fitted_weights[i, j, k] += weight * basis_x[i] * basis_y[j] * basis_z[k]
                end
            end
        end
    end
    is_physical = [signed_distance(mesh.shape, reference_to_physical(mesh, element, reference)) <= 0
                   for reference in fitting.reference_points]
    return ElementQuadrature(fitting.reference_points, vec(fitted_weights), is_physical, fitting.shape_values, fitting.shape_gradients)
end

"""
    element_quadrature(mesh, element; subdivision_depth=DEFAULT_SUBDIVISION_DEPTH, fictitious_weight=DEFAULT_FICTITIOUS_WEIGHT) -> ElementQuadrature

안 요소: 3×3×3 가우스 (Q2 강성의 피적분 함수를 정확히 적분). 경계 요소 K: 형상 안 부분은 부분 칸을 `subdivision_depth`
단계까지 나누고 (가장 작은 부분 칸 변 = h / 2^depth) 형상 경계로 잘라 적분한다. 형상 밖에는 α = `fictitious_weight`를 곱한다:

    ∫_{Ω ∩ K} f dV + α ∫_{K \\ Ω} f dV = (1 − α) ∫_{Ω ∩ K} f dV + α ∫_K f dV.

둘째 적분은 3×3×3 가우스로 정확하므로 형상 밖을 따로 자르지 않는다.
이 점들은 `fitted_quadrature`로 125점으로 줄인다. `is_physical`은 줄인 점이 형상 안인지 나타낸다.
`region`은 `shape_region(mesh)`, `fitting`은 요소 크기의 `FittingPoints`다. 여러 요소를 적분할 때 한 번만 만들어 넘긴다.
"""
function element_quadrature(mesh::SolidMesh, element::Integer; subdivision_depth::Integer=DEFAULT_SUBDIVISION_DEPTH,
                            fictitious_weight::Real=DEFAULT_FICTITIOUS_WEIGHT, region::ImplicitRegion=shape_region(mesh),
                            fitting::FittingPoints=FittingPoints(element_size(mesh, element)))
    if mesh.state[element] == :inside
        return add_gauss_box!(ElementQuadrature(), mesh, element)
    end
    fine = FinePoints(NTuple{3, Float64}[], Float64[])
    add_shape_part!(fine, mesh, region, element, subdivision_depth, 1.0 - fictitious_weight)
    add_gauss_box!(fine, mesh, element, Float64(fictitious_weight))
    return fitted_quadrature(mesh, element, fine, fitting)
end

"""
    physical_quadrature(mesh, element; subdivision_depth=DEFAULT_SUBDIVISION_DEPTH) -> ElementQuadrature

형상 안 부분만 적분하는 규칙 (목표값, 특징 영향 같은 부분 영역 적분용). 경계 요소는 잘게 나눈 점을 그대로 쓴다
(모멘트 맞춤을 하지 않으므로 점마다 가중치가 그 점 둘레 부피다). 형상 밖에는 점이 없다:

    ∫_{Ω ∩ K} f dV ≈ Σ_q w_q f(x_q).

맞춘 규칙 (`element_quadrature`)의 가중치는 요소 전체에 맞춘 값이라 점을 골라 버리면 부분 영역 적분이 틀린다.
"""
function physical_quadrature(mesh::SolidMesh, element::Integer; subdivision_depth::Integer=DEFAULT_SUBDIVISION_DEPTH,
                             region::ImplicitRegion=shape_region(mesh))
    rule = ElementQuadrature()
    if mesh.state[element] == :inside
        return add_gauss_box!(rule, mesh, element)
    end
    return add_cut_volume!(rule, cut_element_volume(mesh, region, element, subdivision_depth), 1.0, element_size(mesh, element))
end

"""
    mesh_quadrature(mesh; subdivision_depth=DEFAULT_SUBDIVISION_DEPTH, fictitious_weight=DEFAULT_FICTITIOUS_WEIGHT,
                    previous=nothing, has_plasticity=false) -> Vector{ElementQuadrature}

`mesh.active_elements` 순서의 적분점. 크기가 같은 안 요소와 똑같이 잘린 요소 (`equally_cut_elements`)는 규칙 하나를 함께 쓴다.
`previous`는 요소를 나누기 전의 (격자, 적분점)이다. 형상이 같고 나누지 않은 잘린 요소는 그 규칙을 다시 쓴다.
깊이와 가중치는 `previous`를 만들 때와 같아야 한다.
`has_plasticity`면 잘린 요소에 양수 가중치만 쓴다 (`positive_quadrature`).
"""
function mesh_quadrature(mesh::SolidMesh; subdivision_depth::Integer=DEFAULT_SUBDIVISION_DEPTH,
                         fictitious_weight::Real=DEFAULT_FICTITIOUS_WEIGHT,
                         previous::Union{Nothing, Tuple{SolidMesh, Vector{ElementQuadrature}}}=nothing, has_plasticity::Bool=false)
    region = shape_region(mesh)
    rules = Vector{ElementQuadrature}(undef, length(mesh.active_elements))
    kept_rules = previous === nothing ? Dict{OctreeKey, ElementQuadrature}() : reusable_rules(mesh, previous...)
    shared_inside = Dict{Int, ElementQuadrature}()
    fitting = Dict{Int, FittingPoints}()
    missing_elements = Int[]
    for (position, element) in enumerate(mesh.active_elements)
        key = mesh.elements[element]
        if mesh.state[element] == :inside
            rules[position] = get!(() -> element_quadrature(mesh, element; region=region), shared_inside, key.level)
        elseif haskey(kept_rules, key)
            rules[position] = kept_rules[key]
        else
            get!(() -> FittingPoints(element_size(mesh, element)), fitting, key.level)
            push!(missing_elements, element)
        end
    end
    position_of = Dict(element => position for (position, element) in enumerate(mesh.active_elements))
    Threads.@threads :greedy for group in equally_cut_elements(mesh, region, missing_elements)
        element = group[1]
        rule = if has_plasticity
            positive_quadrature(mesh, element, region; subdivision_depth=subdivision_depth, fictitious_weight=fictitious_weight)
        else
            element_quadrature(mesh, element; subdivision_depth=subdivision_depth, fictitious_weight=fictitious_weight,
                               region=region, fitting=fitting[mesh.elements[element].level])
        end
        for member in group
            rules[position_of[member]] = rule
        end
    end
    return rules
end

# 이전 격자의 잘린 요소마다 적분점. 격자의 원점, 크기, 형상이 다르면 다시 쓸 수 없다.
function reusable_rules(mesh::SolidMesh, old_mesh::SolidMesh, old_rules::Vector{ElementQuadrature})
    kept = Dict{OctreeKey, ElementQuadrature}()
    if old_mesh.shape !== mesh.shape || old_mesh.origin != mesh.origin || old_mesh.element_size_m != mesh.element_size_m
        return kept
    end
    for (position, element) in enumerate(old_mesh.active_elements)
        if old_mesh.state[element] == :cut
            kept[old_mesh.elements[element]] = old_rules[position]
        end
    end
    return kept
end
