# 요소 부피 적분점이다. 안 요소는 3×3×3 가우스, 경계 (잘린) 요소는 부분 칸을 재귀로 나눠 적분한다.
# 형상 밖 부분은 작은 가중치 α를 곱해 남긴다 (유한 셀 방법의 가상 영역). 작은 조각 요소의 강성이 0에 가까워지는 것을 막는다.

# 형상 밖 부분의 가중치 α. 응력/영률 비가 α보다 훨씬 크면, 형상이 아주 조금 걸친 요소의 형상 밖 절점이 크게 움직인다.
# 그러면 큰 변형 접선 강성이 양의 정부호를 잃는다. 10⁻⁶에서는 100 MPa 강철 관에서 그랬고, 10⁻⁴에서는 1 GPa까지 괜찮았다.
const DEFAULT_FICTITIOUS_WEIGHT = 1e-4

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

# 기준 좌표 상자 [lower, lower + span]³에 order³ 가우스 점을 놓는다.
# 가중치 = w_i w_j w_k (span/2)³ (h/2)³. `fixed_physical`이 `nothing`이면 점마다 안·밖을 판정한다.
# `rule`은 ElementQuadrature 또는 잘게 나눈 임시 목록 (FinePoints)이다.
function add_gauss_box!(rule, mesh, element, lower, span, order, fixed_physical, fictitious_weight)
    points, weights = gauss_legendre(order)
    h = mesh.element_size_m
    jacobian_m3 = (span / 2)^3 * (h / 2)^3
    for k in 1:order
        for j in 1:order
            for i in 1:order
                reference = (lower[1] + span * (points[i] + 1) / 2,
                             lower[2] + span * (points[j] + 1) / 2,
                             lower[3] + span * (points[k] + 1) / 2)
                weight = weights[i] * weights[j] * weights[k] * jacobian_m3
                if fixed_physical === nothing
                    physical_point = reference_to_physical(mesh, element, reference)
                    inside = signed_distance(mesh.shape, physical_point) <= 0
                else
                    inside = fixed_physical
                end
                factor = inside ? 1.0 : fictitious_weight
                add_point!(rule, reference, weight * factor, inside, h)
            end
        end
    end
    return rule
end

# 기준 좌표 상자 [lower, upper] (축마다 다른 폭)에 2×2×2 가우스 점을 놓고 가중치에 `factor`를 곱한다.
function add_gauss_slab!(rule, mesh, lower, upper, factor, is_physical)
    points, weights = gauss_legendre(2)
    jacobian_m3 = 1.0
    for axis in 1:3
        jacobian_m3 *= (upper[axis] - lower[axis]) / 2 * mesh.element_size_m / 2
    end
    if jacobian_m3 <= 0
        return rule
    end
    for k in 1:2
        for j in 1:2
            for i in 1:2
                reference = (lower[1] + (upper[1] - lower[1]) * (points[i] + 1) / 2,
                             lower[2] + (upper[2] - lower[2]) * (points[j] + 1) / 2,
                             lower[3] + (upper[3] - lower[3]) * (points[k] + 1) / 2)
                weight = weights[i] * weights[j] * weights[k] * jacobian_m3 * factor
                add_point!(rule, reference, weight, is_physical, mesh.element_size_m)
            end
        end
    end
    return rule
end

# 가장 깊은 경계 부분 칸: 경계를 평면 φ(x) ≈ φ_c + ∇φ·(x − x_c)로 보고, 법선 n = ∇φ/|∇φ|의
# 가장 큰 성분 축 a를 따라 부분 칸을 안 조각과 밖 조각 두 상자로 자른다.
# 안 조각의 두께 (축 a 방향) t = clamp(s/2 − φ_c/|n_a|, 0, s), s는 부분 칸 변 길이다.
# 안 조각에는 2×2×2 가우스, 밖 조각에는 α를 곱한 2×2×2 가우스를 놓는다.
# 축에 나란한 평면 경계에서는 부피와 모든 모멘트가 정확하고, 곡면에서도 2차 모멘트 (굽힘 강성)가 거의 맞는다.
function add_boundary_leaf!(rule, mesh, element, lower, span, fictitious_weight)
    center_reference = (lower[1] + span / 2, lower[2] + span / 2, lower[3] + span / 2)
    center = reference_to_physical(mesh, element, center_reference)
    side_m = span * mesh.element_size_m / 2
    distance = signed_distance(mesh.shape, center)
    # 중심 차분으로 거리 기울기 ∇φ를 구한다.
    step_m = side_m / 4
    gradient = zeros(3)
    for axis in 1:3
        offset = (axis == 1 ? step_m : 0.0, axis == 2 ? step_m : 0.0, axis == 3 ? step_m : 0.0)
        plus = signed_distance(mesh.shape, (center[1] + offset[1], center[2] + offset[2], center[3] + offset[3]))
        minus = signed_distance(mesh.shape, (center[1] - offset[1], center[2] - offset[2], center[3] - offset[3]))
        gradient[axis] = (plus - minus) / (2 * step_m)
    end
    gradient_norm = sqrt(gradient[1]^2 + gradient[2]^2 + gradient[3]^2)
    upper = (lower[1] + span, lower[2] + span, lower[3] + span)
    if gradient_norm == 0
        inside = distance <= 0
        return add_gauss_slab!(rule, mesh, lower, upper, inside ? 1.0 : fictitious_weight, inside)
    end
    cut_axis = argmax(abs.(gradient))
    normal_component = abs(gradient[cut_axis]) / gradient_norm
    inside_thickness_m = clamp(side_m / 2 - distance / normal_component, 0.0, side_m)
    inside_span = span * inside_thickness_m / side_m
    inside_lower = collect(lower)
    inside_upper = collect(upper)
    outside_lower = collect(lower)
    outside_upper = collect(upper)
    if gradient[cut_axis] > 0
        # φ가 축 + 방향으로 커지므로 형상은 − 쪽 (아래)에 있다.
        inside_upper[cut_axis] = lower[cut_axis] + inside_span
        outside_lower[cut_axis] = lower[cut_axis] + inside_span
    else
        inside_lower[cut_axis] = upper[cut_axis] - inside_span
        outside_upper[cut_axis] = upper[cut_axis] - inside_span
    end
    add_gauss_slab!(rule, mesh, inside_lower, inside_upper, 1.0, true)
    add_gauss_slab!(rule, mesh, outside_lower, outside_upper, fictitious_weight, false)
    return rule
end

# 부분 칸을 형상 거리로 분류한다: 확실히 안 → 3×3×3 가우스, 확실히 밖 → α × 2×2×2,
# 경계이고 가장 깊은 단계 → 안·밖 두 조각으로 잘라 적분 (`add_boundary_leaf!`), 그 밖 → 8개로 나눈다.
function add_subcell!(rule, mesh, element, lower, span, depth, max_depth, fictitious_weight)
    center_reference = (lower[1] + span / 2, lower[2] + span / 2, lower[3] + span / 2)
    center = reference_to_physical(mesh, element, center_reference)
    half_diagonal_m = sqrt(3.0) / 2 * span * mesh.element_size_m / 2
    distance = signed_distance(mesh.shape, center)
    if distance < -half_diagonal_m
        return add_gauss_box!(rule, mesh, element, lower, span, 3, true, fictitious_weight)
    end
    if distance > half_diagonal_m
        return add_gauss_box!(rule, mesh, element, lower, span, 2, false, fictitious_weight)
    end
    if depth == max_depth
        return add_boundary_leaf!(rule, mesh, element, lower, span, fictitious_weight)
    end
    half_span = span / 2
    for dz in 0:1
        for dy in 0:1
            for dx in 0:1
                child_lower = (lower[1] + dx * half_span, lower[2] + dy * half_span, lower[3] + dz * half_span)
                add_subcell!(rule, mesh, element, child_lower, half_span, depth + 1, max_depth, fictitious_weight)
            end
        end
    end
    return rule
end

# 1차원 라그랑주 기저 ℓ_m(ξ) = Π_{n≠m} (ξ − ξ_n)/(ξ_m − ξ_n) 값 (절점 `nodes`).
function lagrange_basis_values(nodes, xi)
    values = ones(length(nodes))
    for m in eachindex(nodes)
        for n in eachindex(nodes)
            if n != m
                values[m] *= (xi - nodes[n]) / (nodes[m] - nodes[n])
            end
        end
    end
    return values
end

# 5점 가우스–르장드르 절점 (1차원, [−1, 1]).
const FITTING_NODES = (-sqrt(5 + 2 * sqrt(10 / 7)) / 3, -sqrt(5 - 2 * sqrt(10 / 7)) / 3, 0.0,
                       sqrt(5 - 2 * sqrt(10 / 7)) / 3, sqrt(5 + 2 * sqrt(10 / 7)) / 3)

"""
    fitted_quadrature(mesh, element, fine) -> ElementQuadrature

잘게 나눈 적분점 (수백~수천 개)을 5×5×5 가우스 위치의 125점으로 줄인다 (모멘트 맞춤).
위치 x_q의 가중치는 그 점의 3차원 라그랑주 기저 L_q = ℓ_i(ξ) ℓ_j(η) ℓ_k(ζ)의 잘게 나눈 적분이다:

    w_q = Σ_f w_f L_q(ξ_f).

L_q는 성분마다 4차까지의 다항식을 정확히 보간하므로, 성분마다 4차 이하의 피적분 함수
(Q2 선형 강성 ∂N_a/∂xᵢ ∂N_b/∂xⱼ가 그렇다)는 잘게 나눈 적분과 같은 값을 얻는다. 가중치는 음수일 수 있다.
"""
function fitted_quadrature(mesh::SolidMesh, element::Integer, fine::FinePoints)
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
    rule = ElementQuadrature()
    for k in 1:node_count_1d
        for j in 1:node_count_1d
            for i in 1:node_count_1d
                reference = (FITTING_NODES[i], FITTING_NODES[j], FITTING_NODES[k])
                inside = signed_distance(mesh.shape, reference_to_physical(mesh, element, reference)) <= 0
                add_point!(rule, reference, fitted_weights[i, j, k], inside, mesh.element_size_m)
            end
        end
    end
    return rule
end

"""
    element_quadrature(mesh, element; subdivision_depth=3, fictitious_weight=DEFAULT_FICTITIOUS_WEIGHT) -> ElementQuadrature

안 요소: 3×3×3 가우스 (Q2 강성의 피적분 함수를 정확히 적분). 경계 요소: 부분 칸을 `subdivision_depth`
단계까지 재귀로 나눈다 (가장 작은 부분 칸 변 = h / 2^depth). 형상 밖 점의 가중치에는 α = `fictitious_weight`를 곱한다:

    ∫_Ω f dV ≈ Σ_q w_q f(x_q) [x_q ∈ Ω] + α Σ_q w_q f(x_q) [x_q ∉ Ω].

잘게 나눈 점은 `fitted_quadrature`로 125점으로 줄인다. `is_physical`은 줄인 점이 형상 안인지 나타낸다.
"""
function element_quadrature(mesh::SolidMesh, element::Integer; subdivision_depth::Integer=3,
                            fictitious_weight::Real=DEFAULT_FICTITIOUS_WEIGHT)
    rule = ElementQuadrature()
    if mesh.state[element] == :inside
        return add_gauss_box!(rule, mesh, element, (-1.0, -1.0, -1.0), 2.0, 3, true, fictitious_weight)
    end
    fine = FinePoints(NTuple{3, Float64}[], Float64[])
    add_subcell!(fine, mesh, element, (-1.0, -1.0, -1.0), 2.0, 0, subdivision_depth, Float64(fictitious_weight))
    return fitted_quadrature(mesh, element, fine)
end

"""
    physical_quadrature(mesh, element; subdivision_depth=3) -> ElementQuadrature

형상 안 부분만 적분하는 규칙 (목표값, 특징 영향 같은 부분 영역 적분용). 경계 요소는 잘게 나눈 점을 그대로 쓴다
(모멘트 맞춤을 하지 않으므로 점마다 가중치가 그 점 둘레 부피다). 형상 밖 점은 가중치 0, `is_physical = false`다:

    ∫_{Ω ∩ K} f dV ≈ Σ_q w_q f(x_q) [x_q ∈ Ω].

맞춘 규칙 (`element_quadrature`)의 가중치는 요소 전체에 맞춘 값이라 점을 골라 버리면 부분 영역 적분이 틀린다.
"""
function physical_quadrature(mesh::SolidMesh, element::Integer; subdivision_depth::Integer=3)
    rule = ElementQuadrature()
    if mesh.state[element] == :inside
        return add_gauss_box!(rule, mesh, element, (-1.0, -1.0, -1.0), 2.0, 3, true, 0.0)
    end
    return add_subcell!(rule, mesh, element, (-1.0, -1.0, -1.0), 2.0, 0, subdivision_depth, 0.0)
end

"""
    mesh_quadrature(mesh; subdivision_depth=3, fictitious_weight=DEFAULT_FICTITIOUS_WEIGHT) -> Vector{ElementQuadrature}

`mesh.active_elements` 순서의 적분점. 안 요소는 모두 같은 규칙 하나를 함께 쓴다.
"""
function mesh_quadrature(mesh::SolidMesh; subdivision_depth::Integer=3, fictitious_weight::Real=DEFAULT_FICTITIOUS_WEIGHT)
    shared_inside = nothing
    rules = ElementQuadrature[]
    for element in mesh.active_elements
        if mesh.state[element] == :inside
            if shared_inside === nothing
                shared_inside = element_quadrature(mesh, element)
            end
            push!(rules, shared_inside)
        else
            push!(rules, element_quadrature(mesh, element; subdivision_depth=subdivision_depth,
                                            fictitious_weight=fictitious_weight))
        end
    end
    return rules
end
