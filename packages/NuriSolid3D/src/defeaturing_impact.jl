# defeaturing 영향 추정 (구조, 선형 탄성): 특징을 지운 형상 Ω₀의 해 u₀와 쌍대 해 z₀만으로,
# 원래 형상 Ω를 풀지 않고 목표값의 변화 ΔQ = Q(Ω) − Q(Ω₀)를 추정한다.
#
# 근거: 열전도의 영향 추정 (NuriHeat3D, Weder·Buffa 2026 arXiv:2512.20124; Buffa·Chanon·Vázquez 2022)을
# 선형 탄성으로 옮긴 것이다. 특징 경계는 힘이 없는 면 (자유면)이라고 가정한다.
#
# 1차 추정 R (잔차를 쌍대 해로 잰 값, 부피 형태):
# - 구멍·홈 (Ω₀ = Ω ∪ F, F를 메움): R = a_F(u₀, z₀) = ∫_F σ(u₀) : ε(z₀) dV.
#   부분 적분하면 ∫_γ d·z₀ ds, d = −σ(u₀) n (γ는 메운 구멍의 벽)과 같다.
# - 돌기·리브 (Ω₀ = Ω \ F, F를 깎음): u₀와 z₀를 F로 잇는 국부 문제 (밑면 γ₀에서 ũ = u₀, 나머지 면은 자유)를 풀고
#   R = −a_F(ũ, z̃). 부분 적분하면 ∫_{γ₀} d·z₀ ds, d = −σ(ũ) n_F와 같다.
# 나머지 크기 (열전도의 E(u₀)E(z₀)/k를 옮긴 것):
#   나머지 ≈ E(d_u) E(d_z) / μ,   E(d)² = |σ|^{1/2} ‖d‖²_{L²(σ)}   (μ는 전단 탄성 계수)
# 탄성에서는 이 상한이 증명되어 있지 않다. 그래서 함정 벤치마크 (benchmarks/bench_solid3d_defeaturing.jl)로
# 실제 영향 ≤ 상한인지 확인한 뒤에만 자동 지우기를 켠다.
# 경계 적분 ∫_σ ds는 매끄러운 델타 함수로 근사한다: ∫_σ g ds ≈ Σ g(x_p) δ_ε(φ) |∇φ| h_s³.

"""
    SolidFeatureImpact

특징 하나의 영향 추정.

- `feature_id`, `kind`: 특징 번호와 종류 (`:cavity`, `:protrusion`).
- `estimate`: R. 원래 형상의 목표값 − 지운 형상의 목표값의 1차 추정 (목표값 단위).
- `remainder_bound`: E(d_u) E(d_z) / μ. `bound`: |R| + 나머지.
- `relative_estimate`, `relative_bound`: 위 값을 |Q(Ω₀)|로 나눈 값.
- `reliable`: 추정을 믿을 수 있는지. `reason`: 믿을 수 없는 이유 (있으면).
- `boundary_area_m2`: σ의 넓이.
"""
struct SolidFeatureImpact
    feature_id::Int
    kind::Symbol
    estimate::Float64
    remainder_bound::Float64
    bound::Float64
    relative_estimate::Float64
    relative_bound::Float64
    reliable::Bool
    reason::String
    boundary_area_m2::Float64
end

# 경계 위 잔차 누적: |σ|, ∫|d_u|², ∫|d_z|².
mutable struct TractionResidualSums
    area::Float64
    primal_square::Float64
    dual_square::Float64
    missing_points::Int
end

TractionResidualSums() = TractionResidualSums(0.0, 0.0, 0.0, 0)

"""
    boundary_estimator(area, square) -> Float64

E(d) = (|σ|^{1/2} ∫_σ |d|² ds)^{1/2}. (Buffa의 E(d)² = |σ|^{1/2}‖d − d̄‖² + |σ|^{3/2}|d̄|²에서 계수 c = 1이면
평균 항이 지워져 이 식이 된다.)
"""
boundary_estimator(area::Real, square::Real) = area > 0 ? sqrt(sqrt(area) * square) : 0.0

"""
    FeatureBoundaryPoint

경계 적분점: 경계 위 점 x (m), 바깥 법선 n, 넓이 가중치 w (m²).
"""
struct FeatureBoundaryPoint
    point::Point3
    normal::Point3
    weight_m2::Float64
end

"""
    feature_boundary_points(level_shape, keep, box, spacing_m) -> Vector{FeatureBoundaryPoint}

`level_shape`의 경계 {φ = 0} 가운데 `keep(x)`가 참인 부분의 적분점. 상자 `box`를 간격 h_s로 나눈 표본 점 x마다

    w = δ_ε(φ(x)) |∇φ(x)| h_s³,  δ_ε(φ) = (1 + cos(πφ/ε)) / (2ε) (|φ| < ε, ε = 1.5 h_s)
    x_p = x − φ ∇φ / |∇φ|²,  n = ∇φ / |∇φ|

로 둔다 (공면적 공식 ∫ g δ(φ)|∇φ| dV = ∫_{φ=0} g ds). ∇φ는 중심 차분 (간격 h_s/2)이다.
"""
function feature_boundary_points(level_shape::Shape, keep, box::BoundingBox, spacing_m::Real)
    h = Float64(spacing_m)
    band_m = 1.5 * h
    extent = box_extent(box)
    counts = ntuple(axis -> max(1, ceil(Int, extent[axis] / h)), 3)
    points = FeatureBoundaryPoint[]
    for k in 1:counts[3]
        for j in 1:counts[2]
            for i in 1:counts[1]
                x = (box.lo[1] + (i - 0.5) * h, box.lo[2] + (j - 0.5) * h, box.lo[3] + (k - 0.5) * h)
                distance = signed_distance(level_shape, x)
                if abs(distance) >= band_m
                    continue
                end
                gradient = central_gradient(level_shape, x, h / 2)
                gradient_norm = norm3(gradient)
                if gradient_norm <= 0
                    continue
                end
                projected = sub3(x, scale3(gradient, distance / gradient_norm^2))
                if !keep(projected)
                    continue
                end
                delta = (1 + cos(pi * distance / band_m)) / (2 * band_m)
                weight = delta * gradient_norm * h^3
                push!(points, FeatureBoundaryPoint(projected, scale3(gradient, 1 / gradient_norm), weight))
            end
        end
    end
    return points
end

function central_gradient(shape::Shape, x, step_m)
    components = ntuple(3) do axis
        plus = ntuple(index -> index == axis ? x[index] + step_m : x[index], 3)
        minus = ntuple(index -> index == axis ? x[index] - step_m : x[index], 3)
        (signed_distance(shape, plus) - signed_distance(shape, minus)) / (2 * step_m)
    end
    return components
end

# 응력 행렬 × 법선 = 표면력 (Pa).
traction(stress::AbstractMatrix, normal) = stress * [normal[1], normal[2], normal[3]]

"""
    local_feature_mesh(shape, box, cells_across; max_elements=4000) -> SolidMesh

특징 영역을 덮는 국부 격자. 요소 크기 h = 상자의 가장 짧은 변 / `cells_across`.
요소 수가 `max_elements`를 넘으면 h를 (상자 부피 / max_elements)^{1/3}로 키운다.
"""
function local_feature_mesh(shape::Shape, box::BoundingBox, cells_across::Integer; max_elements::Integer=4000)
    extent = box_extent(box)
    h = minimum(extent) / cells_across
    h = max(h, cbrt(extent[1] * extent[2] * extent[3] / max_elements))
    return solid_mesh(shape, h; origin=box.lo)
end

box_shape(box::BoundingBox) = Box(scale3(add3(box.lo, box.hi), 0.5), sub3(box.hi, box.lo))

# 형상 안 국부 적분점마다 visit(position, rule, point, x, weight)를 부른다.
# 부분 영역 적분이므로 맞춘 규칙이 아니라 `physical_quadrature` (점마다 제 부피)를 쓴다.
function for_each_physical_point(visit, mesh::SolidMesh)
    region = shape_region(mesh)
    for (position, element) in enumerate(mesh.active_elements)
        rule = physical_quadrature(mesh, element; region=region)
        for point in eachindex(rule.weights_m3)
            if rule.is_physical[point]
                visit(position, rule, point, reference_to_physical(mesh, element, rule.reference_points[point]),
                      rule.weights_m3[point])
            end
        end
    end
    return nothing
end

# 점이 고정·하중 면에서 `tolerance_m` 안이면 참.
function touches_boundary_face(problem::SolidProblem, x, tolerance_m)
    for selector in problem.boundary_faces
        if on_face(selector, x, tolerance_m)
            return true
        end
    end
    return false
end

"""
    cavity_impact(problem0, evaluation, scan, feature) -> (R, sums, touches_face)

구멍·홈 특징. F = (메운 형상) \\ Ω. R = ∫_F σ(u₀) : ε(z₀) dV (국부 격자의 형상 안 적분점).
σ = γ (∂Ω 가운데 메운 형상 안쪽)에서 d_u = −σ(u₀) n, d_z = −σ(z₀) n.
"""
function cavity_impact(problem0::SolidProblem, original::Shape, solution, evaluation::SolidGoalEvaluation,
                       scan::FeatureScan, feature::FeatureRecord; cells_across::Integer=6)
    spacing = scan.grid.spacing_m
    filled = defeature(scan, [feature.id])
    region = expand_box(feature.box, 2 * spacing)
    feature_shape = ShapeIntersection(ShapeDifference(filled, original), box_shape(region))
    mesh = local_feature_mesh(feature_shape, region, cells_across)
    locator = FieldLocator(problem0)
    step_m = problem0.mesh.element_size_m / 4
    material = problem0.material
    estimate = 0.0
    touches_face = false
    sums = TractionResidualSums()
    for_each_physical_point(mesh) do position, rule, point, x, weight
        primal = field_at(locator, solution.u, x; step_m=step_m)
        dual = field_at(locator, evaluation.dual, x; step_m=step_m)
        if primal === nothing || dual === nothing
            sums.missing_points += 1
            return
        end
        stress = linear_stress(material, primal[2])
        dual_strain = strain_measure(dual[2], false)
        estimate += weight * sum(stress .* dual_strain)
        if touches_boundary_face(problem0, x, mesh.element_size_m)
            touches_face = true
        end
    end
    keep = x -> signed_distance(filled, x) < 0
    for boundary_point in feature_boundary_points(original, keep, region, mesh.element_size_m)
        primal = field_at(locator, solution.u, boundary_point.point; step_m=step_m)
        dual = field_at(locator, evaluation.dual, boundary_point.point; step_m=step_m)
        if primal === nothing || dual === nothing
            sums.missing_points += 1
            continue
        end
        primal_residual = -traction(linear_stress(material, primal[2]), boundary_point.normal)
        dual_residual = -traction(linear_stress(material, dual[2]), boundary_point.normal)
        sums.area += boundary_point.weight_m2
        sums.primal_square += boundary_point.weight_m2 * sum(abs2, primal_residual)
        sums.dual_square += boundary_point.weight_m2 * sum(abs2, dual_residual)
        if touches_boundary_face(problem0, boundary_point.point, mesh.element_size_m)
            touches_face = true
        end
    end
    return estimate, sums, touches_face
end

"""
    extend_into_feature(problem, constrained, values) -> Vector

국부 문제 K u = 0을 푼다. `constrained[dof]`인 자유도는 `values[dof]`로 고정한다 (Ω₀ 안 절점, ũ = u₀):

    K_ff u_f = −K_fc u_c
"""
function extend_into_feature(stiffness, constrained::AbstractVector{Bool}, values::AbstractVector, factorization)
    free = findall(!, constrained)
    fixed = findall(constrained)
    result = copy(values)
    rhs = -(stiffness[free, fixed] * values[fixed])
    result[free] = solve_factored(factorization, rhs)
    return result
end

"""
    protrusion_impact(problem0, original, solution, evaluation, scan, feature) -> (R, sums, touches_face, constrained_count)

돌기·리브 특징. F = Ω \\ Ω₀. F 근처의 Ω를 덮는 국부 격자에서 Ω₀ 안 절점을 u₀ (z₀)로 고정하고 K_F u = 0을 풀어
ũ (z̃)를 F로 잇는다. R = −∫_F σ(ũ) : ε(z̃) dV.
σ = γ₀ (∂Ω₀ 가운데 Ω 안쪽, 특징의 밑면)에서 d_u = −σ(ũ) n_F, d_z = −σ(z̃) n_F (n_F = −n_{Ω₀}).
"""
function protrusion_impact(problem0::SolidProblem, original::Shape, solution, evaluation::SolidGoalEvaluation,
                           scan::FeatureScan, feature::FeatureRecord; cells_across::Integer=6)
    spacing = scan.grid.spacing_m
    trimmed = defeature(scan, [feature.id])
    region = expand_box(feature.box, 2 * spacing)
    feature_shape = ShapeIntersection(ShapeDifference(original, trimmed), box_shape(region))
    # 격자는 상자 안의 원래 형상 Ω 전체를 덮는다 (밑면 근처 Ω₀ 쪽 절점과 요소가 있도록).
    # 강성은 F에서만 적분한다: 같은 요소에 형상 F를 주고 모든 요소를 잘린 요소로 본다 (F 밖은 가상 영역).
    # 격자 상자는 경계 표본 상자보다 2 h_s 넓다 (경계로 옮긴 표본 점이 격자 밖으로 나가지 않도록).
    mesh_region = expand_box(region, 2 * spacing)
    covering_mesh = local_feature_mesh(ShapeIntersection(original, box_shape(mesh_region)), mesh_region, cells_across)
    mesh = SolidMesh(feature_shape, covering_mesh.origin, covering_mesh.element_size_m, covering_mesh.dims,
                     fill(:cut, length(covering_mesh.state)), covering_mesh.volume_fraction,
                     covering_mesh.active_elements, covering_mesh.grid_node_to_node, covering_mesh.node_count)
    rules = mesh_quadrature(mesh)
    N = 3 * mesh.node_count
    element_dofs = [element_dof_list(mesh, element) for element in mesh.active_elements]
    local_problem = SolidProblem(mesh, problem0.material, rules, element_dofs, spzeros(N, N), zeros(N), zeros(N),
                                 SurfaceSelector[])
    stiffness, _ = assemble_system(local_problem, zeros(N), false)
    locator = FieldLocator(problem0)
    step_m = problem0.mesh.element_size_m / 4
    coordinates = node_coordinates(mesh)
    constrained = falses(N)
    primal_values = zeros(N)
    dual_values = zeros(N)
    sums = TractionResidualSums()
    for node in 1:mesh.node_count
        x = (coordinates[node, 1], coordinates[node, 2], coordinates[node, 3])
        # Ω₀ 안이면서 원래 형상 안인 절점만 고정한다 (경계 위 절점은 자유로 둔다).
        if signed_distance(trimmed, x) >= 0 || signed_distance(original, x) >= 0
            continue
        end
        primal = field_at(locator, solution.u, x; step_m=step_m)
        dual = field_at(locator, evaluation.dual, x; step_m=step_m)
        if primal === nothing || dual === nothing
            sums.missing_points += 1
            continue
        end
        for i in 1:3
            dof = 3 * (node - 1) + i
            constrained[dof] = true
            primal_values[dof] = primal[1][i]
            dual_values[dof] = dual[1][i]
        end
    end
    constrained_count = count(constrained) ÷ 3
    if constrained_count == 0 || constrained_count == mesh.node_count
        return 0.0, sums, false, constrained_count
    end
    free = findall(!, constrained)
    factorization = factorize_stiffness(MultifrontalLDLT(), stiffness[free, free])
    extended_primal = extend_into_feature(stiffness, constrained, primal_values, factorization)
    extended_dual = extend_into_feature(stiffness, constrained, dual_values, factorization)
    local_locator = FieldLocator(local_problem)
    material = problem0.material
    estimate = 0.0
    touches_face = false
    for_each_physical_point(mesh) do position, rule, point, x, weight
        gradients = rule.shape_gradients[point]
        primal_gradient = displacement_gradient(element_displacement_matrix(extended_primal, element_dofs[position]), gradients)
        dual_gradient = displacement_gradient(element_displacement_matrix(extended_dual, element_dofs[position]), gradients)
        estimate -= weight * sum(linear_stress(material, primal_gradient) .* strain_measure(dual_gradient, false))
        if touches_boundary_face(problem0, x, mesh.element_size_m)
            touches_face = true
        end
    end
    keep = x -> signed_distance(original, x) < -mesh.element_size_m / 4
    for boundary_point in feature_boundary_points(trimmed, keep, region, mesh.element_size_m)
        primal = field_at(local_locator, extended_primal, boundary_point.point; step_m=mesh.element_size_m / 4)
        dual = field_at(local_locator, extended_dual, boundary_point.point; step_m=mesh.element_size_m / 4)
        if primal === nothing || dual === nothing
            sums.missing_points += 1
            continue
        end
        # n_F = −n_{Ω₀}이므로 d = −σ n_F = σ n_{Ω₀}.
        primal_residual = traction(linear_stress(material, primal[2]), boundary_point.normal)
        dual_residual = traction(linear_stress(material, dual[2]), boundary_point.normal)
        sums.area += boundary_point.weight_m2
        sums.primal_square += boundary_point.weight_m2 * sum(abs2, primal_residual)
        sums.dual_square += boundary_point.weight_m2 * sum(abs2, dual_residual)
    end
    return estimate, sums, touches_face, constrained_count
end

"""
    solid_feature_impact(problem0, original, solution, evaluation, scan, feature) -> SolidFeatureImpact

특징 하나의 영향 추정. `problem0`, `solution`, `evaluation`은 특징을 지운 형상 Ω₀의 문제, 선형 해, 목표값과 쌍대 해,
`original`은 원래 형상 Ω다. 믿을 수 없는 경우:
- 특징이 고정·하중 면에 닿음 (자유면 가정이 틀림),
- 특징 경계의 적분점을 찾지 못함 (특징이 격자보다 작음), 돌기의 밑면 절점을 찾지 못함,
- 지운 형상의 해를 계산하지 못한 점이 있음,
- 목표값이 0이라 상대 영향을 정할 수 없음.
"""
function solid_feature_impact(problem0::SolidProblem, original::Shape, solution::SolidSolution,
                              evaluation::SolidGoalEvaluation, scan::FeatureScan, feature::FeatureRecord)
    constrained_count = -1
    if feature.kind == :cavity
        estimate, sums, touches_face = cavity_impact(problem0, original, solution, evaluation, scan, feature)
    else
        estimate, sums, touches_face, constrained_count = protrusion_impact(problem0, original, solution, evaluation,
                                                                            scan, feature)
    end
    shear_modulus = problem0.material.shear_modulus_pa
    remainder = boundary_estimator(sums.area, sums.primal_square) * boundary_estimator(sums.area, sums.dual_square) /
                shear_modulus
    bound = abs(estimate) + remainder
    scale = abs(evaluation.value)
    reliable = true
    reason = ""
    if touches_face
        reliable = false
        reason = "특징이 고정·하중 면에 닿음 (자유면 가정이 맞지 않음)"
    elseif constrained_count == 0
        reliable = false
        reason = "돌기의 밑면 절점을 찾지 못함"
    elseif sums.area <= 0
        reliable = false
        reason = "특징 경계의 적분점을 찾지 못함"
    elseif sums.missing_points > 0
        reliable = false
        reason = "지운 형상의 해를 계산하지 못한 점 $(sums.missing_points)개"
    elseif scale <= 0
        reliable = false
        reason = "목표값이 0이라 상대 영향을 정할 수 없음"
    end
    relative_estimate = scale > 0 ? estimate / scale : NaN
    relative_bound = scale > 0 ? bound / scale : Inf
    return SolidFeatureImpact(feature.id, feature.kind, estimate, remainder, bound, relative_estimate, relative_bound,
                              reliable, reason, sums.area)
end
