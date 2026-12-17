# defeaturing 영향 추정: 특징을 지운 형상 Ω₀의 해 u₀와 쌍대 해 z₀만으로,
# 원래 형상 Ω를 풀지 않고 목표값의 변화 ΔQ = Q(Ω) − Q(Ω₀)를 추정한다.
#
# 근거 (Weder·Buffa 2026, arXiv:2512.20124, 식 (10)–(11)과 정리 3.2; Buffa·Chanon·Vázquez 2022):
#   ΔQ = R(u₀, z₀) + 나머지,   |나머지| ≲ E(u₀) E(z₀) / k
#   R = Σ_F ∫_{σ_F} d_F z₀ ds  (특징 경계의 자료 차이 d를 쌍대 해로 가중한 적분)
#   E(d)² = |σ|^{1/2} ‖d − d̄‖²_{L²(σ)} + |σ|^{3/2} |d̄|²   (3차원, c = 1)
#
# - 구멍·홈 (음의 특징, Ω₀ = Ω ∪ F): σ = γ = ∂Ω ∩ int(Ω₀) (메운 구멍의 벽).
#   d = g(u₀) − k ∂u₀/∂n. g는 원래 경계 조건 (열유속 q_in, 대류 −h_c(u₀ − T_∞), 단열 0).
# - 돌기·리브 (양의 특징, Ω₀ = Ω \ F): u₀를 F로 잇는 국부 문제 (F 위, 밑면 γ₀에서 ũ = u₀, 나머지는 원래 조건)를 푼다.
#   σ = γ₀, d = −(g₀(u₀) + k ∂ũ/∂n_F). g₀는 Ω₀가 밑면에서 쓴 조건이다 (Buffa 2022의 d_{γ₀,p}).
#   쌍대 해도 같은 국부 문제로 잇는다 (나머지 추정 E(z₀)용).
# - 온도 경계에 닿는 특징은 이 추정의 대상이 아니다 (Dirichlet 특징): 믿을 수 없음으로 표시하고 남긴다.

"""
    FeatureImpactEstimate

특징 하나의 영향 추정.

- `feature_id`, `kind`: 특징 번호와 종류 (`:cavity`, `:protrusion`).
- `estimate_K`: R (K). 원래 형상의 목표값 − 지운 형상의 목표값의 추정.
- `remainder_bound_K`: E(u₀) E(z₀) / k (K). 추정의 나머지 크기.
- `bound_K`: |R| + 나머지 (K). 영향의 보수적 크기.
- `relative_estimate`, `relative_bound`: 위 값을 온도 상승 |Q₀ − T_ref|로 나눈 값.
- `reliable`: 추정을 믿을 수 있는지. `reason`: 믿을 수 없는 이유 (있으면).
- `boundary_area_m2`: σ의 넓이.
"""
struct FeatureImpactEstimate
    feature_id::Int
    kind::Symbol
    estimate_K::Float64
    remainder_bound_K::Float64
    bound_K::Float64
    relative_estimate::Float64
    relative_bound::Float64
    reliable::Bool
    reason::String
    boundary_area_m2::Float64
end

# σ 위 적분 누적: |σ|, ∫ d_u, ∫ d_u², ∫ d_z, ∫ d_z², R = ∫ d_u z₀.
mutable struct BoundaryResidualSums
    area::Float64
    primal_integral::Float64
    primal_square::Float64
    dual_integral::Float64
    dual_square::Float64
    weighted::Float64
    dirichlet_area::Float64
    missing_points::Int
end

BoundaryResidualSums() = BoundaryResidualSums(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0)

function add_residual!(sums::BoundaryResidualSums, weight, primal_residual, dual_residual, dual_value)
    sums.area += weight
    sums.primal_integral += weight * primal_residual
    sums.primal_square += weight * primal_residual^2
    sums.dual_integral += weight * dual_residual
    sums.dual_square += weight * dual_residual^2
    sums.weighted += weight * primal_residual * dual_value
    return sums
end

"""
    buffa_estimator(area, integral, square) -> Float64

E(d) = (|σ|^{1/2} ‖d − d̄‖² + |σ|^{3/2} d̄²)^{1/2}, ‖d − d̄‖² = ∫d² − (∫d)²/|σ|, d̄ = ∫d / |σ| (3차원).
"""
function buffa_estimator(area::Real, integral::Real, square::Real)
    if area <= 0
        return 0.0
    end
    mean = integral / area
    variance_integral = max(square - integral^2 / area, 0.0)
    return sqrt(sqrt(area) * variance_integral + area^1.5 * mean^2)
end

"""
    evaluate_field_near(space, all_values, x, step_m) -> Union{Tuple, Nothing}

점 x의 값과 기울기. x가 활성 요소 밖이면 (경계 근사 때문에) 축 방향으로 `step_m`만큼 옮긴 점을 차례로 본다.
"""
function evaluate_field_near(space::Q1Space, all_values::AbstractVector, x, step_m::Real)
    result = evaluate_field(space, all_values, x)
    if result !== nothing
        return result
    end
    for axis in 1:3
        for side in (-1.0, 1.0)
            shifted = ntuple(index -> index == axis ? x[index] + side * step_m : x[index], 3)
            result = evaluate_field(space, all_values, shifted)
            if result !== nothing
                return result
            end
        end
    end
    return nothing
end

# 원래 경계 조건의 자료 g(u) (물체로 들어가는 열유속, W/m²)와 쌍대 자료 g_z(z).
# 온도 경계면 `nothing`을 반환한다.
function boundary_data(condition::Nothing, x, temperature, dual)
    return (0.0, 0.0)
end

function boundary_data(condition::HeatFluxBC, x, temperature, dual)
    return (evaluate_data(condition.flux_in_W_m2, x, 0.0), 0.0)
end

function boundary_data(condition::ConvectionBC, x, temperature, dual)
    coefficient = evaluate_data(condition.coefficient_W_m2K, x, 0.0)
    ambient = evaluate_data(condition.ambient_K, x, 0.0)
    return (-coefficient * (temperature - ambient), -coefficient * dual)
end

boundary_data(condition::TemperatureBC, x, temperature, dual) = nothing

"""
    local_feature_tree(box, cells_across; max_cells=30_000) -> Octree

특징 상자 `box`를 덮는 균일 옥트리 (단계 0). 칸 크기 h = 상자의 가장 짧은 변 / `cells_across`.
칸 수가 `max_cells`를 넘으면 h를 (상자 부피 / max_cells)^{1/3}로 키운다 (긴 리브에서 계산량을 막는다).
"""
function local_feature_tree(box::BoundingBox, cells_across::Integer; max_cells::Integer=30_000)
    extent = box_extent(box)
    h = minimum(extent) / cells_across
    h = max(h, cbrt(extent[1] * extent[2] * extent[3] / max_cells))
    dims = ntuple(axis -> max(1, ceil(Int, extent[axis] / h - 1e-9)), 3)
    return Octree(box.lo, h, dims)
end

"""
    cavity_impact(problem, scan, feature, defeatured_space, temperature, dual; cells_across=8, step_m)
        -> BoundaryResidualSums

구멍·홈 특징의 σ = ∂Ω ∩ int(Ω₀_F) 위에서 d_u = g(u₀) − k ∂u₀/∂n, d_z = g_z(z₀) − k ∂z₀/∂n을 적분한다.
σ의 적분점은 특징 상자를 덮는 고운 국부 격자에서 원래 형상 Ω의 경계 적분점 가운데 φ_{Ω₀_F}(x) < 0인 것이다.
"""
function cavity_impact(problem::HeatProblem3D, scan::FeatureScan, feature::FeatureRecord, defeatured_space::Q1Space,
                       temperature::AbstractVector, dual::AbstractVector; cells_across::Integer=8, step_m::Real)
    k = problem.conductivity_W_mK
    filled_shape = accelerate_shape(defeature(scan, [feature.id]))
    region_box = expand_box(feature.box, 2 * scan.grid.spacing_m)
    tree = local_feature_tree(region_box, cells_across)
    original = ImplicitRegion(problem.shape)
    partitions = ImplicitRegion[ImplicitRegion(region) for region in boundary_partitions(problem)]
    sums = BoundaryResidualSums()
    for key in leaf_keys(tree)
        h = cell_size(tree, key)
        corner = cell_lower_corner(tree, key)
        if abs(signed_distance(problem.shape, cell_center(tree, key))) > sqrt(3.0) / 2 * h
            continue
        end
        quadrature = element_quadrature(original, corner, h; subdivisions=1, partitions=partitions)
        for (point_number, xi) in enumerate(quadrature.surface_points)
            x = add3(corner, scale3(xi, h))
            if signed_distance(filled_shape, x) >= 0
                continue
            end
            weight = quadrature.surface_weights[point_number]
            normal = quadrature.surface_normals[point_number]
            condition = boundary_condition_at(problem, x, h)
            primal = evaluate_field_near(defeatured_space, temperature, x, step_m)
            dual_field = evaluate_field_near(defeatured_space, dual, x, step_m)
            if primal === nothing || dual_field === nothing
                sums.missing_points += 1
                continue
            end
            data = boundary_data(condition, x, primal[1], dual_field[1])
            if data === nothing
                sums.dirichlet_area += weight
                continue
            end
            primal_residual = data[1] - k * dot3(primal[2], normal)
            dual_residual = data[2] - k * dot3(dual_field[2], normal)
            add_residual!(sums, weight, primal_residual, dual_residual, dual_field[1])
        end
    end
    return sums
end

"""
    protrusion_impact(problem, scan, feature, defeatured_space, temperature, dual; cells_across=6, step_m)
        -> BoundaryResidualSums

돌기·리브 특징 F = Ω \\ Ω₀_F 위에서 국부 문제 두 개를 푼다.

    −∇·(k∇ũ) = f (F 안),  ũ = u₀ (밑면 γ₀, 니체),  원래 경계 조건 (나머지 면)
    −∇·(k∇z̃) = 0 (F 안),  z̃ = z₀ (γ₀),            같은 조건의 동차형 (대류는 −h_c z̃, 열유속 0)

γ₀의 점은 Ω₀_F의 경계에 Ω의 경계보다 가까운 점이다 (|φ_{Ω₀_F}| < |φ_Ω|).
γ₀에서 F 쪽 열유속은 니체 일관 유속 k ∂ũ/∂n_F − (βk/h)(ũ − u₀)으로 계산한다.
d_u = −(g₀(u₀) + 유속(ũ)), d_z = −(g₀_z(z₀) + 유속(z̃)).
"""
function protrusion_impact(problem::HeatProblem3D, scan::FeatureScan, feature::FeatureRecord, defeatured_space::Q1Space,
                           temperature::AbstractVector, dual::AbstractVector; cells_across::Integer=6, step_m::Real)
    k = problem.conductivity_W_mK
    trimmed_shape = accelerate_shape(defeature(scan, [feature.id]))
    feature_shape = ShapeDifference(problem.shape, trimmed_shape)
    on_base = x -> abs(signed_distance(trimmed_shape, x)) < abs(signed_distance(problem.shape, x))
    base_selector = PredicateSelector(on_base)
    primal_base = function (x, t)
        field = evaluate_field_near(defeatured_space, temperature, x, step_m)
        return field === nothing ? NaN : field[1]
    end
    dual_base = function (x, t)
        field = evaluate_field_near(defeatured_space, dual, x, step_m)
        return field === nothing ? NaN : field[1]
    end
    dual_conditions = ThermalBoundaryCondition[TemperatureBC(base_selector, dual_base)]
    primal_conditions = ThermalBoundaryCondition[TemperatureBC(base_selector, primal_base)]
    for condition in problem.boundary_conditions
        push!(primal_conditions, condition)
        push!(dual_conditions, homogeneous_condition(condition))
    end
    local_primal = HeatProblem3D(feature_shape; conductivity_W_mK=k, source_W_m3=problem.source_W_m3,
                                 boundary_conditions=primal_conditions)
    local_dual = HeatProblem3D(feature_shape; conductivity_W_mK=k, boundary_conditions=dual_conditions)
    region_box = expand_box(feature.box, scan.grid.spacing_m)
    tree = local_feature_tree(region_box, cells_across)
    space = Q1Space(local_primal, tree)
    primal_solution = solve_steady(local_primal, space)
    dual_solution = solve_steady(local_dual, space)
    penalty_factor = primal_solution.operator.nitsche_penalty
    sums = BoundaryResidualSums()
    for element_number in 1:element_count(space)
        h = space.element_sizes[element_number]
        corner = space.element_corners[element_number]
        quadrature = space.quadratures[element_number]
        primal_nodal = element_values(space, primal_solution.temperature_K, element_number)
        dual_nodal = element_values(space, dual_solution.temperature_K, element_number)
        for (point_number, xi) in enumerate(quadrature.surface_points)
            x = add3(corner, scale3(xi, h))
            if !on_base(x)
                continue
            end
            weight = quadrature.surface_weights[point_number]
            normal = quadrature.surface_normals[point_number]
            values = q1_shape_values(xi)
            gradients = q1_shape_gradients(xi, h)
            local_temperature = sum(values[vertex] * primal_nodal[vertex] for vertex in 1:8)
            local_dual_value = sum(values[vertex] * dual_nodal[vertex] for vertex in 1:8)
            local_gradient = (0.0, 0.0, 0.0)
            local_dual_gradient = (0.0, 0.0, 0.0)
            for vertex in 1:8
                local_gradient = add3(local_gradient, scale3(gradients[vertex], primal_nodal[vertex]))
                local_dual_gradient = add3(local_dual_gradient, scale3(gradients[vertex], dual_nodal[vertex]))
            end
            base_temperature = primal_base(x, 0.0)
            base_dual = dual_base(x, 0.0)
            if isnan(base_temperature) || isnan(base_dual)
                sums.missing_points += 1
                continue
            end
            penalty = penalty_factor * k / h
            primal_flux = k * dot3(local_gradient, normal) - penalty * (local_temperature - base_temperature)
            dual_flux = k * dot3(local_dual_gradient, normal) - penalty * (local_dual_value - base_dual)
            # Ω₀가 밑면에서 쓴 조건 g₀: 원래 조건 목록에서 이 점을 고르는 조건 (Ω₀의 경계로 본다)
            condition = boundary_condition_at(problem, x, h)
            data = boundary_data(condition, x, base_temperature, base_dual)
            if data === nothing
                sums.dirichlet_area += weight
                continue
            end
            primal_residual = -(data[1] + primal_flux)
            dual_residual = -(data[2] + dual_flux)
            add_residual!(sums, weight, primal_residual, dual_residual, base_dual)
        end
    end
    return sums
end

# 쌍대 문제의 동차 경계 조건: 온도 0, 열유속 0, 주위 온도 0인 대류.
homogeneous_condition(condition::TemperatureBC) = TemperatureBC(condition.selector, 0.0)
homogeneous_condition(condition::HeatFluxBC) = HeatFluxBC(condition.selector, 0.0)
homogeneous_condition(condition::ConvectionBC) = ConvectionBC(condition.selector, condition.coefficient_W_m2K, 0.0)

"""
    feature_impact(problem, goal_evaluation, scan, feature, defeatured_space, temperature) -> FeatureImpactEstimate

특징 하나의 영향 추정. 쌍대 해 z₀는 `goal_evaluation.dual`이다. 믿을 수 없는 경우:
- σ가 온도 경계에 닿음 (Dirichlet 특징은 이 추정의 대상이 아님),
- σ의 적분점을 찾지 못함 (특징이 격자보다 작음),
- 해를 계산하지 못한 점이 σ 넓이의 10% 이상.
"""
function feature_impact(problem::HeatProblem3D, evaluation::GoalEvaluation, scan::FeatureScan, feature::FeatureRecord,
                        defeatured_space::Q1Space, temperature::AbstractVector)
    step_m = minimum(defeatured_space.element_sizes) / 4
    if feature.kind == :cavity
        sums = cavity_impact(problem, scan, feature, defeatured_space, temperature, evaluation.dual; step_m=step_m)
    else
        sums = protrusion_impact(problem, scan, feature, defeatured_space, temperature, evaluation.dual; step_m=step_m)
    end
    k = problem.conductivity_W_mK
    estimate = sums.weighted
    primal_estimator = buffa_estimator(sums.area, sums.primal_integral, sums.primal_square)
    dual_estimator = buffa_estimator(sums.area, sums.dual_integral, sums.dual_square)
    remainder = primal_estimator * dual_estimator / k
    bound = abs(estimate) + remainder
    rise = abs(goal_rise(evaluation))
    reliable = true
    reason = ""
    if sums.dirichlet_area > 0
        reliable = false
        reason = "특징 경계가 온도 경계에 닿음 (Dirichlet 특징은 추정 대상이 아님)"
    elseif sums.area <= 0
        reliable = false
        reason = "특징 경계의 적분점을 찾지 못함"
    elseif sums.missing_points > 0
        reliable = false
        reason = "지운 형상의 해를 계산하지 못한 경계 점 $(sums.missing_points)개"
    elseif rise <= 0
        reliable = false
        reason = "목표값의 온도 상승이 0이라 상대 영향을 정할 수 없음"
    end
    relative_estimate = rise > 0 ? estimate / rise : NaN
    relative_bound = rise > 0 ? bound / rise : Inf
    return FeatureImpactEstimate(feature.id, feature.kind, estimate, remainder, bound, relative_estimate, relative_bound,
                         reliable, reason, sums.area)
end
