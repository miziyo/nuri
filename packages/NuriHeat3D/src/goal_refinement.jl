# 목표 기준 세분화: 목표값 Q의 오차에 영향이 큰 칸만 나눈다.
#
# 칸 지표 η_K = ‖∇T_h − G T_h‖_K · ‖∇z_h − G z_h‖_K (곱 형태의 쌍대 가중 지표).
# G는 절점 평균으로 되살린 기울기 (Zienkiewicz–Zhu)다. 첫 인자는 그 칸의 해 오차,
# 둘째 인자는 그 칸이 목표값에 주는 민감도의 크기를 나타낸다. 둘 다 큰 칸이 목표값 오차를 만든다.

"""
    recovered_gradients(space, all_values) -> Vector{Point3}

절점 기울기 G_n = Σ_K |K ∩ Ω| ∇u_h(x_n)|_K / Σ_K |K ∩ Ω| (절점을 꼭짓점으로 갖는 요소의 부피 가중 평균).
"""
function recovered_gradients(space::Q1Space, all_values::AbstractVector)
    sums = fill((0.0, 0.0, 0.0), node_count(space))
    weights = zeros(node_count(space))
    for element_number in 1:element_count(space)
        h = space.element_sizes[element_number]
        volume = volume_measure(space.quadratures[element_number])
        nodal = element_values(space, all_values, element_number)
        for vertex in 1:8
            xi = Float64.(cube_vertex_offset(vertex))
            gradients = q1_shape_gradients(xi, h)
            gradient = (0.0, 0.0, 0.0)
            for b in 1:8
                gradient = add3(gradient, scale3(gradients[b], nodal[b]))
            end
            node = space.element_nodes[vertex, element_number]
            sums[node] = add3(sums[node], scale3(gradient, volume))
            weights[node] += volume
        end
    end
    return [weights[node] > 0 ? scale3(sums[node], 1 / weights[node]) : (0.0, 0.0, 0.0) for node in eachindex(sums)]
end

"""
    gradient_recovery_errors(space, all_values) -> Vector{Float64}

칸마다 ‖∇u_h − G u_h‖_{L²(K∩Ω)}. G u_h는 절점 기울기 G_n의 3선형 보간이다.
"""
function gradient_recovery_errors(space::Q1Space, all_values::AbstractVector)
    recovered = recovered_gradients(space, all_values)
    errors = zeros(element_count(space))
    for element_number in 1:element_count(space)
        h = space.element_sizes[element_number]
        nodal = element_values(space, all_values, element_number)
        quadrature = space.quadratures[element_number]
        total = 0.0
        for (xi, weight) in zip(quadrature.volume_points, quadrature.volume_weights)
            values = q1_shape_values(xi)
            gradients = q1_shape_gradients(xi, h)
            discrete = (0.0, 0.0, 0.0)
            smooth = (0.0, 0.0, 0.0)
            for vertex in 1:8
                discrete = add3(discrete, scale3(gradients[vertex], nodal[vertex]))
                smooth = add3(smooth, scale3(recovered[space.element_nodes[vertex, element_number]], values[vertex]))
            end
            difference = sub3(discrete, smooth)
            total += weight * dot3(difference, difference)
        end
        errors[element_number] = sqrt(total)
    end
    return errors
end

"""
    goal_indicators(space, temperature, dual) -> Vector{Float64}

칸 지표 η_K = ‖∇T_h − G T_h‖_K ‖∇z_h − G z_h‖_K.
"""
function goal_indicators(space::Q1Space, temperature::AbstractVector, dual::AbstractVector)
    return gradient_recovery_errors(space, temperature) .* gradient_recovery_errors(space, dual)
end

"""
    dorfler_marking(indicators; fraction=0.5) -> Vector{Int}

η가 큰 칸부터 골라 Σ_{고른 칸} η ≥ fraction · Σ η가 되는 가장 작은 집합 (Dörfler 표시).
"""
function dorfler_marking(indicators::AbstractVector; fraction::Real=0.5)
    order = sortperm(indicators; rev=true)
    target = fraction * sum(indicators)
    marked = Int[]
    accumulated = 0.0
    for element_number in order
        if accumulated >= target
            break
        end
        push!(marked, element_number)
        accumulated += indicators[element_number]
    end
    return marked
end

"""
    AdaptiveStep

세분화 한 단계의 기록: 칸 수, 자유 절점 수, 목표값 Q (K), Σ η, 앞 단계와의 Q 차이 (K),
추정 오차 (K, `conservative_goal_error`). 모르는 값은 NaN이다.
"""
struct AdaptiveStep
    elements::Int
    unknowns::Int
    goal_K::Float64
    indicator_sum::Float64
    change_K::Float64
    estimated_error_K::Float64
end

"""
    conservative_goal_error(changes; window=3, safety=2.0) -> Float64

목표값 오차의 보수적 추정: 최근 `window`개 단계 차이 |Q_k − Q_{k−1}|의 최댓값 × `safety`.
목표 기준 세분화의 차이는 단계마다 고르게 줄지 않는다 (한 번 작다가 다시 커지기도 한다).
그래서 마지막 차이 하나나 차이의 비로 외삽하면 오차를 작게 보기 쉽다 (칩 예제에서 확인).
차이가 `window`개보다 적으면 NaN이다.
"""
function conservative_goal_error(changes::AbstractVector; window::Integer=3, safety::Real=2.0)
    known = [change for change in changes if !isnan(change)]
    if length(known) < window
        return NaN
    end
    return safety * maximum(known[(end - window + 1):end])
end

"""
    AdaptiveResult

목표 기준 세분화 결과: 마지막 해, 목표값 계산, 단계 기록, 수렴 여부, 판단 기록.
"""
struct AdaptiveResult{S}
    solution::S
    goal::GoalEvaluation
    steps::Vector{AdaptiveStep}
    converged::Bool
    decisions::NuriCore.DecisionLog
end

"""
    solve_goal_adaptive(problem, goal, tree; tolerance=0.01, max_level=tree_level+4, max_steps=8,
                        marking_fraction=0.5, max_elements=400_000, subdivisions=1, log=DecisionLog())
        -> AdaptiveResult

1. 현재 격자에서 T_h와 쌍대 해 z_h를 푼다. Q_h = J(T_h).
2. 추정 오차 (`conservative_goal_error`: 최근 세 단계 Q 차이의 최댓값 × 2) ≤ tolerance · |Q_h − T_ref|이면
   멈춘다 (수렴). 단계가 넷 이상이어야 추정할 수 있다.
3. 아니면 η_K로 Dörfler 표시 (`marking_fraction`)한 칸을 나누고 2:1 균형을 맞춘다.
4. `max_steps`, `max_level`, `max_elements`에 걸리면 수렴하지 못한 채 멈추고 판단 기록에 남긴다.
"""
function solve_goal_adaptive(problem::HeatProblem3D, goal::RegionAverageTemperature, tree::Octree;
                             tolerance::Real=0.01, max_level::Integer=maximum(key.level for key in tree.leaves) + 4,
                             max_steps::Integer=8, marking_fraction::Real=0.5, max_elements::Integer=400_000,
                             subdivisions::Integer=1, log::NuriCore.DecisionLog=NuriCore.DecisionLog())
    if tolerance <= 0
        throw(ArgumentError("tolerance must be positive, got $(tolerance)"))
    end
    steps = AdaptiveStep[]
    previous_goal = NaN
    solution = nothing
    evaluation = nothing
    converged = false
    stop_reason = "최대 단계 수 $(max_steps)에 도달"
    for step in 1:max_steps
        space = Q1Space(problem, tree; subdivisions=subdivisions)
        solution = solve_steady(problem, space)
        evaluation = evaluate_goal(goal, solution)
        indicators = goal_indicators(space, solution.temperature_K, evaluation.dual)
        change = isnan(previous_goal) ? NaN : abs(evaluation.value_K - previous_goal)
        changes = [step_record.change_K for step_record in steps]
        push!(changes, change)
        estimate = conservative_goal_error(changes)
        push!(steps, AdaptiveStep(element_count(space), free_count(space), evaluation.value_K, sum(indicators),
                                  change, estimate))
        rise = abs(goal_rise(evaluation))
        if !isnan(estimate) && estimate <= tolerance * rise
            converged = true
            stop_reason = "추정 오차 $(round(estimate; sigdigits=3)) K ≤ $(tolerance) × 온도 상승 $(round(rise; sigdigits=4)) K"
            break
        end
        previous_goal = evaluation.value_K
        if step == max_steps
            break
        end
        marked = Set(space.elements[element_number] for element_number in dorfler_marking(indicators; fraction=marking_fraction))
        refinable = [key for key in marked if key.level < max_level]
        if isempty(refinable)
            stop_reason = "나눌 칸이 모두 최대 단계 $(max_level)"
            break
        end
        refine_set = Set(refinable)
        refine!(tree, (tree, key) -> key in refine_set; max_level=max_level)
        balance!(tree)
        if length(tree.leaves) > max_elements
            stop_reason = "칸 수가 상한 $(max_elements)를 넘음"
            break
        end
    end
    push!(log, NuriCore.SettingDecision("grid.goal_refinement", converged ? "converged" : "not converged", :auto,
        "목표값 '$(goal.name)' 기준 세분화 $(length(steps))단계: $(stop_reason)"))
    return AdaptiveResult(solution, evaluation, steps, converged, log)
end
