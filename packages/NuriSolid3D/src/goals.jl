# 구조 해석의 목표값 Q (사용자가 알고 싶은 값)와 쌍대 (adjoint) 문제.
#
# 선형 해석에서 Q(u)의 변화는 쌍대 해 z로 잰다: K z = ∂Q/∂u.
# 강성 K는 대칭이므로 선형 해의 분해를 그대로 다시 쓴다.
# 쌍대 해는 "어디의 변화가 목표값에 얼마나 영향을 주는가"를 나타내는 민감도다.

"""
    SolidGoal

구조 목표값의 공통 타입. 새 목표는 `goal_value_and_load(goal, solution)`을 정의한다.
"""
abstract type SolidGoal end

"""
    RegionAverageDisplacement(region, direction; name="region average displacement")

목표값 Q = (1/|R ∩ Ω|) ∫_{R ∩ Ω} u · e dV (m). R은 영역 도형, e는 단위 방향이다 (예: 하중 끝의 처짐).
한 점의 변위 대신 영역 평균을 쓴다 (쌍대 해가 존재하도록).
"""
struct RegionAverageDisplacement{S <: Shape} <: SolidGoal
    region::S
    direction::Point3
    name::String
end

function RegionAverageDisplacement(region::Shape, direction; name::AbstractString="region average displacement")
    vector = point3(direction)
    length_value = sqrt(vector[1]^2 + vector[2]^2 + vector[3]^2)
    if length_value <= 0
        throw(ArgumentError("goal direction must be nonzero"))
    end
    unit = (vector[1] / length_value, vector[2] / length_value, vector[3] / length_value)
    return RegionAverageDisplacement(region, unit, String(name))
end

"""
    RegionStressPNorm(region; exponent=8, name="region stress p-norm")

목표값 Q = ((1/|R ∩ Ω|) ∫_{R ∩ Ω} σ_vm^p dV)^{1/p} (Pa). σ_vm은 von Mises 응력이다.
최대 응력은 미분이 매끄럽지 않으므로 p-노름으로 바꾼다. p가 크면 최대값에 가까워진다 (p = 8이면 국부 최대의 약 0.8~0.95배).
선형 (작은 변형) 해에서만 쓴다.
"""
struct RegionStressPNorm{S <: Shape} <: SolidGoal
    region::S
    exponent::Float64
    name::String
end

function RegionStressPNorm(region::Shape; exponent::Real=8, name::AbstractString="region stress p-norm")
    if exponent < 1
        throw(ArgumentError("p-norm exponent must be at least 1, got $(exponent)"))
    end
    return RegionStressPNorm(region, Float64(exponent), String(name))
end

"""
    SolidGoalEvaluation

목표값 계산 결과: 값 Q, 목표 하중 j = ∂Q/∂u, 쌍대 해 z (K z = j).
"""
struct SolidGoalEvaluation
    value::Float64
    load::Vector{Float64}
    dual::Vector{Float64}
end

# 목표 영역 안 (형상 안이고 영역 안)의 적분점을 차례로 넘긴다: visit(position, rule, point, weight).
# 영역에 닿을 수 있는 요소만 `physical_quadrature` (형상 안 부분만, 점마다 제 부피)로 적분한다.
function for_each_goal_point(visit, goal::SolidGoal, problem::SolidProblem)
    mesh = problem.mesh
    h = mesh.element_size_m
    half_diagonal_m = sqrt(3.0) / 2 * h
    region = shape_region(mesh)
    total_volume = 0.0
    for (position, element) in enumerate(mesh.active_elements)
        center = reference_to_physical(mesh, element, (0.0, 0.0, 0.0))
        if signed_distance(goal.region, center) > half_diagonal_m
            continue
        end
        rule = physical_quadrature(mesh, element; region=region)
        for point in eachindex(rule.weights_m3)
            if !rule.is_physical[point]
                continue
            end
            x = reference_to_physical(mesh, element, rule.reference_points[point])
            if signed_distance(goal.region, x) > 0
                continue
            end
            visit(position, rule, point, rule.weights_m3[point])
            total_volume += rule.weights_m3[point]
        end
    end
    if total_volume <= 0
        throw(ArgumentError("goal region '$(goal.name)' does not overlap the shape"))
    end
    return total_volume
end

"""
    goal_value_and_load(goal, solution) -> (Q, j)

영역 평균 변위: Q = Σ_q w_q (u(x_q)·e) / V, j_ai = Σ_q w_q N_a(x_q) eᵢ / V. Q는 u에 선형이다.
"""
function goal_value_and_load(goal::RegionAverageDisplacement, solution::SolidSolution)
    problem = solution.problem
    load = zeros(dof_count(problem))
    value = 0.0
    total_volume = for_each_goal_point(goal, problem) do position, rule, point, weight
        dofs = problem.element_dofs[position]
        values = rule.shape_values[point]
        for a in 1:Q2_NODE_COUNT
            for i in 1:3
                dof = dofs[3 * (a - 1) + i]
                load[dof] += weight * values[a] * goal.direction[i]
                value += weight * values[a] * goal.direction[i] * solution.u[dof]
            end
        end
    end
    return value / total_volume, load ./ total_volume
end

"""
    goal_value_and_load(goal::RegionStressPNorm, solution) -> (Q, j)

Q = (S / V)^{1/p}, S = Σ_q w_q s_q^p, s = σ_vm. 미분 (선형 탄성, σ = λ tr(ε) I + 2με):

    ∂s/∂u_ai = (3μ / s) (dev(σ) ∇N_a)ᵢ
    ∂Q/∂u_ai = Q^{1−p} / V Σ_q w_q s_q^{p−1} ∂s_q/∂u_ai
"""
function goal_value_and_load(goal::RegionStressPNorm, solution::SolidSolution)
    if solution.nonlinear
        throw(ArgumentError("stress p-norm goal needs a linear solution"))
    end
    problem = solution.problem
    p = goal.exponent
    shear_modulus = problem.material.shear_modulus_pa
    load = zeros(dof_count(problem))
    # 큰 수를 피하려고 응력을 기준 크기 s_ref (점들의 최대)로 나눠 쌓는다.
    stresses = Tuple{Int, Matrix{Float64}, Float64, Float64, Matrix{Float64}}[]
    total_volume = for_each_goal_point(goal, problem) do position, rule, point, weight
        element_displacement = element_displacement_matrix(solution.u, problem.element_dofs[position])
        gradients = rule.shape_gradients[point]
        strain = strain_measure(displacement_gradient(element_displacement, gradients), false)
        stress = second_piola_stress(problem.material, strain)
        push!(stresses, (position, gradients, weight, von_mises_stress(stress), stress))
    end
    reference_stress = maximum(entry[4] for entry in stresses)
    if reference_stress <= 0
        throw(ArgumentError("stress p-norm goal '$(goal.name)' has zero stress"))
    end
    scaled_sum = 0.0
    for (_, _, weight, stress_value, _) in stresses
        scaled_sum += weight * (stress_value / reference_stress)^p
    end
    value = reference_stress * (scaled_sum / total_volume)^(1 / p)
    for (position, gradients, weight, stress_value, stress) in stresses
        if stress_value <= 0
            continue
        end
        dofs = problem.element_dofs[position]
        deviator = stress - (stress[1, 1] + stress[2, 2] + stress[3, 3]) / 3 * Matrix{Float64}(I, 3, 3)
        # Q^{1−p} s^{p−1} / V = (s/Q)^{p−1} / V
        factor = weight * (stress_value / value)^(p - 1) / total_volume * 3 * shear_modulus / stress_value
        direction = gradients * deviator
        for a in 1:Q2_NODE_COUNT
            for i in 1:3
                load[dofs[3 * (a - 1) + i]] += factor * direction[a, i]
            end
        end
    end
    return value, load
end

"""
    evaluate_solid_goal(goal, solution, factorization) -> SolidGoalEvaluation

목표값 Q와 쌍대 해 z (K z = ∂Q/∂u)를 구한다. `factorization`은 `solve_linear`가 돌려준 강성 분해다.
"""
function evaluate_solid_goal(goal::SolidGoal, solution::SolidSolution, factorization)
    value, load = goal_value_and_load(goal, solution)
    dual = solve_factored(factorization, load)
    return SolidGoalEvaluation(value, load, dual)
end
