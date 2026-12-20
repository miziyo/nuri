# 정적 평형 풀이: 선형 (한 번 풀기)과 큰 변형 (하중 증분 + 뉴턴 반복).

"""
    SolidSolution

정적 해. `u`는 절점 변위 (m), `nonlinear`는 큰 변형 해석 여부,
`load_steps`와 `newton_iterations`는 큰 변형 풀이의 하중 증분 수와 전체 뉴턴 반복 수 (선형이면 1, 1).
"""
struct SolidSolution
    problem::SolidProblem
    u::Vector{Float64}
    nonlinear::Bool
    load_steps::Int
    newton_iterations::Int
end

"""
    solve_linear(problem; solver=SkylineLDLT()) -> (solution, factorization)

작은 변형 평형식 K₀ u = f_ext + f_pen을 푼다. 분해는 자동 판단 (`assess_geometric_nonlinearity`)에서 다시 쓴다.
"""
function solve_linear(problem::SolidProblem; solver::AbstractLinearSolver=SkylineLDLT())
    zero_displacement = zeros(dof_count(problem))
    stiffness, _ = assemble_system(problem, zero_displacement, false)
    factorization = factorize_stiffness(solver, stiffness)
    u = solve_factored(factorization, problem.external_force .+ problem.penalty_force)
    return SolidSolution(problem, u, false, 1, 1), factorization
end

"""
    solve_large_deformation(problem; solver=SkylineLDLT(), initial_steps=1, max_iterations=20,
                    residual_tolerance=1e-8, max_cuts=10) -> SolidSolution

큰 변형 (기하 비선형) 평형 r(u, λ) = f_int(u) − λ f_ext = 0을 λ = 0 → 1로 증분하며 푼다.
증분마다 뉴턴 반복 K_T(uᵏ) Δu = −r(uᵏ), uᵏ⁺¹ = uᵏ + Δu.

수렴: ‖r‖ ≤ tol (‖λ f_ext‖ + ‖f_pen‖). 반복이 `max_iterations`를 넘거나 발산하면
증분을 반으로 줄여 다시 푼다 (최대 `max_cuts`번). 4번 안에 수렴하면 다음 증분을 1.5배로 늘린다.
"""
function solve_large_deformation(problem::SolidProblem; solver::AbstractLinearSolver=SkylineLDLT(),
                         initial_steps::Integer=1, max_iterations::Integer=20,
                         residual_tolerance::Real=1e-8, max_cuts::Integer=10)
    u = zeros(dof_count(problem))
    if initial_steps <= 0 || max_iterations <= 0 || max_cuts < 0
        throw(ArgumentError("initial_steps and max_iterations must be positive and max_cuts nonnegative"))
    end
    if !isfinite(residual_tolerance) || residual_tolerance <= 0
        throw(ArgumentError("residual_tolerance must be positive and finite"))
    end
    load_factor = 0.0
    step_size = 1.0 / initial_steps
    load_steps = 0
    total_iterations = 0
    cuts = 0
    while load_factor < 1.0 - 1e-12
        target_factor = min(1.0, load_factor + step_size)
        trial = copy(u)
        reference_norm = target_factor * norm(problem.external_force) + norm(problem.penalty_force)
        converged = false
        iterations = 0
        while iterations < max_iterations
            stiffness, internal_force = assemble_system(problem, trial, true)
            residual = internal_force .- target_factor .* problem.external_force
            residual_norm = norm(residual)
            if !isfinite(residual_norm)
                break
            end
            if residual_norm <= residual_tolerance * max(reference_norm, eps())
                converged = true
                break
            end
            iterations += 1
            correction = solve_factored(factorize_stiffness(solver, stiffness), -residual)
            trial .+= correction
        end
        total_iterations += iterations
        if converged
            u = trial
            load_factor = target_factor
            load_steps += 1
            if iterations <= 4
                step_size = min(1.0, 1.5 * step_size)
            end
        else
            cuts += 1
            if cuts > max_cuts
                throw(ErrorException("large deformation solve did not converge at load factor $(target_factor) after $(max_cuts) step cuts"))
            end
            step_size /= 2
        end
    end
    return SolidSolution(problem, u, true, load_steps, total_iterations)
end

"""
    nodal_displacements(solution) -> Matrix{Float64}

절점 변위 (node_count × 3, m).
"""
function nodal_displacements(solution::SolidSolution)
    return transpose(reshape(solution.u, 3, :)) |> collect
end

"""
    max_displacement(solution) -> (magnitude_m, node)

쓰이는 절점 가운데 |u|가 가장 큰 값과 절점 번호.
"""
function max_displacement(solution::SolidSolution)
    displacements = nodal_displacements(solution)
    best = 0.0
    best_node = 1
    for node in 1:size(displacements, 1)
        magnitude = sqrt(displacements[node, 1]^2 + displacements[node, 2]^2 + displacements[node, 3]^2)
        if magnitude > best
            best = magnitude
            best_node = node
        end
    end
    return best, best_node
end

"""
    displacement_at(solution, point) -> Point3

점 x의 변위 u(x) = Σ_a N_a(ξ) u_a (m). 점을 담는 쓰이는 요소에서 계산한다.
"""
function displacement_at(solution::SolidSolution, point)
    mesh = solution.problem.mesh
    x = point3(point)
    h = mesh.element_size_m
    indices = ntuple(axis -> clamp(floor(Int, (x[axis] - mesh.origin[axis]) / h), 0, mesh.dims[axis] - 1), 3)
    element = element_number(mesh.dims, indices[1], indices[2], indices[3])
    position = findfirst(==(element), mesh.active_elements)
    if position === nothing
        throw(ArgumentError("point $(x) is not in an element that overlaps the shape"))
    end
    corner = element_lower_corner(mesh, element)
    reference = ntuple(axis -> 2 * (x[axis] - corner[axis]) / h - 1, 3)
    values, _ = q2_shape(reference[1], reference[2], reference[3], h)
    dofs = solution.problem.element_dofs[position]
    result = zeros(3)
    for a in 1:Q2_NODE_COUNT
        for i in 1:3
            result[i] += values[a] * solution.u[dofs[3 * (a - 1) + i]]
        end
    end
    return (result[1], result[2], result[3])
end

"""
    max_von_mises(solution) -> Float64

형상 안 적분점의 최대 von Mises 응력 (Pa). 큰 변형이면 Cauchy 응력 σ = P Fᵀ / det F를 쓴다.
"""
function max_von_mises(solution::SolidSolution)
    problem = solution.problem
    best = 0.0
    identity3 = Matrix{Float64}(I, 3, 3)
    for (position, rule) in enumerate(problem.rules)
        element_displacement = element_displacement_matrix(solution.u, problem.element_dofs[position])
        for point in eachindex(rule.weights_m3)
            if !rule.is_physical[point]
                continue
            end
            displacement_grad = displacement_gradient(element_displacement, rule.shape_gradients[point])
            stress = second_piola_stress(problem.material, strain_measure(displacement_grad, solution.nonlinear))
            if solution.nonlinear
                deformation_grad = identity3 + displacement_grad
                stress = deformation_grad * stress * transpose(deformation_grad) / det(deformation_grad)
            end
            best = max(best, von_mises_stress(stress))
        end
    end
    return best
end
