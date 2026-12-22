# 정적 고체 역학의 요소 계산과 조립이다 (전체 라그랑주 정식화).
# 선형 해석은 같은 식에서 F = I, E = ε, 기하 강성 0으로 둔 특별한 경우다.

"""
    SolidProblem

정적 해석 문제. 자유도 번호: 절점 n의 성분 i → 3(n − 1) + i.

- `element_dofs`: `mesh.active_elements` 순서로 요소마다 81 자유도.
- `penalty_stiffness`, `penalty_force`: 고정 조건의 벌칙 항 K_pen u = f_pen.
- `external_force`: 면 하중과 체적력의 등가 절점 힘 (N).
- `hanging_map`: 걸린 절점을 큰 요소에 맞추는 행렬 T (`hanging_node_map`). 걸린 절점이 없으면 `nothing`.
- `boundary_faces`: 고정과 하중을 준 면 (defeaturing 영향 추정이 이 면에 닿는 특징을 가려낸다).
- `supports`: 고정 조건 (최대 응력에서 뺄 고정 면을 찾을 때 쓴다).
"""
struct SolidProblem
    mesh::SolidMesh
    material::LinearElastic
    rules::Vector{ElementQuadrature}
    element_dofs::Vector{Vector{Int}}
    penalty_stiffness::SparseMatrixCSC{Float64, Int}
    penalty_force::Vector{Float64}
    external_force::Vector{Float64}
    boundary_faces::Vector{SurfaceSelector}
    hanging_map::Union{Nothing, SparseMatrixCSC{Float64, Int}}
    supports::Vector{FixedSupport}
end

dof_count(problem::SolidProblem) = 3 * problem.mesh.node_count

function element_dof_list(mesh::SolidMesh, element::Integer)
    dofs = Vector{Int}(undef, 3 * Q2_NODE_COUNT)
    for (a, node) in enumerate(element_nodes(mesh, element))
        for i in 1:3
            dofs[3 * (a - 1) + i] = 3 * (node - 1) + i
        end
    end
    return dofs
end

"""
    SolidProblem(mesh, material; supports, loads, gravity_m_s2=(0,0,0), penalty_factor=1e4,
                 subdivision_depth=DEFAULT_SUBDIVISION_DEPTH, fictitious_weight=DEFAULT_FICTITIOUS_WEIGHT)

적분점, 벌칙 항, 외력 벡터를 미리 만든다.

외력: f_ai = ∫_Γ N_a tᵢ dA (면 하중) + ∫_Ω ρ gᵢ N_a dV (중력).
"""
function SolidProblem(mesh::SolidMesh, material::LinearElastic;
                      supports::Vector{FixedSupport}=FixedSupport[],
                      loads::Vector{SurfaceLoad}=SurfaceLoad[],
                      gravity_m_s2=(0.0, 0.0, 0.0),
                      penalty_factor::Real=1e4,
                      subdivision_depth::Integer=DEFAULT_SUBDIVISION_DEPTH,
                      fictitious_weight::Real=DEFAULT_FICTITIOUS_WEIGHT)
    if isempty(supports)
        throw(ArgumentError("at least one fixed support is needed to remove rigid body motion"))
    end
    rules = mesh_quadrature(mesh; subdivision_depth=subdivision_depth, fictitious_weight=fictitious_weight)
    element_dofs = [element_dof_list(mesh, element) for element in mesh.active_elements]
    N = 3 * mesh.node_count

    # 고정 조건의 벌칙 항: K_pen[(a,i),(b,i)] = β ∫ N_a N_b dA, f_pen[(a,i)] = β ∫ N_a gᵢ dA, β = (벌칙 계수) E / h_e.
    rows = Int[]
    columns = Int[]
    entries = Float64[]
    penalty_force = zeros(N)
    for support in supports
        face = support.face
        # 굽은 면은 요소마다 적분점이 많으므로 ∫ N_a N_b dA를 요소마다 먼저 더한다.
        element_integrals = Dict{Int, Matrix{Float64}}()
        for point in eachindex(face.weights_m2)
            position = face.element_positions[point]
            dofs = element_dofs[position]
            values = face.shape_values[point]
            penalty_pa_m = penalty_factor * material.youngs_modulus_pa / element_size(mesh, mesh.active_elements[position])
            weight = penalty_pa_m * face.weights_m2[point]
            integral = get!(() -> zeros(Q2_NODE_COUNT, Q2_NODE_COUNT), element_integrals, position)
            for b in 1:Q2_NODE_COUNT
                for a in 1:Q2_NODE_COUNT
                    integral[a, b] += weight * values[a] * values[b]
                end
            end
            for i in support.components
                for a in 1:Q2_NODE_COUNT
                    penalty_force[dofs[3 * (a - 1) + i]] += weight * values[a] * support.displacement_m[i]
                end
            end
        end
        for position in sort!(collect(keys(element_integrals)))
            dofs = element_dofs[position]
            integral = element_integrals[position]
            for i in support.components
                for b in 1:Q2_NODE_COUNT
                    for a in 1:Q2_NODE_COUNT
                        push!(rows, dofs[3 * (a - 1) + i])
                        push!(columns, dofs[3 * (b - 1) + i])
                        push!(entries, integral[a, b])
                    end
                end
            end
        end
    end
    penalty_stiffness = sparse(rows, columns, entries, N, N)

    # 외력 벡터.
    external_force = zeros(N)
    for load in loads
        face = load.face
        for point in eachindex(face.weights_m2)
            dofs = element_dofs[face.element_positions[point]]
            values = face.shape_values[point]
            for a in 1:Q2_NODE_COUNT
                for i in 1:3
                    external_force[dofs[3 * (a - 1) + i]] += face.weights_m2[point] * values[a] * load.traction_pa[point][i]
                end
            end
        end
    end
    gravity = point3(gravity_m_s2)
    if material.density_kg_m3 > 0 && any(gravity .!= 0)
        for (position, rule) in enumerate(rules)
            dofs = element_dofs[position]
            # 경계 요소의 맞춘 가중치는 형상 안 부피를 이미 나타내므로 모든 점을 쓴다 (밖 부분은 α배로 작다).
            for point in eachindex(rule.weights_m3)
                mass_kg = material.density_kg_m3 * rule.weights_m3[point]
                values = rule.shape_values[point]
                for a in 1:Q2_NODE_COUNT
                    for i in 1:3
                        external_force[dofs[3 * (a - 1) + i]] += mass_kg * gravity[i] * values[a]
                    end
                end
            end
        end
    end
    boundary_faces = SurfaceSelector[]
    for support in supports
        push!(boundary_faces, support.face.selector)
    end
    for load in loads
        push!(boundary_faces, load.face.selector)
    end
    return SolidProblem(mesh, material, rules, element_dofs, penalty_stiffness, penalty_force, external_force,
                        boundary_faces, hanging_node_map(mesh), supports)
end

"""
    hanging_node_map(mesh) -> Union{Nothing, SparseMatrixCSC}

걸린 절점까지 채우는 N × N 행렬 T. 걸리지 않은 자유도는 T_jj = 1이고, 걸린 절점의 행은 큰 요소 절점의 가중치다.
걸린 자유도의 열은 0이다. 걸리지 않은 자유도의 값 v에서 이어진 변위장은 u = T v다. 걸린 절점이 없으면 `nothing`.
"""
function hanging_node_map(mesh::SolidMesh)
    if isempty(mesh.hanging_nodes)
        return nothing
    end
    rows = Int[]
    columns = Int[]
    entries = Float64[]
    for node in 1:mesh.node_count
        for (master, weight) in get(mesh.hanging_nodes, node, ((node, 1.0),)), i in 1:3
            push!(rows, 3 * (node - 1) + i)
            push!(columns, 3 * (master - 1) + i)
            push!(entries, weight)
        end
    end
    return sparse(rows, columns, entries, 3 * mesh.node_count, 3 * mesh.node_count)
end

# 이어진 변위장에서만 본 잔차 Tᵀ r. 걸린 절점의 힘은 큰 요소의 절점으로 옮긴다.
free_residual(problem::SolidProblem, residual) = problem.hanging_map === nothing ? residual : transpose(problem.hanging_map) * residual

"""
    HangingFactorization(factorization, hanging_map)

이어진 변위장에서의 분해. K̂ = Tᵀ K T + (걸린 자유도의 대각 s)를 분해하고, 풀 때는 u = T K̂⁻¹ Tᵀ f를 돌려준다.
s > 0이라 음의 피벗 수는 걸리지 않은 자유도의 것과 같다.
"""
struct HangingFactorization{F}
    factorization::F
    hanging_map::SparseMatrixCSC{Float64, Int}
end

function solve_factored(factorization::HangingFactorization, rhs::AbstractVector)
    hanging_map = factorization.hanging_map
    return hanging_map * solve_factored(factorization.factorization, transpose(hanging_map) * rhs)
end

negative_pivot_count(factorization::HangingFactorization) = negative_pivot_count(factorization.factorization)

"""
    factorize_system(solver, problem, stiffness) -> factorization

강성 행렬을 분해한다. 크기가 다른 요소가 섞인 격자면 걸린 절점을 없앤 행렬을 분해한다 (`HangingFactorization`).
"""
function factorize_system(solver::AbstractLinearSolver, problem::SolidProblem, stiffness::SparseMatrixCSC)
    hanging_map = problem.hanging_map
    if hanging_map === nothing
        return factorize_stiffness(solver, stiffness)
    end
    scale = maximum(abs, diag(stiffness))
    is_hanging = [hanging_map[dof, dof] == 0 for dof in axes(hanging_map, 1)]
    reduced = transpose(hanging_map) * stiffness * hanging_map + spdiagm(0 => scale .* is_hanging)
    return HangingFactorization(factorize_stiffness(solver, reduced), hanging_map)
end

"""
    displacement_gradient(element_displacement, gradients) -> Matrix

H_ij = ∂uᵢ/∂X_j = Σ_a u_ai ∂N_a/∂X_j. `element_displacement`는 27×3 행렬이다.
"""
function displacement_gradient(element_displacement::AbstractMatrix, gradients::AbstractMatrix)
    return transpose(element_displacement) * gradients
end

"""
    strain_measure(H, nonlinear) -> Matrix

선형: ε = (H + Hᵀ)/2. 큰 변형: Green–Lagrange E = (H + Hᵀ + HᵀH)/2.
"""
function strain_measure(displacement_grad::AbstractMatrix, nonlinear::Bool)
    strain = (displacement_grad + transpose(displacement_grad)) / 2
    if nonlinear
        strain += transpose(displacement_grad) * displacement_grad / 2
    end
    return strain
end

# 등방 재료의 Voigt 행렬 D (순서 11, 22, 33, 23, 13, 12, 전단은 공학 변형률 2E).
function voigt_elasticity(material::LinearElastic)
    lame_lambda = material.lame_lambda_pa
    shear_modulus = material.shear_modulus_pa
    D = zeros(6, 6)
    for i in 1:3
        for j in 1:3
            D[i, j] = lame_lambda
        end
        D[i, i] += 2 * shear_modulus
        D[i + 3, i + 3] = shear_modulus
    end
    return D
end

"""
    element_force_and_tangent(material, rule, element_displacement, nonlinear) -> (f_int, K_T)

요소 내력과 접선 강성 (전체 라그랑주, St. Venant–Kirchhoff):

    F = I + H,  E = (FᵀF − I)/2,  S = λ tr(E) I + 2μE,  P = F S
    f_ai = Σ_q w_q Σ_J P_iJ ∂N_a/∂X_J
    K = Σ_q w_q [Bᵀ D B + (∇N S ∇Nᵀ) ⊗ I]

B는 δE = sym(Fᵀ ∇δu)의 Voigt 행렬이다. 선형이면 F = I, E = ε, 두 번째 (기하) 항이 없다.
"""
function element_force_and_tangent(material::LinearElastic, rule::ElementQuadrature,
                                   element_displacement::AbstractMatrix, nonlinear::Bool)
    dof_total = 3 * Q2_NODE_COUNT
    force = zeros(dof_total)
    tangent = zeros(dof_total, dof_total)
    D = voigt_elasticity(material)
    B = zeros(6, dof_total)
    DB = zeros(6, dof_total)
    identity3 = Matrix{Float64}(I, 3, 3)
    for point in eachindex(rule.weights_m3)
        weight = rule.weights_m3[point]
        gradients = rule.shape_gradients[point]
        displacement_grad = displacement_gradient(element_displacement, gradients)
        deformation_grad = nonlinear ? identity3 + displacement_grad : identity3
        stress = second_piola_stress(material, strain_measure(displacement_grad, nonlinear))
        first_piola = deformation_grad * stress
        # 내력: f_ai = w Σ_J P_iJ ∂N_a/∂X_J.
        point_force = gradients * transpose(first_piola)
        for a in 1:Q2_NODE_COUNT
            for i in 1:3
                force[3 * (a - 1) + i] += weight * point_force[a, i]
            end
        end
        # B 행렬: δE^{(a,i)}_JL = (F_iJ N_a,L + F_iL N_a,J)/2, Voigt 전단은 2δE.
        for a in 1:Q2_NODE_COUNT
            for i in 1:3
                column = 3 * (a - 1) + i
                B[1, column] = deformation_grad[i, 1] * gradients[a, 1]
                B[2, column] = deformation_grad[i, 2] * gradients[a, 2]
                B[3, column] = deformation_grad[i, 3] * gradients[a, 3]
                B[4, column] = deformation_grad[i, 2] * gradients[a, 3] + deformation_grad[i, 3] * gradients[a, 2]
                B[5, column] = deformation_grad[i, 1] * gradients[a, 3] + deformation_grad[i, 3] * gradients[a, 1]
                B[6, column] = deformation_grad[i, 1] * gradients[a, 2] + deformation_grad[i, 2] * gradients[a, 1]
            end
        end
        # 재료 강성 K += w Bᵀ D B (임시 배열 없이 곱한다).
        mul!(DB, D, B)
        mul!(tangent, transpose(B), DB, weight, 1.0)
        if nonlinear
            # 기하 (초기 응력) 강성: K_{ai,bi} += w ∇N_a · S ∇N_b.
            geometric = gradients * stress * transpose(gradients)
            for b in 1:Q2_NODE_COUNT
                for a in 1:Q2_NODE_COUNT
                    value = weight * geometric[a, b]
                    for i in 1:3
                        tangent[3 * (a - 1) + i, 3 * (b - 1) + i] += value
                    end
                end
            end
        end
    end
    return force, tangent
end

function element_displacement_matrix(u::AbstractVector, dofs::Vector{Int})
    element_displacement = zeros(Q2_NODE_COUNT, 3)
    for a in 1:Q2_NODE_COUNT
        for i in 1:3
            element_displacement[a, i] = u[dofs[3 * (a - 1) + i]]
        end
    end
    return element_displacement
end

"""
    assemble_system(problem, u, nonlinear) -> (K_T, f_int)

전체 접선 강성 K_T = Σ_e K_e + K_pen와 내력 f_int = Σ_e f_e + K_pen u − f_pen.
평형식은 r(u) = f_int(u) − λ f_ext = 0이다.
선형 해석에서 안 요소는 모두 같은 강성을 가지므로 한 번만 계산한다.
"""
function assemble_system(problem::SolidProblem, u::AbstractVector, nonlinear::Bool)
    N = dof_count(problem)
    entries_per_element = (3 * Q2_NODE_COUNT)^2
    element_total = length(problem.rules)
    rows = Vector{Int}(undef, entries_per_element * element_total)
    columns = Vector{Int}(undef, entries_per_element * element_total)
    entries = Vector{Float64}(undef, entries_per_element * element_total)
    internal_force = zeros(N)
    linear_cache = IdDict{ElementQuadrature, Matrix{Float64}}()
    cursor = 0
    for (position, rule) in enumerate(problem.rules)
        dofs = problem.element_dofs[position]
        element_displacement = element_displacement_matrix(u, dofs)
        if !nonlinear && haskey(linear_cache, rule)
            # 선형: 같은 적분 규칙 (안 요소)이면 강성이 같다. 내력 = K_e u_e.
            tangent = linear_cache[rule]
            force = tangent * vec(transpose(element_displacement))
        else
            force, tangent = element_force_and_tangent(problem.material, rule, element_displacement, nonlinear)
            if !nonlinear
                linear_cache[rule] = tangent
            end
        end
        for local_column in eachindex(dofs)
            internal_force[dofs[local_column]] += force[local_column]
            for local_row in eachindex(dofs)
                cursor += 1
                rows[cursor] = dofs[local_row]
                columns[cursor] = dofs[local_column]
                entries[cursor] = tangent[local_row, local_column]
            end
        end
    end
    stiffness = sparse(rows, columns, entries, N, N) + problem.penalty_stiffness
    internal_force .+= problem.penalty_stiffness * u .- problem.penalty_force
    return stiffness, internal_force
end
