# 정적 고체 역학의 요소 계산과 조립이다 (전체 라그랑주 정식화).
# 선형 해석은 같은 식에서 F = I, E = ε, 기하 강성 0으로 둔 특별한 경우다.

"""
    SolidProblem

정적 해석 문제. 자유도 번호: 절점 n의 성분 i → 3(n − 1) + i.

- `element_dofs`: `mesh.active_elements` 순서로 요소마다 81 자유도.
- `penalty_stiffness`, `penalty_force`: 고정 조건의 벌칙 항 K_pen u = f_pen.
- `external_force`: 면 하중과 체적력의 등가 절점 힘 (N).
- `boundary_faces`: 고정과 하중을 준 평면 (defeaturing 영향 추정이 이 면에 닿는 특징을 가려낸다).
"""
struct SolidProblem
    mesh::SolidMesh
    material::LinearElastic
    rules::Vector{ElementQuadrature}
    element_dofs::Vector{Vector{Int}}
    penalty_stiffness::SparseMatrixCSC{Float64, Int}
    penalty_force::Vector{Float64}
    external_force::Vector{Float64}
    boundary_faces::Vector{FaceSelector}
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
                 subdivision_depth=3, fictitious_weight=1e-6)

적분점, 벌칙 항, 외력 벡터를 미리 만든다.

외력: f_ai = ∫_Γ N_a tᵢ dA (면 하중) + ∫_Ω ρ gᵢ N_a dV (중력).
"""
function SolidProblem(mesh::SolidMesh, material::LinearElastic;
                      supports::Vector{FixedSupport}=FixedSupport[],
                      loads::Vector{SurfaceLoad}=SurfaceLoad[],
                      gravity_m_s2=(0.0, 0.0, 0.0),
                      penalty_factor::Real=1e4,
                      subdivision_depth::Integer=3,
                      fictitious_weight::Real=1e-6)
    if isempty(supports)
        throw(ArgumentError("at least one fixed support is needed to remove rigid body motion"))
    end
    gravity = point3(gravity_m_s2)
    if material.density_kg_m3 <= 0 && any(!iszero, gravity)
        throw(ArgumentError("gravity requires a positive mass density"))
    end
    if !isfinite(penalty_factor) || penalty_factor <= 0
        throw(ArgumentError("penalty factor must be finite and positive"))
    end
    if any(load -> !all(isfinite, load.traction_pa), loads)
        throw(ArgumentError("traction must be finite"))
    end
    check_rigid_modes(mesh, supports)
    rules = mesh_quadrature(mesh; subdivision_depth=subdivision_depth, fictitious_weight=fictitious_weight)
    element_dofs = [element_dof_list(mesh, element) for element in mesh.active_elements]
    N = 3 * mesh.node_count

    # 고정 조건의 벌칙 항: K_pen[(a,i),(b,i)] = β ∫ N_a N_b dA, f_pen[(a,i)] = β ∫ N_a gᵢ dA.
    penalty_pa_m = penalty_factor * material.youngs_modulus_pa / mesh.element_size_m
    rows = Int[]
    columns = Int[]
    entries = Float64[]
    penalty_force = zeros(N)
    for support in supports
        face = support.face
        for point in eachindex(face.weights_m2)
            dofs = element_dofs[face.element_positions[point]]
            values = face.shape_values[point]
            weight = penalty_pa_m * face.weights_m2[point]
            for i in support.components
                for a in 1:Q2_NODE_COUNT
                    row = dofs[3 * (a - 1) + i]
                    penalty_force[row] += weight * values[a] * support.displacement_m[i]
                    for b in 1:Q2_NODE_COUNT
                        push!(rows, row)
                        push!(columns, dofs[3 * (b - 1) + i])
                        push!(entries, weight * values[a] * values[b])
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
                    external_force[dofs[3 * (a - 1) + i]] += face.weights_m2[point] * values[a] * load.traction_pa[i]
                end
            end
        end
    end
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
    boundary_faces = FaceSelector[]
    for support in supports
        push!(boundary_faces, support.face.selector)
    end
    for load in loads
        push!(boundary_faces, load.face.selector)
    end
    return SolidProblem(mesh, material, rules, element_dofs, penalty_stiffness, penalty_force, external_force,
                        boundary_faces)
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

# 면을 공유하는 활성 요소의 연결 성분을 찾는다. 모서리나 점 접촉만으로는 강체 회전을 막지 못한다.
function solid_components(mesh)
    positions = zeros(Int, length(mesh.state))
    for (position, element) in enumerate(mesh.active_elements)
        positions[element] = position
    end
    strides = (1, mesh.dims[1], mesh.dims[1] * mesh.dims[2])
    labels = zeros(Int, length(mesh.active_elements))
    count = 0
    pending = Int[]
    for start in eachindex(labels)
        if labels[start] != 0
            continue
        end
        count += 1
        labels[start] = count
        push!(pending, start)
        while !isempty(pending)
            position = pop!(pending)
            element = mesh.active_elements[position]
            indices = element_indices(mesh, element)
            for axis in 1:3
                for sign in (-1, 1)
                    neighbor_index = indices[axis] + sign
                    if neighbor_index < 0 || neighbor_index >= mesh.dims[axis]
                        continue
                    end
                    neighbor = positions[element + sign * strides[axis]]
                    if neighbor != 0 && labels[neighbor] == 0
                        labels[neighbor] = count
                        push!(pending, neighbor)
                    end
                end
            end
        end
    end
    return labels, count
end

# 지지면에 강체 변위 u = b + ω × x를 대입한다. 6개 모드가 모두 구속된 경우에만
# 성분별 ∫ Rᵀ R dA가 정칙이다. 좌표와 면적을 각각 대표 길이와 요소 크기로 무차원화한다.
function check_rigid_modes(mesh, supports)
    labels, count = solid_components(mesh)
    gram = [zeros(6, 6) for component in 1:count]
    for support in supports
        if isempty(support.components) || !all(axis -> 1 <= axis <= 3, support.components) || !allunique(support.components)
            throw(ArgumentError("support components must be a nonempty subset of 1, 2, 3"))
        end
        if !all(isfinite, support.displacement_m)
            throw(ArgumentError("support displacement must be finite"))
        end
        face = support.face
        # 잘린 면의 모멘트 맞춤 구적은 부호 있는 가중치를 갖는다. 면적은 합으로 검사한다.
        area = face_area(face)
        if !isfinite(area) || area <= 0
            throw(ArgumentError("support needs a positive finite area"))
        end
        for point in eachindex(face.weights_m2)
            position = face.element_positions[point]
            weight = face.weights_m2[point] / mesh.element_size_m^2
            if !isfinite(weight) || !checkbounds(Bool, labels, position)
                throw(ArgumentError("invalid support integration point"))
            end
            cell = element_indices(mesh, mesh.active_elements[position])
            shape = face.shape_values[point]
            x, y, z = ntuple(3) do axis
                offset = 0.0
                for node in 1:Q2_NODE_COUNT
                    local_index = ((node - 1) ÷ 3^(axis - 1)) % 3
                    offset += 0.5 * local_index * shape[node]
                end
                (cell[axis] + offset - 0.5 * mesh.dims[axis]) / maximum(mesh.dims)
            end
            rows = ((1.0, 0.0, 0.0, 0.0, z, -y),
                    (0.0, 1.0, 0.0, -z, 0.0, x),
                    (0.0, 0.0, 1.0, y, -x, 0.0))
            block = gram[labels[position]]
            for axis in support.components
                row = rows[axis]
                for i in 1:6
                    for j in 1:6
                        block[i, j] += weight * row[i] * row[j]
                    end
                end
            end
        end
    end
    for (component, block) in enumerate(gram)
        constrained = rank(block)
        if constrained < 6
            throw(ArgumentError("solid component $(component) has $(6 - constrained) unconstrained rigid modes"))
        end
        if !isposdef(Symmetric(block))
            throw(ArgumentError("invalid rigid-mode energy on solid component $(component)"))
        end
    end
    return nothing
end
