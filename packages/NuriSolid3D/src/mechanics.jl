# 정적 고체 역학의 요소 계산과 조립이다 (전체 라그랑주 정식화).
# 선형 해석은 같은 식에서 F = I, E = ε, 기하 강성 0으로 둔 특별한 경우다.

"""
    AppliedLoads(surface, gravity_m_s2, rotation, penalty_factor)

문제를 만들 때 준 하중: 표면력 `surface`, 중력, 회전, 고정의 벌칙 계수. 풀이는 더한 절점 힘을 쓰고, 이 값은 단면의 힘 (`section_forces`)이 하중의 자리를 볼 때 쓴다.
"""
struct AppliedLoads
    surface::Vector{SurfaceLoad}
    gravity_m_s2::Point3
    rotation::Union{Nothing, Rotation}
    penalty_factor::Float64
end

"""
    SolidProblem

정적 해석 문제. 자유도 번호: 절점 n의 성분 i → 3(n − 1) + i.

- `element_dofs`: `mesh.active_elements` 순서로 요소마다 81 자유도.
- `penalty_stiffness`, `penalty_force`: 고정 조건의 벌칙 항 K_pen u = f_pen.
- `external_force`: 면 하중과 체적력의 등가 절점 힘 (N).
- `hanging_map`: 걸린 절점을 큰 요소에 맞추는 행렬 T (`hanging_node_map`). 걸린 절점이 없으면 `nothing`.
- `boundary_faces`: 고정과 하중을 준 면 (defeaturing 영향 추정이 이 면에 닿는 특징을 가려낸다).
- `supports`: 고정 조건 (최대 응력에서 뺄 고정 면을 찾을 때 쓴다).
- `temperature_rise`: 응력이 없던 때보다 오른 온도 x -> ΔT (K). 온도 변화가 없으면 `nothing`.
- `thermal_pressures`, `thermal_force`: 적분점마다의 열 압력 (`thermal_pressure`)과 그 등가 절점 힘.
- `fictitious_weight`: 적분점 `rules`를 만들 때 쓴 형상 밖 가중치 α (질량에서 형상 밖 부분을 뺄 때 쓴다).
- `yield_curve`: 소성 재료의 항복 응력 (`YieldCurve`). 탄성이면 `nothing`. 소성은 `solve_plastic`만 푼다.
- `loads`: 준 하중 (`AppliedLoads`).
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
    fictitious_weight::Float64
    temperature_rise::Any
    thermal_pressures::Union{Nothing, Vector{Vector{Float64}}}
    thermal_force::Vector{Float64}
    yield_curve::Union{Nothing, YieldCurve}
    loads::AppliedLoads
end

SolidProblem(mesh, material, rules, element_dofs, penalty_stiffness, penalty_force, external_force, boundary_faces, hanging_map, supports, fictitious_weight) =
    SolidProblem(mesh, material, rules, element_dofs, penalty_stiffness, penalty_force, external_force, boundary_faces, hanging_map, supports,
                 fictitious_weight, nothing, nothing, zeros(length(external_force)), nothing, AppliedLoads(SurfaceLoad[], (0.0, 0.0, 0.0), nothing, 0.0))

# 점 x의 열 압력 (Pa).
function thermal_pressure_at(problem::SolidProblem, x)::Float64
    if problem.temperature_rise === nothing
        return 0.0
    end
    return thermal_pressure(problem.material, problem.temperature_rise(x))
end

# 선형 평형식의 하중: 외력 + 온도 변화 + 정해진 변위.
linear_load(problem::SolidProblem) = problem.external_force .+ problem.thermal_force .+ problem.penalty_force

# 형상, 재료, 고정이 같은 문제인지. 하중만 다르면 한쪽의 정적 해를 다른 쪽의 하중을 받은 상태로 쓸 수 있다.
is_same_structure(first::SolidProblem, second::SolidProblem) =
    first === second || (first.mesh === second.mesh && first.material == second.material &&
                         first.penalty_stiffness == second.penalty_stiffness && first.penalty_force == second.penalty_force &&
                         first.thermal_force == second.thermal_force)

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
    SolidProblem(mesh, material; supports, loads, gravity_m_s2=(0,0,0), rotation=nothing, temperature_rise=nothing, penalty_factor=1e4,
                 subdivision_depth=DEFAULT_SUBDIVISION_DEPTH, fictitious_weight=DEFAULT_FICTITIOUS_WEIGHT (소성이면 PLASTIC_FICTITIOUS_WEIGHT), previous=nothing,
                 allow_free=false, yield_curve=nothing)

적분점, 벌칙 항, 외력 벡터를 미리 만든다.
`previous`에 요소를 나누기 전의 문제를 주면 바뀌지 않은 요소의 적분점을 다시 쓴다 (`mesh_quadrature`).
고정이 없으면 정적 해가 정해지지 않으므로 오류를 낸다. 진동 해석은 고정이 없어도 되므로 `allow_free=true`를 준다.

외력: f_ai = ∫_Γ N_a tᵢ dA (면 하중) + ∫_Ω ρ (gᵢ + ω² r⊥ᵢ) N_a dV (중력과 `rotation`의 원심력).
`temperature_rise`는 온도 변화 (`TemperatureRise` 또는 함수 x -> ΔT)다.
"""
function SolidProblem(mesh::SolidMesh, material::LinearElastic;
                      supports::Vector{FixedSupport}=FixedSupport[],
                      loads::Vector{SurfaceLoad}=SurfaceLoad[],
                      gravity_m_s2=(0.0, 0.0, 0.0),
                      rotation::Union{Nothing, Rotation}=nothing, temperature_rise=nothing,
                      penalty_factor::Real=1e4,
                      subdivision_depth::Integer=DEFAULT_SUBDIVISION_DEPTH,
                      yield_curve::Union{Nothing, YieldCurve}=nothing,
                      fictitious_weight::Real=default_fictitious_weight(yield_curve !== nothing),
                      previous::Union{Nothing, SolidProblem}=nothing, allow_free::Bool=false)
    if isempty(supports) && !allow_free
        throw(ArgumentError("at least one fixed support is needed to remove rigid body motion"))
    end
    rules = mesh_quadrature(mesh; subdivision_depth=subdivision_depth, fictitious_weight=fictitious_weight,
                            previous=previous === nothing ? nothing : (previous.mesh, previous.rules), has_plasticity=yield_curve !== nothing)
    element_dofs = [element_dof_list(mesh, element) for element in mesh.active_elements]
    N = 3 * mesh.node_count

    # 고정 조건의 벌칙 항: K_pen[(a,i),(b,i)] = β ∫ N_a N_b dA, f_pen[(a,i)] = β ∫ N_a gᵢ dA, β = (벌칙 계수) E / h_e.
    # 법선만 고정하면 K_pen[(a,i),(b,j)] = β ∫ nᵢ nⱼ N_a N_b dA다.
    rows = Int[]
    columns = Int[]
    entries = Float64[]
    penalty_force = zeros(N)
    for support in supports
        face = support.face
        if support.along_normal
            add_normal_penalty!(rows, columns, entries, penalty_force, support, mesh, element_dofs, penalty_factor * material.youngs_modulus_pa)
            continue
        end
        # 굽은 면은 요소마다 적분점이 많으므로 ∫ N_a N_b dA를 요소마다 먼저 더한다.
        element_integrals = Dict{Int, Matrix{Float64}}()
        for point in eachindex(face.weights_m2)
            position = face.element_positions[point]
            dofs = element_dofs[position]
            values = face.shape_values[point]
            penalty_pa_m = support_penalty(face.selector, penalty_factor, material.youngs_modulus_pa, element_size(mesh, mesh.active_elements[position]))
            weight = penalty_pa_m * face.weights_m2[point]
            integral = get!(() -> zeros(Q2_NODE_COUNT, Q2_NODE_COUNT), element_integrals, position)
            BLAS.ger!(weight, values, values, integral)
            for i in support.components
                for a in 1:Q2_NODE_COUNT
                    penalty_force[dofs[3 * (a - 1) + i]] += weight * values[a] * support.displacement_m[i]
                end
            end
        end
        entry_count = length(entries) + length(element_integrals) * length(support.components) * Q2_NODE_COUNT^2
        foreach(list -> sizehint!(list, entry_count), (rows, columns, entries))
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
    if material.density_kg_m3 <= 0 && rotation !== nothing && rotation.speed_rad_s != 0
        throw(ArgumentError("a rotating body needs the material density"))
    end
    if material.density_kg_m3 > 0 && (any(gravity .!= 0) || rotation !== nothing)
        for (position, rule) in enumerate(rules)
            dofs = element_dofs[position]
            # 경계 요소의 맞춘 가중치는 형상 안 부피를 이미 나타내므로 모든 점을 쓴다 (밖 부분은 α배로 작다).
            for point in eachindex(rule.weights_m3)
                mass_kg = material.density_kg_m3 * rule.weights_m3[point]
                values = rule.shape_values[point]
                place = reference_to_physical(mesh, mesh.active_elements[position], rule.reference_points[point])
                acceleration = add3(gravity, centrifugal_acceleration(rotation, place))
                for a in 1:Q2_NODE_COUNT
                    for i in 1:3
                        external_force[dofs[3 * (a - 1) + i]] += mass_kg * acceleration[i] * values[a]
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
    applied = AppliedLoads(loads, gravity, rotation, Float64(penalty_factor))
    if temperature_rise === nothing
        return SolidProblem(mesh, material, rules, element_dofs, penalty_stiffness, penalty_force, external_force,
                            boundary_faces, hanging_node_map(mesh), supports, Float64(fictitious_weight), nothing, nothing, zeros(N), yield_curve, applied)
    end
    pressures = thermal_pressures(mesh, material, rules, temperature_rise)
    return SolidProblem(mesh, material, rules, element_dofs, penalty_stiffness, penalty_force, external_force,
                        boundary_faces, hanging_node_map(mesh), supports, Float64(fictitious_weight),
                        temperature_rise, pressures, thermal_force(mesh.node_count, element_dofs, rules, pressures), yield_curve, applied)
end

# 법선 방향만 고정하는 벌칙 항. 굽은 면에서는 적분점마다 법선이 달라 세 성분이 서로 이어진다.
function add_normal_penalty!(rows, columns, entries, penalty_force, support::FixedSupport, mesh::SolidMesh, element_dofs, penalty_pa)
    face = support.face
    element_matrices = Dict{Int, Matrix{Float64}}()
    for point in eachindex(face.weights_m2)
        position = face.element_positions[point]
        weight = penalty_pa / element_size(mesh, mesh.active_elements[position]) * face.weights_m2[point]
        # 법선 방향 변위 n · u = Σ_a Σ_i (N_a nᵢ) u_ai
        normal_values = vec([values * component for component in face.normals[point], values in face.shape_values[point]])
        matrix = get!(() -> zeros(3 * Q2_NODE_COUNT, 3 * Q2_NODE_COUNT), element_matrices, position)
        BLAS.ger!(weight, normal_values, normal_values, matrix)
        view(penalty_force, element_dofs[position]) .+= weight * dot3(face.normals[point], support.displacement_m) .* normal_values
    end
    for position in sort!(collect(keys(element_matrices)))
        dofs = element_dofs[position]
        for (b, column) in enumerate(dofs), (a, row) in enumerate(dofs)
            push!(rows, row)
            push!(columns, column)
            push!(entries, element_matrices[position][a, b])
        end
    end
    return nothing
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

이어진 변위장에서의 분해. K̂ = Tᵀ K T를 분해하고, 풀 때는 u = T K̂⁻¹ Tᵀ f를 돌려준다.
`hanging_map`은 `hanging_node_map`에서 걸리지 않은 자유도의 열만 남긴 것이다.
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

# `hanging_node_map`에서 걸리지 않은 자유도의 열만 남긴 행렬. 걸린 절점이 없으면 `nothing`
function free_dof_map(problem::SolidProblem)
    hanging_map = problem.hanging_map
    if hanging_map === nothing
        return nothing
    end
    return hanging_map[:, [dof for dof in axes(hanging_map, 2) if hanging_map[dof, dof] != 0]]
end

# 0이 아닌 자리가 같은 행렬을 되풀이해 분해하면 `plan` (`elimination_plan`)을 한 번 만들어 함께 쓴다.
function factorize_reduced(solver::AbstractLinearSolver, reduced::SparseMatrixCSC, free_map, plan=elimination_plan(solver, reduced))
    factorization = factorize_stiffness(solver, reduced, plan)
    return free_map === nothing ? factorization : HangingFactorization(factorization, free_map)
end

"""
    factorize_system(solver, problem, stiffness) -> factorization

강성 행렬을 분해한다. 크기가 다른 요소가 섞인 격자면 걸린 절점을 없앤 행렬을 분해한다 (`HangingFactorization`).
"""
function factorize_system(solver::AbstractLinearSolver, problem::SolidProblem, stiffness::SparseMatrixCSC)
    free_map = free_dof_map(problem)
    reduced = free_map === nothing ? stiffness : transpose(free_map) * stiffness * free_map
    return factorize_reduced(solver, reduced, free_map)
end

"""
    assemble_and_factorize(solver, problem, u, nonlinear) -> (factorization, f_int)

`assemble_system`과 `factorize_system`을 이은 것과 같다. 걸린 절점을 없앤 행렬을 바로 만들므로 (`assemble_reduced`) 메모리가 적게 든다.
"""
function assemble_and_factorize(solver::AbstractLinearSolver, problem::SolidProblem, u::AbstractVector, nonlinear::Bool)
    free_map = free_dof_map(problem)
    # 큰 행렬을 만들기 전에 앞에서 쓰고 버린 행렬과 분해의 메모리를 돌려받는다. 분해하기 전에도 같다.
    collect_garbage(problem)
    reduced, internal_force = assemble_reduced(problem, u, nonlinear, free_map)
    collect_garbage(problem)
    return factorize_reduced(solver, reduced, free_map), internal_force
end

# 이보다 자유도가 많으면 버린 메모리를 바로 돌려받는다 (한 번에 약 0.2 s).
const LARGE_SYSTEM = 100_000

function collect_garbage(problem::SolidProblem)
    if dof_count(problem) > LARGE_SYSTEM
        GC.gc()
    end
    return nothing
end

"""
    displacement_gradient(element_displacement, gradients) -> Matrix

H_ij = ∂uᵢ/∂X_j = Σ_a u_ai ∂N_a/∂X_j. `element_displacement`는 27×3 행렬이다.
"""
function displacement_gradient(element_displacement::AbstractMatrix, gradients::AbstractMatrix)
    result = zeros(promote_type(eltype(element_displacement), eltype(gradients)), 3, 3)
    for j in 1:3, i in 1:3
        slope = zero(eltype(result))
        @inbounds @simd for a in axes(gradients, 1)
            slope += element_displacement[a, i] * gradients[a, j]
        end
        result[i, j] = slope
    end
    return result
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
    element_force_and_tangent(material, rule, element_displacement, nonlinear, thermal_pressures=nothing) -> (f_int, K_T)

요소 내력과 접선 강성 (전체 라그랑주, St. Venant–Kirchhoff):

    F = I + H,  E = (FᵀF − I)/2,  S = λ tr(E) I + 2μE,  P = F S
    f_ai = Σ_q w_q Σ_J P_iJ ∂N_a/∂X_J
    K = Σ_q w_q [Bᵀ D B + (∇N S ∇Nᵀ) ⊗ I]

`thermal_pressures` (적분점마다의 p_T)를 주면 S에서 p_T I를 뺀다. 큰 변형에서만 준다: 선형에서는 온도 변화를 등가 힘 (`thermal_force`)으로 넣는다.
B는 δE = sym(Fᵀ ∇δu)의 Voigt 행렬이다. 선형이면 F = I, E = ε, 두 번째 (기하) 항이 없다.

`element_change` (바로 앞 뉴턴 반복이 바꾼 요소 변위 Δu)를 주면 기하 항의 S를 앞 반복에서 1차로 늘린 응력으로 바꾼다:

    S* = S(u) − C : (ΔHᵀ ΔH) / 2,   ΔH = ∂Δu/∂X

얇은 부품이 돌면 반복 도중의 E에 ΔHᵀΔH/2만큼 가짜 늘어남이 생기고, 그 응력이 기하 항을 크게 틀리게 한다. S*에는 그 몫이 없어서
뉴턴 반복이 크게 줄어든다 (Magisano, Leonetti, Garcea의 mixed integration point 방법). 내력은 그대로이므로 답은 바뀌지 않는다.
"""
function element_force_and_tangent(material::LinearElastic, rule::ElementQuadrature,
                                   element_displacement::AbstractMatrix, nonlinear::Bool, thermal_pressures=nothing;
                                   element_change::Union{Nothing, AbstractMatrix}=nothing)
    D = voigt_elasticity(material)
    function without_false_stretch(point, stress)
        change = displacement_gradient(element_change, rule.shape_gradients[point])
        return stress .- second_piola_stress(material, transpose(change) * change / 2, 0.0)
    end
    tangent_stress = element_change === nothing ? (_, stress) -> stress : without_false_stretch
    return element_force_and_tangent(rule, element_displacement, nonlinear; tangent_stress=tangent_stress) do point, displacement_grad
        thermal_pressure_pa = thermal_pressures === nothing ? 0.0 : thermal_pressures[point]
        return second_piola_stress(material, strain_measure(displacement_grad, nonlinear), thermal_pressure_pa), D
    end
end

"""
    element_force_and_tangent(point_response, rule, element_displacement, nonlinear) -> (f_int, K_T)

재료를 함수로 받는 형태. `point_response(적분점 번호, H)`는 응력 S (3×3)와 대칭인 접선 D (6×6, Voigt)를 준다.
`tangent_stress(적분점 번호, S)`는 기하 강성에 쓸 응력이다.
"""
function element_force_and_tangent(point_response, rule::ElementQuadrature, element_displacement::AbstractMatrix, nonlinear::Bool;
                                   tangent_stress=(_, stress) -> stress)
    point_count = length(rule.weights_m3)
    force = zeros(3, Q2_NODE_COUNT)
    # 적분점마다의 ∇N (27 × 3)과 그것에 w M을 곱한 것을 모아 행렬 곱 한 번으로 더한다. 캐시에 드는 만큼씩 모은다.
    (; slopes, weighted, blocks) = element_workspace()
    fill!(weighted, 0.0)
    fill!(blocks, 0.0)
    for point in 1:point_count
        slot = mod1(point, POINT_BATCH)
        weight = rule.weights_m3[point]
        gradients = rule.shape_gradients[point]
        copyto!(view(slopes, :, :, slot), gradients)
        displacement_grad = displacement_gradient(element_displacement, gradients)
        stress, D = point_response(point, displacement_grad)
        deformation = ntuple(i -> ntuple(j -> (i == j) + (nonlinear ? displacement_grad[i, j] : 0.0), Val(3)), Val(3))
        # 내력: f_ai = w Σ_J P_iJ ∂N_a/∂X_J.
        for J in 1:3, i in 1:3
            piola = weight * (deformation[i][1] * stress[1, J] + deformation[i][2] * stress[2, J] + deformation[i][3] * stress[3, J])
            @inbounds @simd for a in 1:Q2_NODE_COUNT
                force[i, a] += piola * gradients[a, J]
            end
        end
        geometric = nonlinear ? tangent_stress(point, stress) : nothing
        add_weighted_slopes!(view(weighted, :, :, :, slot), gradients, deformation, D, geometric, weight)
        if slot == POINT_BATCH || point == point_count
            add_slope_products!(blocks, slopes, weighted, slot)
            fill!(weighted, 0.0)
        end
    end
    return vec(force), tangent_from_blocks(blocks)
end

# 적분점을 한 번에 이만큼 모은다.
const POINT_BATCH = 32

# 요소 강성을 셈할 때 쓰는 배열. 요소마다 새로 만들지 않는다.
struct ElementWorkspace
    slopes::Array{Float64, 3}
    weighted::Array{Float64, 4}
    blocks::Matrix{Float64}
end

ElementWorkspace() = ElementWorkspace(zeros(Q2_NODE_COUNT, 3, POINT_BATCH), zeros(Q2_NODE_COUNT, length(COMPONENT_PAIRS), 3, POINT_BATCH),
                                      zeros(Q2_NODE_COUNT, Q2_NODE_COUNT * length(COMPONENT_PAIRS)))

# 태스크마다 하나씩 둔다. 그래서 여러 스레드가 함께 셈해도 섞이지 않는다.
element_workspace() = get!(ElementWorkspace, task_local_storage(), :nuri_solid3d_element_workspace)::ElementWorkspace

# 요소 강성에서 셈할 변위 성분의 쌍 (i ≤ k). 나머지는 대칭이다.
const COMPONENT_PAIRS = ((1, 1), (1, 2), (2, 2), (1, 3), (2, 3), (3, 3))
# 텐서 성분 (J, L)의 Voigt 번호
const VOIGT_NUMBER = ((1, 6, 5), (6, 2, 4), (5, 4, 3))

"""
    add_weighted_slopes!(weighted, gradients, deformation, D, geometric, weight)

한 적분점에서 `weighted[b, (i, k), J]` = w Σ_L M_iJkL ∂N_b/∂X_L. M은 변위 기울기가 변할 때 1차 Piola–Kirchhoff 응력의 변화다:

    M_iJkL = Σ_MN F_iM C_MJNL F_kN + δ_ik S_JL,   K_{ai,bk} = Σ_q w Σ_JL ∂N_a/∂X_J M_iJkL ∂N_b/∂X_L.

C는 `D`의 텐서 성분, S는 기하 강성에 쓸 응력 `geometric` (선형이면 `nothing`)이다. B 행렬로 쓴 Bᵀ D B와 같은 값이다.
"""
function add_weighted_slopes!(weighted, gradients::AbstractMatrix, deformation, D::AbstractMatrix, geometric, weight::Real)
    for (pair, (i, k)) in enumerate(COMPONENT_PAIRS), L in 1:3, J in 1:3
        value = 0.0
        for N in 1:3, M in 1:3
            value += deformation[i][M] * D[VOIGT_NUMBER[M][J], VOIGT_NUMBER[N][L]] * deformation[k][N]
        end
        if i == k && geometric !== nothing
            value += geometric[J, L]
        end
        value *= weight
        if value != 0
            @inbounds @simd for b in 1:Q2_NODE_COUNT
                weighted[b, pair, J] += value * gradients[b, L]
            end
        end
    end
    return weighted
end

# 모은 적분점 `count`개의 Σ_qJ ∇N_a[J] weighted[b, (i, k), J]를 `blocks[a, (b, (i, k))]`에 더한다.
function add_slope_products!(blocks::Matrix{Float64}, slopes::Array{Float64, 3}, weighted::Array{Float64, 4}, count::Integer)
    left = view(reshape(slopes, Q2_NODE_COUNT, :), :, 1:(3 * count))
    right = view(reshape(weighted, size(blocks, 2), :), :, 1:(3 * count))
    return mul!(blocks, left, transpose(right), 1.0, 1.0)
end

# 변위 성분의 쌍마다 모은 강성을 요소 강성 (81 × 81)의 자리에 옮기고 대칭인 자리를 채운다.
function tangent_from_blocks(blocks::Matrix{Float64})
    tangent = Matrix{Float64}(undef, 3 * Q2_NODE_COUNT, 3 * Q2_NODE_COUNT)
    for (pair, (i, k)) in enumerate(COMPONENT_PAIRS), b in 1:Q2_NODE_COUNT, a in 1:Q2_NODE_COUNT
        value = blocks[a, (pair - 1) * Q2_NODE_COUNT + b]
        tangent[3 * (a - 1) + i, 3 * (b - 1) + k] = value
        tangent[3 * (b - 1) + k, 3 * (a - 1) + i] = value
    end
    return tangent
end

function element_displacement_matrix(u::AbstractVector, dofs::Vector{Int})
    element_displacement = zeros(eltype(u), Q2_NODE_COUNT, 3)
    for a in 1:Q2_NODE_COUNT
        for i in 1:3
            element_displacement[a, i] = u[dofs[3 * (a - 1) + i]]
        end
    end
    return element_displacement
end

"""
    assemble_system(problem, u, nonlinear; load_factor=1) -> (K_T, f_int)

전체 접선 강성 K_T = Σ_e K_e + K_pen와 내력 f_int = Σ_e f_e + K_pen u − f_pen.
평형식은 r(u) = f_int(u) − λ f_ext = 0이다.
선형 해석에서 크기가 같은 안 요소는 모두 같은 강성을 가지므로 한 번만 계산한다.

큰 변형의 내력에는 온도 변화의 λ (`load_factor`)배가 들어 있다. 선형의 내력에는 온도 변화가 없다 (`linear_load`가 더한다).

걸린 절점도 자유도로 센 행렬이다. 분해할 행렬은 `assemble_reduced`가 만든다.
"""
function assemble_system(problem::SolidProblem, u::AbstractVector, nonlinear::Bool; load_factor::Real=1.0, element_response=nothing, old_matrix=nothing)
    mesh = problem.mesh
    element_nodes_of = [collect(element_nodes(mesh, element)) for element in mesh.active_elements]
    couplings = Vector{Union{Nothing, Matrix{Float64}}}(nothing, length(element_nodes_of))
    return assemble_elements(problem, u, nonlinear, element_nodes_of, couplings, mesh.node_count, problem.penalty_stiffness, load_factor, element_response, old_matrix)
end

"""
    free_element_nodes(mesh) -> (element_nodes_of, couplings, free_count)

걸린 절점을 없앤 행렬을 요소마다 더할 때 쓰는 번호. `element_nodes_of[e]`는 요소 e가 닿는 걸리지 않은 절점의 새 번호,
`couplings[e]`는 요소 절점의 변위를 그 절점들의 변위로 나타낸 가중치 Q_e (걸린 절점이 없는 요소는 `nothing`)다.
"""
function free_element_nodes(mesh::SolidMesh)
    # 걸리지 않은 절점의 새 번호 (`free_dof_map`의 열 순서와 같다)
    free_number = zeros(Int, mesh.node_count)
    free_count = 0
    for node in 1:mesh.node_count
        if !haskey(mesh.hanging_nodes, node)
            free_count += 1
            free_number[node] = free_count
        end
    end
    element_nodes_of = Vector{Vector{Int}}(undef, length(mesh.active_elements))
    couplings = Vector{Union{Nothing, Matrix{Float64}}}(nothing, length(mesh.active_elements))
    for (position, element) in enumerate(mesh.active_elements)
        nodes = element_nodes(mesh, element)
        if !any(node -> haskey(mesh.hanging_nodes, node), nodes)
            element_nodes_of[position] = [free_number[node] for node in nodes]
            continue
        end
        masters = [get(mesh.hanging_nodes, node, ((node, 1.0),)) for node in nodes]
        free_nodes = sort!(unique(free_number[master] for list in masters for (master, _) in list))
        coupling = zeros(3 * Q2_NODE_COUNT, 3 * length(free_nodes))
        for (a, list) in enumerate(masters), (master, weight) in list, i in 1:3
            coupling[3 * (a - 1) + i, 3 * (searchsortedfirst(free_nodes, free_number[master]) - 1) + i] += weight
        end
        element_nodes_of[position] = free_nodes
        couplings[position] = coupling
    end
    return element_nodes_of, couplings, free_count
end

"""
    assemble_reduced(problem, u, nonlinear, free_map; load_factor=1, old_matrix=nothing) -> (K̂, f_int)

걸린 절점을 없앤 접선 강성 K̂ = Tᵀ K_T T와 (걸린 절점도 센) 내력. T는 `free_dof_map`이고, 없으면 K_T 그대로다.
K_T를 만들지 않고 요소마다 K̂_e = Q_eᵀ K_e Q_e를 더한다. Q_e는 요소 절점의 변위를 걸리지 않은 절점의 변위로 나타낸 가중치다.
`old_matrix` (같은 문제에서 만든, 이제 쓰지 않는 K̂)를 주면 그 자리에 새 값을 적는다.
"""
assemble_reduced(problem::SolidProblem, u::AbstractVector, nonlinear::Bool, free_map; options...) =
    assemble_reduced(nothing, problem, u, nonlinear, free_map; options...)

# `element_response(요소의 자리, 요소 변위)`를 주면 그것이 주는 (내력, 접선)을 탄성 재료 대신 쓴다.
function assemble_reduced(element_response, problem::SolidProblem, u::AbstractVector, nonlinear::Bool, free_map; load_factor::Real=1.0, old_matrix=nothing)
    if free_map === nothing
        return assemble_system(problem, u, nonlinear; load_factor=load_factor, element_response=element_response, old_matrix=old_matrix)
    end
    element_nodes_of, couplings, free_count = free_element_nodes(problem.mesh)
    penalty_stiffness = transpose(free_map) * problem.penalty_stiffness * free_map
    return assemble_elements(problem, u, nonlinear, element_nodes_of, couplings, free_count, penalty_stiffness, load_factor, element_response, old_matrix)
end

# 큰 변형의 (K̂, f_int). `change`는 바로 앞 뉴턴 반복이 바꾼 변위다 (`element_force_and_tangent`의 `element_change`).
function assemble_after_change(problem::SolidProblem, u::AbstractVector, change::AbstractVector, free_map; load_factor::Real=1.0)
    return assemble_reduced(problem, u, true, free_map; load_factor=load_factor) do position, element_displacement
        return element_force_and_tangent(problem.material, problem.rules[position], element_displacement, true,
                                         scaled_pressures(problem, position, load_factor);
                                         element_change=element_displacement_matrix(change, problem.element_dofs[position]))
    end
end

# 요소 강성과 내력을 더한다. `element_nodes_of[e]`는 요소 e의 강성이 들어갈 행렬의 절점 번호, `couplings[e]`는 Q_e (`nothing`이면 단위 행렬)다.
# 행렬의 자리 (`stiffness_pattern`)를 먼저 만들고 값을 바로 더한다. 요소 강성을 모두 모아 두지 않으므로 메모리가 적게 든다.
# 요소 강성은 묶음 (`ASSEMBLY_BATCH`개)마다 스레드로 나눠 계산하고, 더하는 순서는 언제나 같다.
function assemble_elements(problem::SolidProblem, u::AbstractVector, nonlinear::Bool, element_nodes_of, couplings,
                           node_count::Integer, penalty_stiffness::SparseMatrixCSC, load_factor::Real, element_response=nothing, old_matrix=nothing)
    stiffness = old_matrix === nothing ? stiffness_pattern(element_nodes_of, node_count) : old_matrix
    fill!(nonzeros(stiffness), 0.0)
    internal_force = zeros(dof_count(problem))
    shared = nonlinear || element_response !== nothing ? IdDict{ElementQuadrature, Matrix{Float64}}() : shared_tangents(problem)
    positions = eachindex(problem.rules)
    forces = Vector{Vector{Float64}}(undef, ASSEMBLY_BATCH)
    tangents = Vector{Matrix{Float64}}(undef, ASSEMBLY_BATCH)
    for batch in Iterators.partition(positions, ASSEMBLY_BATCH)
        Threads.@threads :greedy for slot in eachindex(batch)
            position = batch[slot]
            rule = problem.rules[position]
            element_displacement = element_displacement_matrix(u, problem.element_dofs[position])
            if element_response !== nothing
                forces[slot], tangents[slot] = element_response(position, element_displacement)
            elseif haskey(shared, rule)
                tangents[slot] = shared[rule]
                forces[slot] = tangents[slot] * vec(transpose(element_displacement))
            else
                forces[slot], tangents[slot] = element_force_and_tangent(problem.material, rule, element_displacement, nonlinear,
                                                                          nonlinear ? scaled_pressures(problem, position, load_factor) : nothing)
            end
            coupling = couplings[position]
            if coupling !== nothing
                tangents[slot] = transpose(coupling) * tangents[slot] * coupling
            end
        end
        for (slot, position) in enumerate(batch)
            view(internal_force, problem.element_dofs[position]) .+= forces[slot]
            add_element_stiffness!(stiffness, element_nodes_of[position], tangents[slot])
        end
    end
    add_sparse_entries!(stiffness, penalty_stiffness)
    internal_force .+= problem.penalty_stiffness * u .- problem.penalty_force
    return stiffness, internal_force
end

const ASSEMBLY_BATCH = 256

scaled_pressures(problem::SolidProblem, position::Integer, load_factor::Real) =
    problem.thermal_pressures === nothing ? nothing : load_factor .* problem.thermal_pressures[position]

"""
    fictitious_energy_share(problem, u) -> Float64

선형 변형 에너지 ∫ ε : C : ε dV 가운데 형상 밖 (가중치 α의 가상 영역)이 맡은 비율. 잘린 요소 K에서 형상 밖의 몫은

    α ∫_{K \\ Ω} = α (∫_K − ∫_{Ω ∩ K}),   ∫_{Ω ∩ K} = (∫_rule − α ∫_K) / (1 − α).

요소보다 아주 얇은 판이 휘면 요소의 빈 자리도 함께 휜다. 그 강성은 약 α (h/t)³배라서 h/t = 10이면 판보다 뻣뻣함이 30% 는다.
"""
function fictitious_energy_share(problem::SolidProblem, u::AbstractVector)
    mesh = problem.mesh
    alpha = problem.fictitious_weight
    full_rules = full_element_rules(mesh)
    totals = zeros(length(mesh.active_elements))
    outside = zeros(length(mesh.active_elements))
    Threads.@threads for position in eachindex(mesh.active_elements)
        element = mesh.active_elements[position]
        displacement = element_displacement_matrix(u, problem.element_dofs[position])
        totals[position] = strain_energy(problem.material, problem.rules[position], displacement)
        if mesh.state[element] == :cut
            whole = strain_energy(problem.material, full_rules[mesh.elements[element].level], displacement)
            outside[position] = alpha * (whole - totals[position]) / (1 - alpha)
        end
    end
    return sum(totals) > 0 ? max(sum(outside), 0.0) / sum(totals) : 0.0
end

function strain_energy(material::LinearElastic, rule::ElementQuadrature, element_displacement::AbstractMatrix)
    energy = 0.0
    for (gradients, weight_m3) in zip(rule.shape_gradients, rule.weights_m3)
        strain = strain_measure(displacement_gradient(element_displacement, gradients), false)
        energy += weight_m3 * (material.lame_lambda_pa * tr(strain)^2 + 2 * material.shear_modulus_pa * sum(abs2, strain))
    end
    return energy
end

# 여러 안 요소가 함께 쓰는 적분점의 선형 강성
function shared_tangents(problem::SolidProblem)
    tangents = IdDict{ElementQuadrature, Matrix{Float64}}()
    for (position, element) in enumerate(problem.mesh.active_elements)
        rule = problem.rules[position]
        if problem.mesh.state[element] == :inside && !haskey(tangents, rule)
            tangents[rule] = element_force_and_tangent(problem.material, rule, zeros(Q2_NODE_COUNT, 3), false)[2]
        end
    end
    return tangents
end

"""
    stiffness_pattern(element_nodes_of, node_count) -> SparseMatrixCSC

값이 모두 0인 강성 행렬. 같은 요소에 속한 두 절점의 자유도 사이에 자리를 둔다. 한 절점의 세 성분은 같은 자리를 갖는다.
"""
function stiffness_pattern(element_nodes_of::Vector{Vector{Int}}, node_count::Integer)
    elements_of = [Int[] for _ in 1:node_count]
    for (position, nodes) in enumerate(element_nodes_of), node in nodes
        push!(elements_of[node], position)
    end
    neighbors_of = Vector{Vector{Int}}(undef, node_count)
    Threads.@threads for part in 1:Threads.nthreads()
        marker = zeros(Int, node_count)
        for node in part:Threads.nthreads():node_count
            neighbors = Int[]
            for position in elements_of[node], other in element_nodes_of[position]
                if marker[other] != node
                    marker[other] = node
                    push!(neighbors, other)
                end
            end
            neighbors_of[node] = sort!(neighbors)
        end
    end
    column_starts = ones(Int, 3 * node_count + 1)
    for node in 1:node_count, i in 1:3
        column = 3 * (node - 1) + i
        column_starts[column + 1] = column_starts[column] + 3 * length(neighbors_of[node])
    end
    rows = Vector{Int}(undef, column_starts[end] - 1)
    entry = 0
    for node in 1:node_count, _ in 1:3, other in neighbors_of[node], j in 1:3
        entry += 1
        rows[entry] = 3 * (other - 1) + j
    end
    return SparseMatrixCSC(3 * node_count, 3 * node_count, column_starts, rows, zeros(length(rows)))
end

# 요소 강성을 전체 행렬에 더한다. 한 절점의 세 성분은 행과 열에서 이어져 있다.
# `column_part=(k, n)`이면 절점 번호를 n으로 나눈 나머지가 k인 열만 더한다 (여러 스레드가 나눠 더할 때).
function add_element_stiffness!(stiffness::SparseMatrixCSC, nodes::Vector{Int}, tangent::Matrix{Float64}; column_part=(1, 1))
    rows = rowvals(stiffness)
    entries = nonzeros(stiffness)
    for (b, column_node) in enumerate(nodes)
        if mod1(column_node, column_part[2]) != column_part[1]
            continue
        end
        range = nzrange(stiffness, 3 * column_node - 2)
        for (a, row_node) in enumerate(nodes)
            offset = searchsortedfirst(view(rows, range), 3 * row_node - 2) - 1
            for j in 1:3
                start = stiffness.colptr[3 * (column_node - 1) + j] + offset
                @inbounds for i in 1:3
                    entries[start + i - 1] += tangent[3 * (a - 1) + i, 3 * (b - 1) + j]
                end
            end
        end
    end
    return stiffness
end

# 자리가 이미 있는 희소 행렬의 값을 더한다.
function add_sparse_entries!(target::SparseMatrixCSC, addition::SparseMatrixCSC)
    for column in axes(addition, 2)
        range = nzrange(target, column)
        target_rows = view(rowvals(target), range)
        for entry in nzrange(addition, column)
            nonzeros(target)[range[searchsortedfirst(target_rows, rowvals(addition)[entry])]] += nonzeros(addition)[entry]
        end
    end
    return target
end
