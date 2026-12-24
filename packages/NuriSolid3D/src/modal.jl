# 고유 진동 해석: 구조가 스스로 흔들리는 진동수와 모양 (모드)을 구한다. (K − ω² M) φ = 0, f = ω / 2π.
# 하중을 받는 구조는 하중을 받은 상태의 강성을 쓴다 (당기면 진동수가 오르고, 누르면 내린다).

"""
    ModalResult

- `problem`: 푼 문제 (`SolidProblem`) 또는 조립품 (`SolidAssembly`).
- `frequencies_hz`: 고유 진동수 f (Hz), 작은 것부터. 강체 모드 (고정이 모자라 통째로 움직임)는 넣지 않는다.
- `modes`: 모드 모양 φ (열마다 하나, 절점 자유도. 조립품은 부품의 자유도를 차례로 이어 붙인다). 형상 안의 가장 큰 |φ|가 1이다.
- `modal_masses_kg`: 모드마다 φᵀ M φ (kg).
- `effective_mass_fraction`: 모드 × 방향 (x, y, z). 바닥을 그 방향으로 흔들 때 그 모드가 맡는 질량의 비율이다.
- `mass_kg`: 전체 질량.
- `rigid_mode_count`: 강체 모드의 수.
- `iterations`: 고윳값 풀이의 반복 수.
- `rotating`: 도는 물체면 `RotatingModes`, 아니면 `nothing`. 도는 물체의 `frequencies_hz`는 물체와 함께 도는 좌표의 값이다.
"""
struct ModalResult{S <: SolidSystem}
    problem::S
    frequencies_hz::Vector{Float64}
    modes::Matrix{Float64}
    modal_masses_kg::Vector{Float64}
    effective_mass_fraction::Matrix{Float64}
    mass_kg::Float64
    rigid_mode_count::Int
    iterations::Int
    rotating::Union{Nothing, RotatingModes}
end

ModalResult(problem, frequencies_hz, modes, modal_masses_kg, effective_mass_fraction, mass_kg, rigid_mode_count, iterations) =
    ModalResult(problem, frequencies_hz, modes, modal_masses_kg, effective_mass_fraction, mass_kg, rigid_mode_count, iterations, nothing)

# ω²을 재는 단위 E / (ρ L²) (L은 형상의 가장 긴 변)에 곱하는 비율이다.
# 이 비율보다 작은 ω²은 강체 모드로 본다. 가늘기 t/L인 외팔보의 ω²은 약 (t/L)²이므로 t/L이 0.0003보다 크면 헷갈리지 않는다.
const RIGID_MODE_RATIO = 1e-7
# 분해할 때 더하는 이동. 강체 모드가 있어도 분해되고, 반올림 오차가 강체 모드의 문턱보다 작게 남을 만큼 크다.
const EIGEN_SHIFT_RATIO = 1e-4

"""
    shape_integral(integral_over, problem, full_rules, position) -> Matrix{Float64}

형상 안의 적분 ∫_{Ω ∩ K} g dV. `integral_over(rule)`은 적분점 목록에서 Σ_q w_q g(ξ_q)를 구하는 함수다.
잘린 요소의 적분점은 형상 밖에 α를 곱한 (1 − α) ∫_{Ω ∩ K} + α ∫_K이므로, 요소 전체의 적분 (`full_rules`)으로 형상 밖을 뺀다:

    ∫_{Ω ∩ K} g dV = (∫_rule g dV − α ∫_K g dV) / (1 − α).

형상 밖에 질량을 남기면 그곳만 흔들리는 가짜 모드가 생길 수 있다.
"""
function shape_integral(integral_over, problem::SolidProblem, full_rules, position::Integer)
    mesh = problem.mesh
    element = mesh.active_elements[position]
    integral = integral_over(problem.rules[position])
    if mesh.state[element] == :inside
        return integral
    end
    alpha = problem.fictitious_weight
    return (integral .- alpha .* integral_over(full_rules[mesh.elements[element].level])) ./ (1 - alpha)
end

# 크기 (수준)마다 요소 전체의 적분점
function full_element_rules(mesh::SolidMesh)
    rules = Dict{Int, ElementQuadrature}()
    for element in mesh.active_elements
        get!(() -> add_gauss_box!(ElementQuadrature(), mesh, element), rules, mesh.elements[element].level)
    end
    return rules
end

# Σ_q w_q N_a(ξ_q) N_b(ξ_q)
function shape_product_integral(rule::ElementQuadrature)
    values = reduce(hcat, rule.shape_values)
    return (values .* transpose(rule.weights_m3)) * transpose(values)
end

"""
    assemble_mass(problem) -> SparseMatrixCSC

질량 행렬 M (kg). 걸린 절점을 없앤 행렬 Tᵀ M T이고, 자리는 `assemble_reduced`의 강성과 같다.
"""
assemble_mass(problem::SolidProblem) = assemble_volume_matrix(problem, problem.material.density_kg_m3)

# ∫_Ω c N_a N_b dV를 세 성분에 똑같이 넣은 행렬. c가 밀도면 질량, 단위 부피마다의 스프링 상수면 약한 스프링이다.
function assemble_volume_matrix(problem::SolidProblem, coefficient::Real)
    full_rules = full_element_rules(problem.mesh)
    return assemble_component_matrix(problem) do position
        return coefficient .* shape_integral(shape_product_integral, problem, full_rules, position)
    end
end

# 세 성분에 똑같이 들어가고 성분끼리는 섞이지 않는 행렬. `element_block(요소 위치)`는 한 성분의 요소 행렬 (27 × 27)이다.
# 걸린 절점을 없앤 행렬이고, 자리는 `assemble_reduced`의 강성과 같다.
function assemble_component_matrix(element_block, problem::SolidProblem)
    element_nodes_of, couplings, free_count = free_element_nodes(problem.mesh)
    matrix = stiffness_pattern(element_nodes_of, free_count)
    blocks = Vector{Matrix{Float64}}(undef, ASSEMBLY_BATCH)
    for batch in Iterators.partition(eachindex(problem.rules), ASSEMBLY_BATCH)
        Threads.@threads :greedy for slot in eachindex(batch)
            position = batch[slot]
            block = kron(element_block(position), Matrix{Float64}(I, 3, 3))
            coupling = couplings[position]
            blocks[slot] = coupling === nothing ? block : transpose(coupling) * block * coupling
        end
        for (slot, position) in enumerate(batch)
            add_element_stiffness!(matrix, element_nodes_of[position], blocks[slot])
        end
    end
    return matrix
end

check_loaded_state(::SolidSystem, ::Nothing) = nothing

function check_loaded_state(problem::SolidSystem, loaded_state::SolidSolution)
    if problem isa SolidAssembly || !is_same_structure(problem, loaded_state.problem)
        throw(ArgumentError("loaded_state must be a static solution of the same mesh, material and supports (one part)"))
    end
end

"""
    solve_modes(problem; mode_count=6, loaded_state=nothing, rotation=nothing, solver=MultifrontalLDLT()) -> ModalResult

`problem`은 부품 하나 (`SolidProblem`) 또는 이은 부품들 (`SolidAssembly`)이다. 고유 진동 문제 K φ = ω² M φ를 풀어 가장 낮은 진동수 `mode_count`개를 구한다 (강체 모드는 따로 센다).

`loaded_state`에 같은 구조의 정적 해 (`SolidSolution`, 하중은 달라도 된다)를 주면, 그 변형 상태의 접선 강성 K_T(u)를 K로 쓴다.
하중이 만든 응력이 진동수를 바꾸는 효과다. 누르는 하중이 좌굴 하중을 넘으면 `ArgumentError`를 던진다.

`rotation`에 `Rotation`을 주면 물체와 함께 도는 좌표에서 원심 연화와 코리올리 힘을 넣어 푼다 (`rotating_matrices`. 부품 하나만).
이때 `loaded_state`에는 원심력을 받은 상태를 준다. 결과의 `rotating`에 서 있는 사람이 보는 진동수가 있다.

방향 d의 유효 질량 비율은 (φᵀ M r_d)² / (φᵀ M φ · m)이다. r_d는 모든 절점이 d로 1만큼 움직이는 벡터, m은 전체 질량이다.
"""
function solve_modes(problem::SolidSystem; mode_count::Integer=6, loaded_state::Union{Nothing, SolidSolution}=nothing,
                     rotation::Union{Nothing, Rotation}=nothing, solver::AbstractLinearSolver=MultifrontalLDLT())
    if mode_count < 1
        throw(ArgumentError("mode_count must be at least 1, got $(mode_count)"))
    end
    materials = [part.material for part in system_problems(problem)]
    if any(material -> material.density_kg_m3 <= 0, materials)
        throw(ArgumentError("vibration analysis needs a positive material density (kg/m^3)"))
    end
    check_loaded_state(problem, loaded_state)
    if rotation !== nothing && problem isa SolidAssembly
        throw(ArgumentError("the vibration of a rotating body supports one part only"))
    end
    free_map = free_dof_map(problem)
    u = loaded_state === nothing ? zeros(dof_count(problem)) : loaded_state.u
    stiffness = free_stiffness(problem, u, loaded_state !== nothing, free_map)
    mass = assemble_mass(problem)

    unit = maximum(material -> material.youngs_modulus_pa / material.density_kg_m3, materials) / longest_extent(problem)^2
    if rotation !== nothing
        return solve_rotating_modes(problem, rotation, stiffness, mass, free_map, mode_count, unit, solver)
    end
    is_rigid(value) = abs(value) <= RIGID_MODE_RATIO * unit
    wanted(values) = mode_count + count(is_rigid, values)
    pairs = try
        smallest_eigenpairs(solver, stiffness, mass, wanted; shift=EIGEN_SHIFT_RATIO * unit)
    catch failure
        if failure isa DomainError
            throw(ArgumentError(BUCKLED_STATE_MESSAGE))
        end
        rethrow()
    end
    if any(value -> value < -RIGID_MODE_RATIO * unit, pairs.values)
        throw(ArgumentError(BUCKLED_STATE_MESSAGE))
    end

    rigid_count = count(is_rigid, pairs.values)
    elastic = findall(!is_rigid, pairs.values)
    return modal_result(problem, pairs.values[elastic], pairs.vectors[:, elastic], mass, free_map, rigid_count, pairs.iterations)
end

# 전체 질량과 모드 × 방향의 유효 질량 비율. φᴴ M φ = 1이므로 참여 계수 φᴴ M r_d의 크기의 제곱이 유효 질량이다.
function effective_masses(mass, vectors)
    directions = [mod1(dof, 3) == axis ? 1.0 : 0.0 for dof in axes(mass, 1), axis in 1:3]
    mass_directions = mass * directions
    mass_kg = dot(view(directions, :, 1), view(mass_directions, :, 1))
    return mass_kg, abs2.(adjoint(vectors) * mass_directions) ./ mass_kg
end

# 고윳값 ω²과 φᵀ M φ = 1인 고유 벡터 (걸린 절점을 없앤 자유도)로 결과를 만든다.
function modal_result(problem::SolidSystem, values, vectors, mass, free_map, rigid_count, iterations)
    mass_kg, effective_fraction = effective_masses(mass, vectors)
    modes = free_map === nothing ? vectors : free_map * vectors
    modal_masses_kg = ones(size(modes, 2))
    for column in axes(modes, 2)
        amplitude, _ = largest_physical_displacement(problem, view(modes, :, column))
        modes[:, column] ./= amplitude
        modal_masses_kg[column] = 1 / amplitude^2
    end
    return ModalResult(problem, sqrt.(values) ./ (2 * pi), modes, modal_masses_kg, effective_fraction, mass_kg, rigid_count, iterations)
end

"""
    refined_modes(coarse, problem, stiffness, factorization, free_map) -> ModalResult

`coarse`의 격자에서 요소를 나눈 격자의 모드. 처음부터 다시 찾지 않고 `coarse`의 모드를 옮겨 와서 고친다 (역반복 한 번과 Rayleigh–Ritz):

    Y = K⁻¹ M Φ₀,   (Yᵀ K Y) z = ω² (Yᵀ M Y) z,   Φ = Y z.

`factorization`은 K (`stiffness`)의 분해다. 분해 한 번으로 끝난다. `coarse`의 모드에 남은 오차 가운데 높은 모드 j의 몫은 ω_k² / ω_j²배로 준다.
"""
function refined_modes(coarse::ModalResult, problem::SolidSystem, stiffness, factorization, free_map)
    mass = assemble_mass(problem)
    moved = moved_to_finer(coarse.problem, problem, coarse.modes)
    moved = free_map === nothing ? moved : moved[free_dofs(problem), :]
    vectors = solve_factored(factorization, mass * moved)
    projected(matrix) = Symmetric(transpose(vectors) * (matrix * vectors))
    decomposition = eigen(projected(stiffness), projected(mass))
    return modal_result(problem, decomposition.values, vectors * decomposition.vectors, mass, free_map, 0, 1)
end

# 절점 자유도의 벡터 (열마다 하나)를, 같은 격자에서 요소를 나눈 격자의 절점으로 옮긴다. 두 격자의 모양 함수가 겹치므로 값이 그대로 옮겨진다.
moved_to_finer(coarse::SolidAssembly, fine::SolidAssembly, vectors::AbstractMatrix) =
    reduce(vcat, [moved_to_finer(before.problem, after.problem, vectors[range, :])
                  for (before, after, range) in zip(coarse.parts, fine.parts, part_dof_ranges(coarse))])

function moved_to_finer(coarse::SolidProblem, fine::SolidProblem, vectors::AbstractMatrix)
    moved = zeros(dof_count(fine), size(vectors, 2))
    position_of = Dict(element => position for (position, element) in enumerate(coarse.mesh.active_elements))
    coordinates = node_coordinates(fine.mesh)
    for element in fine.mesh.active_elements
        key = fine.mesh.elements[element]
        while !haskey(coarse.mesh.element_of, key)
            key = OctreeKey(key.level - 1, key.i ÷ 2, key.j ÷ 2, key.k ÷ 2)
        end
        parent_element = coarse.mesh.element_of[key]
        parent_dofs = coarse.element_dofs[position_of[parent_element]]
        for node in element_nodes(fine.mesh, element)
            values = q2_values(physical_to_reference(coarse.mesh, parent_element, Tuple(coordinates[node, :])))
            for i in 1:3, column in axes(vectors, 2)
                moved[3 * (node - 1) + i, column] = sum(values[a] * vectors[parent_dofs[3 * (a - 1) + i], column] for a in 1:Q2_NODE_COUNT)
            end
        end
    end
    return moved
end

const BUCKLED_STATE_MESSAGE = "the loaded structure has buckled (its stiffness is not positive), so it has no natural frequencies; reduce the load"

"""
    mode_samplers(modal) -> Vector{SurfaceSampler}

고유 진동의 모드마다 표면의 움직임을 재는 도구. 요소를 찾는 표는 함께 쓴다. 조립품이면 `part_modes`로 부품마다 나눈다.
"""
function mode_samplers(modal::ModalResult{SolidProblem})
    solution_of(mode) = SolidSolution(modal.problem, modal.modes[:, mode], false, 1, 1)
    first_sampler = SurfaceSampler(solution_of(1))
    return [SurfaceSampler(solution_of(mode), first_sampler.position_of, first_sampler.sources) for mode in axes(modal.modes, 2)]
end

"""
    part_modes(modal, number) -> ModalResult{SolidProblem}

조립품의 고유 진동에서 부품 `number`의 움직임만 담은 결과. 진동수와 질량은 조립품 전체의 값이다.
"""
part_modes(modal::ModalResult{SolidAssembly}, number::Integer) =
    ModalResult(modal.problem.parts[number].problem, modal.frequencies_hz, modal.modes[part_dof_ranges(modal.problem)[number], :], modal.modal_masses_kg,
                modal.effective_mass_fraction, modal.mass_kg, modal.rigid_mode_count, modal.iterations)
