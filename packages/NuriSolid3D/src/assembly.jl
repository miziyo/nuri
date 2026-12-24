# 진동 해석이 푸는 대상: 부품 하나 (`SolidProblem`) 또는 붙이거나 눌러 이은 여러 부품 (`SolidAssembly`).
# 두 가지를 같은 함수 (자유도, 강성, 질량, 변위 읽기)로 다룬다.

"""
    SolidAssembly(parts, pairs; contact_state=nothing)

이은 부품들. 아주 작게 흔들릴 때의 선형 모델이다. 이음은 스프링으로 넣는다.

- `:bonded`: 세 방향으로 붙는다.
- `:frictionless`, `:friction`: `contact_state` (같은 부품과 접촉의 `ContactSolution`)에서 밀고 있던 점만 잇는다.
  마찰이 없으면 법선 방향만, 마찰이 있으면 세 방향을 잇는다. 작은 진동에서는 떨어지거나 미끄러지지 않는다고 본다.

떨어질 수 있는 접촉이 있는데 `contact_state`가 없으면 오류를 낸다. 하중이 만든 응력이 강성을 바꾸는 효과는 `with_load_stress`로 넣는다.
"""
struct SolidAssembly
    parts::Vector{SolidPart}
    pairs::Vector{ContactPair}
    # 접촉마다, 조각마다, 점마다 이어져 있는지
    connected::Vector{Vector{Vector{Bool}}}
    # 부품마다 일정한 하중을 받은 해. 있으면 그 응력을 강성에 넣는다.
    loaded_parts::Union{Nothing, Vector{SolidSolution}}
end

SolidAssembly(parts, pairs, connected) = SolidAssembly(parts, pairs, connected, nothing)

function SolidAssembly(parts::Vector{SolidPart}, pairs::Vector{ContactPair}; contact_state::Union{Nothing, ContactSolution}=nothing)
    if contact_state === nothing
        if any(pair -> pair.kind != :bonded, pairs)
            throw(ArgumentError("contacts that can open need contact_state, the static solution that tells where they are pressed"))
        end
        return SolidAssembly(parts, pairs, [[trues(length(patch.points)) for patch in pair.patches] for pair in pairs])
    end
    is_same = length(contact_state.contacts) == length(pairs) &&
              all(summary.pair === pair for (summary, pair) in zip(contact_state.contacts, pairs)) && contact_state.parts == parts
    if !is_same
        throw(ArgumentError("contact_state must be a solution of the same parts and contacts"))
    end
    connected = [[pair.kind == :bonded ? trues(length(pressures)) : pressures .> 0 for pressures in summary.pressures_pa]
                 for (pair, summary) in zip(pairs, contact_state.contacts)]
    return SolidAssembly(parts, pairs, connected)
end

"""
    with_loads(assembly, parts) -> SolidAssembly

이음은 그대로 두고 하중만 `parts`의 것으로 바꾼 조립품. 부품의 격자, 재료, 고정은 같아야 한다.
일정한 하중으로 이음의 상태를 정하고, 다른 하중으로 흔들 때 쓴다.
"""
function with_loads(assembly::SolidAssembly, parts::Vector{SolidPart})
    is_same = length(parts) == length(assembly.parts) &&
              all(is_same_structure(new.problem, old.problem) for (new, old) in zip(parts, assembly.parts))
    if !is_same
        throw(ArgumentError("the new parts must have the same meshes, materials and supports"))
    end
    return SolidAssembly(parts, assembly.pairs, assembly.connected, assembly.loaded_parts)
end

"""
    with_load_stress(assembly, state) -> SolidAssembly

일정한 하중의 접촉 해 `state`가 만든 응력을 강성에 넣은 조립품. 당기는 응력은 부품을 단단하게 하고 누르는 응력은 무르게 한다.
강성은 부품마다 K₀ + K_σ다 (`geometric_stiffness`). 부품의 격자, 재료, 고정은 `state`와 같아야 한다.

이은 자리의 양쪽은 함께 움직이고, 두 부품이 주고받는 힘은 크기가 같고 방향이 반대다. 그래서 부품이 돌 때 그 힘이 하는 일은 서로 지워진다.
마찰 없는 접촉은 두 면이 따로 미끄러져서 지워지지 않는다. 그 항을 넣지 않았으므로 오류를 낸다.
"""
function with_load_stress(assembly::SolidAssembly, state::ContactSolution)
    if any(pair -> pair.kind == :frictionless, assembly.pairs)
        throw(ArgumentError("the stress of steady loads cannot be added to the stiffness of an assembly with frictionless contacts"))
    end
    is_same = length(state.parts) == length(assembly.parts) &&
              all(is_same_structure(loaded.problem, part.problem) for (loaded, part) in zip(state.parts, assembly.parts))
    if !is_same
        throw(ArgumentError("state must be a solution of parts with the same meshes, materials and supports"))
    end
    return SolidAssembly(assembly.parts, assembly.pairs, assembly.connected, state.solutions)
end

# 떨어질 수 있는 접촉을 정적 해의 상태로 이은 조립품인지.
has_contact_state(assembly::SolidAssembly) = any(pair -> pair.kind != :bonded, assembly.pairs)

const SolidSystem = Union{SolidProblem, SolidAssembly}

system_problems(problem::SolidProblem) = [problem]
system_problems(assembly::SolidAssembly) = [part.problem for part in assembly.parts]

dof_count(assembly::SolidAssembly) = sum(dof_count, system_problems(assembly))

# 부품마다 전체 자유도 벡터에서 차지하는 자리. 부품의 자유도를 차례로 이어 붙인다.
function part_dof_ranges(system::SolidSystem)
    last_dofs = cumsum(dof_count.(system_problems(system)))
    return [(k == 1 ? 1 : last_dofs[k - 1] + 1):last_dofs[k] for k in eachindex(last_dofs)]
end

external_force(system::SolidSystem) = reduce(vcat, [problem.external_force for problem in system_problems(system)])

# 걸리지 않은 절점의 자유도 (전체 번호).
free_dofs(system::SolidSystem) =
    [first(range) - 1 + 3 * (node - 1) + i for (problem, range) in zip(system_problems(system), part_dof_ranges(system))
     for node in 1:problem.mesh.node_count if !haskey(problem.mesh.hanging_nodes, node) for i in 1:3]

function free_dof_map(assembly::SolidAssembly)
    maps = free_dof_map.(system_problems(assembly))
    if all(isnothing, maps)
        return nothing
    end
    return blockdiag([free_map === nothing ? sparse(1.0I, dof_count(problem), dof_count(problem)) : free_map
                      for (free_map, problem) in zip(maps, system_problems(assembly))]...)
end

# 걸린 절점을 없앤 접선 강성.
free_stiffness(problem::SolidProblem, u, nonlinear::Bool, free_map) = assemble_reduced(problem, u, nonlinear, free_map)[1]

function free_stiffness(assembly::SolidAssembly, u, nonlinear::Bool, _)
    if nonlinear
        throw(ArgumentError("an assembly has no stiffness for a deformed state"))
    end
    numberings = part_numberings(assembly.parts)
    rows_of_pairs = [contact_rows(pair, numberings) for pair in assembly.pairs]
    blocks = [free_stiffness(problem, zeros(dof_count(problem)), false, free_dof_map(problem)) for problem in system_problems(assembly)]
    if assembly.loaded_parts !== nothing
        blocks = [shifted_matrix(block, geometric_stiffness(problem, state.u), 1.0)
                  for (block, problem, state) in zip(blocks, system_problems(assembly), assembly.loaded_parts)]
    end
    stiffness = coupled_matrix(numberings, reduce(vcat, rows_of_pairs; init=ContactRows[]), blocks)
    for (pair_rows, pair_connected) in zip(rows_of_pairs, assembly.connected), (rows, connected) in zip(pair_rows, pair_connected)
        limits_n = [is_connected ? Inf : 0.0 for is_connected in connected]
        add_element_stiffness!(stiffness, rows.nodes, transpose(rows.rows) * weighted_rows(rows, rows.rows, zero(rows.gaps_m), connected, limits_n))
    end
    return stiffness
end

# 부품마다의 행렬을 대각선에 놓은 전체 행렬. 접촉이 잇는 자리도 (값 0으로) 만들어 둔다.
function coupled_matrix(numberings::Vector{PartNumbering}, all_rows::Vector{ContactRows}, blocks)
    groups = vcat(reduce(vcat, [numbering.element_nodes_of for numbering in numberings]), [rows.nodes for rows in all_rows])
    matrix = stiffness_pattern(groups, sum(numbering -> numbering.node_count, numberings))
    return add_sparse_entries!(matrix, blockdiag(blocks...))
end

# 자리는 `free_stiffness`와 같다.
function assemble_mass(assembly::SolidAssembly)
    numberings = part_numberings(assembly.parts)
    all_rows = reduce(vcat, [contact_rows(pair, numberings) for pair in assembly.pairs]; init=ContactRows[])
    return coupled_matrix(numberings, all_rows, assemble_mass.(system_problems(assembly)))
end

function longest_extent(system::SolidSystem)
    boxes = [bounding_box(problem.mesh.shape) for problem in system_problems(system)]
    lo = ntuple(axis -> minimum(box -> box.lo[axis], boxes), 3)
    hi = ntuple(axis -> maximum(box -> box.hi[axis], boxes), 3)
    return maximum(hi .- lo)
end

function largest_physical_displacement(assembly::SolidAssembly, u::AbstractVector)
    return argmax(first, [largest_physical_displacement(problem, view(u, range))
                          for (problem, range) in zip(system_problems(assembly), part_dof_ranges(assembly))])
end

# 점 `point`가 든 부품 (없으면 가장 가까운 부품)의 문제와 자유도의 자리.
function part_at(system::SolidSystem, point)
    problems = system_problems(system)
    number = length(problems) == 1 ? 1 : argmin([signed_distance(problem.mesh.shape, point3(point)) for problem in problems])
    return problems[number], part_dof_ranges(system)[number]
end
