# 재료가 조금만 든 요소를 이웃 요소에 묶는 약한 스프링. 큰 변형의 접촉에서 잘린 요소의 빈 자리가 불안정해지는 것을 막는다.

# 요소에서 재료가 있는 부피의 비율이 이보다 작으면 묶는다.
const TIED_VOLUME_FRACTION = 0.5
# 스프링의 세기 c. 요소를 묶지 않으면 접촉 자리의 응력 / E가 빈 자리의 가중치 (`DEFAULT_FICTITIOUS_WEIGHT`)보다 커서 접선 강성이 양의 정부호를 잃는다.
const TIE_STRENGTH = 1e-2

"""
    cut_ties(problem, numbering) -> (matrix, groups)

재료가 조금만 든 요소의 변위를, 재료가 많은 이웃 요소의 변위를 늘인 것에 묶는 스프링의 강성 (부품의 걸리지 않은 자유도)과 묶인 절점들 (전체 번호):

    ½ c E / h² ∫_요소 |u_요소 − u_이웃|² dV

두 요소의 변위가 같은 2차식이면 스프링의 힘은 0이다. 강체 회전과 고른 변형도 그렇다. 그래서 요소를 줄이면 이 항의 영향은 없어진다.
"""
function cut_ties(problem::SolidProblem, numbering::PartNumbering)
    mesh = problem.mesh
    position_of = Dict(element => position for (position, element) in enumerate(mesh.active_elements))
    gauss, gauss_weights = gauss_legendre(3)
    groups = Vector{Int}[]
    stiffnesses = Matrix{Float64}[]
    for (position, element) in enumerate(mesh.active_elements)
        partner = mesh.volume_fraction[element] < TIED_VOLUME_FRACTION ? fullest_neighbor(mesh, position_of, element) : 0
        if partner == 0
            continue
        end
        h = element_size(mesh, element)
        products = zeros(2 * Q2_NODE_COUNT, 2 * Q2_NODE_COUNT)
        for (z, wz) in zip(gauss, gauss_weights), (y, wy) in zip(gauss, gauss_weights), (x, wx) in zip(gauss, gauss_weights)
            place = reference_to_physical(mesh, element, (x, y, z))
            own = collect(q2_values((x, y, z)))
            extended = collect(q2_values(physical_to_reference(mesh, mesh.active_elements[partner], place)))
            BLAS.ger!(wx * wy * wz * (h / 2)^3, [own; -extended], [own; -extended], products)
        end
        stiffness = kron(products, Matrix{Float64}(I, 3, 3)) .* (TIE_STRENGTH * problem.material.youngs_modulus_pa / h^2)
        if any(k -> numbering.couplings[k] !== nothing, (position, partner))
            side = 3 * Q2_NODE_COUNT
            coupling(k) = numbering.couplings[k] === nothing ? Matrix{Float64}(I, side, side) : numbering.couplings[k]
            both = cat(coupling(position), coupling(partner); dims=(1, 2))
            stiffness = transpose(both) * stiffness * both
        end
        push!(groups, [numbering.element_nodes_of[position]; numbering.element_nodes_of[partner]])
        push!(stiffnesses, stiffness)
    end
    matrix = stiffness_pattern([nodes .- numbering.node_offset for nodes in groups], numbering.node_count)
    for (nodes, stiffness) in zip(groups, stiffnesses)
        add_element_stiffness!(matrix, nodes .- numbering.node_offset, stiffness)
    end
    return matrix, groups
end

# 면을 맞댄 이웃 가운데 재료가 가장 많은 요소의 위치. 이 요소보다 재료가 많은 이웃이 없으면 0.
function fullest_neighbor(mesh::SolidMesh, position_of, element)
    best, most = 0, mesh.volume_fraction[element]
    for axis in 1:3, side in (-1, 1), first in (-0.5, 0.5), second in (-0.5, 0.5)
        reference = ntuple(i -> i == axis ? 1.25 * side : (i == mod1(axis + 1, 3) ? first : second), 3)
        place = reference_to_physical(mesh, element, reference)
        if any(i -> place[i] < mesh.origin[i] || place[i] > mesh.origin[i] + mesh.dims[i] * mesh.element_size_m, 1:3)
            continue
        end
        neighbor = element_containing(mesh, place)
        if haskey(position_of, neighbor) && mesh.volume_fraction[neighbor] > most
            best, most = position_of[neighbor], mesh.volume_fraction[neighbor]
        end
    end
    return best
end
