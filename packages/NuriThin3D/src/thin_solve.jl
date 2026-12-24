# 강성 방정식 K u = f를 모아 푼다.

"""
    ThinSolution

- `model`, `mesh`.
- `u`: 절점의 자유도 (절점마다 u_x, u_y, u_z (m), θ_x, θ_y, θ_z (rad)).
- `reactions`: 묶은 자유도에서 받침이 주는 힘 (N, N·m). 나머지는 0이다.
"""
struct ThinSolution
    model::ThinModel
    mesh::ThinMesh
    u::Vector{Float64}
    reactions::Vector{Float64}
end

node_dofs(node::Integer) = (NODE_DOFS * (node - 1) + 1):(NODE_DOFS * node)
beam_dofs(beam::BeamElement) = [node_dofs(beam.nodes[1]); node_dofs(beam.nodes[2])]

"""
    node_displacement(solution, node) -> Point3
    node_rotation(solution, node) -> Point3

절점의 변위 (m)와 회전 (rad). 모델의 점 번호가 곧 절점 번호다.
"""
node_displacement(solution::ThinSolution, node::Integer) = Tuple(solution.u[node_dofs(node)[1:3]])
node_rotation(solution::ThinSolution, node::Integer) = Tuple(solution.u[node_dofs(node)[4:6]])

# 막대 축에서 쓴 요소의 강성과 고른 힘
function beam_matrices(model::ThinModel, beam::BeamElement)
    part = model.beams[beam.part]
    stiffness = (part.pinned ? bar_stiffness : beam_stiffness)(part.section, part.material, beam.length_m)
    return stiffness, beam_line_load(beam.axes * collect(line_load(model, beam.part)), beam.length_m, part.pinned)
end

# 막대의 길이마다 걸리는 힘 (전체 좌표, N/m): 케이스가 준 힘과 자기 무게 ρ A g
function line_load(model::ThinModel, part_number::Integer)
    part = model.beams[part_number]
    total = scale3(model.gravity_m_s2, part.material.density_kg_m3 * part.section.area_m2)
    for load in model.beam_loads
        if load.beam == part.name
            total = add3(total, load.force_per_length_n_m)
        end
    end
    return total
end

"""
    solve_thin(model; mesh=thin_mesh(model)) -> ThinSolution

작은 변형의 정적 평형 K u = f. 받침에서 정한 자유도를 옮긴 뒤 나머지를 직접 푼다.
"""
function solve_thin(model::ThinModel; mesh::ThinMesh=thin_mesh(model))
    dof_count = NODE_DOFS * length(mesh.coordinates_m)
    stiffness, loads = assemble_beams(model, mesh, dof_count)
    add_point_loads!(loads, model)
    prescribed = prescribed_dofs(model)
    u = solve_reduced(stiffness, loads, prescribed)
    reactions = zeros(dof_count)
    held = collect(keys(prescribed))
    reactions[held] .= (stiffness * u .- loads)[held]
    return ThinSolution(model, mesh, u, reactions)
end

function assemble_beams(model::ThinModel, mesh::ThinMesh, dof_count::Integer)
    rows, columns, values = Int[], Int[], Float64[]
    loads = zeros(dof_count)
    for beam in mesh.beams
        rotation = beam_rotation(beam.axes)
        local_stiffness, local_load = beam_matrices(model, beam)
        dofs = beam_dofs(beam)
        append!(rows, repeat(dofs, length(dofs)))
        append!(columns, repeat(dofs; inner=length(dofs)))
        append!(values, vec(transpose(rotation) * local_stiffness * rotation))
        loads[dofs] .+= transpose(rotation) * local_load
    end
    return sparse(rows, columns, values, dof_count, dof_count), loads
end

function add_point_loads!(loads::Vector{Float64}, model::ThinModel)
    for load in model.point_loads, point in load.points
        loads[node_dofs(point)] .+= [load.force_n..., load.torque_n_m...] ./ length(load.points)
    end
    return loads
end

# 정한 자유도 => 값. 한 자유도에 다른 값을 두 번 주면 오류다.
function prescribed_dofs(model::ThinModel)
    prescribed = Dict{Int, Float64}()
    for support in model.supports, point in support.points
        for (dof, value) in zip(node_dofs(point), support.displacements)
            if value === nothing
                continue
            elseif haskey(prescribed, dof) && prescribed[dof] != value
                throw(ArgumentError("point $(point) is held at two different displacements, $(prescribed[dof]) and $(value)"))
            end
            prescribed[dof] = value
        end
    end
    return prescribed
end

"""
    solve_reduced(stiffness, loads, prescribed) -> Vector{Float64}

정한 자유도 u_c를 옮겨 K_ff u_f = f_f − K_fc u_c를 푼다. 강성이 전혀 없는 자유도 (핀으로만 이은 점의 회전, 평면 트러스의 옆 방향)는 0으로 두고 뺀다.
구조가 버티지 못하면 (K_ff가 특이 행렬) 오류를 낸다. 아는 벡터 x로 만든 K_ff x를 풀어 x가 돌아오는지 본다.
"""
function solve_reduced(stiffness::SparseMatrixCSC, loads::Vector{Float64}, prescribed::Dict{Int, Float64})
    is_loose = vec(maximum(abs, stiffness; dims=1)) .== 0
    for dof in findall(is_loose)
        if loads[dof] != 0 && !haskey(prescribed, dof)
            throw(ArgumentError("point $((dof - 1) ÷ NODE_DOFS + 1) has a load that nothing carries: pinned beams carry only the force along them"))
        end
    end
    u = zeros(length(loads))
    for (dof, value) in prescribed
        u[dof] = value
    end
    free = [dof for dof in eachindex(loads) if !is_loose[dof] && !haskey(prescribed, dof)]
    if isempty(free)
        return u
    end
    reduced = stiffness[free, free]
    factorization = try
        factorize_stiffness(MultifrontalLDLT(), reduced)
    catch problem
        if problem isa ArgumentError
            throw(unstable_error())
        end
        rethrow()
    end
    known = [1 + sin(12.9898 * k) for k in eachindex(free)] ./ sqrt.(diag(reduced))
    if norm(solve_factored(factorization, reduced * known) .- known) > 1e-3 * norm(known)
        throw(unstable_error())
    end
    u[free] .= solve_factored(factorization, loads[free] .- (stiffness * u)[free])
    return u
end

unstable_error() = ArgumentError("the structure can move without resistance: add supports, or add bars (or rigid joints) where pinned bars form a mechanism")
