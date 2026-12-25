# 강성 방정식 K u = f를 모아 푼다. 한쪽으로만 버티는 층이나 접촉이 있으면 뉴턴 방법으로 되풀이한다.

"""
    ThinSolution

- `model`, `mesh`.
- `u`: 절점의 자유도 (절점마다 u_x, u_y, u_z (m), θ_x, θ_y, θ_z (rad)).
- `reactions`: 묶은 자유도에서 받침이 주는 힘 (N, N·m). 나머지는 0이다.
- `iterations`: 연립방정식을 푼 횟수. 선형이면 1이다.
- `contact_points`: 접촉을 본 자리 (`ContactPoint`).
"""
struct ThinSolution
    model::ThinModel
    mesh::ThinMesh
    u::Vector{Float64}
    reactions::Vector{Float64}
    iterations::Int
    contact_points::Vector{ContactPoint}
end

node_dofs(node::Integer) = (NODE_DOFS * (node - 1) + 1):(NODE_DOFS * node)
beam_dofs(beam::BeamElement) = [node_dofs(beam.nodes[1]); node_dofs(beam.nodes[2])]
shell_places(mesh::ThinMesh, shell::ShellElement) = map(node -> mesh.coordinates_m[node], shell.nodes)
thin_dof_count(mesh::ThinMesh) = NODE_DOFS * length(mesh.coordinates_m)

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

const LARGEST_NEWTON_COUNT = 300
const NEWTON_TOLERANCE = 1e-8

"""
    solve_thin(model; mesh=thin_mesh(model)) -> ThinSolution

작은 변형의 정적 평형. 받침에서 정한 자유도를 옮긴 뒤 나머지를 직접 푼다.

층이 모두 탄성이고 접촉이 없으면 K u = f를 한 번 푼다. 한쪽으로만 버티는 층이나 접촉이 있으면 f_int(u) = f를 뉴턴 방법으로 푼다:

    K_t(u) Δu = f − f_int(u),   u ← u + s Δu.

에너지가 볼록하므로, 나아가는 방향의 힘 Δu·(f − f_int(u + s Δu))이 거의 0이 되는 s를 찾으면 반드시 답에 다가간다.
"""
function solve_thin(model::ThinModel; mesh::ThinMesh=thin_mesh(model))
    loads = thin_loads(model, mesh)
    prescribed = prescribed_dofs(model, mesh)
    held = collect(keys(prescribed))
    system = thin_system(model, mesh)
    u = zeros(length(loads))
    stiffness, forces = system_response(system, u)
    u = solve_reduced(stiffness, loads .- forces, prescribed)
    if isempty(system.contacts) && isempty(system.one_sided)
        return ThinSolution(model, mesh, u, held_forces(stiffness * u .- loads, held), 1, system.contacts)
    end
    iterations = 1
    for softness in (isempty(system.contacts) ? (1.0,) : CONTACT_SOFTENING)
        softened = merge(system, (; contacts=[soften(point, softness) for point in system.contacts]))
        u, forces, count = newton_solve(softened, u, loads, held)
        iterations += count
    end
    return ThinSolution(model, mesh, u, held_forces(forces .- loads, held), iterations, system.contacts)
end

# 묶은 자유도가 이미 제자리에 있는 `u`에서 시작해 f_int(u) = f를 푼다.
function newton_solve(system, u::Vector{Float64}, loads, held)
    still = Dict(dof => 0.0 for dof in held)
    for iteration in 1:LARGEST_NEWTON_COUNT
        stiffness, forces = system_response(system, u)
        step = solve_reduced(stiffness, free_part(loads .- forces, held), still)
        # 뉴턴 걸음이 남은 에너지에 견준 비율로 수렴을 본다.
        remaining = dot(step, free_part(loads .- forces, held))
        reached = abs(dot(u, forces)) + abs(dot(u, loads))
        if remaining <= NEWTON_TOLERANCE^2 * reached || norm(step) <= NEWTON_TOLERANCE * norm(u)
            return u, forces, iteration
        end
        u = u .+ step_length(system, u, step, loads, held, remaining) .* step
    end
    throw(ErrorException("the one-sided shell layers or the contacts did not reach equilibrium in $(LARGEST_NEWTON_COUNT) iterations; check that the shell can carry the load that way"))
end

free_part(values::Vector{Float64}, held) = (kept = copy(values); kept[held] .= 0.0; kept)
held_forces(values::Vector{Float64}, held) = (kept = zeros(length(values)); kept[held] .= values[held]; kept)

# 나아가는 방향의 힘이 처음의 절반보다 작아지는 걸음. 1이면 충분할 때가 많고, 지나쳤으면 할선법으로 줄인다.
function step_length(system, u, step, loads, held, start_slope::Real)
    low, high = 0.0, Inf
    low_slope, high_slope = start_slope, 0.0
    scale = 1.0
    for _ in 1:20
        slope = dot(step, free_part(loads .- system_forces(system, u .+ scale .* step), held))
        if abs(slope) <= 0.5 * abs(start_slope)
            return scale
        elseif slope > 0
            low, low_slope = scale, slope
        else
            high, high_slope = scale, slope
        end
        scale = isfinite(high) ? clamp(low + (high - low) * low_slope / (low_slope - high_slope), low + 0.1 * (high - low), high - 0.1 * (high - low)) : 2 * scale
    end
    return scale
end

# ---- 조립 ----

"""
    thin_system(model, mesh)

푸는 동안 바뀌지 않는 것: 막대와 탄성 껍질의 강성 `linear`, 한쪽으로만 버티는 층이 있는 껍질 `one_sided`, 접촉을 볼 자리 `contacts`.
"""
function thin_system(model::ThinModel, mesh::ThinMesh)
    is_one_sided = [is_nonlinear(model.shells[shell.part].layers) for shell in mesh.shells]
    beam_blocks = map(mesh.beams) do beam
        rotation = beam_rotation(beam.axes)
        return transpose(rotation) * beam_matrices(model, beam)[1] * rotation
    end
    shell_blocks = threaded_map(mesh.shells[.!is_one_sided]) do shell
        sampled = sampled_shell(model, mesh, shell)
        return first(shell_response(sampled.samples, sampled.drilling, sampled.layers, zeros(SHELL_DOFS)))
    end
    dofs = [beam_dofs.(mesh.beams); shell_dofs.(mesh.shells[.!is_one_sided])]
    linear = gather_stiffness(dofs, [beam_blocks; shell_blocks], thin_dof_count(mesh))
    one_sided = threaded_map(shell -> sampled_shell(model, mesh, shell), mesh.shells[is_one_sided])
    return (linear=linear, one_sided=one_sided, contacts=contact_points(model, mesh))
end

# 껍질 요소 하나의 자유도, 층, 적분점, 법선 둘레의 회전을 묶는 강성
function sampled_shell(model::ThinModel, mesh::ThinMesh, shell::ShellElement)
    places, layers = shell_places(mesh, shell), model.shells[shell.part].layers
    return (dofs=shell_dofs(shell), layers=layers, samples=shell_samples(places, shell, layers), drilling=drilling_stiffness(places, shell, layers))
end

function threaded_map(change, items)
    tasks = [Threads.@spawn map(change, items[part]) for part in Iterators.partition(eachindex(items), max(1, cld(length(items), 4 * Threads.nthreads())))]
    return reduce(vcat, fetch.(tasks); init=[])
end

"""
    system_response(system, u) -> (stiffness, forces)

변위 `u`에서 안쪽 힘과 접선 강성: 탄성인 부분 K₀ u, 한쪽으로만 버티는 껍질, 닿은 자리의 벌칙을 더한다.
"""
function system_response(system, u::Vector{Float64})
    responses = threaded_map(shell -> shell_response(shell.samples, shell.drilling, shell.layers, u[shell.dofs]), system.one_sided)
    touching = touching_points(system, u)
    forces = gather_system_forces(system, u, last.(responses), touching)
    if isempty(touching) && isempty(responses)
        return system.linear, forces
    end
    blocks = [first.(responses); [point.stiffness_n_m .* (point.row * transpose(point.row)) for point in touching]]
    dofs = [[shell.dofs for shell in system.one_sided]; [point.dofs for point in touching]]
    return system.linear + gather_stiffness(dofs, blocks, length(u)), forces
end

function system_forces(system, u::Vector{Float64})
    shell_parts = threaded_map(shell -> shell_forces(shell.samples, shell.drilling, shell.layers, u[shell.dofs]), system.one_sided)
    return gather_system_forces(system, u, shell_parts, touching_points(system, u))
end

touching_points(system, u::Vector{Float64}) = [point for point in system.contacts if contact_gap(point, u) < 0]

function gather_system_forces(system, u::Vector{Float64}, shell_parts, touching)
    forces = system.linear * u
    for (shell, own_forces) in zip(system.one_sided, shell_parts)
        forces[shell.dofs] .+= own_forces
    end
    for point in touching
        forces[point.dofs] .-= contact_force(point, u) .* point.row
    end
    return forces
end

# 요소의 블록을 희소 행렬 하나로 모은다.
function gather_stiffness(dofs, blocks, dof_count::Integer)
    rows, columns, values = Int[], Int[], Float64[]
    for (own_dofs, block) in zip(dofs, blocks)
        append!(rows, repeat(own_dofs, length(own_dofs)))
        append!(columns, repeat(own_dofs; inner=length(own_dofs)))
        append!(values, vec(block))
    end
    return sparse(rows, columns, values, dof_count, dof_count)
end

# ---- 하중과 받침 ----

"""
    place_shares(mesh, model, place) -> Vector{(절점, 몫)}

자리의 절점마다 전체 힘을 나눠 갖는 몫 (합이 1). 점은 똑같이, 변은 길이에 고르게 (요소마다 1/6, 4/6, 1/6), 껍질은 넓이에 고르게 나눈다.
"""
function place_shares(mesh::ThinMesh, model::ThinModel, place::ThinPlace)
    shares = Dict{Int, Float64}()
    give(node, amount) = shares[node] = get(shares, node, 0.0) + amount
    foreach(point -> give(point, 1.0), place.points)
    for nodes in place_chains(mesh, place)
        for k in 1:2:(length(nodes) - 2)
            first_node, middle, last_node = nodes[k:(k + 2)]
            length_m = quadratic_length(mesh.coordinates_m[first_node], mesh.coordinates_m[middle], mesh.coordinates_m[last_node])
            give(first_node, length_m / 6)
            give(middle, 4 * length_m / 6)
            give(last_node, length_m / 6)
        end
    end
    for shell in mesh.shells
        if model.shells[shell.part].name in place.surfaces
            forces = shell_surface_load(shell_places(mesh, shell), shell, _ -> (1.0, 0.0, 0.0))
            foreach(k -> give(shell.nodes[k], forces[NODE_DOFS * (k - 1) + 1]), 1:SHELL_NODES)
        end
    end
    total = sum(values(shares))
    return [(node, amount / total) for (node, amount) in sort(collect(shares))]
end

# 세 절점을 지나는 2차 곡선의 길이
function quadratic_length(start::Point3, middle::Point3, stop::Point3)
    speed(x) = norm3(add3(add3(scale3(start, x - 0.5), scale3(middle, -2 * x)), scale3(stop, x + 0.5)))
    return sum(weight * speed(x) for (x, weight) in zip(THREE_POINTS, THREE_WEIGHTS))
end

# 자리에 든 변과 관의 끝마다의 절점 목록
function place_chains(mesh::ThinMesh, place::ThinPlace)
    for edge in place.edges
        if !haskey(mesh.edge_nodes, edge)
            throw(ArgumentError("points $(edge[1]) and $(edge[2]) are not an edge of a shell"))
        end
    end
    return [[mesh.edge_nodes[edge] for edge in place.edges]; [mesh.end_nodes[side] for side in place.ends]]
end

function place_nodes(mesh::ThinMesh, model::ThinModel, place::ThinPlace)
    nodes = [place.points; reduce(vcat, place_chains(mesh, place); init=Int[])]
    for shell in mesh.shells
        if model.shells[shell.part].name in place.surfaces
            append!(nodes, shell.nodes)
        end
    end
    return sort(unique(nodes))
end

# 하중 벡터: 막대의 고른 힘, 껍질의 압력과 무게, 자리에 준 힘
function thin_loads(model::ThinModel, mesh::ThinMesh)
    loads = zeros(thin_dof_count(mesh))
    for beam in mesh.beams
        loads[beam_dofs(beam)] .+= transpose(beam_rotation(beam.axes)) * beam_matrices(model, beam)[2]
    end
    for shell in mesh.shells
        part = model.shells[shell.part]
        weight = scale3(model.gravity_m_s2, sum(layer.material.density_kg_m3 * layer.thickness_m for layer in part.layers))
        pressure_pa = sum(load.pressure_pa for load in model.pressures if load.shell == part.name; init=0.0)
        if norm3(weight) > 0 || pressure_pa != 0
            loads[shell_dofs(shell)] .+= shell_surface_load(shell_places(mesh, shell), shell, normal -> sub3(weight, scale3(normal, pressure_pa)))
        end
    end
    for load in model.loads, (node, share) in place_shares(mesh, model, load.place)
        loads[node_dofs(node)] .+= share .* [load.force_n..., load.torque_n_m...]
    end
    return loads
end

# 정한 자유도 => 값. 한 자유도에 다른 값을 두 번 주면 오류다.
function prescribed_dofs(model::ThinModel, mesh::ThinMesh)
    prescribed = Dict{Int, Float64}()
    for support in model.supports, node in place_nodes(mesh, model, support.place)
        for (dof, value) in zip(node_dofs(node), support.displacements)
            if value === nothing
                continue
            elseif haskey(prescribed, dof) && prescribed[dof] != value
                throw(ArgumentError("the place $(mesh.coordinates_m[node]) is held at two different displacements, $(prescribed[dof]) and $(value)"))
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
