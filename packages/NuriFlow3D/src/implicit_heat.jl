# 부력이 있는 난류의 정상 해를 음해 전진으로 찾을 때 온도의 식 (`implicit_march.jl`과 같은 방법).
#   (칸의 열용량/dt + Σ a + 벽 + 복사) δ − Σ a δ_이웃 = −(칸에서 나가는 열 − 받는 복사),  a = 들어오는 유량의 ρ c + 전도
# 오른쪽은 앞의 풀이와 같은 열의 균형이므로 정상 온도는 같다.

heat_sweep(::Nothing) = nothing
heat_sweep(heat::MarchingHeat) = HeatSweep(heat.mesh)

function HeatSweep(mesh::HeatMesh)
    count = length(mesh.centers)
    rows = [Int[] for _ in 1:count]
    for face in mesh.faces
        lower, upper = mesh.owners[face.lower], mesh.owners[face.upper]
        if lower != upper
            push!(rows[lower], upper)
            push!(rows[upper], lower)
        end
    end
    foreach(row -> unique!(sort!(row)), rows)
    start = cumsum([1; length.(rows)])
    slots = map(mesh.faces) do face
        lower, upper = mesh.owners[face.lower], mesh.owners[face.upper]
        lower == upper ? (0, 0) : (start[lower] - 1 + searchsortedfirst(rows[lower], upper), start[upper] - 1 + searchsortedfirst(rows[upper], lower))
    end
    neighbors = collect(Int, Iterators.flatten(rows))
    return HeatSweep(start, neighbors, zeros(length(neighbors)), slots, zeros(count), zeros(count), zeros(count))
end

# 한 단계 동안 온도의 변화 (K). 칸의 열용량이 0인 (다른 칸에 합친) 칸은 0이다.
function heat_changes!(sweep::HeatSweep, heat::BuoyantHeat, problem::HeatProblem, dt::Real)
    mesh, couplings, diagonal = problem.mesh, sweep.couplings, sweep.diagonal
    residual = heat_residual!(heat.residual, problem, heat.temperature, heat.gradients)
    for cell in eachindex(diagonal)
        sweep.force[cell] = radiation_source(heat.radiation, cell) - residual[cell]
    end
    fill!(couplings, 0.0)
    fill!(diagonal, 0.0)
    add_radiation_damping!(diagonal, heat, heat.radiation)
    @. diagonal += heat.heat_capacity * heat.volumes / (dt * heat.time_shares)
    for (face, (lower_slot, upper_slot)) in zip(mesh.faces, sweep.slots)
        if lower_slot > 0
            conductance = face_conductance(problem, face)
            into_upper = conductance + problem.heat_capacity * max(face.flow_m3_s, 0.0)
            into_lower = conductance + problem.heat_capacity * max(-face.flow_m3_s, 0.0)
            couplings[lower_slot] += into_lower
            couplings[upper_slot] += into_upper
            diagonal[mesh.owners[face.lower]] += into_lower
            diagonal[mesh.owners[face.upper]] += into_upper
        end
    end
    for face in mesh.port_faces
        diagonal[mesh.owners[face.cell]] += problem.heat_capacity * max(face.inflow_m3_s, 0.0)
    end
    for patch in mesh.patches
        diagonal[mesh.owners[patch.cell]] += wall_conductance(problem, patch)
    end
    return solve_heat_changes!(sweep, mesh.owners)
end

# 번호의 차례와 거꾸로를 번갈아 훑는다 (가우스-자이델).
function solve_heat_changes!(sweep::HeatSweep, owners)
    change = fill!(sweep.change, 0.0)
    for pass in 1:MARCH_SWEEPS, cell in (isodd(pass) ? (1:1:length(change)) : (length(change):-1:1))
        if owners[cell] == cell
            total = sweep.force[cell]
            @inbounds for entry in sweep.start[cell]:(sweep.start[cell + 1] - 1)
                total += sweep.couplings[entry] * change[sweep.neighbors[entry]]
            end
            change[cell] = total / sweep.diagonal[cell]
        end
    end
    return change
end
