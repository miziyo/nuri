# 벽 옆만 가늘게 나눈 격자의 난류 정상 흐름 풀이.
#
# 단계마다 `InternalFlowSimulation` 하나를 두고 균일 격자의 식을 그대로 쓴다. 첫 단계만 포트를 가진다. 한 걸음은 다음과 같다 (`march_levels!`).
#   1. 가장 가는 단계부터 속도를 전진한다. 굵은 단계는 맞닿은 면의 유량으로 가는 유량의 합을 읽으므로, 단계 사이에서 운동량을 나르는 유량이 같다.
#   2. 모든 단계의 칸을 한 식에 넣어 압력을 푼다 (`CompositePoisson`).
#   3. 속도, 압력, k, ε, ν_t를 단계 사이에 옮긴다 (`LevelExchange`).
# 가는 단계의 시간 단계는 칸 크기에 맞춰 짧게 한다 (`time_share`). 정상 해는 시간 단계와 관계없다.

# 더 가는 단계의 풀이를 만든다. `main`은 첫 단계다.
function refined_level(main::InternalFlowSimulation, plans::Vector{PatchPlan}, number::Integer, refinement::WallRefinement)
    plan = plans[number]
    has_finer = number < length(plans)
    finer = has_finer ? patch_simulation(main, plans, number + 1, refinement) : nothing
    exchange = has_finer ? LevelExchange(plan, plans[number + 1]) : nothing
    border = [(cell, d, plan.is_own[cell]) for d in 1:3 for cell in plan.cuts.faces[d] if plan.is_own[cell] != plan.is_own[cell - unit_offset(d)]]
    return RefinedLevel(plan.is_own, plan.is_near, border, 0.5^(number - 1), finer, exchange, refinement)
end

function patch_simulation(main::InternalFlowSimulation, plans::Vector{PatchPlan}, number::Integer, refinement::WallRefinement)
    plan = plans[number]
    grid, cuts = plan.grid, plan.cuts
    u = fill_wall_velocity!(vector_field(grid), grid, plan.region, cuts)
    return InternalFlowSimulation(grid, plan.region, cuts, flux_shifts(grid, cuts), FlowOpening[], (fluid_fraction=cuts.aperture,), main.nu, main.density, main.scheme,
                                  u, copy(u), copy(u), scalar_field(grid), scalar_field(grid), scalar_field(grid), vector_field(grid), PatchPressure(plan.is_solved), 0.0, 0,
                                  main.cfl, main.reference_velocity, main.reference_length, main.poisson_tolerance, 0, nothing, nothing, nothing, nothing,
                                  refined_level(main, plans, number, refinement))
end

"""
    flow_levels(simulation) -> Vector{InternalFlowSimulation}

굵은 단계부터 차례대로 모든 단계의 풀이. 나누지 않은 격자이면 자기 하나다.
"""
function flow_levels(simulation::InternalFlowSimulation)
    levels = [simulation]
    while levels[end].refined !== nothing && levels[end].refined.finer !== nothing
        push!(levels, levels[end].refined.finer)
    end
    return levels
end

"""
    CompositePoisson(plans, coefficient, anchors) -> CompositePoisson

`coefficient`는 첫 단계의 면 계수, `anchors`는 비스듬한 압력 포트에 닿은 칸의 계수다 (`MultigridPoisson`과 같다).
`coefficient`에서는 압력 포트가 닿은 영역 경계의 계수만 읽는다.
"""
function CompositePoisson(plans::Vector{PatchPlan}, coefficient::Array{Float64, 4}, anchors)
    cells = [[cell for cell in interior_cells(plan.grid) if plan.is_own[cell] && plan.is_solved[cell]] for plan in plans]
    numbers = [zeros(Int, array_size(plan.grid)) for plan in plans]
    count = 0
    for level in eachindex(plans), cell in cells[level]
        count += 1
        numbers[level][cell] = count
    end
    # 다른 단계의 칸은 그 칸을 담는 앞 단계의 칸이다.
    number_of(level, cell) = plans[level].is_own[cell] ? numbers[level][cell] : numbers[level - 1][parent_cell(plans[level].low, cell)]
    rows, columns, values = Int[], Int[], Float64[]
    diagonal = zeros(count)
    faces = [PressureFace[] for _ in plans]
    for (level, plan) in enumerate(plans), d in 1:3, cell in plan.cuts.faces[d]
        h, share = plan.grid.h, 0.5^(level - 1)
        lower, upper = number_of(level, cell - unit_offset(d)), number_of(level, cell)
        if lower == 0 || upper == 0
            throw(ErrorException("wall refinement: an open face touches a cell without fluid"))
        end
        gap = plan.is_own[cell] == plan.is_own[cell - unit_offset(d)] ? h : 1.5 * h
        push!(faces[level], PressureFace(cell, d, lower, upper, share / gap))
        weight = share * plan.cuts.aperture[cell, d] * h^2 / gap
        append!(rows, (lower, upper))
        append!(columns, (upper, lower))
        append!(values, (weight, weight))
        diagonal[lower] -= weight
        diagonal[upper] -= weight
    end
    grid = plans[1].grid
    has_fixed_pressure = false
    for axis in 1:3, side in (:lower, :upper)
        index = boundary_face_index(grid, axis, side)
        for cell in cells[1]
            face = side == :lower ? cell : cell + unit_offset(axis)
            if face[axis] == index && coefficient[face, axis] > 0
                diagonal[numbers[1][cell]] -= coefficient[face, axis] * grid.h
                has_fixed_pressure = true
            end
        end
    end
    for (cell, anchor) in anchors
        diagonal[numbers[1][cell]] -= anchor * grid.h
        has_fixed_pressure = true
    end
    append!(rows, 1:count)
    append!(columns, 1:count)
    append!(values, diagonal)
    keys = [OctreeKey(level - 1, (Tuple(cell) .- 2 .+ plan.offset)...) for (level, plan) in enumerate(plans) for cell in cells[level]]
    solver = OctreePoisson(sparse(rows, columns, values, count, count), keys; singular=!has_fixed_pressure)
    return CompositePoisson(solver, plans[1].is_solved, cells, faces, zeros(count), zeros(count))
end

# 푸는 칸마다 흘러 나가는 유량 (m³/s)을 `poisson.source`에 모은다. 단계가 만나는 면에서는 가는 면의 유량을 쓴다.
function gather_outflow!(levels, velocities, poisson::CompositePoisson)
    for number in length(levels):-1:1
        level = levels[number]
        face_flux!(level.face_flux, level, velocities[number])
        if number < length(levels)
            fill_from!(level.face_flux, level.refined.exchange.mean_flux, levels[number + 1].face_flux)
        end
    end
    position = 0
    for (level, cells) in zip(levels, poisson.cells)
        flux, area = level.face_flux, level.grid.h^2
        for cell in cells
            position += 1
            poisson.source[position] = area * sum(d -> flux[cell + unit_offset(d), d] - flux[cell, d], 1:3)
        end
    end
    return poisson.source
end

# 모든 단계의 칸에서 발산의 최댓값 (1/s)
function max_divergence_of_levels(simulation::InternalFlowSimulation)
    levels = flow_levels(simulation)
    outflow = gather_outflow!(levels, [level.u for level in levels], simulation.poisson)
    largest = 0.0
    position = 0
    for (level, cells) in zip(levels, simulation.poisson.cells)
        here = view(outflow, position .+ eachindex(cells))
        largest = max(largest, maximum(abs, here; init=0.0) / level.grid.h^3)
        position += length(cells)
    end
    return largest
end

# 모든 단계의 속도를 함께 투영한다. `u`는 첫 단계의 `u` 또는 `u_next`이고, 다른 단계도 같은 이름의 배열을 고친다. φ는 단계마다의 `potential`에 남는다.
function project_levels!(simulation::InternalFlowSimulation, u)
    poisson = simulation.poisson
    levels = flow_levels(simulation)
    velocities = [level === simulation ? u : (u === simulation.u ? level.u : level.u_next) for level in levels]
    gather_outflow!(levels, velocities, poisson)
    finest = levels[end].grid.h
    fill!(poisson.solution, 0.0)
    tolerance = max(simulation.poisson_tolerance * finest^2, LOOSE_PRESSURE * maximum(abs, poisson.source))
    iterations, _ = solve_octree_poisson!(poisson.solver, poisson.solution, poisson.source; tolerance=tolerance)
    simulation.last_poisson_iterations += iterations
    position = 0
    for (number, level) in enumerate(levels)
        for cell in poisson.cells[number]
            position += 1
            level.potential[cell] = poisson.solution[position]
        end
        velocity = velocities[number]
        for face in poisson.faces[number]
            velocity[face.cell, face.axis] -= face.slope * (poisson.solution[face.upper] - poisson.solution[face.lower])
        end
    end
    for opening in simulation.openings
        if !is_inflow(opening.port)
            correct_port!(simulation, opening, u)
        end
    end
    exchange_levels!(levels, velocities, :mean_velocity, :halo_velocity)
    return u
end

# 한 걸음마다 압력 식의 잔차를 이 비율까지만 줄인다. 남은 만큼은 다음 걸음이 줄인다.
const LOOSE_PRESSURE = 0.01

# 가는 값의 평균을 굵은 단계로 (가는 쪽부터), 굵은 값의 보간을 가는 단계의 둘레로 (굵은 쪽부터) 옮긴다. `fields`는 단계마다의 배열이다.
function exchange_levels!(levels, fields, mean::Symbol, halo::Symbol)
    for number in (length(levels) - 1):-1:1
        fill_from!(fields[number], getfield(levels[number].refined.exchange, mean), fields[number + 1])
    end
    for number in eachindex(levels)
        if number > 1
            fill_from!(fields[number], getfield(levels[number - 1].refined.exchange, halo), fields[number - 1])
        end
        if ndims(fields[number]) == 4
            fill_port_ghosts!(levels[number], fields[number])
        end
    end
    return fields
end

# 음해 전진 한 걸음 (`march_step!`)
function march_levels!(simulation::InternalFlowSimulation, dt::Real)
    levels = flow_levels(simulation)
    simulation.last_poisson_iterations = 0
    for level in reverse(levels)
        advance_stage!(level, level.u_next, dt * level.refined.time_share)
    end
    project_levels!(simulation, simulation.u_next)
    for level in levels
        level.u .= level.u_next
        level.pressure .+= level.potential ./ dt
    end
    exchange_levels!(levels, [level.pressure for level in levels], :mean_cells, :halo_pressure)
    match_port_pressures!(simulation, dt)
    for level in levels
        advance_scalars!(level, level.turbulence, dt * level.refined.time_share)
    end
    update_viscosity!(simulation, simulation.turbulence)
    if simulation.heat !== nothing
        advance_heat!(simulation, simulation.heat, dt)
    end
    simulation.time += dt
    simulation.steps += 1
    return simulation
end

# 모든 단계의 k와 ε을 서로 맞추고 점성을 구한다.
function update_refined_viscosity!(simulation::InternalFlowSimulation, model::TurbulenceModel)
    levels = flow_levels(simulation)
    models = [level.turbulence for level in levels]
    exchange_levels!(levels, [part.k for part in models], :mean_cells, :halo_cells)
    exchange_levels!(levels, [part.epsilon for part in models], :mean_cells, :halo_cells)
    for level in levels
        update_cell_viscosity!(level, level.turbulence)
    end
    exchange_levels!(levels, [part.eddy_viscosity for part in models], :mean_viscosity, :halo_viscosity)
    for level in levels
        update_face_viscosity!(level, level.turbulence)
    end
    return model
end

# 굵은 칸의 평균만 보면 가는 칸에서 아직 변하는 흐름을 놓친다. 그래서 정상 판정은 모든 단계의 속도를 본다.
marched_velocities(simulation::InternalFlowSimulation) =
    [(level.u, is_refined(level) ? level.refined.time_share : 1.0) for level in flow_levels(simulation)]

"""
    level_at(simulation, point) -> InternalFlowSimulation

점을 담는 칸을 푸는 단계. 벽 옆을 나누지 않은 격자이면 자기 자신이다.
"""
function level_at(simulation::InternalFlowSimulation, point)
    if !is_refined(simulation)
        return simulation
    end
    levels = flow_levels(simulation)
    return levels[level_number(levels, point)]
end

# 점을 담는 칸을 푸는 단계의 번호. 격자 밖의 점이면 첫 단계다.
function level_number(levels, point)
    for number in length(levels):-1:2
        level = levels[number]
        cell = CartesianIndex(ntuple(a -> floor(Int, (point[a] - level.grid.origin[a]) / level.grid.h) + 2, 3))
        if checkbounds(Bool, level.refined.is_own, cell) && level.refined.is_own[cell]
            return number
        end
    end
    return 1
end

velocity_at(simulation::InternalFlowSimulation, point) = uniform_velocity(level_at(simulation, point), point)
