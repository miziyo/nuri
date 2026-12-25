# 다른 칸 크기로 푼 답에서 시작하기. 거친 칸은 한 단계가 싸고 시간 간격도 길다. 그래서 멈춘 유체에서 시작한 큰 소용돌이를
# 거친 칸에서 먼저 흘려보내고, 가는 칸은 남은 차이만 푼다. 정상 해는 시작하는 상태에 따라 달라지지 않는다.

# 격자 안으로 당긴 점. 칸 크기가 다르면 두 격자의 상자가 조금 다르다.
function clamp_into(grid::StaggeredGrid, point)
    margin = 1e-6 * grid.h
    return ntuple(a -> clamp(point[a], grid.origin[a] + margin, grid.origin[a] + grid.dims[a] * grid.h - margin), 3)
end

"""
    start_from!(simulation, previous) -> simulation

칸 크기가 다른 `previous`의 속도, 압력, k, ε을 옮겨 시작한다. 두 풀이의 형상과 포트는 같아야 한다.
두께에 칸이 하나인 2D 흐름에서는 두께가 달라도 된다.
"""
function start_from!(simulation::InternalFlowSimulation, previous::InternalFlowSimulation)
    if length(simulation.openings) != length(previous.openings) || solves_turbulence(simulation) != solves_turbulence(previous)
        throw(ArgumentError("the previous solution must have the same ports and the same turbulence setting"))
    end
    grid, aperture = simulation.grid, simulation.cuts.aperture
    has_pressure = simulation.poisson.levels[1].inverse_diagonal
    for cell in interior_cells(grid)
        for d in 1:3
            if aperture[cell, d] > 0
                simulation.u[cell, d] = velocity_at(previous, clamp_into(previous.grid, face_center(grid, cell, d)))[d]
            end
        end
        if has_pressure[cell] != 0
            pressure_pa = fluid_pressure(previous, clamp_into(previous.grid, cell_center(grid, cell)))
            if pressure_pa !== nothing
                simulation.pressure[cell] = pressure_pa / previous.density
            end
        end
    end
    for (opening, old) in zip(simulation.openings, previous.openings)
        opening.boundary_pressure = old.boundary_pressure
        set_inflow!(simulation.u, opening, 0.0)
    end
    fill_port_ghosts!(simulation, simulation.u)
    project_internal!(simulation, simulation.u)
    simulation.potential .= 0.0
    if solves_turbulence(simulation)
        copy_turbulence!(simulation, previous)
    end
    return simulation
end

# k와 ε은 가장 가까운 유체 칸의 값을 쓴다. 벽 옆에서 크게 변하므로 섞지 않는다.
function copy_turbulence!(simulation::InternalFlowSimulation, previous::InternalFlowSimulation)
    grid, old_grid = simulation.grid, previous.grid
    model, old = simulation.turbulence, previous.turbulence
    inside = interior_cells(old_grid)
    for cell in interior_cells(grid)
        if model.wall_distance[cell] <= 0
            continue
        end
        center = clamp_into(old_grid, cell_center(grid, cell))
        home = CartesianIndex(ntuple(a -> floor(Int, (center[a] - old_grid.origin[a]) / old_grid.h) + 2, 3))
        nearby = [home + shift for shift in CartesianIndices((-1:1, -1:1, -1:1)) if home + shift in inside && old.wall_distance[home + shift] > 0]
        if !isempty(nearby)
            nearest = argmin(place -> norm3(sub3(cell_center(old_grid, place), center)), nearby)
            model.k[cell] = old.k[nearest]
            model.epsilon[cell] = old.epsilon[nearest]
        end
    end
    match_frequency!(model, model.frequency)
    update_viscosity!(simulation, model)
    return model
end
