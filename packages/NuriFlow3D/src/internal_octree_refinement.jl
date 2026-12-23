# 정상 해를 보고 옥트리의 칸을 더 나눈다. 폭만 보고 정한 칸은 넓은 곳을 지나는 제트에서 너무 굵다.

const LARGEST_REFINEMENT_ROUNDS = 4
# 칸을 고르는 동안에는 정상 판정을 이만큼 느슨하게 한다. 마지막 격자에서는 정한 값까지 푼다.
const REFINEMENT_TOLERANCE_FACTOR = 10.0

"""
    cells_to_refine(simulation, cells_across) -> Set{OctreeKey}

이웃한 세 속도의 두 번째 차이 |u₋ − 2u + u₊|가 한계보다 큰 칸. 한계는 폭에 칸이 `cells_across`개 놓인 곧은 관의 값
16 U/`cells_across`²이다 (u = 2U (1 − 4r²/D²), U는 대표 속도). 그래서 어디에서나 관 속과 비슷한 정확도가 된다.
가장 가는 칸과, 벽에 막힌 방향은 보지 않는다.
"""
function cells_to_refine(simulation::InternalOctreeSimulation, cells_across::Real)
    grid, u = simulation.grid, simulation.u
    limit = 16 * simulation.reference_velocity / cells_across^2
    finest = length(grid.grids) - 1
    chosen = Set{OctreeKey}()
    for (f, (level, _, _)) in enumerate(grid.faces)
        if level == finest || !grid.solved_faces[f] || grid.aperture[f] == 0
            continue
        end
        for e in 1:3
            both_open = 0x03 << (2 * (e - 1))
            if grid.open_neighbors[f] & both_open == both_open &&
               abs(u[grid.stencil[8 * (e - 1) + 6, f]] + u[grid.stencil[8 * (e - 1) + 7, f]] - 2 * u[f]) > limit
                for number in (grid.lower_cells[f], grid.upper_cells[f])
                    if grid.cells[number][1] == level
                        push!(chosen, octree_key(grid.cells[number]))
                    end
                end
            end
        end
    end
    return chosen
end

"""
    start_from!(simulation, previous) -> simulation

다른 옥트리에서 푼 `previous`의 속도와 압력을 옮겨 시작한다.
"""
function start_from!(simulation::InternalOctreeSimulation, previous::InternalOctreeSimulation)
    grid = simulation.grid
    for (f, (level, cell, d)) in enumerate(grid.faces)
        simulation.u[f] = velocity_at(previous, face_center(level_grid(grid, level), cell, d))[d]
    end
    for number in findall(grid.active_cells)
        level, cell = grid.cells[number]
        # 벽 속의 칸을 섞지 않은 압력. 읽을 칸이 없으면 처음 압력을 그대로 둔다.
        pressure_pa = fluid_pressure(previous, cell_center(level_grid(grid, level), cell))
        if pressure_pa !== nothing
            simulation.pressure[number] = pressure_pa / previous.density
        end
    end
    for (opening, old) in zip(simulation.openings, previous.openings)
        opening.boundary_pressure = old.boundary_pressure
        set_inflow!(simulation.u, opening, 0.0)
    end
    fill_ghosts!(simulation, simulation.u)
    project_internal!(simulation, simulation.u)
    simulation.potential .= 0.0
    return simulation
end

"""
    solve_refined_octree(simulation, finest_m; cells_across, buffer_cells, cell_limit, end_time, steady_tolerance, cfl, monitor)

정상 흐름을 풀고, `cells_to_refine`이 고른 칸을 나눠 다시 푼다. 고른 칸이 없거나, 유체가 있는 칸이 `cell_limit`를 넘거나,
$(LARGEST_REFINEMENT_ROUNDS)번 나누면 멈춘다. `simulation`은 `internal_octree(region, finest_m; cells_across, buffer_cells)`로 만든 것이어야 한다.
결과: (simulation, status, cell_counts, complete). `complete`는 더 나눌 칸이 없는지다.
"""
function solve_refined_octree(simulation::InternalOctreeSimulation, finest_m::Real; cells_across::Real=AUTO_CELLS_ACROSS_PASSAGE,
                              buffer_cells::Integer=LEVEL_BUFFER_CELLS, cell_limit::Integer=typemax(Int), end_time::Real,
                              steady_tolerance::Real=1e-4, cfl::Real=steady_cfl(simulation), monitor=nothing)
    region = simulation.region
    settings = (nu=simulation.nu, density=simulation.density, scheme=simulation.scheme, cfl=simulation.cfl,
                reference_velocity=simulation.reference_velocity, reference_length=simulation.reference_length)
    cell_counts = [count(simulation.grid.active_cells)]
    more = Set{OctreeKey}()
    chords = passage_chords(region, finest_m)
    complete = false
    for _ in 1:LARGEST_REFINEMENT_ROUNDS
        run_until_steady!(simulation; end_time=end_time, steady_tolerance=REFINEMENT_TOLERANCE_FACTOR * steady_tolerance, cfl=cfl, confirm=false, monitor=monitor)
        chosen = cells_to_refine(simulation, cells_across)
        if isempty(chosen)
            complete = true
            break
        end
        union!(more, chosen)
        tree = internal_octree(region, finest_m; cells_across=cells_across, buffer_cells=buffer_cells, more=more, chords=chords)
        # 큰 풀이를 만들고 버리지 않게, 중심이 유체에 있는 칸을 먼저 센다.
        if cell_limit < typemax(Int) && fluid_leaf_count(region, tree) > cell_limit
            break
        end
        finer = InternalOctreeSimulation(region, tree; previous=simulation.grid, settings...)
        if count(finer.grid.active_cells) > cell_limit
            break
        end
        simulation = start_from!(finer, simulation)
        push!(cell_counts, count(simulation.grid.active_cells))
    end
    status = run_until_steady!(simulation; end_time=simulation.time + end_time, steady_tolerance=steady_tolerance, cfl=cfl, monitor=monitor)
    complete = complete || isempty(cells_to_refine(simulation, cells_across))
    return (simulation=simulation, status=status, cell_counts=cell_counts, complete=complete)
end
