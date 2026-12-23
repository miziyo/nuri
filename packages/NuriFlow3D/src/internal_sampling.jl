# 내부 유동의 결과를 화면과 검사에 쓰기: 유체 안의 압력과 속도 읽기, 고른 간격의 3D 표본, 칸을 키워 다시 푼 답과의 차이.

# 칸에 풀이한 압력이 있는지. 벽 속의 칸에는 없다.
has_cell_pressure(simulation::InternalFlowSimulation, level, cell) = simulation.poisson.levels[1].inverse_diagonal[cell] != 0
has_cell_pressure(simulation::InternalOctreeSimulation, level, cell) = has_pressure(simulation.grid, level, cell)

# 점 둘레의 여덟 칸을 잇는 3선형 보간. `value_at(level, cell)`을 읽는다. 균일 격자의 level은 늘 0이다.
corner_sum(value_at, simulation::InternalOctreeSimulation, point) = octree_trilinear(value_at, simulation.grid, point, 0)

function corner_sum(value_at, simulation::InternalFlowSimulation, point)
    index = fractional_index(simulation.grid, point, 0)
    base = ntuple(a -> clamp(floor(Int, index[a]), 1, size(simulation.pressure, a) - 1), 3)
    share = ntuple(a -> clamp(index[a] - base[a], 0.0, 1.0), 3)
    total = 0.0
    for corner in CartesianIndices((0:1, 0:1, 0:1))
        weight = prod(corner[a] == 1 ? share[a] : 1 - share[a] for a in 1:3)
        total += weight * value_at(0, CartesianIndex(base) + corner)
    end
    return total
end

const SMALLEST_FLUID_SHARE = 1e-3

"""
    fluid_pressure(simulation, point) -> Float64 또는 nothing

점 `point` (m)의 압력 (Pa). `pressure_at`은 벽 속 칸의 압력을 0으로 섞어 읽어서 벽 근처에서 틀린다. 여기서는 유체가 있는 칸만 읽고 그 무게로 나눈다.
둘레에 유체가 있는 칸이 없으면 `nothing`이다.
"""
function fluid_pressure(simulation::AbstractInternalFlow, point)
    share = corner_sum((level, cell) -> has_cell_pressure(simulation, level, cell) ? 1.0 : 0.0, simulation, point)
    if share < SMALLEST_FLUID_SHARE
        return nothing
    end
    return simulation.density * solved_pressure_sum(simulation, point) / share
end

# 유체가 있는 칸의 압력에 보간의 무게를 곱해 더한 값. 옥트리의 pressure_at은 유체가 없는 칸을 이미 0으로 읽는다.
solved_pressure_sum(simulation::InternalOctreeSimulation, point) = pressure_at(simulation, point)
solved_pressure_sum(simulation::InternalFlowSimulation, point) =
    corner_sum((level, cell) -> has_cell_pressure(simulation, level, cell) ? simulation.pressure[cell] : 0.0, simulation, point)

fluid_speed(simulation::AbstractInternalFlow, point) = norm3(velocity_at(simulation, point))

"""
    fastest_point(simulation) -> (speed_m_s, point)

칸 중심에서 잰 가장 빠른 속력과 그 자리.
"""
function fastest_point(simulation::AbstractInternalFlow)
    best = (0.0, (0.0, 0.0, 0.0))
    for center in solved_centers(simulation)
        speed = fluid_speed(simulation, center)
        if speed > best[1]
            best = (speed, center)
        end
    end
    return best
end

"""
    largest_reynolds(result) -> Float64

내부 유동에서 가장 큰 레이놀즈 수. 풀이한 유량으로 포트마다 구한 값 (평균 속도 × 수력 지름 / ν)과, 가장 빠른 자리의 값 가운데 큰 쪽이다.
가장 빠른 자리의 값은 속력 × 벽까지의 거리 / ν다. 둥근 관의 중심에서는 관의 레이놀즈 수와 같다. 그래서 포트보다 좁은 목도 본다.
시간에 따라 변하는 흐름과 벽이 끄는 흐름은 케이스에 적은 속도로 구한 값도 본다. 끝 시각의 흐름만으로는 가장 빠른 때를 모른다.
"""
function largest_reynolds(result::FlowCaseResult)
    simulation = result.simulation
    region, nu = simulation.region, simulation.nu
    in_ports = [abs(port_flow_rate(simulation, number)) / opening.port.area_m2 * hydraulic_diameter(opening.port) / nu
                for (number, opening) in enumerate(simulation.openings)]
    box = bounding_box(region.shape)
    speed_m_s, point = fastest_point(simulation)
    at_fastest = speed_m_s * abs(wall_distance(region, point, maximum(box.hi .- box.lo))) / nu
    is_given = result.history !== nothing || !isempty(region.walls)
    given = is_given ? simulation.reference_velocity * simulation.reference_length / nu : 0.0
    return maximum(in_ports; init=max(at_fastest, given))
end

solved_centers(simulation::InternalFlowSimulation) =
    (cell_center(simulation.grid, cell) for cell in CartesianIndices(simulation.pressure) if has_cell_pressure(simulation, 0, cell))

function solved_centers(simulation::InternalOctreeSimulation)
    grid = simulation.grid
    return (cell_center(level_grid(grid, level), cell) for ((level, cell), is_active) in zip(grid.cells, grid.active_cells) if is_active)
end

"""
    FluidVolume(lower_m, spacing_m, counts, wall_distance_m, speed_m_s, pressure_pa)

유체를 덮는 고른 간격의 표본. 점 (i, j, k)는 `lower_m + spacing_m · (i−1, j−1, k−1)`에 있다.
`wall_distance_m`은 형상 표면까지의 거리이고 유체 안에서 음수다. 표면 바깥의 점에는, 안쪽 점과 직선으로 이으면 표면에서 맞는 값이 나오게 정한 값이 있다.
표면에서 두 간격 넘게 떨어진 바깥 점의 값은 0이고 뜻이 없다.
"""
struct FluidVolume
    lower_m::NTuple{3, Float64}
    spacing_m::Float64
    counts::NTuple{3, Int}
    wall_distance_m::Array{Float32, 3}
    speed_m_s::Array{Float32, 3}
    pressure_pa::Array{Float64, 3} # 압력 차이가 압력 자체보다 훨씬 작을 수 있어서 Float32로 두지 않는다.
end

const LARGEST_SAMPLE_COUNT = 300_000

"""
    fluid_volume(simulation; largest_count=LARGEST_SAMPLE_COUNT) -> FluidVolume

유체를 고른 간격으로 잰다. 간격은 가장 작은 칸이고, 점이 `largest_count`개를 넘으면 키운다.
"""
function fluid_volume(simulation::AbstractInternalFlow; largest_count::Integer=LARGEST_SAMPLE_COUNT)
    box = bounding_box(simulation.region.shape)
    counts_for(spacing) = ntuple(axis -> ceil(Int, (box.hi[axis] - box.lo[axis]) / spacing) + 3, 3)
    spacing_m = smallest_cell_size(simulation)
    while prod(counts_for(spacing_m)) > largest_count
        spacing_m *= 1.05
    end
    lower_m = ntuple(axis -> box.lo[axis] - spacing_m, 3)
    counts = counts_for(spacing_m)
    volume = FluidVolume(lower_m, spacing_m, counts, zeros(Float32, counts), zeros(Float32, counts), zeros(counts))
    Threads.@threads :greedy for layer in 1:counts[3]
        for place in CartesianIndices((counts[1], counts[2]))
            index = CartesianIndex(place, layer)
            point = ntuple(axis -> lower_m[axis] + (index[axis] - 1) * spacing_m, 3)
            distance = signed_distance(simulation.region.shape, point)
            volume.wall_distance_m[index] = distance
            if distance < 2 * spacing_m
                speed, pressure = distance <= 0 ? inside_values(simulation, point) : outside_values(simulation, point, distance)
                volume.speed_m_s[index] = speed
                volume.pressure_pa[index] = pressure
            end
        end
    end
    return volume
end

inside_values(simulation::AbstractInternalFlow, point) = (fluid_speed(simulation, point), nearest_pressure(simulation, point))

# 압력을 읽을 칸이 없으면 (벽에 붙은 작은 조각) 표면에서 멀어지는 쪽으로 반 칸씩 옮겨 읽는다.
function nearest_pressure(simulation::AbstractInternalFlow, point)
    step_m = local_cell_size(simulation, point) / 2
    for _ in 1:6
        found = fluid_pressure(simulation, point)
        if found !== nothing
            return found
        end
        point = sub3(point, scale3(outward_direction(simulation.region.shape, point, step_m), step_m))
    end
    return 0.0
end

# 표면까지의 거리가 가장 빨리 커지는 방향.
function outward_direction(shape, point, step_m::Real)
    difference(axis) = signed_distance(shape, Base.setindex(point, point[axis] + step_m / 2, axis)) - signed_distance(shape, Base.setindex(point, point[axis] - step_m / 2, axis))
    slope = (difference(1), difference(2), difference(3))
    size = norm3(slope)
    return size == 0 ? (0.0, 0.0, 0.0) : scale3(slope, 1 / size)
end

# 표면 바깥의 점: 표면에 비춘 안쪽 점의 값에서 구한다. 벽에서는 속력이 벽의 속력 v가 되게 2v − (안쪽 속력)을 쓰고, 포트에서는 안쪽 값을 그대로 쓴다.
function outside_values(simulation::AbstractInternalFlow, point, distance::Real)
    region = simulation.region
    outward = outward_direction(region.shape, point, distance)
    surface = sub3(point, scale3(outward, distance))
    mirrored = sub3(point, scale3(outward, 2 * distance))
    inner_speed = fluid_speed(simulation, mirrored)
    reach_m = 4 * distance
    is_wall = abs(wall_distance(region, point, reach_m)) < 1.5 * distance
    wall_speed = is_wall ? norm3(wall_velocity(region, surface, reach_m)) : inner_speed
    return (2 * wall_speed - inner_speed, nearest_pressure(simulation, mirrored))
end

# ---- 칸을 키워 다시 풀기 ----

"""
    solves_turbulence(simulation) -> Bool

난류 모형을 켜고 푸는 내부 유동인가.
"""
solves_turbulence(simulation::InternalFlowSimulation) = simulation.turbulence !== nothing
solves_turbulence(simulation::AbstractInternalFlow) = false

"""
    has_sudden_expansion(simulation) -> Bool

난류로 푼 형상에 단면이 날카롭게 바뀌는 자리가 있는가. 그런 형상은 압력 강하의 오차가 크다 (보고서 137).
"""
has_sudden_expansion(simulation::AbstractInternalFlow) = solves_turbulence(simulation) && any(simulation.turbulence.is_area_jump)

"""
    coarser_flow_change(result; ratio=2) -> (pressure, flow_rate)

정상 내부 유동 `result`를 칸이 `ratio`배 큰 격자로 다시 풀어, 포트 압력의 차이와 포트 유량이 바뀐 비율을 잰다.
압력은 포트 사이의 가장 큰 압력 차로, 유량은 가장 큰 포트 유량으로 나눈다. 큰 칸으로는 풀지 못하거나 (포트에 놓이는 칸이 너무 적거나 발산함) 정상에 닿지 않으면 `nothing`이다.
"""
function coarser_flow_change(result::FlowCaseResult; ratio::Real=2)
    simulation = result.simulation
    if isempty(simulation.openings)
        return nothing
    end
    decided(name, fallback) = (position = findlast(entry -> entry.name == name, result.decisions.decisions); position === nothing ? fallback : result.decisions.decisions[position].value)
    limits = (end_time=Float64(decided("time.end_time", result.run_status.time)), steady_tolerance=Float64(decided("time.steady_tolerance", AUTO_INTERNAL_STEADY_TOLERANCE)))
    coarse, status = try
        solve_coarser(simulation, ratio, limits, decided)
    catch exception
        # 견주려고 다시 푸는 일이 실패해도 이미 얻은 답은 그대로 쓴다.
        exception isa Union{ArgumentError, ErrorException} ? (return nothing) : rethrow()
    end
    if !status.steady
        return nothing
    end
    pressure_differences(flow) = [port_pressure(flow, 1) - port_pressure(flow, number) for number in eachindex(flow.openings)]
    flow_rates(flow) = [port_flow_rate(flow, number) for number in eachindex(flow.openings)]
    pressures_pa = [port_pressure(simulation, number) for number in eachindex(simulation.openings)]
    largest_pa = maximum(pressures_pa) - minimum(pressures_pa)
    largest_m3_s = maximum(abs, flow_rates(simulation))
    share(change, largest) = largest > 0 ? maximum(abs, change) / largest : 0.0
    return (pressure=share(pressure_differences(coarse) .- pressure_differences(simulation), largest_pa),
            flow_rate=share(flow_rates(coarse) .- flow_rates(simulation), largest_m3_s))
end

same_flow_settings(simulation::AbstractInternalFlow) =
    (nu=simulation.nu, density=simulation.density, scheme=simulation.scheme, cfl=simulation.cfl,
     reference_velocity=simulation.reference_velocity, reference_length=simulation.reference_length)

function solve_coarser(simulation::InternalFlowSimulation, ratio::Real, limits, decided)
    coarse = InternalFlowSimulation(simulation.region, ratio * simulation.grid.h; turbulence=solves_turbulence(simulation),
                                    turbulence_intensity=solves_turbulence(simulation) ? simulation.turbulence.intensity : nothing, same_flow_settings(simulation)...)
    return coarse, run_until_steady!(coarse; limits...)
end

# 옥트리는 벽 사이에 놓는 칸의 수도 함께 줄여야 모든 자리의 칸이 커진다.
function solve_coarser(simulation::InternalOctreeSimulation, ratio::Real, limits, decided)
    size_m = ratio * Float64(decided("grid.cell_size", smallest_cell_size(simulation)))
    cells_across = decided("grid.cells_across", AUTO_CELLS_ACROSS_PASSAGE) / ratio
    buffer_cells = decided("grid.buffer_cells", LEVEL_BUFFER_CELLS)
    tree = internal_octree(simulation.region, size_m; cells_across=cells_across, buffer_cells=buffer_cells)
    coarse = InternalOctreeSimulation(simulation.region, tree; same_flow_settings(simulation)...)
    if decided("grid.flow_refinement", false) != true
        return coarse, run_until_steady!(coarse; limits...)
    end
    refined = solve_refined_octree(coarse, size_m; cells_across=cells_across, buffer_cells=buffer_cells, limits...)
    return refined.simulation, refined.status
end
