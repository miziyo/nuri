# 옥트리 위의 내부 유동 풀이. 시간 전진 순서는 균일 격자의 `step!`과 같다 (정상 해가 dt와 관계없다).
# 압력 풀이는 이웃 칸 사이의 단순한 기울기로 하고, 운동량은 보간한 정확한 압력 기울기를 쓴다.
# 정상 해에서는 압력을 고치는 양 φ가 0이므로 단순한 기울기의 오차가 답에 남지 않는다.

"""
    OctreeOpening

포트의 칸 면. `faces`는 면 번호, `sides`는 유체에서 바깥으로 가는 방향 (+1 또는 −1), `cells`는 유체 쪽 칸,
`velocities`는 유입 속도 (축의 양의 방향이 양수)다. `inner_faces`는 이웃 값을 빌려 읽는 면이다: 축에 수직인 포트는
영역 경계에 있으므로 바로 안쪽 면, 비스듬한 포트는 자기 자신이다. `section_weights`는 포트 면의 평균 압력을 읽는 무게다.
`changing_profile`은 `PortOpening`과 같다. `ghosts`는 비스듬한 포트의 바깥 면이다. 유입이면 `ghost_velocities`를, 압력 포트면 안쪽 면 `donors`의 값을 쓴다.
"""
mutable struct OctreeOpening <: FlowOpening
    port::FlowPort
    h::Float64
    faces::Vector{Int}
    sides::Vector{Int}
    inner_faces::Vector{Int}
    cells::Vector{Int}
    velocities::Vector{Float64}
    section_weights::Vector{Pair{Int, Float64}}
    boundary_pressure::Float64
    ghosts::Vector{Int}
    ghost_velocities::Vector{Float64}
    donors::Vector{Int}
    changing_profile::Union{Nothing, ChangingProfile}
end

"""
    InternalOctreeSimulation

옥트리 위의 내부 유동 상태. `u`는 면 속도 뒤에 보간한 값 (`grid.velocity_ghosts`)을 이은 목록 (m/s), `pressure`는 칸의 p/ρ (m²/s²)다.
"""
mutable struct InternalOctreeSimulation{S <: ConvectionScheme} <: AbstractInternalFlow
    grid::InternalOctreeGrid
    region::FluidRegion
    openings::Vector{OctreeOpening}
    flux_shifts::Vector{Tuple{Int, NTuple{2, Int}, NTuple{2, Float64}}}
    nu::Float64
    density::Float64
    scheme::S
    u::Vector{Float64}
    u_start::Vector{Float64}
    u_next::Vector{Float64}
    pressure::Vector{Float64}
    pressure_values::Vector{Float64}
    potential::Vector{Float64}
    source::Vector{Float64}
    face_flux::Vector{Float64}
    poisson::OctreePoisson
    time::Float64
    steps::Int
    cfl::Float64
    reference_velocity::Float64
    reference_length::Float64
    poisson_tolerance::Float64
    last_poisson_iterations::Int
end

face_size(grid::InternalOctreeGrid, f::Integer) = level_grid(grid, grid.faces[f][1]).h

# 면 양쪽 칸 중심 사이의 축 방향 거리
function face_spacing(grid::InternalOctreeGrid, f::Integer)
    lower_h = level_grid(grid, grid.cells[grid.lower_cells[f]][1]).h
    upper_h = level_grid(grid, grid.cells[grid.upper_cells[f]][1]).h
    return (lower_h + upper_h) / 2
end

"""
    InternalOctreeSimulation(region, tree; nu, density=1.0, scheme=QuickScheme(), cfl=0.5, reference_velocity, reference_length, previous=nothing)

옥트리 `tree`에서 정지 상태로 시작한다. 포트 둘레의 칸은 모두 같은 크기여야 한다. `previous`는 같은 형상을 덜 나눈
`InternalOctreeGrid`다. 주면 벽까지의 거리를 다시 재지 않는다.
"""
function InternalOctreeSimulation(region::FluidRegion, tree::Octree; nu::Real, density::Real=1.0, scheme::ConvectionScheme=QuickScheme(),
                                  cfl::Real=0.5, reference_velocity::Real, reference_length::Real, previous=nothing)
    0 < cfl <= 1 || throw(ArgumentError("cfl must be in (0, 1], got $(cfl)"))
    if any(port -> port.swirl_rad_s != 0, region.ports)
        throw(ArgumentError("swirl of a port cannot be used with the octree grid yet; use grid.type = \"uniform\""))
    end
    region = limit_slanted_reach(region, tree)
    grid = InternalOctreeGrid(tree, region; previous=previous)
    check_port_paths(grid, region)
    openings = [is_slanted(port) ? octree_slanted_opening(grid, region, port, region.slanted_reach_m[number] / WALL_REACH_CELLS) :
                octree_opening(grid, region, port, nu) for (number, port) in enumerate(region.ports)]
    port_faces = Set(face for opening in openings for face in opening.faces)
    is_boundary(f) = grid.lower_cells[f] == 0 || grid.upper_cells[f] == 0
    # 포트가 아닌 영역 경계의 면은 막는다.
    for f in eachindex(grid.faces)
        if is_boundary(f) && f ∉ port_faces
            grid.aperture[f] = 0.0
        end
    end

    count = length(grid.cells)
    rows, columns, entries = Int[], Int[], Float64[]
    connect(row, column, weight) = (push!(rows, row); push!(columns, column); push!(entries, weight))
    for f in eachindex(grid.faces)
        if !grid.solved_faces[f] || grid.aperture[f] == 0
            continue
        end
        lower, upper = grid.lower_cells[f], grid.upper_cells[f]
        weight = grid.aperture[f] * face_size(grid, f)^2 / face_spacing(grid, f)
        connect(lower, upper, weight); connect(upper, lower, weight)
        connect(lower, lower, -weight); connect(upper, upper, -weight)
    end
    for opening in openings
        if !is_inflow(opening.port)
            for (face, cell) in zip(opening.faces, opening.cells)
                connect(cell, cell, -2 * grid.aperture[face] * opening.h)
            end
        end
    end
    for cell in 1:count
        connect(cell, cell, 0.0)
    end
    poisson = OctreePoisson(sparse(rows, columns, entries, count, count), [octree_key(cell) for cell in grid.cells]; singular=all(is_inflow, region.ports))

    values = length(grid.faces) + length(grid.velocity_ghosts)
    simulation = InternalOctreeSimulation(grid, region, openings, octree_flux_shifts(grid), Float64(nu), Float64(density), scheme,
        zeros(values), zeros(values), zeros(values), zeros(count), zeros(count + length(grid.pressure_ghosts)), zeros(count), zeros(count),
        zeros(length(grid.faces)), poisson, 0.0, 0, Float64(cfl), Float64(reference_velocity), Float64(reference_length),
        1e-6 * reference_velocity, 0)
    for opening in openings
        set_inflow!(simulation.u, opening, 0.0)
    end
    fill_ghosts!(simulation, simulation.u)
    project_internal!(simulation, simulation.u)
    simulation.potential .= 0.0
    simulation.pressure .= starting_pressure(region)
    return simulation
end

function octree_opening(grid::InternalOctreeGrid, region::FluidRegion, port::FlowPort, nu::Real)
    axis = port.axis
    faces, inner_faces, cells = Int[], Int[], Int[]
    for (f, (level, cell, d)) in enumerate(grid.faces)
        if d != axis || (port.side < 0 ? grid.lower_cells[f] : grid.upper_cells[f]) != 0
            continue
        end
        levels = level_grid(grid, level)
        center = face_center(levels, cell, d)
        if !all(a -> a == axis || port.lower[a] - levels.h <= center[a] <= port.upper[a] + levels.h, 1:3)
            continue
        end
        inner = get(grid.velocity_numbers, (level, cell - port.side * unit_offset(axis), d), 0)
        if 0 < inner <= length(grid.faces)
            push!(faces, f)
            push!(inner_faces, inner)
            push!(cells, port.side < 0 ? grid.upper_cells[f] : grid.lower_cells[f])
        end
    end
    if length(faces) < 4
        throw(ArgumentError("port $(repr(port.name)) is covered by only $(length(faces)) cells; use a smaller cell size"))
    end
    levels = unique(grid.faces[f][1] for f in faces)
    if length(levels) > 1
        throw(ArgumentError("port $(repr(port.name)) touches cells of different sizes"))
    end
    level = levels[1]
    h = level_grid(grid, level).h
    velocities = Float64[]
    changing = nothing
    if is_inflow(port)
        weights = ones(length(faces))
        if port.profile in DEVELOPED_PROFILES
            list(values) = ntuple(d -> d == axis ? values : eltype(values)[], 3)
            cuts = (friction=list(grid.friction[inner_faces]), open_neighbors=list(grid.open_neighbors[inner_faces]),
                    diffusion_scale=list(grid.diffusion_scale[inner_faces]))
            stiffness = section_stiffness((face, other, side) -> false, cuts, axis, eachindex(faces), [grid.faces[f][2] for f in faces])
            weights = stiffness \ ones(length(faces))
            changing = changing_profile(port, weights, stiffness ./ h^2, grid.aperture[faces] .* h^2, nu)
        end
        if !isa(port.profile, Symbol)
            weights = [port.profile(face_center(level_grid(grid, level), grid.faces[f][2], axis)) for f in faces]
        end
        scale = port.velocity * port.area_m2 / sum(weights .* grid.aperture[faces] .* h^2)
        velocities = -port.side * scale .* weights
    end
    return OctreeOpening(port, h, faces, fill(port.side, length(faces)), inner_faces, cells, velocities, section_weights(grid, port, level, faces),
                         is_inflow(port) ? 0.0 : port.pressure * port.time_factor(0.0), Int[], Float64[], Int[], changing)
end

# 비스듬한 포트를 잇는 길이를 포트가 놓인 칸 크기에 맞춘 영역. 크기가 다른 칸도 같은 곳까지 잇는다.
function limit_slanted_reach(region::FluidRegion, tree::Octree)
    if !any(is_slanted, region.ports)
        return region
    end
    reaches = [is_slanted(port) ? WALL_REACH_CELLS * port_cell_size(region, tree, port) : Inf for port in region.ports]
    return FluidRegion(region.shape, region.ports, region.walls, region.wall_region, region.other_shapes, region.nudge_m, reaches, region.symmetry)
end

# 포트 면에 걸친 칸의 크기. 유체 안의 칸 크기가 서로 다르면 오류를 낸다.
function port_cell_size(region::FluidRegion, tree::Octree, port::FlowPort)
    sizes = Set{Float64}()
    for key in tree.leaves
        h = NuriGrid3D.cell_size(tree, key)
        center = NuriGrid3D.cell_center(tree, key)
        place = port_coordinates(port, center)
        if abs(place[3]) <= h && beside_port(port, place, 0.0) && wall_distance(region, center, WALL_REACH_CELLS * h) > 0
            push!(sizes, h)
        end
    end
    if length(sizes) != 1
        throw(ArgumentError("port $(repr(port.name)) must be covered by cells of one size, got $(sort!(collect(sizes)))"))
    end
    return only(sizes)
end

function check_port_paths(grid::InternalOctreeGrid, region::FluidRegion)
    for (number, port) in enumerate(region.ports)
        if is_slanted(port)
            check_slanted_path(region, port, region.slanted_reach_m[number] / WALL_REACH_CELLS)
        end
    end
    straight = filter(port -> !is_slanted(port), region.ports)
    check_port_paths(grid.grids[end], FluidRegion(region.shape, straight, region.walls, region.wall_region, region.other_shapes, region.nudge_m,
                                                  fill(Inf, length(straight)), region.symmetry))
    return nothing
end

# 비스듬한 포트 (`slanted_opening`과 같은 방법). 포트 바깥 `WALL_REACH_CELLS`칸보다 먼 칸을 떼어 내고, 그 경계 면을 포트로 삼는다.
function octree_slanted_opening(grid::InternalOctreeGrid, region::FluidRegion, port::FlowPort, h::Real)
    reach_m = WALL_REACH_CELLS * h
    center_of(number) = cell_center(level_grid(grid, grid.cells[number][1]), grid.cells[number][2])
    height(number) = port_coordinates(port, center_of(number))[3]
    function is_outside(number)
        place = port_coordinates(port, center_of(number))
        return reach_m < place[3] <= SLANTED_ZONE * reach_m && beside_port(port, place, reach_m)
    end
    outside = BitVector(is_outside(number) for number in eachindex(grid.cells))
    faces, sides, cells, ghosts = Int[], Int[], Int[], Int[]
    for f in eachindex(grid.faces)
        lower, upper = grid.lower_cells[f], grid.upper_cells[f]
        lower_out, upper_out = lower > 0 && outside[lower], upper > 0 && outside[upper]
        if !lower_out && !upper_out
            continue
        end
        inner = lower_out ? upper : lower
        if lower_out != upper_out && inner > 0 && height(inner) <= reach_m
            push!(faces, f)
            push!(sides, upper_out ? 1 : -1)
            push!(cells, inner)
        else
            push!(ghosts, f)
        end
        grid.solved_faces[f] = false
    end
    if length(faces) < 4
        throw(ArgumentError("port $(repr(port.name)) is covered by only $(length(faces)) cells; use a smaller cell size"))
    end
    if any(f -> !isapprox(face_size(grid, f), h), faces) || any(cell -> !isapprox(level_grid(grid, grid.cells[cell][1]).h, h), cells)
        throw(ArgumentError("cells next to port $(repr(port.name)) have different sizes"))
    end
    position(f) = face_center(level_grid(grid, grid.faces[f][1]), grid.faces[f][2], grid.faces[f][3])
    velocities, ghost_velocities, donors = Float64[], Float64[], Int[]
    if is_inflow(port)
        profile = slanted_inflow(region, port, h, ((position(f), grid.faces[f][3], side, grid.aperture[f]) for (f, side) in zip(faces, sides)))
        velocities = [profile(position(f), grid.faces[f][3]) for f in faces]
        ghost_velocities = [profile(position(f), grid.faces[f][3]) for f in ghosts]
    else
        level = grid.faces[faces[1]][1]
        solved = [Set(cell for (f, (own, cell, d)) in enumerate(grid.faces) if own == level && d == axis && grid.solved_faces[f] && grid.aperture[f] > 0)
                  for axis in 1:3]
        # 크기가 다른 바깥 면은 풀이 면이 읽지 않으므로 값을 그대로 둔다.
        donors = map(ghosts) do f
            own, cell, d = grid.faces[f]
            own == level ? grid.velocity_numbers[(level, ghost_donor(level_grid(grid, level), port, solved[d], cell, d), d)] : f
        end
    end
    grid.aperture[ghosts] .= 0.0
    for number in findall(outside)
        grid.active_cells[number] = false
        delete!(grid.pressure_numbers, grid.cells[number])
    end
    volumes = zeros(length(grid.cells))
    for f in eachindex(grid.faces), number in (grid.lower_cells[f], grid.upper_cells[f])
        if number > 0
            volumes[number] += grid.aperture[f] / 6
        end
    end
    weights = plane_weights(port, h, (number => (center_of(number), volumes[number]) for number in eachindex(grid.cells) if grid.active_cells[number]))
    return OctreeOpening(port, h, faces, sides, faces, cells, velocities, weights, is_inflow(port) ? 0.0 : port.pressure * port.time_factor(0.0),
                         ghosts, ghost_velocities, donors, nothing)
end

# 비스듬한 압력 포트의 바깥 면에 안쪽 면의 값을 넣고, 보간한 값을 다시 채운다.
function fill_ghosts!(simulation::InternalOctreeSimulation, u)
    grid = simulation.grid
    for opening in simulation.openings
        for (ghost, donor) in zip(opening.ghosts, opening.donors)
            u[ghost] = u[donor]
        end
    end
    return fill_interpolated!(u, length(grid.faces), grid.velocity_ghosts)
end

# 포트 면의 평균 압력을 읽는 칸의 무게 (`section_pressure`와 같은 식)
function section_weights(grid::InternalOctreeGrid, port::FlowPort, level::Integer, faces)
    levels = level_grid(grid, level)
    place = clamp((port.plane_m - levels.origin[port.axis]) / levels.h + 1.5, 1.5, levels.dims[port.axis] + 1.5)
    layer = clamp(floor(Int, place), 2, levels.dims[port.axis])
    terms = Pair{Int, Float64}[]
    area = sum(grid.aperture[faces])
    for f in faces, (index, share) in ((layer, 1 - (place - layer)), (layer + 1, place - layer))
        number = get(grid.cell_numbers, (level, replace_index(grid.faces[f][2], port.axis, index)), 0)
        if number == 0
            throw(ArgumentError("cells next to port $(repr(port.name)) have different sizes"))
        end
        push!(terms, number => grid.aperture[f] * share / area)
    end
    return terms
end

# 잘린 면의 유량을 열린 부분의 가운데 속도로 고치는 항 (`flux_shifts`): (면, 이웃 값의 번호, 무게)
function octree_flux_shifts(grid::InternalOctreeGrid)
    shifts = Tuple{Int, NTuple{2, Int}, NTuple{2, Float64}}[]
    for (f, (level, cell, d)) in enumerate(grid.faces)
        if grid.aperture[f] == 1 || !grid.solved_faces[f] || grid.aperture[f] == 0
            continue
        end
        part = open_part(grid.distances[level + 1], cell, d, face_size(grid, f))
        neighbors = map((axis, shift) -> Int(grid.stencil[8 * (axis - 1) + (shift > 0 ? 7 : 6), f]), tangent_axes(d), part.shift)
        weights = map(tangent_axes(d), part.shift) do axis, shift
            other = cell + (shift > 0 ? 1 : -1) * unit_offset(axis)
            open_part(grid.distances[level + 1], other, d, face_size(grid, f)).fraction > 0 ? part.fraction * abs(shift) : 0.0
        end
        if any(>(0), weights)
            push!(shifts, (f, neighbors, weights))
        end
    end
    return shifts
end

# 풀지 않는 자리의 값을 채운다. `values`의 앞 `solved`개가 풀이 값이다. 풀이를 만든 뒤에 생긴 식 (`stored_velocity`)은 넣을 자리가 없다.
function fill_interpolated!(values, solved::Integer, ghosts::Vector{InterpolatedValue})
    Threads.@threads for number in 1:min(length(ghosts), length(values) - solved)
        ghost = ghosts[number]
        total = ghost.constant
        for (source, weight) in ghost.sources
            total += weight * values[source]
        end
        values[solved + number] = total
    end
    return values
end

function stable_time_step(simulation::InternalOctreeSimulation)
    grid = simulation.grid
    largest = [zeros(3) for _ in grid.grids]
    for (f, (level, _, d)) in enumerate(grid.faces)
        largest[level + 1][d] = max(largest[level + 1][d], abs(simulation.u[f]))
    end
    rate = maximum(eachindex(grid.grids)) do number
        h = grid.grids[number].h
        sum(max.(largest[number], simulation.reference_velocity / sqrt(3.0))) / h + 6 * simulation.nu / h^2
    end
    return simulation.cfl / rate
end

@inline function convected_value(::QuickScheme, far_lower, lower, upper, far_upper, speed, usable::Bool)
    if !usable
        return 0.5 * (lower + upper)
    end
    return speed > 0 ? (6 * lower + 3 * upper - far_lower) / 8 : (6 * upper + 3 * lower - far_upper) / 8
end

@inline convected_value(::CentralScheme, far_lower, lower, upper, far_upper, speed, usable::Bool) = 0.5 * (lower + upper)

# `open_acceleration`과 같은 식. 이웃 값을 `stencil`의 번호로 읽는다.
@inline function octree_acceleration(scheme, u, grid::InternalOctreeGrid, f::Integer, h::Float64, nu::Float64)
    total = 0.0
    stencil = grid.stencil
    neighbors = grid.open_neighbors[f]
    scale = grid.diffusion_scale[f]
    quick = grid.quick[f]
    own = u[f]
    @inbounds for e in 1:3
        row = 8 * (e - 1)
        lower_speed = 0.5 * (u[stencil[row + 1, f]] + u[stencil[row + 2, f]])
        upper_speed = 0.5 * (u[stencil[row + 3, f]] + u[stencil[row + 4, f]])
        below = u[stencil[row + 6, f]]
        above = u[stencil[row + 7, f]]
        lower_flux = lower_speed * convected_value(scheme, u[stencil[row + 5, f]], below, own, above, lower_speed, quick & (0x01 << (2 * (e - 1))) != 0)
        upper_flux = upper_speed * convected_value(scheme, below, own, above, u[stencil[row + 8, f]], upper_speed, quick & (0x02 << (2 * (e - 1))) != 0)
        total += (lower_flux - upper_flux + own * (upper_speed - lower_speed)) / h
        if neighbors & (0x01 << (2 * (e - 1))) != 0
            total += nu * scale[e] * (below - own) / h^2
        end
        if neighbors & (0x02 << (2 * (e - 1))) != 0
            total += nu * scale[e] * (above - own) / h^2
        end
    end
    return total
end

function advance_stage!(simulation::InternalOctreeSimulation, result, dt::Real)
    grid, u, nu = simulation.grid, simulation.u, simulation.nu
    values = simulation.pressure_values
    copyto!(values, simulation.pressure)
    fill_interpolated!(values, length(grid.cells), grid.pressure_ghosts)
    result .= u
    Threads.@threads for f in eachindex(grid.faces)
        if grid.solved_faces[f]
            h = face_size(grid, f)
            force = octree_acceleration(simulation.scheme, u, grid, f, h, nu) -
                    (values[grid.pressure_cells[2, f]] - values[grid.pressure_cells[1, f]]) / h + nu * grid.friction_source[f] / h^2
            result[f] = (u[f] + dt * force) / (1 + dt * nu * grid.friction[f] / h^2)
        end
    end
    for opening in simulation.openings
        if is_inflow(opening.port)
            set_inflow!(result, opening, simulation.time + dt)
            continue
        end
        h = opening.h
        for (face, side, inner, cell) in zip(opening.faces, opening.sides, opening.inner_faces, opening.cells)
            slope = 2 * side * (opening.boundary_pressure - simulation.pressure[cell]) / h
            force = octree_acceleration(simulation.scheme, u, grid, inner, h, nu) + nu * grid.friction_source[inner] / h^2 - slope
            result[face] = (u[face] + dt * force) / (1 + dt * nu * grid.friction[inner] / h^2)
        end
    end
    return result
end

function set_inflow!(u, opening::OctreeOpening, time::Real)
    if is_inflow(opening.port)
        factor = opening.port.time_factor(time)
        u[opening.faces] .= inflow_velocities(opening, time)
        u[opening.ghosts] .= factor .* opening.ghost_velocities
    end
    return u
end

# 칸마다 나가는 유량에서 들어오는 유량을 뺀 값 (m³/s). 면의 유량은 `face_flux!`와 같은 식으로 센다.
function net_outflow!(source, simulation::InternalOctreeSimulation, u)
    grid = simulation.grid
    flux = simulation.face_flux
    Threads.@threads for f in eachindex(grid.faces)
        d = grid.faces[f][3]
        mean = grid.aperture[f] * u[f]
        tangent_bits = 0x3f & ~(0x03 << (2 * (d - 1)))
        if grid.aperture[f] == 1 && grid.solved_faces[f] && grid.open_neighbors[f] & tangent_bits == tangent_bits
            for axis in tangent_axes(d)
                mean += (u[grid.stencil[8 * (axis - 1) + 6, f]] + u[grid.stencil[8 * (axis - 1) + 7, f]] - 2 * u[f]) / 24
            end
        end
        flux[f] = mean * face_size(grid, f)^2
    end
    for (f, neighbors, weights) in simulation.flux_shifts
        flux[f] += face_size(grid, f)^2 * sum(weights[k] * (u[neighbors[k]] - u[f]) for k in 1:2)
    end
    source .= 0.0
    for f in eachindex(grid.faces)
        if grid.lower_cells[f] > 0
            source[grid.lower_cells[f]] += flux[f]
        end
        if grid.upper_cells[f] > 0
            source[grid.upper_cells[f]] -= flux[f]
        end
    end
    return source
end

function project_internal!(simulation::InternalOctreeSimulation, u)
    grid = simulation.grid
    potential = simulation.potential
    # 유량 식이 옆 면의 보간한 값도 읽는다. 방금 전진한 속도로 다시 채우지 않으면 앞 단계의 값이 섞인다.
    fill_ghosts!(simulation, u)
    source = net_outflow!(simulation.source, simulation, u)
    potential .= 0.0
    tolerance = simulation.poisson_tolerance * grid.grids[end].h^2
    iterations, _ = solve_octree_poisson!(simulation.poisson, potential, source; tolerance=tolerance)
    simulation.last_poisson_iterations += iterations
    Threads.@threads for f in eachindex(grid.faces)
        if grid.solved_faces[f]
            u[f] -= (potential[grid.upper_cells[f]] - potential[grid.lower_cells[f]]) / face_spacing(grid, f)
        end
    end
    for opening in simulation.openings
        if !is_inflow(opening.port)
            for (face, side, cell) in zip(opening.faces, opening.sides, opening.cells)
                u[face] += 2 * side * potential[cell] / opening.h
            end
        end
    end
    fill_ghosts!(simulation, u)
    return u
end

function inward_flow_rate(simulation::InternalOctreeSimulation, opening::OctreeOpening)
    return -sum(side * simulation.grid.aperture[f] * simulation.u[f] for (f, side) in zip(opening.faces, opening.sides)) * opening.h^2
end

opening_pressure(simulation::InternalOctreeSimulation, opening::OctreeOpening) =
    sum(weight * simulation.pressure[cell] for (cell, weight) in opening.section_weights)

# 열린 넓이를 넣은 발산의 최댓값 (1/s)
function max_divergence(simulation::InternalOctreeSimulation)
    outflow = net_outflow!(simulation.source, simulation, simulation.u)
    return maximum(abs(outflow[number]) / level_grid(simulation.grid, simulation.grid.cells[number][1]).h^3
                   for number in eachindex(outflow) if simulation.poisson.active[number])
end

# 점을 담는 잎 칸의 단계
function local_level(grid::InternalOctreeGrid, point)
    finest = grid.grids[end]
    index = CartesianIndex(ntuple(a -> clamp(floor(Int, (point[a] - finest.origin[a]) / finest.h), 0, finest.dims[a] - 1) + 2, 3))
    return covering_leaf(grid.tree, grid.grids, length(grid.grids) - 1, index)[1]
end

# 점 둘레 여덟 자리의 값을 3선형으로 잇는다. 풀지 않는 자리는 보간 식으로 읽는다. d = 0이면 칸 중심 값이다.
function octree_trilinear(value_at, grid::InternalOctreeGrid, point, d::Integer)
    total = Ref(0.0)
    each_octree_corner(grid, point, d) do level, cell, weight
        total[] += weight * value_at(level, cell)
    end
    return total[]
end

# 점 둘레의 여덟 자리마다 `visit(level, cell, weight)`. weight는 3선형 보간의 무게다.
function each_octree_corner(visit, grid::InternalOctreeGrid, point, d::Integer)
    level = local_level(grid, point)
    index = fractional_index(level_grid(grid, level), point, d)
    base = floor.(Int, Tuple(index))
    for corner in CartesianIndices((0:1, 0:1, 0:1))
        weight = prod(corner[a] == 1 ? index[a] - base[a] : 1 - (index[a] - base[a]) for a in 1:3)
        if weight > 0
            visit(level, CartesianIndex(base) + corner, weight)
        end
    end
end

# `simulation.u`에서 면 속도가 있는 자리. 없으면 0이다. 풀이를 만든 뒤에 새로 생긴 보간 식 (영역 밖을 읽을 때)은 번호가 있어도 값이 `u`에 없다.
function stored_velocity(simulation::InternalOctreeSimulation, level::Integer, cell, d::Integer)
    number = get(simulation.grid.velocity_numbers, (level, cell, d), 0)
    return number > length(simulation.u) ? 0 : number
end

# 번호가 있으면 그 값, 없으면 새 보간 식의 값
function evaluate(values, number::Integer, describe)
    if number != 0
        return values[number]
    end
    formula = describe()
    return formula.constant + sum(weight * values[source] for (source, weight) in formula.sources; init=0.0)
end

function velocity_at(simulation::InternalOctreeSimulation, point)
    grid = simulation.grid
    return ntuple(3) do d
        octree_trilinear(grid, point, d) do level, cell
            evaluate(simulation.u, stored_velocity(simulation, level, cell, d), () -> describe_velocity(grid, level, cell, d))
        end
    end
end

function pressure_at(simulation::InternalOctreeSimulation, point)
    grid = simulation.grid
    return octree_trilinear(grid, point, 0) do level, cell
        has_pressure(grid, level, cell) || return 0.0
        number = get(grid.pressure_numbers, (level, cell), 0)
        evaluate(simulation.pressure, number > length(grid.cells) ? 0 : number, () -> describe_pressure(grid, level, cell))
    end
end

smallest_cell_size(simulation::InternalOctreeSimulation) = simulation.grid.grids[end].h
local_cell_size(simulation::InternalOctreeSimulation, point) = level_grid(simulation.grid, local_level(simulation.grid, point)).h
solved_faces(::InternalOctreeSimulation) = nothing
value_index_type(::InternalOctreeSimulation) = Int
read_velocity(simulation::InternalOctreeSimulation, number::Integer, ::Integer) = simulation.u[number]

# 조각이 있는 칸의 크기, 그다음 절반 크기, 두 배 크기의 순서다. 이웃한 칸의 크기는 두 배까지만 다르다.
function patch_lookups(simulation::InternalOctreeSimulation, solved, center)
    level = local_level(simulation.grid, center)
    finest = length(simulation.grid.grids) - 1
    return [LevelLookup(simulation, near, level_grid(simulation.grid, near)) for near in (level, level + 1, level - 1) if 0 <= near <= finest]
end

struct LevelLookup{S <: InternalOctreeSimulation}
    simulation::S
    level::Int
    grid::StaggeredGrid
end

velocity_index(lookup::LevelLookup, cell, d::Integer) = stored_velocity(lookup.simulation, lookup.level, cell, d)
pressure_index(lookup::LevelLookup, cell) = get(lookup.simulation.grid.pressure_numbers, (lookup.level, cell), 0)

function has_velocity(lookup::LevelLookup, cell, d::Integer)
    grid = lookup.simulation.grid
    number = velocity_index(lookup, cell, d)
    return 0 < number <= length(grid.faces) && grid.aperture[number] > 0
end

function has_pressure(lookup::LevelLookup, cell)
    grid = lookup.simulation.grid
    number = pressure_index(lookup, cell)
    return 0 < number <= length(grid.cells) && grid.active_cells[number]
end

# 조각을 여러 스레드가 나눠 만드므로, 기억한 거리는 읽기만 하고 새로 넣지 않는다.
function patch_distance(lookup::LevelLookup, cell, d::Integer)
    known = lookup.simulation.grid.distances[lookup.level + 1].values
    return get(known, CartesianIndex(Tuple(cell)..., d)) do
        wall_distance(lookup.simulation.region, face_center(lookup.grid, cell, d), WALL_REACH_CELLS * lookup.grid.h)
    end
end

"""
    write_flow_vtk(path, simulation::InternalOctreeSimulation) -> path

옥트리 칸을 크기 그대로 육면체로 쓴다. 칸 자료: `velocity` (m/s), `pressure` (p/ρ), `level` (0이 가장 큰 칸).
유체가 없는 칸은 뺀다.
"""
function write_flow_vtk(path::AbstractString, simulation::InternalOctreeSimulation)
    grid = simulation.grid
    selected = findall(grid.active_cells)
    corner_offsets = ((0, 0, 0), (1, 0, 0), (1, 1, 0), (0, 1, 0), (0, 0, 1), (1, 0, 1), (1, 1, 1), (0, 1, 1))
    open(path, "w") do io
        println(io, "# vtk DataFile Version 3.0")
        println(io, "NuriFlow3D result t=$(simulation.time)")
        println(io, "ASCII")
        println(io, "DATASET UNSTRUCTURED_GRID")
        println(io, "POINTS $(8 * length(selected)) double")
        for number in selected
            level, cell = grid.cells[number]
            h = level_grid(grid, level).h
            center = cell_center(level_grid(grid, level), cell)
            for offset in corner_offsets
                println(io, join((center[a] + (offset[a] - 0.5) * h for a in 1:3), " "))
            end
        end
        println(io, "CELLS $(length(selected)) $(9 * length(selected))")
        for position in 0:(length(selected) - 1)
            println(io, "8 ", join((8 * position):(8 * position + 7), " "))
        end
        println(io, "CELL_TYPES $(length(selected))")
        foreach(_ -> println(io, 12), selected)
        println(io, "CELL_DATA $(length(selected))")
        println(io, "VECTORS velocity double")
        for number in selected
            level, cell = grid.cells[number]
            println(io, join(velocity_at(simulation, cell_center(level_grid(grid, level), cell)), " "))
        end
        println(io, "SCALARS pressure double 1")
        println(io, "LOOKUP_TABLE default")
        foreach(number -> println(io, simulation.pressure[number]), selected)
        println(io, "SCALARS level int 1")
        println(io, "LOOKUP_TABLE default")
        foreach(number -> println(io, grid.cells[number][1]), selected)
    end
    return path
end
