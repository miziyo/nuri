# 좌표축에 비스듬한 포트. 포트 바깥으로 단면을 몇 칸 이어서, 그 끝의 계단 모양 칸 면에 유입 속도나 압력을 준다.
# 계단 모양이 만드는 흐트러짐은 이은 칸 안에서 사라지고, 압력은 포트 면의 평균을 맞춘다 (`match_port_pressures!`).

# 이은 길이는 WALL_REACH_CELLS 칸이다. 그 바깥으로 이 배수까지는 대류와 확산이 읽는 유령 면이다.
const SLANTED_ZONE = 2.5

# 포트 면의 중심에서 잰 (접선 1, 접선 2, 바깥 법선) 좌표와 그 역변환
port_coordinates(port::FlowPort, x) = ntuple(d -> dot3(sub3(x, port.center), port.frame[d]), 3)
port_point(port::FlowPort, place) =
    add3(add3(port.center, scale3(port.frame[1], place[1])), add3(scale3(port.frame[2], place[2]), scale3(port.frame[3], place[3])))

# 단면 상자를 `margin_m`만큼 넓힌 기둥 안인가
beside_port(port::FlowPort, place, margin_m::Real) = all(d -> port.lower[d] - margin_m <= place[d] <= port.upper[d] + margin_m, 1:2)

"""
    PortFace

비스듬한 포트의 칸 면 하나. `cell`과 `axis`는 속도 면의 번호, `side`는 유체에서 바깥으로 가는 방향 (+1 또는 −1),
`velocity`는 유입 속도 (축의 양의 방향이 양수), `open_neighbors`, `friction`, `friction_source`, `diffusion_scale`은 `WallCuts`와 같다.
"""
struct PortFace
    cell::CartesianIndex{3}
    axis::Int
    side::Int
    velocity::Float64
    open_neighbors::UInt8
    friction::Float64
    friction_source::Float64
    diffusion_scale::NTuple{3, Float64}
end

# 바깥 칸의 속도 면. 유입이면 `velocity`를, 압력 포트면 안쪽 면 `donor`의 값을 쓴다.
struct PortGhost
    cell::CartesianIndex{3}
    axis::Int
    velocity::Float64
    donor::CartesianIndex{3}
end

"""
    SlantedOpening

비스듬한 포트의 칸 면들. `faces`는 유체와 바깥의 경계 면, `ghosts`는 그 바깥의 면이다.
포트 면의 평균 압력은 Σ `section_weights` · p다.
"""
mutable struct SlantedOpening <: FlowOpening
    port::FlowPort
    faces::Vector{PortFace}
    ghosts::Vector{PortGhost}
    section_weights::Vector{Pair{CartesianIndex{3}, Float64}}
    boundary_pressure::Float64
end

# 유체 쪽 칸 (압력을 푸는 칸)
inner_cell(face::PortFace) = face.side > 0 ? face.cell - unit_offset(face.axis) : face.cell

"""
    slanted_opening(grid, region, cuts, port) -> (SlantedOpening, WallCuts)

포트에서 `WALL_REACH_CELLS` 칸 바깥에 중심이 있는 칸을 떼어 내고, 그 경계 면을 포트의 면으로 삼는다.
떼어 낸 칸의 면은 새 `WallCuts`에서 뺀다 (넓이 0).
"""
function slanted_opening(grid::StaggeredGrid, region::FluidRegion, cuts::WallCuts, port::FlowPort; wall_profile=nothing)
    h = grid.h
    reach_m = WALL_REACH_CELLS * h
    outside = Set{CartesianIndex{3}}()
    for cell in interior_cells(grid)
        place = port_coordinates(port, cell_center(grid, cell))
        if reach_m < place[3] <= SLANTED_ZONE * reach_m && beside_port(port, place, reach_m)
            push!(outside, cell)
        end
    end
    is_inside(cell) = port_coordinates(port, cell_center(grid, cell))[3] <= reach_m

    # 풀이 면을 남는 면, 포트 면, 떼어 낸 면으로 나눈다.
    kept = ntuple(d -> Int[], 3)
    candidates = Tuple{Int, Int, Int}[]     # (축, 목록 안 위치, 바깥 방향)
    ghost_places = Tuple{CartesianIndex{3}, Int}[]
    aperture = copy(cuts.aperture)
    for d in 1:3, (position, cell) in enumerate(cuts.faces[d])
        lower, upper = cell - unit_offset(d), cell
        if lower ∉ outside && upper ∉ outside
            push!(kept[d], position)
        elseif lower ∉ outside && is_inside(lower)
            push!(candidates, (d, position, 1))
        elseif upper ∉ outside && is_inside(upper)
            push!(candidates, (d, position, -1))
        else
            push!(ghost_places, (cell, d))
            aperture[cell, d] = 0.0
        end
    end
    if length(candidates) < 4
        throw(ArgumentError("port $(repr(port.name)) is covered by only $(length(candidates)) cells; use a smaller cell size"))
    end

    velocity_at_face(cell, d) = 0.0
    if is_inflow(port)
        profile = slanted_inflow(region, port, h, ((face_center(grid, cuts.faces[d][position], d), d, side, cuts.aperture[cuts.faces[d][position], d])
                                                   for (d, position, side) in candidates); wall_profile=wall_profile)
        velocity_at_face = (cell, d) -> profile(face_center(grid, cell, d), d)
    end
    faces = map(candidates) do (d, position, side)
        cell = cuts.faces[d][position]
        PortFace(cell, d, side, velocity_at_face(cell, d), cuts.open_neighbors[d][position], cuts.friction[d][position],
                 cuts.friction_source[d][position], cuts.diffusion_scale[d][position])
    end
    remaining = WallCuts(aperture, map(d -> cuts.faces[d][kept[d]], (1, 2, 3)), map(d -> cuts.open_neighbors[d][kept[d]], (1, 2, 3)),
                         map(d -> cuts.friction[d][kept[d]], (1, 2, 3)), map(d -> cuts.friction_source[d][kept[d]], (1, 2, 3)),
                         map(d -> cuts.diffusion_scale[d][kept[d]], (1, 2, 3)), cuts.distance)
    solved = map(Set, remaining.faces)
    ghosts = map(ghost_places) do (cell, d)
        donor = is_inflow(port) ? cell : ghost_donor(grid, port, solved[d], cell, d)
        PortGhost(cell, d, velocity_at_face(cell, d), donor)
    end
    pressure = is_inflow(port) ? 0.0 : port.pressure * port.time_factor(0.0)
    return SlantedOpening(port, faces, ghosts, plane_weights(port, h, (cell => (cell_center(grid, cell), open_volume(remaining, cell))
                                                               for cell in interior_cells(grid) if cell ∉ outside)), pressure), remaining
end

# 바깥 면의 속도로 쓸 안쪽 면: 법선을 따라 이은 부분의 안쪽 두 칸 자리로 옮긴 점에서 가장 가까운 풀이 면
function ghost_donor(grid::StaggeredGrid, port::FlowPort, solved, cell::CartesianIndex{3}, d::Integer)
    position = face_center(grid, cell, d)
    depth = port_coordinates(port, position)[3] - (WALL_REACH_CELLS - 1) * grid.h
    target = sub3(position, scale3(port.frame[3], depth))
    offset = ntuple(a -> round(Int, (target[a] - position[a]) / grid.h), 3)
    best = cell
    best_distance = Inf
    for shift in CartesianIndices((-2:2, -2:2, -2:2))
        other = cell + CartesianIndex(offset) + shift
        if other in solved
            distance = norm3(sub3(face_center(grid, other, d), target))
            if distance < best_distance
                best, best_distance = other, distance
            end
        end
    end
    return best
end

"""
    slanted_inflow(region, port, h, openings; wall_profile=nothing) -> (면 중심, 축) -> 속도

`openings`는 포트의 칸 면마다 (면 중심, 축, 바깥 방향, 열린 넓이 비율)이다. 단면 위의 속도 모양에 안쪽 법선을 곱한 유입 속도. 포트 면을 지나는 유량이 (평균 속도) × (면의 실제 넓이)와 같게 맞춘다.
`wall_profile`은 난류에서 발달한 속도의 모양 (벽까지의 거리의 함수)이다.
"""
function slanted_inflow(region::FluidRegion, port::FlowPort, h::Real, openings; wall_profile=nothing)
    shape_at = if port.profile == :uniform
        place -> 1.0
    elseif wall_profile === nothing
        developed_section(region, port, h / 2)
    else
        place -> wall_profile(max(wall_distance(region, port_point(port, (place[1], place[2], 0.0)), 3 * h), h / 20))
    end
    inward = scale3(port.frame[3], -1.0)
    raw(center, d) = inward[d] * shape_at(port_coordinates(port, center))
    total = -sum(side * aperture * h^2 * raw(center, d) for (center, d, side, aperture) in openings)
    scale = port.velocity * port.area_m2 / total
    return (center, d) -> scale * raw(center, d)
end

"""
    developed_section(region, port, spacing) -> (단면 좌표 -> 값)

비스듬한 단면에서 완전히 발달한 속도의 모양 (∇²w = −1, 벽에서 w = 0)을 단면의 정사각 격자에서 풀고 겹선형으로 잇는다.
"""
function developed_section(region::FluidRegion, port::FlowPort, spacing::Real)
    counts = ntuple(d -> ceil(Int, (port.upper[d] - port.lower[d]) / spacing) + 5, 2)
    origin = ntuple(d -> (port.lower[d] + port.upper[d] - (counts[d] - 1) * spacing) / 2, 2)
    reach_m = 3 * spacing
    distance = [wall_distance(region, port_point(port, (origin[1] + (i - 1) * spacing, origin[2] + (j - 1) * spacing, 0.0)), reach_m)
                for i in 1:counts[1], j in 1:counts[2]]
    number = zeros(Int, counts)
    inside = [place for place in CartesianIndices(counts) if distance[place] > 0]
    number[inside] = 1:length(inside)
    rows, columns, entries = Int[], Int[], Float64[]
    for place in inside
        diagonal = 0.0
        for step in (CartesianIndex(1, 0), CartesianIndex(-1, 0), CartesianIndex(0, 1), CartesianIndex(0, -1))
            other = place + step
            if number[other] > 0
                diagonal += 1
                push!(rows, number[place]); push!(columns, number[other]); push!(entries, -1.0)
            else
                diagonal += 1 / max(distance[place] / (distance[place] - distance[other]), SMALLEST_WALL_GAP)
            end
        end
        push!(rows, number[place]); push!(columns, number[place]); push!(entries, diagonal)
    end
    values = zeros(counts)
    values[inside] = sparse(rows, columns, entries) \ ones(length(inside))
    return function (place)
        coordinates = ntuple(d -> (place[d] - origin[d]) / spacing + 1, 2)
        if any(d -> !(1 <= coordinates[d] < counts[d]), 1:2)
            return 0.0
        end
        i, j = floor.(Int, coordinates)
        a, b = coordinates[1] - i, coordinates[2] - j
        return (1 - a) * (1 - b) * values[i, j] + a * (1 - b) * values[i + 1, j] + (1 - a) * b * values[i, j + 1] + a * b * values[i + 1, j + 1]
    end
end

# 칸의 열린 부피 비율 (면의 열린 넓이 비율의 평균)
open_volume(cuts::WallCuts, cell) = sum(cuts.aperture[cell, d] + cuts.aperture[cell + unit_offset(d), d] for d in 1:3) / 6

# 포트 면의 평균 압력을 만드는 칸 가중치. 면에서 두 칸 안의 칸 압력을 법선 방향 1차식으로 맞춰 면 위의 값을 읽는다.
# `candidates`는 칸 번호 => (칸 중심, 열린 부피 비율) 목록이다.
function plane_weights(port::FlowPort, h::Real, candidates)
    cells = typeof(first(candidates).first)[]
    heights = Float64[]
    volumes = Float64[]
    for (cell, (center, volume)) in candidates
        place = port_coordinates(port, center)
        if volume > 0 && abs(place[3]) <= 2 * h && beside_port(port, place, h)
            push!(cells, cell)
            push!(heights, place[3])
            push!(volumes, volume)
        end
    end
    total = sum(volumes)
    mean_height = sum(volumes .* heights) / total
    spread = sum(volumes .* (heights .- mean_height) .^ 2)
    return [cell => volume * (1 / total - mean_height * (height - mean_height) / spread) for (cell, height, volume) in zip(cells, heights, volumes)]
end

# 포트에서 이은 부분에 형상의 다른 부분이 있으면 풀 수 없다.
function check_slanted_path(region::FluidRegion, port::FlowPort, h::Real)
    samples = 9
    # 축에 수직인 포트 (`shorten_inner_port`)는 형상의 상자 끝까지 앞이 비어 있어야 한다.
    is_aligned = maximum(abs, port.frame[3]) > 1 - 1e-9
    reach_m = is_aligned ? norm3(box_extent(bounding_box(region.shape))) : SLANTED_ZONE * WALL_REACH_CELLS * h
    for first_index in 1:samples, second_index in 1:samples
        fractions = ((first_index - 0.5) / samples, (second_index - 0.5) / samples)
        at(height) = port_point(port, (port.lower[1] + fractions[1] * (port.upper[1] - port.lower[1]),
                                       port.lower[2] + fractions[2] * (port.upper[2] - port.lower[2]), height))
        if signed_distance(region.shape, at(-region.nudge_m)) >= 0
            continue
        end
        if any(height -> signed_distance(region.shape, at(height)) < 0, range(h / 4, reach_m; step=h / 2))
            throw(ArgumentError("port $(repr(port.name)) is blocked: another part of the fluid lies in front of it. " *
                                "Ports must open to the outside of the model"))
        end
    end
    return nothing
end

# 압력 식에서 포트 면을 막고, 압력 포트면 φ = 0인 면으로 넣는다. 칸 중심에서 면까지 반 칸이므로 계수는 2배다.
function close_slanted_faces!(coefficient, anchors, opening::SlantedOpening, cuts::WallCuts)
    for face in opening.faces
        coefficient[face.cell, face.axis] = 0.0
        if !is_inflow(opening.port)
            cell = inner_cell(face)
            anchors[cell] = get(anchors, cell, 0.0) + 2 * cuts.aperture[face.cell, face.axis]
        end
    end
    return coefficient
end

function set_inflow!(u, opening::SlantedOpening, time::Real)
    factor = opening.port.time_factor(time)
    for face in opening.faces
        u[face.cell, face.axis] = factor * face.velocity
    end
    for ghost in opening.ghosts
        u[ghost.cell, ghost.axis] = factor * ghost.velocity
    end
    return u
end

function fill_ghosts!(grid::StaggeredGrid, opening::SlantedOpening, u)
    if !is_inflow(opening.port)
        for ghost in opening.ghosts
            u[ghost.cell, ghost.axis] = u[ghost.donor, ghost.axis]
        end
    end
    return u
end

# 포트 면에서 축 방향 기울기. 바깥 값 `port_value`는 면 위에 있다.
slanted_slope(face::PortFace, field, port_value::Real, h::Float64) = 2 * face.side * (port_value - field[inner_cell(face)]) / h

function advance_port!(simulation::InternalFlowSimulation, opening::SlantedOpening, result, dt::Real, viscosity)
    u, h = simulation.u, simulation.grid.h
    for face in opening.faces
        nu = wall_viscosity(viscosity, face.cell, face.axis)
        damping = dt * side_damping(viscosity, face.cell, face.axis, face.diffusion_scale, h)
        force = open_acceleration(simulation.scheme, u, face.cell, face.axis, h, viscosity, array_size(simulation.grid), face.open_neighbors, face.diffusion_scale) +
                nu * face.friction_source / h^2 - slanted_slope(face, simulation.pressure, opening.boundary_pressure, h)
        result[face.cell, face.axis] = ((1 + damping) * u[face.cell, face.axis] + dt * force) / (1 + damping + dt * nu * face.friction / h^2)
    end
    return result
end

function correct_port!(simulation::InternalFlowSimulation, opening::SlantedOpening, u)
    for face in opening.faces
        u[face.cell, face.axis] -= slanted_slope(face, simulation.potential, 0.0, simulation.grid.h)
    end
    return u
end

function inward_flow_rate(simulation::InternalFlowSimulation, opening::SlantedOpening)
    aperture = simulation.cuts.aperture
    total = sum(-face.side * aperture[face.cell, face.axis] * simulation.u[face.cell, face.axis] for face in opening.faces)
    return total * simulation.grid.h^2
end

opening_pressure(simulation::InternalFlowSimulation, opening::SlantedOpening) =
    sum(weight * simulation.pressure[cell] for (cell, weight) in opening.section_weights)
