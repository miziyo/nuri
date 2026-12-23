# 내부 유동의 옥트리 격자. 칸 크기 (단계)마다 균일한 엇갈림 격자를 두고, 잎 칸이 있는 자리의 면만 푼다.
# 벽, 확산, 대류, 유량은 균일 격자와 같은 식을 쓴다. 식이 읽는 이웃이 다른 크기의 칸에 있으면 보간한 값을 쓴다.
#   더 가는 칸이 덮은 면: 가는 면 네 개를 열린 넓이로 평균한다.
#   더 굵은 칸이 덮은 면: 굵은 면 값을 2차식으로 보간한다. 벽 근처에서는 최소 제곱 1차식과 벽의 속도를 쓴다.

const VelocityKey = Tuple{Int, CartesianIndex{3}, Int}     # (단계, 칸 번호, 축)
const CellKey = Tuple{Int, CartesianIndex{3}}

"""
    InterpolatedValue

풀지 않는 자리의 값: `constant` + Σ 무게 × 풀이 값.
"""
struct InterpolatedValue
    sources::Vector{Pair{Int, Float64}}
    constant::Float64
end

# 단계 하나의 면 중심에서 벽까지의 거리. 처음 읽을 때 재고 기억한다. `open_part`가 배열처럼 읽는다.
struct LevelDistance <: AbstractArray{Float64, 4}
    region::FluidRegion
    grid::StaggeredGrid
    values::Dict{CartesianIndex{4}, Float64}
end

LevelDistance(region::FluidRegion, grid::StaggeredGrid) = LevelDistance(region, grid, Dict{CartesianIndex{4}, Float64}())

Base.size(distance::LevelDistance) = (array_size(distance.grid)..., 3)

function Base.getindex(distance::LevelDistance, i::Int, j::Int, k::Int, d::Int)
    return get!(distance.values, CartesianIndex(i, j, k, d)) do
        position = face_center(distance.grid, CartesianIndex(i, j, k), d)
        wall_distance(distance.region, position, WALL_REACH_CELLS * distance.grid.h)
    end
end

"""
    InternalOctreeGrid

- `grids[단계 + 1]`: 단계마다 영역 전체를 덮는 균일 격자 (좌표와 번호만 쓴다).
- `distances`, `center_distances`: 이미 잰 벽까지의 거리 (면 중심, 잎 칸의 중심). 칸을 더 나눈 격자가 다시 쓴다.
- `cells`: 유체가 있을 수 있는 잎 칸. `cell_numbers`는 칸 → 번호.
- 면 (번호 f): `faces[f]` = (단계, 칸 번호, 축), `aperture[f]`, `lower_cells[f]`, `upper_cells[f]` (영역 경계는 0),
  `open_neighbors[f]`, `friction[f]`, `friction_source[f]`, `diffusion_scale[f]` (`WallCuts`와 같은 뜻).
  크기가 다른 칸 사이의 면은 가는 칸 쪽 면이다.
- `solved_faces[f]`: 운동량과 압력 보정으로 푸는 면. 영역 경계의 면과 비스듬한 포트의 면은 아니다.
- `stencil[:, f]`: 가속도 식이 읽는 값의 번호. 축 e마다 여덟 개: 나르는 속도 네 개 (아래 면 둘, 위 면 둘)와
  u_d의 −2, −1, +1, +2 이웃. `quick[f]`는 QUICK을 쓸 수 있는 면의 비트다.
- `pressure_cells[:, f]`: 면 아래쪽과 위쪽의 압력 번호.
- `velocity_ghosts`, `pressure_ghosts`: 풀지 않는 자리의 값. 번호는 풀이 값 다음부터 센다.
"""
struct InternalOctreeGrid
    tree::Octree
    region::FluidRegion
    grids::Vector{StaggeredGrid}
    distances::Vector{LevelDistance}
    center_distances::Dict{OctreeKey, Float64}
    cells::Vector{CellKey}
    cell_numbers::Dict{CellKey, Int}
    active_cells::BitVector
    solved_faces::BitVector
    faces::Vector{VelocityKey}
    velocity_numbers::Dict{VelocityKey, Int}
    aperture::Vector{Float64}
    lower_cells::Vector{Int}
    upper_cells::Vector{Int}
    open_neighbors::Vector{UInt8}
    friction::Vector{Float64}
    friction_source::Vector{Float64}
    diffusion_scale::Vector{NTuple{3, Float64}}
    velocity_ghosts::Vector{InterpolatedValue}
    pressure_numbers::Dict{CellKey, Int}
    pressure_ghosts::Vector{InterpolatedValue}
    stencil::Matrix{Int32}
    quick::Vector{UInt8}
    pressure_cells::Matrix{Int32}
end

level_grid(grid::InternalOctreeGrid, level::Integer) = grid.grids[level + 1]
octree_key(cell::CellKey) = OctreeKey(cell[1], cell[2][1] - 2, cell[2][2] - 2, cell[2][3] - 2)
grid_cell(key::OctreeKey) = (key.level, CartesianIndex(key.i + 2, key.j + 2, key.k + 2))
in_domain(grid::StaggeredGrid, cell::CartesianIndex{3}) = all(a -> 2 <= cell[a] <= grid.dims[a] + 1, 1:3)

# 단계 `level`의 칸 자리에 있는 잎: `:outside`, `:finer`, 또는 그 잎 (같거나 굵은 칸)
function covering_leaf(tree::Octree, grids, level::Integer, cell::CartesianIndex{3})
    if !in_domain(grids[level + 1], cell)
        return :outside
    end
    leaf = NuriGrid3D.containing_leaf(tree, level, cell[1] - 2, cell[2] - 2, cell[3] - 2)
    return leaf === nothing ? :finer : grid_cell(leaf)
end

is_coarser(leaf, level::Integer) = leaf isa Tuple && leaf[1] < level

"""
    InternalOctreeGrid(tree, region; previous=nothing) -> InternalOctreeGrid

2:1 균형을 맞춘 옥트리로 면 목록과 이웃 표를 만든다. `previous`는 같은 형상을 덜 나눈 격자다. 거기서 잰 벽까지의 거리를 다시 쓴다.
"""
function InternalOctreeGrid(tree::Octree, region::FluidRegion; previous=nothing)
    keys = leaf_keys(tree)
    deepest = maximum(key.level for key in keys)
    grids = [StaggeredGrid(tree.origin, tree.root_size_m / 2^level, tree.root_dims .* 2^level) for level in 0:deepest]
    reuses = previous !== nothing && shares_distances(previous, tree, region)
    distances = map(eachindex(grids)) do number
        known = reuses && number <= length(previous.grids) ? copy(previous.distances[number].values) : Dict{CartesianIndex{4}, Float64}()
        LevelDistance(region, grids[number], known)
    end
    known_centers = reuses ? previous.center_distances : Dict{OctreeKey, Float64}()

    # 벽에서 먼 칸은 거리를 한 번만 잰다. 벽 속 깊은 칸은 뺀다.
    middle_distance = zeros(length(keys))
    Threads.@threads for number in eachindex(keys)
        middle_distance[number] = get(known_centers, keys[number]) do
            wall_distance(region, NuriGrid3D.cell_center(tree, keys[number]), WALL_REACH_CELLS * NuriGrid3D.cell_size(tree, keys[number]))
        end
    end
    sizes = [NuriGrid3D.cell_size(tree, key) for key in keys]
    kept = findall(number -> middle_distance[number] > -sizes[number], eachindex(keys))
    cells = [grid_cell(keys[number]) for number in kept]
    is_far = [middle_distance[number] > 4 * sizes[number] for number in kept]
    cell_numbers = Dict(cell => number for (number, cell) in enumerate(cells))

    faces = VelocityKey[]
    aperture = Float64[]
    lower_cells = Int[]
    upper_cells = Int[]
    from_far = Bool[]
    for (number, (level, index)) in enumerate(cells), d in 1:3, side in (-1, 1)
        neighbor = index + side * unit_offset(d)
        leaf = covering_leaf(tree, grids, level, neighbor)
        # 같은 크기면 위쪽 칸이, 크기가 다르면 가는 칸이 면을 만든다.
        if leaf === :finer || (side > 0 && leaf isa Tuple && leaf[1] == level)
            continue
        end
        face = side > 0 ? neighbor : index
        fraction = is_far[number] ? 1.0 : open_part(distances[level + 1], face, d, grids[level + 1].h).fraction
        other = leaf === :outside ? 0 : get(cell_numbers, leaf, 0)
        if fraction == 0 || (other == 0 && leaf !== :outside)
            continue
        end
        push!(faces, (level, face, d))
        push!(aperture, fraction)
        push!(lower_cells, side > 0 ? number : other)
        push!(upper_cells, side > 0 ? other : number)
        push!(from_far, is_far[number])
    end
    dead = dead_end_faces(length(cells), lower_cells, upper_cells, faces)
    foreach(list -> deleteat!(list, dead), (faces, aperture, lower_cells, upper_cells, from_far))
    active = falses(length(cells))
    for f in eachindex(faces), cell in (lower_cells[f], upper_cells[f])
        if cell > 0
            active[cell] = true
        end
    end

    count = length(faces)
    velocity_numbers = Dict(face => f for (f, face) in enumerate(faces))
    pressure_numbers = Dict(cells[number] => number for number in eachindex(cells) if active[number])
    grid = InternalOctreeGrid(tree, region, grids, distances, Dict(zip(keys, middle_distance)), cells, cell_numbers, active, (lower_cells .> 0) .& (upper_cells .> 0), faces, velocity_numbers, aperture, lower_cells, upper_cells,
                              zeros(UInt8, count), zeros(count), zeros(count), fill((1.0, 1.0, 1.0), count), InterpolatedValue[], pressure_numbers, InterpolatedValue[],
                              zeros(Int32, 24, count), zeros(UInt8, count), zeros(Int32, 2, count))
    for f in eachindex(faces)
        level, face, d = faces[f]
        if from_far[f]
            grid.open_neighbors[f] = 0x3f
        else
            grid.open_neighbors[f], grid.friction[f], grid.friction_source[f], grid.diffusion_scale[f] =
                wall_friction(grids[level + 1], region, distances[level + 1], aperture[f], face, d, WALL_REACH_CELLS * grids[level + 1].h)
        end
        if grid.solved_faces[f]
            fill_stencil!(grid, f)
        end
    end
    return grid
end

# 한쪽만 열린 칸 (`close_dead_ends!`)의 면을 모두 찾는다. 결과: 막을 면마다 참.
function dead_end_faces(cell_count::Integer, lower_cells, upper_cells, faces)
    dead = falses(length(faces))
    while true
        open_sides = zeros(UInt8, cell_count)
        mark(cell, bit) = cell > 0 && (open_sides[cell] |= 0x01 << bit)
        for f in findall(!, dead)
            d = faces[f][3]
            mark(lower_cells[f], 2 * d - 1)
            mark(upper_cells[f], 2 * d - 2)
        end
        is_dead_end(cell) = cell > 0 && count_ones(open_sides[cell]) == 1
        found = [f for f in findall(!, dead) if is_dead_end(lower_cells[f]) || is_dead_end(upper_cells[f])]
        if isempty(found)
            return dead
        end
        dead[found] .= true
    end
end

# 잰 거리는 칸 번호로 기억한다. 원점과 칸 크기가 같고, 비스듬한 포트를 이은 길이도 같아야 다시 쓸 수 있다.
shares_distances(previous::InternalOctreeGrid, tree::Octree, region::FluidRegion) =
    previous.tree.origin == tree.origin && previous.tree.root_size_m == tree.root_size_m && previous.tree.root_dims == tree.root_dims &&
    previous.region.wall_region === region.wall_region && previous.region.slanted_reach_m == region.slanted_reach_m

function fill_stencil!(grid::InternalOctreeGrid, f::Integer)
    level, cell, d = grid.faces[f]
    dims = level_grid(grid, level).dims
    normal = unit_offset(d)
    bits = 0x00
    for e in 1:3
        offset = unit_offset(e)
        row = 8 * (e - 1)
        grid.stencil[row + 1, f] = velocity_number!(grid, level, cell, e)
        grid.stencil[row + 2, f] = velocity_number!(grid, level, cell - normal, e)
        grid.stencil[row + 3, f] = velocity_number!(grid, level, cell + offset, e)
        grid.stencil[row + 4, f] = velocity_number!(grid, level, cell + offset - normal, e)
        grid.stencil[row + 6, f] = velocity_number!(grid, level, cell - offset, d)
        grid.stencil[row + 7, f] = velocity_number!(grid, level, cell + offset, d)
        # QUICK은 두 칸 떨어진 값이 영역 안에 있을 때만 쓴다 (`face_value`와 같은 규칙).
        lower_ok = 2 < cell[e] < dims[e] + 2
        upper_ok = 2 < cell[e] + 1 < dims[e] + 2
        grid.stencil[row + 5, f] = lower_ok ? velocity_number!(grid, level, cell - 2 * offset, d) : f
        grid.stencil[row + 8, f] = upper_ok ? velocity_number!(grid, level, cell + 2 * offset, d) : f
        bits |= (lower_ok ? 0x01 << (2 * (e - 1)) : 0x00) | (upper_ok ? 0x02 << (2 * (e - 1)) : 0x00)
    end
    grid.quick[f] = bits
    grid.pressure_cells[1, f] = pressure_number!(grid, level, cell - normal)
    grid.pressure_cells[2, f] = pressure_number!(grid, level, cell)
    return grid
end

# 면 속도의 번호. 풀지 않는 자리면 보간 식을 만들어 목록에 더한다.
function velocity_number!(grid::InternalOctreeGrid, level::Integer, cell::CartesianIndex{3}, d::Integer)
    return get!(grid.velocity_numbers, (level, cell, d)) do
        value = describe_velocity(grid, level, cell, d)
        if length(value.sources) == 1 && value.sources[1].second == 1 && value.constant == 0
            return value.sources[1].first
        end
        push!(grid.velocity_ghosts, value)
        length(grid.faces) + length(grid.velocity_ghosts)
    end
end

function pressure_number!(grid::InternalOctreeGrid, level::Integer, cell::CartesianIndex{3})
    return get!(grid.pressure_numbers, (level, cell)) do
        push!(grid.pressure_ghosts, describe_pressure(grid, level, cell))
        length(grid.cells) + length(grid.pressure_ghosts)
    end
end

# (번호, 무게) 목록을 풀이 값만의 식으로 편다.
function combine_values(ghosts::Vector{InterpolatedValue}, solved::Integer, terms, constant::Real=0.0)
    total = Dict{Int, Float64}()
    for (number, weight) in terms
        if number <= solved
            total[number] = get(total, number, 0.0) + weight
        else
            ghost = ghosts[number - solved]
            constant += weight * ghost.constant
            for (source, share) in ghost.sources
                total[source] = get(total, source, 0.0) + weight * share
            end
        end
    end
    return InterpolatedValue(sort!([source => weight for (source, weight) in total if weight != 0]; by=first), Float64(constant))
end

combine_velocities(grid::InternalOctreeGrid, terms, constant=0.0) = combine_values(grid.velocity_ghosts, length(grid.faces), terms, constant)

# 면 (level, cell, d)의 값을 풀이 값으로 나타낸다.
function describe_velocity(grid::InternalOctreeGrid, level::Integer, cell::CartesianIndex{3}, d::Integer)
    levels = level_grid(grid, level)
    number = get(grid.velocity_numbers, (level, cell, d), 0)
    if number != 0
        return combine_velocities(grid, [number => 1.0])
    end
    outside = outside_axis(levels, cell, d)
    if outside !== nothing
        return describe_outside(grid, level, cell, d, outside...)
    end
    lower = covering_leaf(grid.tree, grid.grids, level, cell - unit_offset(d))
    upper = covering_leaf(grid.tree, grid.grids, level, cell)
    if lower === :finer || upper === :finer
        return average_finer_faces(grid, level, cell, d)
    elseif grid.distances[level + 1][cell, d] <= 0 || !(is_coarser(lower, level) && is_coarser(upper, level))
        return InterpolatedValue(Pair{Int, Float64}[], solid_velocity(grid, level, cell, d))
    end
    return interpolate_coarser_faces(grid, level, cell, d)
end

solid_velocity(grid::InternalOctreeGrid, level::Integer, cell, d::Integer) =
    wall_velocity(grid.region, face_center(level_grid(grid, level), cell, d), 2 * WALL_REACH_CELLS * level_grid(grid, level).h)[d]

# 영역 밖이면 (축, 안쪽 번호), 아니면 `nothing`
function outside_axis(levels::StaggeredGrid, cell::CartesianIndex{3}, d::Integer)
    for axis in 1:3
        last_index = levels.dims[axis] + (axis == d ? 2 : 1)
        if cell[axis] < 2
            return (axis, 2)
        elseif cell[axis] > last_index
            return (axis, last_index)
        end
    end
    return nothing
end

# 영역 밖 유령 값 (`fill_ghosts!`와 같다): 수직 속도는 경계 면 값, 접선 속도는 유입 포트에서 −안쪽 값, 압력 포트에서 안쪽 값
function describe_outside(grid::InternalOctreeGrid, level::Integer, cell, d::Integer, axis::Integer, inner_index::Integer)
    inner = replace_index(cell, axis, inner_index)
    sign = 1.0
    if axis != d
        position = face_center(level_grid(grid, level), inner, d)
        side = inner_index == 2 ? -1 : 1
        port = findfirst(port -> port.axis == axis && port.side == side &&
                                 all(a -> a == axis || port.lower[a] <= position[a] <= port.upper[a], 1:3), grid.region.ports)
        sign = port !== nothing && is_inflow(grid.region.ports[port]) ? -1.0 : 1.0
    end
    return combine_velocities(grid, [velocity_number!(grid, level, inner, d) => sign])
end

function average_finer_faces(grid::InternalOctreeGrid, level::Integer, cell::CartesianIndex{3}, d::Integer)
    finer = level_grid(grid, level + 1)
    first_axis, second_axis = tangent_axes(d)
    children = [CartesianIndex(ntuple(a -> 2 * cell[a] - 2 + (a == first_axis ? first_step : (a == second_axis ? second_step : 0)), 3))
                for first_step in 0:1, second_step in 0:1]
    open_area = [open_part(grid.distances[level + 2], child, d, finer.h).fraction for child in children]
    if sum(open_area) == 0
        return InterpolatedValue(Pair{Int, Float64}[], solid_velocity(grid, level, cell, d))
    end
    return combine_velocities(grid, [velocity_number!(grid, level + 1, child, d) => area / sum(open_area)
                                     for (child, area) in zip(children, open_area) if area > 0])
end

# 굵은 면 사이에서 1차원 보간의 (번호 이동, 무게). `quarter`는 접선 방향 위치 (−1, +1: 굵은 칸 중심에서 ∓H/4), 0이면 같은 자리,
# `:middle`은 두 면의 가운데다.
function interpolation_nodes(place, quadratic::Bool)
    if place == 0
        return [0 => 1.0]
    elseif place === :middle
        return quadratic ? [-1 => -1 / 16, 0 => 9 / 16, 1 => 9 / 16, 2 => -1 / 16] : [0 => 0.5, 1 => 0.5]
    elseif quadratic
        return [-place => -3 / 32, 0 => 15 / 16, place => 5 / 32]
    end
    return [0 => 0.75, place => 0.25]
end

# 세 방향 보간을 곱한 (칸, 무게) 목록
tensor_nodes(base::CartesianIndex{3}, places, quadratic::Bool) =
    [CartesianIndex(ntuple(a -> base[a] + node[a].first, 3)) => prod(node[a].second for a in 1:3)
     for node in vec(collect(Iterators.product(ntuple(a -> interpolation_nodes(places[a], quadratic), 3)...)))]

# 가는 칸 번호의 (굵은 칸 번호, 굵은 칸 안의 자리)
coarse_place(index::Integer) = ((index - 2) ÷ 2 + 2, iseven(index) ? -1 : 1)

function interpolate_coarser_faces(grid::InternalOctreeGrid, level::Integer, cell::CartesianIndex{3}, d::Integer)
    coarser = level_grid(grid, level - 1)
    distance = grid.distances[level]
    places = ntuple(3) do a
        a == d ? (iseven(cell[a]) ? 0 : :middle) : coarse_place(cell[a])[2]
    end
    base = CartesianIndex(ntuple(a -> coarse_place(cell[a])[1], 3))
    usable(node) = outside_axis(coarser, node, d) === nothing && distance[node, d] > 0
    for quadratic in (true, false)
        nodes = tensor_nodes(base, places, quadratic)
        if all(node -> usable(node.first), nodes)
            return combine_velocities(grid, [velocity_number!(grid, level - 1, node, d) => weight for (node, weight) in nodes])
        end
    end
    # 벽 근처: 열린 굵은 면과 벽 위의 점에 1차식을 맞춘다.
    position = face_center(level_grid(grid, level), cell, d)
    nodes = [base + shift for shift in CartesianIndices((-1:2, -1:2, -1:2)) if usable(base + shift)]
    offsets = [scale3(sub3(face_center(coarser, node, d), position), 1 / coarser.h) for node in nodes]
    foot, wall_value = nearest_wall_point(grid.region, position, coarser.h)
    weights = linear_fit_weights([offsets; [scale3(sub3(foot, position), 1 / coarser.h)]])
    terms = [velocity_number!(grid, level - 1, node, d) => weight for (node, weight) in zip(nodes, weights)]
    return combine_velocities(grid, terms, weights[end] * wall_value[d])
end

# 점에서 가장 가까운 벽 위의 점과 그곳의 벽 속도
function nearest_wall_point(region::FluidRegion, x, h::Real)
    reach_m = WALL_REACH_CELLS * h
    step = h / 8
    at(axis, shift) = wall_distance(region, ntuple(a -> x[a] + (a == axis ? shift : 0.0), 3), reach_m)
    slope = ntuple(axis -> (at(axis, step) - at(axis, -step)) / (2 * step), 3)
    foot = sub3(x, scale3(slope, wall_distance(region, x, reach_m) / max(norm3(slope), 1e-9)))
    return foot, wall_velocity(region, foot, 2 * reach_m)
end

# 자리 `offsets` (칸 크기로 나눈 거리)의 값에 1차식을 맞춰 원점의 값을 읽는 무게
function linear_fit_weights(offsets)
    importance = [exp(-dot3(offset, offset) / 2) for offset in offsets]
    matrix = [column == 1 ? 1.0 : offsets[row][column - 1] for row in eachindex(offsets), column in 1:4]
    return vec(pinv(importance .* matrix; rtol=1e-6)[1, :]) .* importance
end

# 칸 (level, cell) 자리의 압력을 풀이 값으로 나타낸다.
function describe_pressure(grid::InternalOctreeGrid, level::Integer, cell::CartesianIndex{3})
    solved = length(grid.cells)
    combine(terms) = combine_values(grid.pressure_ghosts, solved, terms)
    if covering_leaf(grid.tree, grid.grids, level, cell) === :finer
        children = [CartesianIndex(ntuple(a -> 2 * cell[a] - 2 + shift[a], 3)) for shift in CartesianIndices((0:1, 0:1, 0:1))]
        open_children = [child for child in children if has_pressure(grid, level + 1, child)]
        return combine([pressure_number!(grid, level + 1, child) => 1 / length(open_children) for child in open_children])
    end
    places = ntuple(a -> coarse_place(cell[a])[2], 3)
    base = CartesianIndex(ntuple(a -> coarse_place(cell[a])[1], 3))
    for quadratic in (true, false)
        nodes = tensor_nodes(base, places, quadratic)
        if all(node -> has_pressure(grid, level - 1, node.first), nodes)
            return combine([pressure_number!(grid, level - 1, node) => weight for (node, weight) in nodes])
        end
    end
    nodes = [base + shift for shift in CartesianIndices((-1:1, -1:1, -1:1)) if has_pressure(grid, level - 1, base + shift)]
    offsets = [ntuple(a -> Float64(node[a] - base[a]) - places[a] / 4, 3) for node in nodes]
    return combine([pressure_number!(grid, level - 1, node) => weight for (node, weight) in zip(nodes, linear_fit_weights(offsets))])
end

# 그 자리에 압력을 푸는 칸이 있는지 (더 굵은 칸 안이거나, 가는 칸으로 나뉘어도 된다)
function has_pressure(grid::InternalOctreeGrid, level::Integer, cell::CartesianIndex{3})
    leaf = covering_leaf(grid.tree, grid.grids, level, cell)
    if leaf === :outside
        return false
    elseif leaf === :finer
        return any(shift -> has_pressure(grid, level + 1, CartesianIndex(ntuple(a -> 2 * cell[a] - 2 + shift[a], 3))), CartesianIndices((0:1, 0:1, 0:1)))
    end
    number = get(grid.cell_numbers, leaf, 0)
    return number != 0 && grid.active_cells[number]
end
