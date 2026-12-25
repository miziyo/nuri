# 상자 안에 멈춰 있는 물체 주위의 흐름을 내부 유동 풀이로 푼다. 상자에서 물체를 뺀 공간이 유체 영역이다.
# 물체의 표면은 칸을 자른다. 그래서 힘이 2차로 수렴한다. `FlowSimulation`의 BDIM은 표면을 두 칸 폭으로 번지게 해서 1차다.

"""
    BodyInBox(lower, upper, body)

상자 [lower, upper] (m)에서 `body`를 뺀 형상.
"""
struct BodyInBox{S <: Shape} <: Shape
    lower::NTuple{3, Float64}
    upper::NTuple{3, Float64}
    body::S
end

NuriGeometry.bounding_box(shape::BodyInBox) = BoundingBox(shape.lower, shape.upper)

function NuriGeometry.signed_distance(shape::BodyInBox, x)
    outside = ntuple(a -> max(shape.lower[a] - x[a], x[a] - shape.upper[a]), 3)
    farthest = maximum(outside)
    box = farthest > 0 ? norm3(max.(outside, 0.0)) : farthest
    return max(box, -signed_distance(shape.body, x))
end

"""
    flows_around_body(simulation) -> Bool

상자 안의 물체 주위 흐름인가. 내부 유동 풀이를 함께 쓰므로 `AbstractInternalFlow`만으로는 구별할 수 없다.
"""
flows_around_body(simulation) = false
flows_around_body(simulation::AbstractInternalFlow) = simulation.region.shape isa BodyInBox

box_triangles() = NTuple{3, Int}[(1, 3, 4), (1, 4, 2), (5, 6, 8), (5, 8, 7), (1, 2, 6), (1, 6, 5), (3, 7, 8), (3, 8, 4), (1, 5, 7), (1, 7, 3), (2, 4, 8), (2, 8, 6)]

# 상자의 면 번호: (축, 방향 −1/+1) → 번호
function box_faces(lower, upper)
    corners = [(i == 1 ? lower[1] : upper[1], j == 1 ? lower[2] : upper[2], k == 1 ? lower[3] : upper[3]) for i in 1:2, j in 1:2, k in 1:2]
    catalog = NuriGeometry.boundary_faces(NuriGeometry.TriangleMesh(vec(corners), box_triangles()))
    numbers = Dict{Tuple{Int, Int}, Int}()
    for face in catalog.faces
        axis = argmax(abs.(face.direction))
        numbers[(axis, face.direction[axis] > 0 ? 1 : -1)] = face.number
    end
    return catalog, numbers
end

is_still_wall(condition) = condition isa VelocityBC && condition.velocity isa ConstantVelocity && all(==(0), condition.velocity.value)

# 경계 면 (축, 방향)의 유입이 면에 수직으로 들어오면 (축 방향 속도의 모양, 시간 계수), 아니면 `nothing`
normal_inflow(condition, axis::Integer, side::Integer) = nothing
normal_inflow(condition::VelocityBC, axis::Integer, side::Integer) = normal_inflow(condition.velocity, axis, side)
function normal_inflow(velocity::ConstantVelocity, axis::Integer, side::Integer)
    is_normal = all(a -> a == axis || velocity.value[a] == 0, 1:3) && side * velocity.value[axis] < 0
    return is_normal ? (x -> abs(velocity.value[axis]), ConstantSignal()) : nothing
end
function normal_inflow(profile::ParabolicChannelProfile, axis::Integer, side::Integer)
    if profile.axis != axis || side * profile.peak_velocity >= 0
        return nothing
    end
    steady = ParabolicChannelProfile(profile.axis, profile.lower, profile.upper, profile.peak_velocity, SteadyFactor(), profile.profile_axes)
    return (x -> abs(steady(x, 0.0)[axis]), profile.time_factor isa SteadyFactor ? ConstantSignal() : profile.time_factor)
end

each_side(boundaries::DomainBoundaries) = ((axis, side, side < 0 ? boundaries.lower[axis] : boundaries.upper[axis]) for axis in 1:3 for side in (-1, 1))

"""
    cut_body_obstacle(shape, boundaries, lower, upper) -> String 또는 nothing

물체의 표면으로 칸을 자르는 풀이 (`cut_body_region`)를 쓸 수 없는 이유. 쓸 수 있으면 `nothing`이다.
"""
function cut_body_obstacle(shape::Shape, boundaries::DomainBoundaries, lower, upper)
    sides = collect(each_side(boundaries))
    open_sides = [(axis, side, condition) for (axis, side, condition) in sides if !isa(condition, SlipBC) && !is_still_wall(condition)]
    inflows = [(axis, side) for (axis, side, condition) in open_sides if normal_inflow(condition, axis, side) !== nothing]
    outflows = [(axis, side) for (axis, side, condition) in open_sides if condition isa OutflowBC]
    if length(open_sides) != 2 || length(inflows) != 1 || length(outflows) != 1 || inflows[1][1] != outflows[1][1]
        return "마주 보는 두 면이 수직으로 들어오는 유입과 유출이고 나머지 면이 멈춘 벽이나 미끄럼 벽인 상자에서만 쓴다"
    end
    box = bounding_box(shape)
    margin = 1e-6 * maximum(upper .- lower)
    axis = inflows[1][1]
    if box.lo[axis] < lower[axis] + margin || box.hi[axis] > upper[axis] - margin
        return "몸이 유입이나 유출 면에 닿는다"
    end
    for a in 1:3
        if abs(box.lo[a] - lower[a]) <= margin || abs(box.hi[a] - upper[a]) <= margin
            return "몸의 끝이 영역의 면과 같은 자리에 있다. 몸을 영역 밖까지 길게 두면 쓸 수 있다"
        end
    end
    return nothing
end

# 단면에서 평균한 유입 속도 (m/s)
function mean_inflow(speed_at, lower, upper, axis::Integer, plane_m::Real)
    first_axis, second_axis = tangent_axes(axis)
    count = 200
    place(a, index) = lower[a] + (index - 0.5) / count * (upper[a] - lower[a])
    return sum(speed_at(ntuple(a -> a == axis ? plane_m : (a == first_axis ? place(a, i) : place(a, j)), 3)) for i in 1:count, j in 1:count) / count^2
end

"""
    cut_body_region(shape, boundaries, lower, upper) -> FluidRegion

상자 [lower, upper] (m)에서 `shape`를 뺀 유체 영역. 유입 면은 속도 포트, 유출 면은 압력 0인 포트, 미끄럼 벽은 대칭면이 된다.
`cut_body_obstacle`이 `nothing`인 경우에만 쓴다.
"""
function cut_body_region(shape::Shape, boundaries::DomainBoundaries, lower, upper)
    low, high = Tuple(Float64.(lower)), Tuple(Float64.(upper))
    catalog, numbers = box_faces(low, high)
    slip_faces = [numbers[(axis, side)] for (axis, side, condition) in each_side(boundaries) if condition isa SlipBC]
    wall_faces = [numbers[(axis, side)] for (axis, side, condition) in each_side(boundaries) if is_still_wall(condition)]
    ports = FlowPort[]
    for (axis, side, condition) in each_side(boundaries)
        if condition isa OutflowBC
            push!(ports, FlowPort("outflow", catalog, [numbers[(axis, side)]]; pressure=0.0, symmetry_faces=slip_faces))
            continue
        end
        inflow = normal_inflow(condition, axis, side)
        if inflow !== nothing
            speed_at, time_factor = inflow
            speed = mean_inflow(speed_at, low, high, axis, side < 0 ? low[axis] : high[axis])
            push!(ports, FlowPort("inflow", catalog, [numbers[(axis, side)]]; velocity=speed, profile=speed_at, time_factor=time_factor, symmetry_faces=slip_faces))
        end
    end
    domain = BodyInBox(low, high, shape)
    walls = isempty(wall_faces) ? nothing : FaceRegion(catalog, wall_faces)
    symmetry = [SymmetryPlane(catalog, face, bounding_box(domain)) for face in slip_faces]
    return FluidRegion(domain, ports, SlidingWall[], walls, Shape[shape], 1e-6 * maximum(high .- low), fill(Inf, length(ports)), symmetry)
end

# 상자의 면마다 벽이면 그 바깥에 둘 두께 (m): 벽에 닿은 칸이 벽 바깥의 칸을 읽는다. 다른 면에는 두지 않는다.
function wall_padding(region::FluidRegion, thickness_m::Real)
    is_open(axis, side) = any(plane -> plane.axis == axis && plane.side == side, region.symmetry) || any(port -> port.axis == axis && port.side == side, region.ports)
    return ntuple(a -> is_open(a, -1) ? 0.0 : Float64(thickness_m), 3), ntuple(a -> is_open(a, 1) ? 0.0 : Float64(thickness_m), 3)
end

"""
    cut_body_grid(region, h) -> StaggeredGrid

상자에 꼭 맞는 격자. 벽 바깥에만 다중격자의 묶음 절반 (한쪽만 벽이면 한 묶음)을 더 둔다. 상자의 변은 `h`의 배수여야 한다 (`fit_grid`).
"""
function cut_body_grid(region::FluidRegion, h::Real)
    lower, upper = region.shape.lower, region.shape.upper
    below, above = wall_padding(region, MULTIGRID_BLOCK ÷ 2 * h)
    widen(own, other) = own > 0 && other == 0 ? 2 * own : own
    first_pad = ntuple(a -> widen(below[a], above[a]), 3)
    last_pad = ntuple(a -> widen(above[a], below[a]), 3)
    dims = ntuple(a -> round(Int, (upper[a] - lower[a] + first_pad[a] + last_pad[a]) / h), 3)
    return StaggeredGrid(lower .- first_pad, Float64(h), dims)
end

# 옥트리에서 크기가 다른 칸 사이에 두는 같은 크기 칸의 겹 수
const CUT_BODY_BUFFER_CELLS = 2

"""
    cut_body_octree(region, fine_size, levels, band, boxes) -> Octree

몸 둘레 `band`겹과 상자 `boxes`를 나눈 옥트리 (`build_flow_tree`). 포트에 닿은 칸은 모두 같은 크기로 맞추고, 크기가 다른 칸 사이에
같은 크기 칸을 `CUT_BODY_BUFFER_CELLS`겹 둔다. 벽 바깥에는 뿌리 칸 한 겹을 더 둔다.
"""
function cut_body_octree(region::FluidRegion, fine_size::Real, levels::Integer, band::Real, boxes)
    domain = region.shape
    below, above = wall_padding(region, fine_size * 2^levels)
    lower = domain.lower .- below
    tree, root, dims = build_flow_tree(lower, domain.upper .+ above .- lower, fine_size, levels, band, boxes, domain.body)
    split = [Set{NTuple{3, Int}}() for _ in 1:levels]
    for key in tree.leaves
        for level in key.level:-1:1
            push!(split[level], (key.i, key.j, key.k) .>> (key.level - level + 1))
        end
    end
    return finish_octree(region, split, lower, root, dims, zeros(Int, length(region.ports)), CUT_BODY_BUFFER_CELLS)
end

"""
    start_from_velocity!(simulation, velocity) -> simulation

유체 안의 면에 `velocity(x)` (m/s)를 넣고 발산을 없앤 상태에서 시작한다.
"""
function start_from_velocity!(simulation::AbstractInternalFlow, velocity)
    each_solved_face(simulation) do index, position, d
        simulation.u[index] = velocity(position)[d]
    end
    start_projection!(simulation)
    simulation.potential .= 0.0
    return simulation
end

function each_solved_face(visit, simulation::InternalFlowSimulation)
    for d in 1:3, cell in simulation.cuts.faces[d]
        visit(CartesianIndex(cell, d), face_center(simulation.grid, cell, d), d)
    end
end

function each_solved_face(visit, simulation::InternalOctreeSimulation)
    grid = simulation.grid
    for (f, (level, cell, d)) in enumerate(grid.faces)
        if grid.solved_faces[f] && grid.aperture[f] > 0
            visit(f, face_center(level_grid(grid, level), cell, d), d)
        end
    end
end

function start_projection!(simulation::InternalFlowSimulation)
    fill_port_ghosts!(simulation, simulation.u)
    return project_internal!(simulation, simulation.u)
end
start_projection!(simulation::InternalOctreeSimulation) = project_internal!(simulation, simulation.u)

# ---- 물체가 받는 힘 ----

"""
    BodyForceBox(simulation, shape, margin_cells)

`shape`를 `margin_cells`칸 넓혀 감싼 상자 (영역 밖은 자른다). 상자의 면은 가장 가는 칸의 면에 놓인다. 이 상자의 운동량 균형으로 물체가 받는 힘을 잰다:

    F_d = −ρ ∮ (u_d u_n + p n_d − ν (∂u_d/∂n + ∂u_n/∂x_d)) dA − dM_d/dt

상자 면을 h × h 조각으로 나눈다. 물체 속의 조각은 뺀다. 조각에서 읽는 속도와 압력은 격자의 값에 무게를 곱해 더한 것이므로, 무게를 한 번만 구해 둔다.
행렬의 줄 번호는 속도 `u`나 압력 `pressure`에서 그 값이 있는 자리다.

- `velocity`: 영역의 벽이 아닌 조각마다 속도 성분 세 개의 무게 (열 3개). `flow_areas`: 그 조각의 (바깥 법선의 축, 방향 × 넓이 m²).
- `stress`: 점성 응력이 d 방향으로 미는 힘 / ρ의 무게 (열 d). `pressure`: 압력이 미는 힘 / ρ의 무게.
- `momentum`: 상자 안 유체의 운동량 / ρ의 무게.
"""
struct BodyForceBox
    velocity::SparseMatrixCSC{Float64, Int}
    flow_areas::Vector{Tuple{Int, Float64}}
    stress::SparseMatrixCSC{Float64, Int}
    pressure::SparseMatrixCSC{Float64, Int}
    momentum::SparseMatrixCSC{Float64, Int}
end

# 희소 행렬을 만들 (줄, 열, 값) 목록
struct WeightList
    rows::Vector{Int}
    columns::Vector{Int}
    values::Vector{Float64}
end
WeightList() = WeightList(Int[], Int[], Float64[])

function add_weight!(list::WeightList, row::Integer, column::Integer, value::Real)
    push!(list.rows, row)
    push!(list.columns, column)
    push!(list.values, value)
    return list
end

weight_matrix(list::WeightList, values, column_count::Integer) = sparse(list.rows, list.columns, list.values, length(values), column_count)

# 점에서 읽는 속도 성분 d (`velocity_at`)의 무게에 `scale`을 곱해 더한다. 벽은 멈춰 있으므로 더할 상수가 없다.
function add_velocity!(list::WeightList, column::Integer, simulation::InternalFlowSimulation, point, d::Integer, scale::Real)
    numbers = LinearIndices(simulation.u)
    index = fractional_index(simulation.grid, point, d)
    base = ntuple(a -> clamp(floor(Int, index[a]), 1, size(simulation.u, a) - 1), 3)
    share = ntuple(a -> clamp(index[a] - base[a], 0.0, 1.0), 3)
    for corner in CartesianIndices((0:1, 0:1, 0:1))
        weight = prod(corner[a] == 1 ? share[a] : 1 - share[a] for a in 1:3)
        if weight > 0
            add_weight!(list, numbers[CartesianIndex(base) + corner, d], column, scale * weight)
        end
    end
    return list
end

function add_velocity!(list::WeightList, column::Integer, simulation::InternalOctreeSimulation, point, d::Integer, scale::Real)
    grid = simulation.grid
    each_octree_corner(grid, point, d) do level, cell, weight
        add_formula!(list, column, stored_velocity(simulation, level, cell, d), scale * weight, () -> describe_velocity(grid, level, cell, d))
    end
    return list
end

function add_formula!(list::WeightList, column::Integer, number::Integer, weight::Real, describe)
    if number != 0
        return add_weight!(list, number, column, weight)
    end
    for (source, share) in describe().sources
        add_weight!(list, source, column, weight * share)
    end
    return list
end

# 점에서 읽는 압력 / ρ (`fluid_pressure`)의 무게에 `scale`을 곱해 더한다.
function add_pressure!(list::WeightList, column::Integer, simulation::AbstractInternalFlow, point, scale::Real)
    share = corner_sum((level, cell) -> has_cell_pressure(simulation, level, cell) ? 1.0 : 0.0, simulation, point)
    if share < SMALLEST_FLUID_SHARE
        return list
    end
    return add_solved_pressure!(list, column, simulation, point, scale / share)
end

function add_solved_pressure!(list::WeightList, column::Integer, simulation::InternalFlowSimulation, point, scale::Real)
    numbers = LinearIndices(simulation.pressure)
    index = fractional_index(simulation.grid, point, 0)
    base = ntuple(a -> clamp(floor(Int, index[a]), 1, size(simulation.pressure, a) - 1), 3)
    share = ntuple(a -> clamp(index[a] - base[a], 0.0, 1.0), 3)
    for corner in CartesianIndices((0:1, 0:1, 0:1))
        cell = CartesianIndex(base) + corner
        weight = prod(corner[a] == 1 ? share[a] : 1 - share[a] for a in 1:3)
        if weight > 0 && has_cell_pressure(simulation, 0, cell)
            add_weight!(list, numbers[cell], column, scale * weight)
        end
    end
    return list
end

function add_solved_pressure!(list::WeightList, column::Integer, simulation::InternalOctreeSimulation, point, scale::Real)
    grid = simulation.grid
    each_octree_corner(grid, point, 0) do level, cell, weight
        if has_pressure(grid, level, cell)
            number = get(grid.pressure_numbers, (level, cell), 0)
            add_formula!(list, column, number > length(grid.cells) ? 0 : number, scale * weight, () -> describe_pressure(grid, level, cell))
        end
    end
    return list
end

function BodyForceBox(simulation::AbstractInternalFlow, shape::Shape, margin_cells::Integer)
    region = simulation.region
    h = smallest_cell_size(simulation)
    domain = region.shape
    body = bounding_box(shape)
    # 영역의 면은 칸 면에 놓이므로 영역의 아래 모서리에서 센다.
    snap(a, x) = clamp(domain.lower[a] + round((x - domain.lower[a]) / h) * h, domain.lower[a], domain.upper[a])
    lower = ntuple(a -> snap(a, body.lo[a] - margin_cells * h), 3)
    upper = ntuple(a -> snap(a, body.hi[a] + margin_cells * h), 3)
    below, above = wall_padding(region, 1.0)
    nu, area = simulation.nu, h^2
    velocity, stress, pressure, flow_areas = WeightList(), WeightList(), WeightList(), Tuple{Int, Float64}[]
    for axis in 1:3, side in (-1, 1)
        plane = side < 0 ? lower[axis] : upper[axis]
        is_limit = isapprox(plane, side < 0 ? domain.lower[axis] : domain.upper[axis]; atol=1e-6 * h)
        is_wall = is_limit && (side < 0 ? below : above)[axis] > 0
        first_axis, second_axis = tangent_axes(axis)
        counts = map(a -> round(Int, (upper[a] - lower[a]) / h), (first_axis, second_axis))
        for i in 1:counts[1], j in 1:counts[2]
            point = ntuple(a -> a == axis ? plane : lower[a] + ((a == first_axis ? i : j) - 0.5) * h, 3)
            if signed_distance(shape, point) <= 0
                continue
            end
            add_pressure!(pressure, axis, simulation, point, -side * area)
            if is_wall
                # 벽에서 속도는 0이다. 안쪽 h/2와 3h/2의 속도로 기울기를 잰다.
                for d in (first_axis, second_axis), (depth, factor) in ((h / 2, 9), (3 * h / 2, -1))
                    add_velocity!(stress, d, simulation, shifted(point, axis, -side * depth), d, -nu * area * factor / (3 * h))
                end
                continue
            end
            push!(flow_areas, (axis, side * area))
            for d in 1:3
                add_velocity!(velocity, 3 * (length(flow_areas) - 1) + d, simulation, point, d, 1.0)
                # ν (∂u_d/∂n + ∂u_n/∂x_d), 간격 h의 가운데 차분
                for direction in (-1, 1)
                    factor = direction * side * nu * area / h
                    add_velocity!(stress, d, simulation, shifted(point, axis, direction * h / 2), d, factor)
                    add_velocity!(stress, d, simulation, shifted(point, d, direction * h / 2), axis, factor)
                end
            end
        end
    end
    momentum = WeightList()
    each_face_volume(simulation) do index, d, position, size, side, cell_size, distance
        # 면은 양쪽 칸 중심까지의 유체를 맡는다.
        ends = minmax(position[d], position[d] + side * cell_size / 2)
        share = max(min(ends[2], upper[d]) - max(ends[1], lower[d]), 0.0)
        for a in tangent_axes(d)
            share *= max(min(position[a] + size / 2, upper[a]) - max(position[a] - size / 2, lower[a]), 0.0)
        end
        if share > 0
            add_weight!(momentum, index, d, share * clamp(distance / size + 0.5, 0.0, 1.0))
        end
    end
    return BodyForceBox(weight_matrix(velocity, simulation.u, 3 * length(flow_areas)), flow_areas, weight_matrix(stress, simulation.u, 3),
                        weight_matrix(pressure, simulation.pressure, 3), weight_matrix(momentum, simulation.u, 3))
end

# 풀이하는 면마다 양쪽 칸을 차례로 본다: (면 번호, 축, 면 중심, 면의 변, 칸이 있는 쪽, 그 칸의 크기, 벽까지의 거리)
function each_face_volume(visit, simulation::InternalFlowSimulation)
    grid, numbers = simulation.grid, LinearIndices(simulation.u)
    for d in 1:3, cell in simulation.cuts.faces[d], side in (-1, 1)
        visit(numbers[cell, d], d, face_center(grid, cell, d), grid.h, side, grid.h, simulation.cuts.distance[cell, d])
    end
end

function each_face_volume(visit, simulation::InternalOctreeSimulation)
    grid = simulation.grid
    for (f, (level, cell, d)) in enumerate(grid.faces)
        if !grid.solved_faces[f] || grid.aperture[f] == 0
            continue
        end
        levels = level_grid(grid, level)
        distance = grid.open_neighbors[f] == 0x3f && grid.aperture[f] == 1 ? levels.h : grid.distances[level + 1][cell, d]
        for (side, number) in ((-1, grid.lower_cells[f]), (1, grid.upper_cells[f]))
            visit(f, d, face_center(levels, cell, d), levels.h, side, level_grid(grid, grid.cells[number][1]).h, distance)
        end
    end
end

shifted(point, axis::Integer, step::Real) = ntuple(a -> a == axis ? point[a] + step : point[a], 3)

weighted_sums(weights::SparseMatrixCSC, values) = Tuple(transpose(weights) * vec(values))

# 상자 면의 적분 (N): (운동량 수송 + 점성 몫, 압력 몫)
function body_flux_force(simulation::AbstractInternalFlow, box::BodyForceBox)
    velocities = reshape(transpose(box.velocity) * vec(simulation.u), 3, :)
    transport = zeros(3)
    for (sample, (axis, area)) in enumerate(box.flow_areas), d in 1:3
        transport[d] -= velocities[d, sample] * velocities[axis, sample] * area
    end
    rho = simulation.density
    return rho .* (Tuple(transport) .+ weighted_sums(box.stress, simulation.u)), rho .* weighted_sums(box.pressure, simulation.pressure)
end

body_box_momentum(simulation::AbstractInternalFlow, box::BodyForceBox) = simulation.density .* weighted_sums(box.momentum, simulation.u)

"""
    body_force(simulation, box) -> NTuple{3, Float64}

정상 흐름에서 상자 `box` 안의 물체가 받는 힘 (N).
"""
function body_force(simulation::AbstractInternalFlow, box::BodyForceBox)
    transport, pressure = body_flux_force(simulation, box)
    return transport .+ pressure
end

"""
    BodyForceRecorder(simulation, box)

단계마다 물체가 받는 힘을 tⁿ⁺¹ᐟ²에 기록한다. 식은 `TransientForceRecorder`와 같다.
"""
mutable struct BodyForceRecorder
    box::BodyForceBox
    times::Vector{Float64}
    forces::Vector{NTuple{3, Float64}}
    torques::Vector{Float64}
    previous_time::Float64
    previous_momentum::NTuple{3, Float64}
    previous_transport::NTuple{3, Float64}
end

BodyForceRecorder(simulation::AbstractInternalFlow, box::BodyForceBox) =
    BodyForceRecorder(box, Float64[], NTuple{3, Float64}[], Float64[], simulation.time, body_box_momentum(simulation, box), body_flux_force(simulation, box)[1])

function record_force!(recorder::BodyForceRecorder, simulation::AbstractInternalFlow)
    momentum = body_box_momentum(simulation, recorder.box)
    transport, pressure = body_flux_force(simulation, recorder.box)
    dt = simulation.time - recorder.previous_time
    push!(recorder.times, recorder.previous_time + dt / 2)
    push!(recorder.forces, @. (transport + recorder.previous_transport) / 2 + pressure - (momentum - recorder.previous_momentum) / dt)
    recorder.previous_time = simulation.time
    recorder.previous_momentum = momentum
    recorder.previous_transport = transport
    return recorder
end

"""
    run_transient!(simulation::AbstractInternalFlow; end_time, recorder=nothing, monitor=nothing, monitor_every=100)

`FlowSimulation`의 `run_transient!`와 같다 (마지막 단계도 줄이지 않는다).
"""
function run_transient!(simulation::AbstractInternalFlow; end_time::Real, recorder=nothing, monitor=nothing, monitor_every::Integer=100)
    while simulation.time < end_time - 1e-12 * max(1.0, end_time)
        step!(simulation)
        check_divergence(simulation)
        if recorder !== nothing
            record_force!(recorder, simulation)
        end
        if monitor !== nothing && simulation.steps % monitor_every == 0
            monitor(simulation)
        end
    end
    return (time=simulation.time, steps=simulation.steps)
end

# 물체 표면의 점이면 유체 쪽 두 점의 압력을 표면까지 잇는다 (`surface_pressure`와 같은 식). 아니면 그 점의 압력 (Pa)이다.
function surface_or_field_pressure(simulation::AbstractInternalFlow, shape, point)
    h = smallest_cell_size(simulation)
    if shape === nothing || abs(signed_distance(shape, point)) >= h
        return something(fluid_pressure(simulation, point), NaN)
    end
    normal = distance_gradient(shape, point, h / 4)
    surface = offset_point(point, normal, -signed_distance(shape, point))
    first, second = SURFACE_SAMPLE_FIRST * h, SURFACE_SAMPLE_SECOND * h
    near = something(fluid_pressure(simulation, offset_point(surface, normal, first)), NaN)
    far = something(fluid_pressure(simulation, offset_point(surface, normal, second)), NaN)
    return (second * near - first * far) / (second - first)
end

"""
    body_flow_report(simulation, shape, table; recorder=nothing, statistics_start=0.0)

물체 주위 흐름의 보고값. 이름은 `FlowSimulation`의 보고값과 같다. 옥트리이면 칸 수 `cells`를 더한다.
"""
function body_flow_report(simulation::AbstractInternalFlow, shape::Shape, table::AbstractDict; recorder=nothing, statistics_start::Float64=0.0)
    report = Pair{String, Float64}[]
    if simulation isa InternalOctreeSimulation
        push!(report, "cells" => Float64(count(simulation.grid.active_cells)))
    end
    push!(report, "max_divergence_1_per_s" => max_divergence(simulation))
    dynamic = dynamic_force_scale(simulation, table)
    if recorder === nothing
        push_force_report!(report, body_force(simulation, BodyForceBox(simulation, shape, force_box_margin(table, simulation))), dynamic)
    elseif !isempty(recorder.times)
        push_transient_report!(report, recorder, table, dynamic, "control_volume", statistics_start)
    end
    for probe in get(table, "probes", Any[])
        point = Tuple(Float64.(probe["point"]))
        velocity = velocity_at(simulation, point)
        push!(report, "$(probe["name"])_pressure" => something(fluid_pressure(simulation, point), 0.0))
        append!(report, ["$(probe["name"])_u$(AXIS_NAMES[d])" => velocity[d] for d in 1:3])
    end
    for pair in get(table, "pressure_differences", Any[])
        first, second = (surface_or_field_pressure(simulation, shape, Tuple(Float64.(pair[key]))) for key in ("first", "second"))
        push!(report, String(pair["name"]) => first - second)
    end
    return report
end

# 옥트리에서는 몸 둘레의 가장 가는 칸 (기본 4겹) 안에서 잰다. 크기가 다른 칸 사이에서는 운동량의 수지가 정확히 맞지 않아서, 상자가 그 경계를 넘으면
# 구의 항력 (Re 100, D/16)이 1.129에서 1.18로 커진다.
force_box_margin(table::AbstractDict, simulation::AbstractInternalFlow) = Int(get(table, "force_box_margin", simulation isa InternalOctreeSimulation ? 2 : 4))
