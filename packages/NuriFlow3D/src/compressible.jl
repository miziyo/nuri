# 압축성 유동: 점성이 없는 이상 기체의 Euler 방정식을 균일 직교 격자의 유한 체적법으로 푼다 (충격파, 팽창파).
# 몸은 칸을 잘라서 (cut cell) 넣고, 작은 조각 칸은 흐름 재분배 (Chern·Colella 1987)로 안정하게 만든다.

const GasState = NTuple{5, Float64}

# 재구성에 이웃 칸 두 개가 필요하므로 유령 칸은 두 겹이다.
const GAS_GHOSTS = 2
# 이웃 칸과의 압력 차가 작은 쪽 압력의 이 비율을 넘고 기체가 눌리면 충격파로 본다.
const SHOCK_PRESSURE_JUMP = 0.33
# 몸에서 이 칸 수 안에서는 늘 HLL을 쓴다. 모서리에서 생긴 느린 층을 HLLC가 벽을 따라 그대로 남기면,
# 벽에서 반사하는 충격파의 자리가 틀린다 (Woodward·Colella 1984의 계단).
const WALL_LAYER_CELLS = 2
const FACE_PARTS = 4
const SMALLEST_GAS_FRACTION = 1e-3
const EMPTY_STATE = (0.0, 0.0, 0.0, 0.0, 0.0)

"""
    IdealGas(gas_constant, heat_capacity_ratio)

이상 기체 p = ρ R T. R (J/(kg K)), γ = c_p / c_v.
"""
struct IdealGas
    gas_constant::Float64
    heat_capacity_ratio::Float64
end

"""
    GasInflow(velocity, temperature, pressure)

들어오는 기체. 속도 (m/s), 온도 (K), 압력 (Pa)이다. `pressure = nothing`이면 압력은 안쪽 칸의 값을 쓴다.
"""
struct GasInflow
    velocity::NTuple{3, Float64}
    temperature::Float64
    pressure::Union{Nothing, Float64}
end

"""
    GasOutflow(pressure)

나가는 면. `nothing`이면 안쪽 칸의 상태를 그대로 쓴다 (초음속 유출). 압력 (Pa)을 주면 아음속 유출에서 그 압력을 맞춘다.
"""
struct GasOutflow
    pressure::Union{Nothing, Float64}
end

const GasBoundary = Union{SlipBC, GasInflow, GasOutflow}

"""
    CompressibleSimulation

압축성 유동의 상태. 배열은 유령 칸 두 겹을 두며, 안쪽 칸 (i, j, k)의 번호는 (i, j, k) + 2이다.

- `conserved`: (ρ, ρu, ρv, ρw, E). `primitive`: (ρ, u, v, w, p).
- `aperture[칸, d]`: 칸의 d 방향 아래 면이 열린 비율. `fraction`: 칸에서 기체가 차지하는 부피 비율.
- `wall_area`: 몸이 자른 면의 넓이 벡터 (칸 면 넓이의 배수, 기체에서 몸으로).
- `near_body`: 몸에서 칸 두 개 안. `shocked`: 접촉면을 뭉개는 HLL을 쓸 칸 (충격파 옆과 `near_body`).
- `cut_neighbors`: 잘린 칸마다 흐름을 나눌 이웃 칸.
"""
mutable struct CompressibleSimulation
    grid::StaggeredGrid
    gas::IdealGas
    lower::NTuple{3, GasBoundary}
    upper::NTuple{3, GasBoundary}
    conserved::Array{GasState, 3}
    primitive::Array{GasState, 3}
    start::Array{GasState, 3}
    rate::Array{GasState, 3}
    flux::Array{GasState, 4}
    near_body::Array{Bool, 3}
    shocked::Array{Bool, 3}
    aperture::Array{Float64, 4}
    fraction::Array{Float64, 3}
    wall_area::Dict{CartesianIndex{3}, NTuple{3, Float64}}
    cut_neighbors::Dict{CartesianIndex{3}, Vector{CartesianIndex{3}}}
    cfl::Float64
    time::Float64
    steps::Int
end

"""
    CompressibleSimulation(grid, gas, lower, upper, initial; shape=nothing, cfl=0.6)

`lower`, `upper`는 축마다의 경계 조건 (`SlipBC`, `GasInflow`, `GasOutflow`), `initial(x)`는 처음 상태 (압력 Pa, 온도 K, 속도 m/s)를 주는 함수다.
칸이 하나뿐인 축은 풀지 않는다 (1D와 2D 흐름).
"""
function CompressibleSimulation(grid::StaggeredGrid, gas::IdealGas, lower, upper, initial; shape=nothing, cfl::Float64=0.6)
    sizes = grid.dims .+ 2 * GAS_GHOSTS
    aperture = ones(sizes..., 3)
    fraction = ones(sizes)
    wall_area = Dict{CartesianIndex{3}, NTuple{3, Float64}}()
    if shape !== nothing
        cut_gas_cells!(aperture, fraction, wall_area, grid, shape)
        mirror_fraction!(fraction, grid)
    end
    simulation = CompressibleSimulation(grid, gas, lower, upper, fill(EMPTY_STATE, sizes), fill(EMPTY_STATE, sizes), fill(EMPTY_STATE, sizes),
                                        fill(EMPTY_STATE, sizes), fill(EMPTY_STATE, sizes..., 3), cells_near_body(grid, fraction), fill(false, sizes), aperture, fraction, wall_area,
                                        Dict{CartesianIndex{3}, Vector{CartesianIndex{3}}}(), cfl, 0.0, 0)
    for cell in gas_cells(grid)
        if fraction[cell] <= 0
            continue
        end
        pressure, temperature, velocity = initial(gas_cell_center(grid, cell))
        state = (pressure / (gas.gas_constant * temperature), velocity..., pressure)
        simulation.conserved[cell] = conserved_state(gas, state)
        if fraction[cell] < 1
            simulation.cut_neighbors[cell] = connected_cells(simulation, cell)
        end
    end
    update_primitive!(simulation)
    return simulation
end

gas_cells(grid::StaggeredGrid) = CartesianIndices(ntuple(a -> (GAS_GHOSTS + 1):(GAS_GHOSTS + grid.dims[a]), 3))

gas_cell_center(grid::StaggeredGrid, cell::CartesianIndex{3}) = ntuple(a -> grid.origin[a] + (cell[a] - GAS_GHOSTS - 0.5) * grid.h, 3)

# 칸이 하나보다 많아서 흐름을 풀어야 하는 축
active_axes(grid::StaggeredGrid) = filter(d -> grid.dims[d] > 1, (1, 2, 3))

function conserved_state(gas::IdealGas, state::GasState)
    rho, u, v, w, p = state
    return (rho, rho * u, rho * v, rho * w, p / (gas.heat_capacity_ratio - 1) + 0.5 * rho * (u^2 + v^2 + w^2))
end

function primitive_state(gas::IdealGas, state::GasState)
    rho = state[1]
    u, v, w = state[2] / rho, state[3] / rho, state[4] / rho
    return (rho, u, v, w, (gas.heat_capacity_ratio - 1) * (state[5] - 0.5 * rho * (u^2 + v^2 + w^2)))
end

sound_speed(gas::IdealGas, state::GasState) = sqrt(gas.heat_capacity_ratio * state[5] / state[1])
gas_temperature(gas::IdealGas, state::GasState) = state[5] / (state[1] * gas.gas_constant)
mach_number(gas::IdealGas, state::GasState) = sqrt(state[2]^2 + state[3]^2 + state[4]^2) / sound_speed(gas, state)

# 몸이 자른 칸을 잰다. 몸 가까이의 면과 칸을 작은 조각으로 나누고, 조각 안에서는 벽을 평면으로 본다.
function cut_gas_cells!(aperture, fraction, wall_area, grid::StaggeredGrid, shape::Shape)
    h = grid.h
    measured = CartesianIndices(ntuple(a -> (GAS_GHOSTS + 1):(GAS_GHOSTS + grid.dims[a] + 1), 3))
    threaded_slabs(measured) do cell
        center = gas_cell_center(grid, cell)
        distance = signed_distance(shape, center)
        for d in 1:3
            face = ntuple(a -> a == d ? center[a] - h / 2 : center[a], 3)
            aperture[cell, d] = gas_face_fraction(shape, face, d, h)
        end
        fraction[cell] = abs(distance) > h ? Float64(distance > 0) : gas_volume_fraction(shape, center, h)
    end
    for cell in gas_cells(grid)
        if fraction[cell] < SMALLEST_GAS_FRACTION
            fraction[cell] = 0.0
            for d in 1:3
                aperture[cell, d] = 0.0
                aperture[cell + unit_offset(d), d] = 0.0
            end
        end
    end
    for cell in gas_cells(grid)
        area = ntuple(d -> aperture[cell, d] - aperture[cell + unit_offset(d), d], 3)
        if fraction[cell] > 0 && any(area .!= 0)
            wall_area[cell] = area
        end
    end
    return nothing
end

# 유령 칸이 비추는 칸이 몸 안이면 그 유령 칸도 몸 안으로 둔다.
function mirror_fraction!(fraction, grid::StaggeredGrid)
    for d in active_axes(grid), layer in 1:GAS_GHOSTS
        first_cell, last_cell = GAS_GHOSTS + 1, GAS_GHOSTS + grid.dims[d]
        selectdim(fraction, d, first_cell - layer) .= selectdim(fraction, d, first_cell + layer - 1)
        selectdim(fraction, d, last_cell + layer) .= selectdim(fraction, d, last_cell - layer + 1)
    end
    return nothing
end

# 가운데 점의 거리와 기울기. 기울기는 아주 가까운 점의 차이로 구한다.
function distance_plane(shape::Shape, point, size::Float64)
    step = 1e-3 * size
    slope = ntuple(3) do a
        ahead = ntuple(b -> b == a ? point[b] + step : point[b], 3)
        behind = ntuple(b -> b == a ? point[b] - step : point[b], 3)
        return (signed_distance(shape, ahead) - signed_distance(shape, behind)) / (2 * step)
    end
    return (signed_distance(shape, point) / size, slope)
end

function gas_face_fraction(shape::Shape, middle, d::Integer, h::Float64)
    distance = signed_distance(shape, middle)
    if abs(distance) >= h
        return Float64(distance > 0)
    end
    first_axis, second_axis = tangent_axes(d)
    part = h / FACE_PARTS
    total = 0.0
    for j in 1:FACE_PARTS, i in 1:FACE_PARTS
        point = face_point(middle, d, h, (i - 0.5) / FACE_PARTS - 0.5, (j - 0.5) / FACE_PARTS - 0.5)
        gap, slope = distance_plane(shape, point, part)
        # 벽과 나란한 면이 벽 위에 놓이면 거리가 0이다. 그 면은 막힌 것으로 본다. 다른 면은 거리 ≥ 0인 넓이를 센다.
        first_slope, second_slope = slope[first_axis], slope[second_axis]
        if abs(first_slope) + abs(second_slope) < 1e-6
            total += Float64(gap > 1e-6)
        else
            total += plane_volume((-first_slope, -second_slope, 0.0), gap - 0.5 * (first_slope + second_slope))
        end
    end
    return snap_fraction(total / FACE_PARTS^2)
end

function gas_volume_fraction(shape::Shape, center, h::Float64)
    part = h / FACE_PARTS
    total = 0.0
    for k in 1:FACE_PARTS, j in 1:FACE_PARTS, i in 1:FACE_PARTS
        shifts = ((i, j, k) .- 0.5) ./ FACE_PARTS .- 0.5
        gap, slope = distance_plane(shape, center .+ h .* shifts, part)
        if all(iszero, slope)
            total += Float64(gap > 0)
        else
            # 기체 쪽: 거리 = gap + slope · (x − 1/2) ≥ 0
            total += plane_volume(.-slope, gap - 0.5 * sum(slope))
        end
    end
    return snap_fraction(total / FACE_PARTS^3)
end

function snap_fraction(value::Float64)
    if value < 1e-3
        return 0.0
    end
    return value > 1 - 1e-3 ? 1.0 : value
end

# 열린 면으로 이어진 둘레 칸 (자기 자신을 포함한다)
function connected_cells(simulation::CompressibleSimulation, cell::CartesianIndex{3})
    cells = [cell]
    inside = gas_cells(simulation.grid)
    # 축마다 한 번씩만 움직이므로 둘레 27칸 안에 머문다.
    reached = Set(cells)
    frontier = [(cell, (false, false, false))]
    while !isempty(frontier)
        current, used = popfirst!(frontier)
        for d in active_axes(simulation.grid), side in (-1, 1)
            if used[d]
                continue
            end
            next = current + side * unit_offset(d)
            face = side == 1 ? next : current
            if next ∉ inside || simulation.aperture[face, d] <= 0 || simulation.fraction[next] <= 0
                continue
            end
            push!(frontier, (next, Base.setindex(used, true, d)))
            if next ∉ reached
                push!(reached, next)
                push!(cells, next)
            end
        end
    end
    return cells
end

function update_primitive!(simulation::CompressibleSimulation)
    (; gas, conserved, primitive, fraction) = simulation
    threaded_slabs(gas_cells(simulation.grid)) do cell
        if fraction[cell] > 0
            state = primitive_state(gas, conserved[cell])
            if state[1] <= 0 || state[5] <= 0 || isnan(state[5])
                position = round.(gas_cell_center(simulation.grid, cell); sigdigits=4)
                throw(ErrorException("the gas density or pressure became negative at $(position) m, t = $(simulation.time) s; use a smaller time.cfl or grid.cell_size"))
            end
            primitive[cell] = state
        end
    end
    fill_gas_ghosts!(simulation)
    return nothing
end

function fill_gas_ghosts!(simulation::CompressibleSimulation)
    for d in active_axes(simulation.grid)
        fill_gas_side!(simulation, simulation.lower[d], d, GAS_GHOSTS + 1, -1)
        fill_gas_side!(simulation, simulation.upper[d], d, GAS_GHOSTS + simulation.grid.dims[d], 1)
    end
    return nothing
end

# 경계 한 면의 유령 칸을 채운다. `edge_index`는 경계에 닿은 칸의 번호, `side`는 바깥쪽 (−1 또는 1)이다.
function fill_gas_side!(simulation::CompressibleSimulation, condition, d::Int, edge_index::Int, side::Int)
    (; primitive, gas) = simulation
    outward = side * unit_offset(d)
    for base in CartesianIndices(ntuple(a -> a == d ? (edge_index:edge_index) : axes(primitive, a), 3))
        edge = primitive[base]
        for layer in 1:GAS_GHOSTS
            primitive[base + layer * outward] = ghost_state(condition, gas, primitive[base - (layer - 1) * outward], edge, d)
        end
    end
    return nothing
end

# 유령 칸의 상태. `mirror`는 경계에 대칭인 칸, `edge`는 경계에 닿은 칸이다.
ghost_state(::SlipBC, gas::IdealGas, mirror::GasState, edge::GasState, d::Integer) = Base.setindex(mirror, -mirror[d + 1], d + 1)

function ghost_state(condition::GasInflow, gas::IdealGas, mirror::GasState, edge::GasState, d::Integer)
    pressure = condition.pressure === nothing ? edge[5] : condition.pressure
    return (pressure / (gas.gas_constant * condition.temperature), condition.velocity..., pressure)
end

function ghost_state(condition::GasOutflow, gas::IdealGas, mirror::GasState, edge::GasState, d::Integer)
    if condition.pressure === nothing || edge[1] <= 0 || abs(edge[d + 1]) >= sound_speed(gas, edge)
        return edge
    end
    return (edge[1] * condition.pressure / edge[5], edge[2], edge[3], edge[4], condition.pressure)
end

# van Leer 제한을 건 칸 안의 변화 (칸 하나의 차이). 앞뒤 차이의 부호가 다르면 0이다.
function limited_change(behind::Float64, ahead::Float64)
    product = behind * ahead
    return product > 0 ? 2 * product / (behind + ahead) : 0.0
end

# 칸의 면 쪽 끝에서의 상태. 이웃이 몸 안이면, 자르지 않은 칸에서는 벽에 비춘 상태를 이웃으로 쓰고 잘린 칸에서는 기울기를 0으로 둔다.
function face_state(simulation::CompressibleSimulation, cell::CartesianIndex{3}, d::Integer, side::Int)
    (; primitive, fraction) = simulation
    offset = unit_offset(d)
    middle = primitive[cell]
    is_below_open, is_above_open = fraction[cell - offset] > 0, fraction[cell + offset] > 0
    if (!is_below_open || !is_above_open) && fraction[cell] < 1
        return middle
    end
    mirrored = Base.setindex(middle, -middle[d + 1], d + 1)
    below = is_below_open ? primitive[cell - offset] : mirrored
    above = is_above_open ? primitive[cell + offset] : mirrored
    state = middle .+ (0.5 * side) .* limited_change.(middle .- below, above .- middle)
    return state[1] > 0 && state[5] > 0 ? state : middle
end

function cells_near_body(grid::StaggeredGrid, fraction)
    near = fill(false, size(fraction))
    for cell in gas_cells(grid), d in active_axes(grid), shift in -WALL_LAYER_CELLS:WALL_LAYER_CELLS
        if fraction[cell + shift * unit_offset(d)] < 1
            near[cell] = true
        end
    end
    return near
end

function mark_shocks!(simulation::CompressibleSimulation)
    (; shocked, primitive, fraction, grid) = simulation
    copyto!(shocked, simulation.near_body)
    for d in active_axes(grid)
        offset = unit_offset(d)
        for cell in CartesianIndices(ntuple(a -> a == d ? ((GAS_GHOSTS + 1):(GAS_GHOSTS + grid.dims[a] + 1)) : gas_cells(grid).indices[a], 3))
            if fraction[cell] <= 0 || fraction[cell - offset] <= 0
                continue
            end
            first_pressure, second_pressure = primitive[cell - offset][5], primitive[cell][5]
            is_compressed = primitive[cell][d + 1] < primitive[cell - offset][d + 1]
            if is_compressed && abs(second_pressure - first_pressure) > SHOCK_PRESSURE_JUMP * min(first_pressure, second_pressure)
                shocked[cell] = true
                shocked[cell - offset] = true
            end
        end
    end
    return nothing
end

function physical_flux(state::GasState, conserved::GasState, d::Integer)
    speed = state[d + 1]
    flux = conserved .* speed
    flux = Base.setindex(flux, flux[d + 1] + state[5], d + 1)
    return Base.setindex(flux, flux[5] + state[5] * speed, 5)
end

# HLLC 흐름 (Toro 1994, 파의 속도는 Einfeldt 1988). `smear`이면 접촉면을 뺀 HLL을 쓴다.
# 격자와 나란한 강한 충격파에서 HLLC만 쓰면 충격파가 울퉁불퉁해진다 (Quirk 1994).
function gas_flux(gas::IdealGas, left::GasState, right::GasState, d::Integer, smear::Bool)
    left_conserved, right_conserved = conserved_state(gas, left), conserved_state(gas, right)
    left_speed, right_speed = left[d + 1], right[d + 1]
    left_sound, right_sound = sound_speed(gas, left), sound_speed(gas, right)
    left_weight, right_weight = sqrt(left[1]), sqrt(right[1])
    total_weight = left_weight + right_weight
    mean_speed = (left_weight * left_speed + right_weight * right_speed) / total_weight
    mean_sound = sqrt((left_weight * left_sound^2 + right_weight * right_sound^2) / total_weight +
                      0.5 * left_weight * right_weight / total_weight^2 * (right_speed - left_speed)^2)
    slowest = min(left_speed - left_sound, mean_speed - mean_sound)
    fastest = max(right_speed + right_sound, mean_speed + mean_sound)
    if slowest >= 0
        return physical_flux(left, left_conserved, d)
    elseif fastest <= 0
        return physical_flux(right, right_conserved, d)
    end
    left_flux, right_flux = physical_flux(left, left_conserved, d), physical_flux(right, right_conserved, d)
    if smear
        return (fastest .* left_flux .- slowest .* right_flux .+ (slowest * fastest) .* (right_conserved .- left_conserved)) ./ (fastest - slowest)
    end
    left_mass, right_mass = left[1] * (slowest - left_speed), right[1] * (fastest - right_speed)
    contact = (right[5] - left[5] + left_mass * left_speed - right_mass * right_speed) / (left_mass - right_mass)
    if contact >= 0
        return star_flux(left, left_conserved, left_flux, slowest, contact, d)
    end
    return star_flux(right, right_conserved, right_flux, fastest, contact, d)
end

function star_flux(state::GasState, conserved::GasState, flux::GasState, wave::Float64, contact::Float64, d::Integer)
    speed = state[d + 1]
    density = state[1] * (wave - speed) / (wave - contact)
    energy = density * (conserved[5] / state[1] + (contact - speed) * (contact + state[5] / (state[1] * (wave - speed))))
    star = Base.setindex((density, density * state[2], density * state[3], density * state[4], energy), density * contact, d + 1)
    return flux .+ wave .* (star .- conserved)
end

# 벽이 받는 압력: 벽에 대칭인 두 흐름이 부딪힐 때의 압력 (HLL).
function wall_pressure(gas::IdealGas, state::GasState, normal)
    toward_wall = state[2] * normal[1] + state[3] * normal[2] + state[4] * normal[3]
    pressure = state[5] + state[1] * toward_wall * (toward_wall + abs(toward_wall) + sound_speed(gas, state))
    return max(pressure, 0.1 * state[5])
end

function open_face_flux(simulation::CompressibleSimulation, face::CartesianIndex{3}, d::Int)
    open = simulation.aperture[face, d]
    if open <= 0
        return EMPTY_STATE
    end
    behind = face - unit_offset(d)
    smear = simulation.shocked[face] || simulation.shocked[behind]
    return open .* gas_flux(simulation.gas, face_state(simulation, behind, d, 1), face_state(simulation, face, d, -1), d, smear)
end

# 칸에 들어온 흐름에서 나간 흐름을 뺀다. 풀지 않는 축의 흐름은 0이다.
net_flux(flux, cell::CartesianIndex{3}, d::Int, h::Float64) = (flux[cell, d] .- flux[cell + unit_offset(d), d]) ./ h

# 칸 평균의 변화율을 구한다. 잘린 칸은 부피 비율을 곱한 값을 먼저 구한 뒤 이웃과 나눈다.
function gas_rates!(simulation::CompressibleSimulation)
    (; grid, gas, flux, rate, primitive, wall_area) = simulation
    mark_shocks!(simulation)
    axes_to_solve = active_axes(grid)
    for d in axes_to_solve
        faces = CartesianIndices(ntuple(a -> a == d ? ((GAS_GHOSTS + 1):(GAS_GHOSTS + grid.dims[a] + 1)) : gas_cells(grid).indices[a], 3))
        threaded_slabs(faces) do face
            flux[face, d] = open_face_flux(simulation, face, d)
        end
    end
    threaded_slabs(gas_cells(grid)) do cell
        rate[cell] = net_flux(flux, cell, 1, grid.h) .+ net_flux(flux, cell, 2, grid.h) .+ net_flux(flux, cell, 3, grid.h)
    end
    for (cell, area) in wall_area
        size = norm3(area)
        pressure = wall_pressure(gas, primitive[cell], area ./ size)
        change = rate[cell]
        rate[cell] = (change[1], ntuple(d -> d in axes_to_solve ? change[d + 1] - pressure * area[d] / grid.h : change[d + 1], 3)..., change[5])
    end
    redistribute_rates!(simulation)
    return nothing
end

# 작은 조각 칸의 변화율을 둘레의 평균과 섞고, 남은 양은 둘레 칸에 나눠 전체 양을 지킨다.
function redistribute_rates!(simulation::CompressibleSimulation)
    (; rate, fraction, cut_neighbors) = simulation
    shared = Dict{CartesianIndex{3}, GasState}()
    mixed = Dict{CartesianIndex{3}, GasState}()
    for (cell, neighbors) in cut_neighbors
        volume = sum(neighbor -> fraction[neighbor], neighbors)
        own_volume = fraction[cell]
        average = ntuple(n -> sum(neighbor -> rate[neighbor][n], neighbors) / volume, 5)
        own = ntuple(n -> rate[cell][n] / own_volume, 5)
        mixed[cell] = ntuple(n -> own_volume * own[n] + (1 - own_volume) * average[n], 5)
        left_over = ntuple(n -> own_volume * (1 - own_volume) * (own[n] - average[n]) / volume, 5)
        for neighbor in neighbors
            shared[neighbor] = get(shared, neighbor, EMPTY_STATE) .+ left_over
        end
    end
    for (cell, value) in mixed
        rate[cell] = value
    end
    for (cell, value) in shared
        rate[cell] = rate[cell] .+ value
    end
    return nothing
end

"""
    stable_gas_time_step(simulation) -> Float64

파가 한 단계에 지나는 거리의 합 Σ (|u_d| + c) Δt / h가 `cfl`이 되는 시간 간격 (s).
"""
function stable_gas_time_step(simulation::CompressibleSimulation)
    is_solved = simulation.grid.dims .> 1
    fastest = 0.0
    for cell in gas_cells(simulation.grid)
        if simulation.fraction[cell] <= 0
            continue
        end
        state = simulation.primitive[cell]
        sound = sound_speed(simulation.gas, state)
        speeds = is_solved .* (abs.((state[2], state[3], state[4])) .+ sound)
        fastest = max(fastest, speeds[1] + speeds[2] + speeds[3])
    end
    return simulation.cfl * simulation.grid.h / fastest
end

"""
    step!(simulation::CompressibleSimulation; dt=stable_gas_time_step(simulation)) -> dt

2단 Runge·Kutta (Heun, SSP)로 한 단계 나아간다.
"""
function step!(simulation::CompressibleSimulation; dt::Float64=stable_gas_time_step(simulation))
    (; conserved, start, rate, fraction) = simulation
    copyto!(start, conserved)
    cells = gas_cells(simulation.grid)
    for stage in 1:2
        gas_rates!(simulation)
        kept = stage == 1 ? 0.0 : 0.5
        threaded_slabs(cells) do cell
            if fraction[cell] > 0
                conserved[cell] = kept .* start[cell] .+ (1 - kept) .* (conserved[cell] .+ dt .* rate[cell])
            end
        end
        update_primitive!(simulation)
    end
    simulation.time += dt
    simulation.steps += 1
    return dt
end

"""
    gas_state_at(simulation, x) -> (density, velocity, pressure, temperature, mach)

점 x (m)의 상태. 몸 밖의 둘레 칸 값을 거리에 따라 섞는다 (칸 가운데 사이의 3선형 보간).
"""
function gas_state_at(simulation::CompressibleSimulation, x)
    grid = simulation.grid
    base = ntuple(a -> clamp((x[a] - grid.origin[a]) / grid.h - 0.5, 0.0, Float64(grid.dims[a] - 1)), 3)
    corner = ntuple(a -> min(floor(Int, base[a]), max(grid.dims[a] - 2, 0)), 3)
    total = 0.0
    state = EMPTY_STATE
    for shift in CartesianIndices((0:1, 0:1, 0:1))
        weight = prod(a -> shift[a] == 1 ? base[a] - corner[a] : 1 - base[a] + corner[a], 1:3)
        if weight <= 1e-12
            continue
        end
        cell = CartesianIndex(corner) + shift + CartesianIndex(GAS_GHOSTS + 1, GAS_GHOSTS + 1, GAS_GHOSTS + 1)
        if simulation.fraction[cell] > 0
            total += weight
            state = state .+ weight .* simulation.primitive[cell]
        end
    end
    if total <= 0
        throw(ArgumentError("the point $(x) lies inside the body"))
    end
    state = state ./ total
    gas = simulation.gas
    return (density=state[1], velocity=(state[2], state[3], state[4]), pressure=state[5],
            temperature=gas_temperature(gas, state), mach=mach_number(gas, state))
end

"""
    gas_totals(simulation) -> (mass, energy)

영역 안 기체의 질량 (kg)과 전체 에너지 (J).
"""
function gas_totals(simulation::CompressibleSimulation)
    volume = simulation.grid.h^3
    mass = sum(cell -> simulation.fraction[cell] * simulation.conserved[cell][1], gas_cells(simulation.grid))
    energy = sum(cell -> simulation.fraction[cell] * simulation.conserved[cell][5], gas_cells(simulation.grid))
    return (mass=mass * volume, energy=energy * volume)
end

"""
    gas_body_force(simulation) -> NTuple{3, Float64}

몸이 압력으로 받는 힘 (N).
"""
function gas_body_force(simulation::CompressibleSimulation)
    force = (0.0, 0.0, 0.0)
    for (cell, area) in simulation.wall_area
        pressure = wall_pressure(simulation.gas, simulation.primitive[cell], area ./ norm3(area))
        force = force .+ pressure * simulation.grid.h^2 .* area
    end
    return force
end
