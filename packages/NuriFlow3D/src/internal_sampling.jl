# 내부 유동의 결과를 화면과 검사에 쓰기: 유체 안의 압력과 속도 읽기, 고른 간격의 3D 표본, 칸을 키워 다시 푼 답과의 차이.

# 칸에 풀이한 압력이 있는지. 벽 속의 칸에는 없다.
has_cell_pressure(simulation::InternalFlowSimulation, level, cell) = has_pressure(simulation.poisson, cell)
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

level_at(simulation::AbstractInternalFlow, point) = simulation

const SMALLEST_FLUID_SHARE = 1e-3

"""
    fluid_pressure(simulation, point) -> Float64 또는 nothing

점 `point` (m)의 압력 (Pa). `pressure_at`은 벽 속 칸의 압력을 0으로 섞어 읽어서 벽 근처에서 틀린다. 여기서는 유체가 있는 칸만 읽고 그 무게로 나눈다.
둘레에 유체가 있는 칸이 없으면 `nothing`이다.
"""
function fluid_pressure(simulation::AbstractInternalFlow, point)
    simulation = level_at(simulation, point)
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
    fastest_moment(result) -> (speed_m_s, point, time_s)

칸 중심에서 잰 가장 빠른 속력과 그 자리, 그 시각. 시간에 따라 변하는 흐름은 남긴 시각 가운데서 찾는다.
"""
function fastest_moment(result::FlowCaseResult)
    frames = result.history === nothing ? FlowFrame[] : result.history.frames
    found = each_frame(fastest_point, result.simulation, result.history)
    place = argmax(first.(found))
    return found[place]..., isempty(frames) ? result.simulation.time : frames[place].time_s
end

"""
    largest_reynolds(result; fastest=fastest_moment(result)) -> Float64

내부 유동에서 가장 큰 레이놀즈 수. 풀이한 유량으로 포트마다 구한 값 (평균 속도 × 수력 지름 / ν)과, 가장 빠른 자리의 값 가운데 큰 쪽이다.
가장 빠른 자리의 값은 속력 × 벽까지의 거리 / ν다. 둥근 관의 중심에서는 관의 레이놀즈 수와 같다. 그래서 포트보다 좁은 목도 본다.
시간에 따라 변하는 흐름은 모든 시각의 유량과 남긴 시각의 속력을 본다. 벽이 끄는 흐름은 케이스에 적은 속도로 구한 값도 본다.
"""
function largest_reynolds(result::FlowCaseResult; fastest=fastest_moment(result))
    simulation = result.simulation
    region, nu = simulation.region, simulation.nu
    count = length(simulation.openings)
    flow_rates = result.history === nothing || count == 0 ? [port_flow_rate(simulation, number) for number in 1:count] :
                 vec(maximum(abs, port_histories(result.history, count).flow_rates; dims=1))
    in_ports = [abs(flow_rate) / opening.port.area_m2 * hydraulic_diameter(opening.port) / nu for (flow_rate, opening) in zip(flow_rates, simulation.openings)]
    box = bounding_box(region.shape)
    speed_m_s, point, _ = fastest
    at_fastest = speed_m_s * abs(wall_distance(region, point, maximum(box.hi .- box.lo))) / nu
    given = isempty(region.walls) ? 0.0 : simulation.reference_velocity * simulation.reference_length / nu
    return maximum(in_ports; init=max(at_fastest, given))
end

solved_centers(simulation::InternalFlowSimulation) =
    (cell_center(simulation.grid, cell) for cell in CartesianIndices(simulation.pressure) if has_cell_pressure(simulation, 0, cell))

function solved_centers(simulation::InternalOctreeSimulation)
    grid = simulation.grid
    return (cell_center(level_grid(grid, level), cell) for ((level, cell), is_active) in zip(grid.cells, grid.active_cells) if is_active)
end

"""
    FluidVolume(lower_m, spacing_m, counts, times_s, wall_distance_m, speed_m_s, pressure_pa)

유체를 덮는 고른 간격의 표본. 점 (i, j, k)는 `lower_m + spacing_m · (i−1, j−1, k−1)`에 있다.
`wall_distance_m`은 형상 표면까지의 거리이고 유체 안에서 음수다. 표면 바깥의 점에는, 안쪽 점과 직선으로 이으면 표면에서 맞는 값이 나오게 정한 값이 있다.
표면에서 두 간격 넘게 떨어진 바깥 점의 값은 0이고 뜻이 없다. `speed_m_s`와 `pressure_pa`의 네 번째 번호는 `times_s`의 시각이다. 정상 흐름에는 시각이 하나다.
"""
struct FluidVolume
    lower_m::NTuple{3, Float64}
    spacing_m::Float64
    counts::NTuple{3, Int}
    times_s::Vector{Float64}
    wall_distance_m::Array{Float32, 3}
    speed_m_s::Array{Float32, 4}
    pressure_pa::Array{Float64, 4} # 압력 차이가 압력 자체보다 훨씬 작을 수 있어서 Float32로 두지 않는다.
end

const LARGEST_SAMPLE_COUNT = 300_000
# 모든 시각의 표본을 더한 수의 한계
const LARGEST_SAMPLE_VALUES = 3_000_000

# 표본 점 하나의 값을 읽을 자리. 시각마다 같으므로 한 번만 찾는다.
# `wall_speed_m_s`가 있으면 벽 바깥의 점이고, 벽에서 속력이 그 값이 되게 2v − (안쪽 속력)을 쓴다. `pressure_point`가 `nothing`이면 압력이 없다.
struct SamplePlace
    speed_point::NTuple{3, Float64}
    wall_speed_m_s::Union{Nothing, Float64}
    pressure_point::Union{Nothing, NTuple{3, Float64}}
end

function sample_speed(simulation::AbstractInternalFlow, place::SamplePlace)
    speed = fluid_speed(simulation, place.speed_point)
    return place.wall_speed_m_s === nothing ? speed : 2 * place.wall_speed_m_s - speed
end

placed_pressure(simulation::AbstractInternalFlow, point) = point === nothing ? 0.0 : fluid_pressure(simulation, point)

"""
    fluid_volume(simulation, recorder=nothing; largest_count=LARGEST_SAMPLE_COUNT) -> FluidVolume

유체를 고른 간격으로 잰다. `recorder`에 남긴 시각이 있으면 그 시각마다 잰다. 간격은 가장 작은 칸이고, 점이 `largest_count`개를 넘으면 키운다.
"""
function fluid_volume(simulation::AbstractInternalFlow, recorder=nothing; largest_count::Integer=LARGEST_SAMPLE_COUNT)
    times_s = recorder === nothing || isempty(recorder.frames) ? [simulation.time] : [frame.time_s for frame in recorder.frames]
    largest_count = min(largest_count, LARGEST_SAMPLE_VALUES ÷ length(times_s))
    box = bounding_box(simulation.region.shape)
    counts_for(spacing) = ntuple(axis -> ceil(Int, (box.hi[axis] - box.lo[axis]) / spacing) + 3, 3)
    spacing_m = smallest_cell_size(simulation)
    while prod(counts_for(spacing_m)) > largest_count
        spacing_m *= 1.05
    end
    lower_m = ntuple(axis -> box.lo[axis] - spacing_m, 3)
    counts = counts_for(spacing_m)
    distances = zeros(Float32, counts)
    places = Array{Union{Nothing, SamplePlace}}(nothing, counts)
    Threads.@threads :greedy for index in CartesianIndices(counts)
        point = ntuple(axis -> lower_m[axis] + (index[axis] - 1) * spacing_m, 3)
        distance = signed_distance(simulation.region.shape, point)
        distances[index] = distance
        if distance < 2 * spacing_m
            places[index] = distance <= 0 ? SamplePlace(point, nothing, pressure_place(simulation, point)) : outside_place(simulation, point, distance)
        end
    end
    found = each_frame(simulation, recorder) do shown
        speeds, pressures = zeros(Float32, counts), zeros(counts)
        Threads.@threads for index in CartesianIndices(counts)
            place = places[index]
            if place !== nothing
                speeds[index] = sample_speed(shown, place)
                pressures[index] = placed_pressure(shown, place.pressure_point)
            end
        end
        (speeds, pressures)
    end
    return FluidVolume(lower_m, spacing_m, counts, times_s, distances, stack(first.(found)), stack(last.(found)))
end

# 압력을 읽을 자리. 읽을 칸이 없으면 (벽에 붙은 작은 조각) 표면에서 멀어지는 쪽으로 반 칸씩 옮긴다. 그래도 없으면 `nothing`이다.
function pressure_place(simulation::AbstractInternalFlow, point)
    step_m = local_cell_size(simulation, point) / 2
    for _ in 1:6
        if fluid_pressure(simulation, point) !== nothing
            return point
        end
        point = sub3(point, scale3(outward_direction(simulation.region.shape, point, step_m), step_m))
    end
    return nothing
end

nearest_pressure(simulation::AbstractInternalFlow, point) = placed_pressure(simulation, pressure_place(simulation, point))

"""
    wall_pressures(simulation, recorder, points) -> Matrix{Float64}

점마다 (행), 남긴 시각마다 (열)의 압력 (Pa). 점은 벽이나 그 가까이에 있다.
"""
function wall_pressures(simulation::AbstractInternalFlow, recorder, points)
    places = Vector{Any}(nothing, length(points))
    Threads.@threads :greedy for number in eachindex(points)
        places[number] = pressure_place(simulation, points[number])
    end
    return stack(each_frame(shown -> [placed_pressure(shown, place) for place in places], simulation, recorder))
end

# 표면까지의 거리가 가장 빨리 커지는 방향.
function outward_direction(shape, point, step_m::Real)
    difference(axis) = signed_distance(shape, Base.setindex(point, point[axis] + step_m / 2, axis)) - signed_distance(shape, Base.setindex(point, point[axis] - step_m / 2, axis))
    slope = (difference(1), difference(2), difference(3))
    size = norm3(slope)
    return size == 0 ? (0.0, 0.0, 0.0) : scale3(slope, 1 / size)
end

# 표면 바깥의 점: 표면에 비춘 안쪽 점의 값에서 구한다. 벽에서는 속력이 벽의 속력이 되게 하고, 포트에서는 안쪽 값을 그대로 쓴다.
function outside_place(simulation::AbstractInternalFlow, point, distance::Real)
    region = simulation.region
    outward = outward_direction(region.shape, point, distance)
    surface = sub3(point, scale3(outward, distance))
    mirrored = sub3(point, scale3(outward, 2 * distance))
    reach_m = 4 * distance
    is_wall = abs(wall_distance(region, point, reach_m)) < 1.5 * distance
    return SamplePlace(mirrored, is_wall ? norm3(wall_velocity(region, surface, reach_m)) : nothing, pressure_place(simulation, mirrored))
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

난류로 푼 형상에 단면이 날카롭게 바뀌는 자리가 있는가. 그런 형상은 압력 강하의 오차가 크다 (보고서 137c).
"""
has_sudden_expansion(simulation::AbstractInternalFlow) = solves_turbulence(simulation) && any(simulation.turbulence.is_area_jump)

"""
    coarser_flow_change(result; ratio=2) -> (pressure, flow_rate)

내부 유동 `result`를 칸이 `ratio`배 큰 격자로 다시 풀어, 포트 압력의 차이와 포트 유량이 바뀐 비율을 잰다.
시간에 따라 변하는 흐름은 시간 간격도 `ratio`배로 하고, 남긴 시각마다 견줘 가장 큰 차이를 준다 (`history_change`).
압력은 포트 사이의 가장 큰 압력 차로, 유량은 가장 큰 포트 유량으로 나눈다. 큰 칸으로는 풀지 못하거나 (포트에 놓이는 칸이 너무 적거나 발산함) 정상에 닿지 않으면 `nothing`이다.
"""
function coarser_flow_change(result::FlowCaseResult; ratio::Real=2)
    simulation = result.simulation
    if isempty(simulation.openings)
        return nothing
    end
    decided(name, fallback) = (position = findlast(entry -> entry.name == name, result.decisions.decisions); position === nothing ? fallback : result.decisions.decisions[position].value)
    limits = (end_time=Float64(decided("time.end_time", result.run_status.time)), steady_tolerance=Float64(decided("time.steady_tolerance", AUTO_INTERNAL_STEADY_TOLERANCE)))
    is_transient = result.history !== nothing
    coarse, status = try
        is_transient ? solve_coarser_transient(result, ratio, decided) : solve_coarser(simulation, ratio, limits, decided)
    catch exception
        # 견주려고 다시 푸는 일이 실패해도 이미 얻은 답은 그대로 쓴다.
        exception isa Union{ArgumentError, ErrorException} ? (return nothing) : rethrow()
    end
    if is_transient
        return history_change(result.history, status, length(simulation.openings))
    elseif !status.steady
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
    coarse, _ = coarser_simulation(simulation, ratio, decided)
    return coarse, run_until_steady!(coarse; limits...)
end

function turbulence_settings(simulation::InternalFlowSimulation)
    if !solves_turbulence(simulation)
        return (turbulence=false,)
    end
    model, frame = simulation.turbulence, simulation.rotating_frame
    return (turbulence=true, turbulence_intensity=model.intensity, turbulence_length=model.mixing_length, standard_turbulence=model.is_standard,
            shear_stress_turbulence=model.frequency !== nothing,
            refinement=is_refined(simulation) ? simulation.refined.refinement : nothing,
            rotating_zone=frame === nothing ? nothing : frame.zone)
end

coarser_simulation(simulation::InternalFlowSimulation, ratio::Real, decided) =
    (InternalFlowSimulation(simulation.region, ratio * simulation.grid.h; turbulence_settings(simulation)..., same_flow_settings(simulation)...), nothing)

# 시간에 따라 변하는 흐름은 시간 간격도 함께 키워 푼다. 안정 한계가 정하는 간격은 칸이 커지면 저절로 길어진다. 두 번째 답은 기록이다.
function solve_coarser_transient(result::FlowCaseResult, ratio::Real, decided)
    coarse, _ = coarser_simulation(result.simulation, ratio, decided)
    recorder, _ = solve_transient!(coarse, Pair{String, WallForceSampler}[], result.run_status.schedule; times=result.history.frame_times, step_ratio=ratio)
    return coarse, recorder
end

"""
    history_change(fine, coarse, port_count) -> (pressure, flow_rate)

남긴 시각마다 두 기록의 압력 강하와 유량을 견줘, 가장 큰 차이를 가장 큰 압력 강하와 가장 큰 유량으로 나눈 값.
멈춘 유체에서 시작하는 시각 0에는 압력이 없으므로 보지 않는다.
"""
function history_change(fine::InternalFlowRecorder, coarse::InternalFlowRecorder, port_count::Integer)
    times = filter(>(0), fine.frame_times)
    rows(recorder) = [findfirst(time -> is_reached(time, wanted), recorder.times) for wanted in times]
    fine_rows, coarse_rows = rows(fine), rows(coarse)
    fine_values, coarse_values = port_histories(fine, port_count), port_histories(coarse, port_count)
    function change(fine_column, coarse_column)
        largest = maximum(abs, fine_column[fine_rows, :])
        return largest > 0 ? maximum(abs, coarse_column[coarse_rows, :] .- fine_column[fine_rows, :]) / largest : 0.0
    end
    return (pressure=change(pressure_drops(fine_values.pressures), pressure_drops(coarse_values.pressures)),
            flow_rate=change(fine_values.flow_rates, coarse_values.flow_rates))
end

# 옥트리는 벽 사이에 놓는 칸의 수도 함께 줄여야 모든 자리의 칸이 커진다.
function coarser_simulation(simulation::InternalOctreeSimulation, ratio::Real, decided)
    size_m = ratio * Float64(decided("grid.cell_size", smallest_cell_size(simulation)))
    cells_across = decided("grid.cells_across", AUTO_CELLS_ACROSS_PASSAGE) / ratio
    buffer_cells = decided("grid.buffer_cells", LEVEL_BUFFER_CELLS)
    tree = internal_octree(simulation.region, size_m; cells_across=cells_across, buffer_cells=buffer_cells)
    return InternalOctreeSimulation(simulation.region, tree; same_flow_settings(simulation)...), (size_m=size_m, cells_across=cells_across, buffer_cells=buffer_cells)
end

function solve_coarser(simulation::InternalOctreeSimulation, ratio::Real, limits, decided)
    coarse, sizes = coarser_simulation(simulation, ratio, decided)
    if decided("grid.flow_refinement", false) != true
        return coarse, run_until_steady!(coarse; limits...)
    end
    refined = solve_refined_octree(coarse, sizes.size_m; cells_across=sizes.cells_across, buffer_cells=sizes.buffer_cells, limits...)
    return refined.simulation, refined.status
end
