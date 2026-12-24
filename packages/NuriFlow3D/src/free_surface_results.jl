# 자유 수면 결과: 액체 부피, 수면 높이, 액체 앞끝, 에너지, 몸이 받는 압력 힘, 시간 기록.

"""
    liquid_volume(simulation) -> Float64

영역 안 액체 부피 Σ f h³ (m³). 수송이 보존하는 값이다.
"""
function liquid_volume(simulation::FreeSurfaceSimulation)
    total = 0.0
    for cell in interior_cells(simulation.grid)
        total += simulation.fraction[cell]
    end
    return total * simulation.grid.h^3
end

"""
    outer_liquid_volume(simulation) -> Float64

떠 있는 몸 바깥의 액체 부피 Σ θ f h³ (m³). θ는 칸 가운데 몸 바깥의 부피 비율이다. 떠 있는 몸이 없으면 `liquid_volume`이다.
"""
function outer_liquid_volume(simulation::FreeSurfaceSimulation)
    floating = simulation.floating
    if floating === nothing
        return liquid_volume(simulation)
    end
    return outer_liquid_cells(simulation.fraction, floating, simulation.grid) * simulation.grid.h^3
end

"""
    liquid_height(simulation, point, axis) -> Float64

점 `point` (m)를 지나 `axis` 방향으로 선 줄 위의 액체 길이 ∫ f dx_axis (m). 실험의 수위계와 같은 양이다.
다른 두 방향은 칸 중심 값을 선형 보간한다. 몸 안 (μ₀ = 0)은 더하지 않는다.
"""
function liquid_height(simulation::FreeSurfaceSimulation, point, axis::Integer)
    grid = simulation.grid
    total = 0.0
    for index in 2:grid.dims[axis] + 1
        coordinate = grid.origin[axis] + (index - 1.5) * grid.h
        position = replace_coordinate(point, axis, coordinate)
        value = trilinear(simulation.fraction, grid, position, 0, nothing)
        if is_inside_body(simulation, position)
            value = 0.0
        end
        total += value * grid.h
    end
    return total
end

"""
    liquid_center(simulation, open_shares=open_cell_shares(simulation)) -> NTuple{3, Float64}

액체의 부피 중심 Σ θ f x / Σ θ f (m). θ는 칸에서 정지한 몸 바깥의 부피 비율 (`open_cell_shares`)이다.
"""
function liquid_center(simulation::FreeSurfaceSimulation, open_shares=open_cell_shares(simulation))
    total = 0.0
    moment = (0.0, 0.0, 0.0)
    for (share, cell) in zip(open_shares, interior_cells(simulation.grid))
        value = share * simulation.fraction[cell]
        total += value
        moment = add3(moment, scale3(cell_center(simulation.grid, cell), value))
    end
    return scale3(moment, 1 / total)
end

# 안쪽 칸마다 정지한 몸 바깥의 부피 비율.
function open_cell_shares(simulation::FreeSurfaceSimulation)
    grid, shape = simulation.grid, simulation.shape
    if shape === nothing
        return ones(prod(grid.dims))
    end
    return [1 - refined_cell_share(shape, cell_center(grid, cell), grid.h) for cell in vec(interior_cells(grid))]
end

# 점이 정지한 몸이나 떠 있는 몸 안인지.
function is_inside_body(simulation::FreeSurfaceSimulation, position)
    if simulation.shape !== nothing && signed_distance(simulation.shape, position) < 0
        return true
    end
    return simulation.floating !== nothing && signed_distance(current_shape(simulation.floating), position) < 0
end

"""
    liquid_front(simulation, axis) -> Float64

`axis` 방향으로 액체가 닿은 가장 먼 좌표 (m). 첫 층 (중력 쪽 벽에 붙은 칸 층)에서 f가 1/2을 지나는 곳을
선형 보간해 찾고, 가로 방향 줄마다 잰 값의 평균을 낸다. 액체가 없는 줄은 영역 아래 끝으로 센다.
"""
function liquid_front(simulation::FreeSurfaceSimulation, axis::Integer)
    grid = simulation.grid
    vertical = argmax(abs.(simulation.gravity))
    if vertical == axis
        throw(ArgumentError("the liquid front axis must differ from the gravity axis"))
    end
    across = 6 - vertical - axis
    floor_index = simulation.gravity[vertical] <= 0 ? 2 : grid.dims[vertical] + 1
    total = 0.0
    for across_index in 2:grid.dims[across] + 1
        line = replace_index(replace_index(CartesianIndex(2, 2, 2), vertical, floor_index), across, across_index)
        total += front_on_line(simulation.fraction, grid, line, axis)
    end
    return total / grid.dims[across]
end

function front_on_line(fraction, grid::StaggeredGrid, line::CartesianIndex{3}, axis::Integer)
    for index in grid.dims[axis] + 1:-1:2
        value = fraction[replace_index(line, axis, index)]
        if value < 0.5
            continue
        end
        center = grid.origin[axis] + (index - 1.5) * grid.h
        if index == grid.dims[axis] + 1
            return domain_upper(grid)[axis]
        end
        next_value = fraction[replace_index(line, axis, index + 1)]
        return center + grid.h * (value - 0.5) / (value - next_value)
    end
    return grid.origin[axis]
end

"""
    liquid_energy(simulation) -> (kinetic, potential)

액체의 운동 에너지 Σ ½ ρ_l f |u|² h³와 위치 에너지 −Σ ρ_l f g·x h³ (J). u는 칸 양쪽 면 속도의 평균이다.
"""
function liquid_energy(simulation::FreeSurfaceSimulation)
    grid = simulation.grid
    kinetic = 0.0
    potential = 0.0
    for cell in interior_cells(grid)
        value = simulation.fraction[cell]
        if simulation.floating !== nothing
            value *= simulation.floating.open_volume[cell]
        end
        if value <= 0
            continue
        end
        center = cell_center(grid, cell)
        for d in 1:3
            speed = 0.5 * (simulation.u[cell, d] + simulation.u[cell + unit_offset(d), d])
            kinetic += 0.5 * value * speed^2
            potential -= value * simulation.gravity[d] * center[d]
        end
    end
    mass_scale = simulation.fluids.liquid_density * grid.h^3
    return (kinetic * mass_scale, potential * mass_scale)
end

"""
    body_pressure_force(simulation) -> NTuple{3, Float64}

몸이 받는 압력 힘 F = −∮ p n dA (N). 몸의 부드러운 체적 비율 1 − μ₀를 써서 면 합으로 바꾼다:

    F_d = −Σ_면 (1 − μ₀) (p(I) − p(I − e_d)) h²

몸 속 (μ₀ = 0)의 압력은 합에서 서로 지워지므로 표면 층의 압력만 남는다. 점성 힘은 넣지 않는다.
바닥에 놓인 몸은 바닥면 압력을 받지 않는 것으로 센다 (물이 스며들지 않은 경우).
떠 있는 몸이 받는 힘은 넣지 않는다 (`FloatingBody`의 `force`).
"""
function body_pressure_force(simulation::FreeSurfaceSimulation)
    grid = simulation.grid
    pressure = simulation.pressure
    open_share = simulation.floating === nothing ? simulation.body.fluid_fraction : simulation.floating.fixed_share
    return ntuple(3) do d
        total = 0.0
        for cell in free_faces(grid, d)
            solid = 1 - open_share[cell, d]
            if solid > 0
                total -= solid * (pressure[cell] - pressure[cell - unit_offset(d)])
            end
        end
        total * grid.h^2
    end
end

"""
    FreeSurfaceRecorder(; front_axis=0, gauges=[], probes=[], with_body=false, with_flow=false, with_floating=false, with_center=false)

시간 기록기. `gauges`는 (이름, 점) 수위계, `probes`는 (이름, 점) 압력계 목록이다.
기록하는 열: 시각, 액체 부피, 운동·위치 에너지, 액체 앞끝 (`front_axis` ≠ 0일 때), 수위, 압력, 몸 힘 (`with_body`),
경계로 들어온 액체와 나간 액체의 부피 (`with_flow`, m³), 떠 있는 몸의 무게 중심 (m), 돈 각도 (도, `rotation_vector_deg`),
속도 (m/s)와 물이 미는 힘 (N) (`with_floating`), 액체의 부피 중심 (m) (`with_center`).
"""
struct FreeSurfaceRecorder
    front_axis::Int
    gauges::Vector{Tuple{String, NTuple{3, Float64}}}
    probes::Vector{Tuple{String, NTuple{3, Float64}}}
    names::Vector{String}
    rows::Vector{Vector{Float64}}
    open_shares::Vector{Float64}
end

function FreeSurfaceRecorder(; front_axis::Integer=0, gauges=Tuple{String, NTuple{3, Float64}}[],
                             probes=Tuple{String, NTuple{3, Float64}}[], with_body::Bool=false, with_flow::Bool=false,
                             with_floating::Bool=false, with_center::Bool=false)
    names = ["time_s", "liquid_volume_m3", "kinetic_energy_J", "potential_energy_J"]
    if front_axis != 0
        push!(names, "front_m")
    end
    for (name, _) in gauges
        push!(names, "$(name)_height_m")
    end
    for (name, _) in probes
        push!(names, "$(name)_pressure_Pa")
    end
    if with_body
        append!(names, ["body_force_x_N", "body_force_y_N", "body_force_z_N"])
    end
    if with_flow
        append!(names, ["entered_volume_m3", "left_volume_m3"])
    end
    if with_floating
        for (kind, unit) in (("position", "m"), ("rotation", "deg"), ("velocity", "m_s"), ("force", "N"))
            for axis in ("x", "y", "z")
                push!(names, "floating_$(kind)_$(axis)_$(unit)")
            end
        end
    end
    if with_center
        append!(names, ["liquid_center_x_m", "liquid_center_y_m", "liquid_center_z_m"])
    end
    return FreeSurfaceRecorder(Int(front_axis), collect(gauges), collect(probes), names, Vector{Float64}[], Float64[])
end

"""
    record!(recorder, simulation)

지금 상태를 한 줄 적는다.
"""
function record!(recorder::FreeSurfaceRecorder, simulation::FreeSurfaceSimulation)
    kinetic, potential = liquid_energy(simulation)
    row = [simulation.time, outer_liquid_volume(simulation), kinetic, potential]
    if recorder.front_axis != 0
        push!(row, liquid_front(simulation, recorder.front_axis))
    end
    vertical = argmax(abs.(simulation.gravity))
    for (_, point) in recorder.gauges
        push!(row, liquid_height(simulation, point, vertical))
    end
    for (_, point) in recorder.probes
        push!(row, pressure_at(simulation, point))
    end
    if "body_force_x_N" in recorder.names
        append!(row, body_pressure_force(simulation))
    end
    if "entered_volume_m3" in recorder.names
        push!(row, simulation.entered_volume, simulation.left_volume)
    end
    if "floating_position_x_m" in recorder.names
        floating = simulation.floating
        append!(row, floating.position, rotation_vector_deg(floating), floating.velocity, floating.force)
    end
    if "liquid_center_x_m" in recorder.names
        # 정지한 몸은 움직이지 않으므로 처음 한 번만 잰다.
        if isempty(recorder.open_shares)
            append!(recorder.open_shares, open_cell_shares(simulation))
        end
        append!(row, liquid_center(simulation, recorder.open_shares))
    end
    push!(recorder.rows, row)
    return recorder
end

"""
    recorded_column(recorder, name) -> Vector{Float64}

기록에서 열 하나를 꺼낸다.
"""
function recorded_column(recorder::FreeSurfaceRecorder, name::AbstractString)
    index = findfirst(==(name), recorder.names)
    if index === nothing
        throw(ArgumentError("unknown recorded column $(repr(name)); available: $(join(recorder.names, ", "))"))
    end
    return [row[index] for row in recorder.rows]
end

"""
    run_free_surface!(simulation; end_time, recorder=nothing, output_times=[], on_output=nothing) -> simulation

`end_time` (s)까지 전진한다. 단계마다 `recorder`에 적는다. `output_times`의 시각에 정확히 멈춰
`on_output(simulation)`을 부른다 (장면 저장). 멈추는 단계만 시간 간격을 줄인다.
"""
function run_free_surface!(simulation::FreeSurfaceSimulation; end_time::Real, recorder=nothing,
                           output_times=Float64[], on_output=nothing)
    pending = sort!([Float64(t) for t in output_times if t > simulation.time])
    small = 1e-12 * max(1.0, Float64(end_time))
    if recorder !== nothing && isempty(recorder.rows)
        record!(recorder, simulation)
    end
    while simulation.time < end_time - small
        target = isempty(pending) ? Float64(end_time) : min(pending[1], Float64(end_time))
        regular = stable_time_step(simulation)
        remaining = target - simulation.time
        # 남은 시간이 두 간격보다 짧으면 반으로 나눠 아주 작은 간격이 생기지 않게 한다.
        dt = remaining <= regular ? remaining : min(regular, max(remaining / 2, regular / 2))
        step!(simulation; dt=dt)
        # 멈추려고 줄인 간격이 다음 간격을 묶지 않게 한다.
        simulation.last_dt = max(dt, regular)
        if recorder !== nothing
            record!(recorder, simulation)
        end
        if !isempty(pending) && simulation.time >= pending[1] - small
            popfirst!(pending)
            if on_output !== nothing
                on_output(simulation)
            end
        end
    end
    return simulation
end
