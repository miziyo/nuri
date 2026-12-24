# 케이스 파일의 여러 구역 열전달: `flow3d` 케이스에 [[zone]] 표가 있으면 이 경로로 푼다.

const AUTO_ZONE_CFL = 0.7
const CELLS_ACROSS_THINNEST_BOX = 4
const ZONE_HISTORY_POINTS = 200
const ZONE_TABLES = ["case", "zone", "condition", "contact", "temperature", "domain", "grid", "time", "report", "output"]
const ZONE_KEYS = ["name", "boxes", "density", "molar_mass", "pressure", "viscosity", "conductivity", "specific_heat", "temperature", "velocity"]
const ZONE_CONDITION_KEYS = ["name", "zone", "side", "type", "speed", "temperature", "heat_flux"]

"""
    run_flow3d_zones(params; base_directory=".", log=DecisionLog(), monitor=nothing) -> FlowCaseResult

물, 공기, 고체처럼 물성이 다른 구역이 맞닿은 상자의 흐름과 열전달을 `end_time`까지 푼다 (층류). 표:

- `[[zone]]`: 구역. `name`, `boxes` (`{lower, upper}` (m)의 목록. 겹치면 뒤에 적은 구역을 쓴다), `conductivity` (W/(m K)), `specific_heat` (J/(kg K)).
  밀도는 `density` (kg/m³, 일정) 또는 `molar_mass` (kg/mol, 이상 기체. `pressure`는 절대 압력 Pa, 기본 101325). `viscosity` (점성 계수 μ, Pa s)를 적으면 유체, 적지 않으면 고체다.
  `temperature` (처음 온도 K), `velocity` (유체의 처음 속도 m/s)도 줄 수 있다.
- `[[condition]]`: 상자 면에서 구역이 닿은 부분의 조건. `zone`, `side` ("x_min", …), `type`:
  - `"inflow"`: `speed` (m/s, 안쪽으로), `temperature` (K). `"outflow"`: `temperature` (K, 거꾸로 들어오는 유체의 온도. 기본은 처음 온도)
  - `"temperature"`: `temperature` (K), `"heat_flux"`: `heat_flux` (W/m², 들어가면 양수), `"slip"`: 미끄럼 벽
  조건이 없는 면은 단열인 점착 벽이다.
- `[[contact]]` (선택): 두 구역 사이의 얇은 층. `zones` (이름 두 개), `resistance` (m² K/W) 또는 `thickness` (m)와 `conductivity` (W/(m K)).
- `[temperature]`: `initial` (K), `gravity` (m/s², 기본 [0, 0, −9.81]).
- `[domain]`: `lower`, `upper` (m). `[grid]`: `cell_size` (m 또는 "auto"). 구역의 경계는 칸 면에 놓인다.
- `[time]`: `end_time` (s), `cfl`.
- `[report]`: `[[report.probes]]` (`name`, `point`): 점이 든 칸의 온도와 속도.
- `[output]`: `vtk`, `vtk_interval` (s), `history` (구역 평균 온도의 CSV).

보고값: 구역마다의 평균, 최소, 최대 온도 (K), 유체 구역의 최대 속도 (m/s), 맞닿은 구역 사이를 흐르는 열 (W), 점의 값.
"""
function run_flow3d_zones(params::AbstractDict; base_directory::AbstractString=".",
                            log::NuriCore.DecisionLog=NuriCore.DecisionLog(), monitor=nothing)
    check_known_keys(params, ZONE_TABLES, "flow with [[zone]]")
    for name in ("domain", "time")
        if !haskey(params, name)
            throw(ArgumentError("flow with [[zone]] needs a [$(name)] table"))
        end
    end
    lower, upper = Float64.(params["domain"]["lower"]), Float64.(params["domain"]["upper"])
    if any(upper .<= lower)
        throw(ArgumentError("domain upper must be larger than lower, got $(lower) .. $(upper)"))
    end
    entries = params["zone"]
    names = [String(entry["name"]) for entry in entries]
    if !allunique(names)
        throw(ArgumentError("zone names must differ, got $(join(names, ", "))"))
    end
    materials = [zone_material_from_table(entry) for entry in entries]
    boxes = [(number, Float64.(box["lower"]), Float64.(box["upper"])) for (number, entry) in enumerate(entries) for box in entry["boxes"]]

    settings = get(params, "temperature", Dict{String, Any}())
    check_known_keys(settings, ["initial", "gravity"], "[temperature]")
    gravity = NuriCore.decide_setting!(log, settings, "gravity"; name="temperature.gravity") do
        ([0.0, 0.0, -STANDARD_GRAVITY], "z축이 위쪽인 지구 중력")
    end
    initial = zone_initial_temperatures(entries, names, settings)
    target = NuriCore.decide_setting!(log, get(params, "grid", Dict{String, Any}()), "cell_size"; name="grid.cell_size") do
        automatic_zone_cell_size(boxes, lower, upper)
    end
    grid = fit_gas_grid(lower, upper, Float64(target), log)
    warn_moved_boxes!(log, grid, names, boxes)

    zone_at(x) = zone_of_point(boxes, x)
    sides = [zone_side_from_table(entry, names, initial) for entry in get(params, "condition", Any[])]
    time_table = params["time"]
    cfl = Float64(NuriCore.decide_setting!(() -> (AUTO_ZONE_CFL, "명시적 두 단계 전진의 안정 한계 1보다 작게"), log, time_table, "cfl"; name="time.cfl"))
    if cfl <= 0 || cfl > 1
        throw(ArgumentError("time.cfl must be between 0 and 1 for flow with [[zone]], got $(cfl)"))
    end
    if !haskey(time_table, "end_time")
        throw(ArgumentError("flow with [[zone]] needs time.end_time (s)"))
    end
    end_time = Float64(time_table["end_time"])
    velocities = [Tuple(Float64.(get(entry, "velocity", [0.0, 0.0, 0.0]))) for entry in entries]
    flow = ZoneFlow(grid, zone_at, materials; sides=sides, contacts=contacts_from_tables(get(params, "contact", Any[]), names), gravity=gravity,
                      initial_temperature=x -> initial[zone_at(x)], initial_velocity=number -> velocities[number], cfl=cfl)

    output = get(params, "output", Dict{String, Any}())
    output_times, on_output = snapshot_plan(output, base_directory, end_time, monitor)
    history = run_zones!(flow, end_time, output_times, on_output)
    if haskey(output, "vtk")
        write_flow_vtk(joinpath(base_directory, output["vtk"]), flow)
    end
    if haskey(output, "history")
        write_zone_history(joinpath(base_directory, output["history"]), names, history)
    end
    status = (steady=false, time=flow.time, steps=flow.steps, residual=NaN)
    return FlowCaseResult(flow, log, status, zone_report(flow, get(params, "report", Dict{String, Any}())), history)
end

function zone_material_from_table(entry::AbstractDict)
    label = "zone $(repr(get(entry, "name", "")))"
    check_known_keys(entry, ZONE_KEYS, label)
    for key in ("boxes", "conductivity", "specific_heat")
        if !haskey(entry, key)
            throw(ArgumentError("$(label) needs $(key)"))
        end
    end
    return ZoneMaterial(entry["name"]; density=get(entry, "density", 0.0), gas_mass=get(entry, "molar_mass", 0.0), pressure=get(entry, "pressure", 101325.0),
                          conductivity=entry["conductivity"], specific_heat=entry["specific_heat"], viscosity=get(entry, "viscosity", 0.0))
end

function zone_initial_temperatures(entries, names, settings)
    return map(entries, names) do entry, name
        value = get(entry, "temperature", get(settings, "initial", nothing))
        if value === nothing
            throw(ArgumentError("zone $(repr(name)) needs an initial temperature: its own temperature or [temperature] initial (K)"))
        elseif value <= 0
            throw(ArgumentError("zone $(repr(name)): the initial temperature must be positive (K), got $(value)"))
        end
        return Float64(value)
    end
end

function automatic_zone_cell_size(boxes, lower, upper)
    longest = maximum(upper .- lower)
    thinnest = minimum(minimum(min.(box_upper, upper) .- max.(box_lower, lower)) for (_, box_lower, box_upper) in boxes)
    if thinnest <= 0
        throw(ArgumentError("a zone box lies outside the domain or has no volume"))
    end
    return (min(longest / AUTO_CELLS_ACROSS_DOMAIN, thinnest / CELLS_ACROSS_THINNEST_BOX),
            "가장 긴 영역 변에 칸 $(AUTO_CELLS_ACROSS_DOMAIN)개, 가장 얇은 구역 상자 $(round(thinnest; sigdigits=3)) m에 칸 $(CELLS_ACROSS_THINNEST_BOX)개 가운데 가는 쪽")
end

# 점이 든 구역의 번호. 겹치면 뒤에 적은 상자를 쓴다. 없으면 0이다.
function zone_of_point(boxes, x)
    position = findlast(box -> all(box[2] .<= x .<= box[3]), boxes)
    return position === nothing ? 0 : boxes[position][1]
end

# 칸 면에 놓이지 않은 구역 경계는 가장 가까운 칸 면으로 옮겨진다. 얼마나 옮겨지는지 알린다.
function warn_moved_boxes!(log, grid::StaggeredGrid, names, boxes)
    top = domain_upper(grid)
    for (number, name) in enumerate(names)
        moved = 0.0
        for (owner, box_lower, box_upper) in boxes, corner in (box_lower, box_upper), a in 1:3
            if owner == number && grid.origin[a] < corner[a] < top[a]
                places = (corner[a] - grid.origin[a]) / grid.h
                moved = max(moved, abs(places - round(places)) * grid.h)
            end
        end
        if moved > 1e-6 * grid.h
            push!(log, NuriCore.SettingDecision("zone.$(name)", moved, :auto, "주의: 구역의 경계가 칸 면에 놓이지 않아 $(round(moved; sigdigits=3)) m까지 옮겨진다. cell_size를 상자의 크기를 나누는 값으로 고른다"))
        end
    end
    return log
end

function zone_number(names, name, label)
    number = findfirst(==(name), names)
    if number === nothing
        throw(ArgumentError("$(label): unknown zone $(repr(name)); available: $(join(names, ", "))"))
    end
    return number
end

function zone_side_from_table(entry::AbstractDict, names, initial)
    label = "condition $(repr(get(entry, "name", get(entry, "side", ""))))"
    check_known_keys(entry, ZONE_CONDITION_KEYS, label)
    for key in ("zone", "side", "type")
        if !haskey(entry, key)
            throw(ArgumentError("$(label) needs $(key)"))
        end
    end
    number = zone_number(names, entry["zone"], label)
    axis, side = side_from_name(entry["side"], label)
    kind = entry["type"]
    needed = get(Dict("inflow" => ["speed", "temperature"], "temperature" => ["temperature"], "heat_flux" => ["heat_flux"], "outflow" => String[], "slip" => String[]), kind, nothing)
    if needed === nothing
        throw(ArgumentError("$(label): unknown type $(repr(kind)); available: inflow, outflow, temperature, heat_flux, slip"))
    end
    for key in needed
        if !haskey(entry, key)
            throw(ArgumentError("$(label) of type $(kind) needs $(key)"))
        end
    end
    value = kind == "inflow" ? entry["speed"] : kind == "temperature" ? entry["temperature"] : get(entry, "heat_flux", 0.0)
    return ZoneSide(axis, side, Symbol(kind); zone=number, value=value, temperature=get(entry, "temperature", initial[number]))
end

function contacts_from_tables(entries, names)
    contacts = Dict{Tuple{Int, Int}, Float64}()
    for entry in entries
        check_known_keys(entry, ["zones", "resistance", "thickness", "conductivity"], "[[contact]]")
        pair = get(entry, "zones", String[])
        if length(pair) != 2 || pair[1] == pair[2]
            throw(ArgumentError("[[contact]] needs zones with two different names, got $(pair)"))
        end
        is_layer = haskey(entry, "thickness") && haskey(entry, "conductivity")
        if haskey(entry, "resistance") == is_layer
            throw(ArgumentError("contact between $(join(pair, " and ")) needs either resistance (m^2 K/W) or thickness (m) and conductivity (W/(m K))"))
        end
        resistance = is_layer ? entry["thickness"] / entry["conductivity"] : entry["resistance"]
        if isnan(resistance) || resistance < 0
            throw(ArgumentError("contact between $(join(pair, " and ")): the resistance must not be negative, got $(resistance)"))
        end
        contacts[minmax(zone_number(names, pair[1], "[[contact]]"), zone_number(names, pair[2], "[[contact]]"))] = resistance
    end
    return contacts
end

"""
    run_zones!(flow, end_time, output_times=Float64[], on_output=nothing) -> (times, temperatures)

`end_time` (s)까지 푼다. `times` (s)마다 구역의 평균 온도 (K)를 `temperatures` (구역 × 시각)에 모은다.
"""
function run_zones!(flow::ZoneFlow, end_time::Float64, output_times=Float64[], on_output=nothing)
    means() = [zone_mean_temperature(flow, number) for number in eachindex(flow.materials)]
    times, temperatures = [flow.time], [means()]
    for stop in vcat(filter(<(end_time), output_times), end_time)
        while flow.time < stop * (1 - 1e-12)
            step!(flow; dt=min(stable_time_step(flow), stop - flow.time))
            if !all(isfinite, (flow.last_dt, flow.temperature[first(interior_cells(flow.grid))]))
                throw(ErrorException("the flow with zones diverged at t = $(flow.time) s; use a smaller time.cfl"))
            end
            if flow.time >= times[end] + end_time / ZONE_HISTORY_POINTS || flow.time >= end_time * (1 - 1e-12)
                push!(times, flow.time)
                push!(temperatures, means())
            end
        end
        if on_output !== nothing && any(time -> isapprox(time, stop), output_times)
            on_output(flow)
        end
    end
    return (times=times, temperatures=reduce(hcat, temperatures))
end

function write_zone_history(path::AbstractString, names, history)
    open(path, "w") do io
        println(io, join(["time_s"; names .* "_mean_K"], ","))
        for (n, time) in enumerate(history.times)
            println(io, join([time; history.temperatures[:, n]], ","))
        end
    end
    return path
end

# 칸 중심의 속도: 마주 보는 두 면의 평균.
cell_velocity(flow::ZoneFlow, cell) = ntuple(d -> 0.5 * (flow.u[cell, d] + flow.u[cell + unit_offset(d), d]), 3)

"""
    zone_report(flow, table) -> Vector{Pair{String, Float64}}

구역마다의 온도, 유체의 최대 속도, 구역 사이의 열, `[[report.probes]]`의 값.
"""
function zone_report(flow::ZoneFlow, table::AbstractDict)
    report = Pair{String, Float64}[]
    for (number, material) in enumerate(flow.materials)
        cells = [cell for cell in interior_cells(flow.grid) if flow.zone[cell] == number]
        lowest, highest = extrema(cell -> flow.temperature[cell], cells)
        push!(report, "$(material.name)_mean_K" => zone_mean_temperature(flow, number), "$(material.name)_min_K" => lowest, "$(material.name)_max_K" => highest)
        if is_fluid(material)
            push!(report, "$(material.name)_max_speed_m_s" => maximum(cell -> norm3(cell_velocity(flow, cell)), cells))
        end
    end
    for first in eachindex(flow.materials), second in (first + 1):length(flow.materials)
        if zones_touch(flow, first, second)
            push!(report, "$(flow.materials[first].name)_to_$(flow.materials[second].name)_W" => zone_heat_flow(flow, first, second))
        end
    end
    for probe in get(table, "probes", Any[])
        cell = cell_of_point(flow.grid, Float64.(probe["point"]))
        push!(report, "$(probe["name"])_temperature_K" => flow.temperature[cell])
        if is_fluid(flow.materials[flow.zone[cell]])
            push!(report, "$(probe["name"])_speed_m_s" => norm3(cell_velocity(flow, cell)))
        end
    end
    return report
end

function zones_touch(flow::ZoneFlow, first::Integer, second::Integer)
    return any(interior_cells(flow.grid)) do cell
        any(d -> minmax(flow.zone[cell], flow.zone[cell - unit_offset(d)]) == (first, second), 1:3)
    end
end

function cell_of_point(grid::StaggeredGrid, point)
    index = ntuple(a -> floor(Int, (point[a] - grid.origin[a]) / grid.h) + 2, 3)
    if !all(a -> 2 <= index[a] <= grid.dims[a] + 1, 1:3)
        throw(ArgumentError("the probe point $(point) lies outside the domain"))
    end
    return CartesianIndex(index)
end

"""
    write_flow_vtk(path, flow::ZoneFlow) -> path

칸 중심 값을 VTK STRUCTURED_POINTS (ASCII)로 쓴다: 속도 (m/s), 온도 (K), 압력 (Pa, 정수압을 뺀 값), 구역 번호.
"""
function write_flow_vtk(path::AbstractString, flow::ZoneFlow)
    grid = flow.grid
    cells = interior_cells(grid)
    open(path, "w") do io
        println(io, "# vtk DataFile Version 3.0")
        println(io, "NuriFlow3D result t=$(flow.time)")
        println(io, "ASCII\nDATASET STRUCTURED_POINTS")
        println(io, "DIMENSIONS ", join(grid.dims, " "))
        println(io, "ORIGIN ", join(cell_center(grid, first(cells)), " "))
        println(io, "SPACING $(grid.h) $(grid.h) $(grid.h)")
        println(io, "POINT_DATA $(length(cells))\nVECTORS velocity double")
        for cell in cells
            println(io, join(cell_velocity(flow, cell), " "))
        end
        for (name, values) in ("temperature" => flow.temperature, "pressure" => flow.pressure, "zone" => flow.zone)
            println(io, "SCALARS $(name) double 1\nLOOKUP_TABLE default")
            for cell in cells
                println(io, values[cell])
            end
        end
    end
    return path
end
