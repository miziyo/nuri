# 케이스 파일의 압축성 유동: `flow3d` 케이스에 [gas] 표가 있으면 이 경로로 푼다.

const AIR_GAS_CONSTANT = 287.05
const AIR_HEAT_CAPACITY_RATIO = 1.4
const AUTO_GAS_CFL = 0.6
const AUTO_GAS_CROSSINGS = 5
const GAS_CELLS_ACROSS_DOMAIN = 80
const GAS_TABLES = ["case", "gas", "initial", "domain", "geometry", "boundary", "grid", "time", "report", "output"]

"""
    run_flow3d_compressible(params; base_directory=".", log=DecisionLog(), monitor=nothing) -> FlowCaseResult

점성이 없는 이상 기체의 압축성 유동 (충격파)을 `end_time`까지 푼다. 표:

- `[gas]`: `gas_constant` (R, J/(kg K)), `heat_capacity_ratio` (γ). 기본 "auto" = 공기 (287.05, 1.4).
- `[initial]`: 처음 상태. `pressure` (Pa), `temperature` (K), `velocity` (m/s, 기본 0).
  `[[initial.regions]]` (`lower`, `upper` (m), `pressure`, `temperature`, `velocity`)로 상자 안의 상태를 따로 줄 수 있다. 겹치면 뒤에 적은 것을 쓴다.
- `[domain]`, `[geometry]` (정지한 몸): `run_flow3d`와 같다. 두께가 칸 하나인 축은 풀지 않으므로, 2D 흐름은 z 두께를 `cell_size`와 같게 둔다.
- `[boundary]`: `x_min`, `x_max`, … 마다
  - `"slip"` (기본): 미끄럼 벽 또는 대칭면.
  - `{type = "inflow", velocity, temperature, pressure}`: 들어오는 기체. `pressure`를 빼면 안쪽의 압력을 쓴다.
  - `"outflow"` 또는 `{type = "outflow", pressure = p}`: 나가는 면. 아음속으로 나가면 `pressure`를 준다.
- `[grid]`: `cell_size` (m). 기본 "auto" = 가장 긴 변에 칸 80개, 몸이 있으면 몸의 가장 얇은 변에 칸 16개 이상 (영역보다 두꺼운 몸은 영역 안의 크기).
- `[time]`: `end_time` (s), `cfl` (1 이하).
- `[report]`: `[[report.probes]]` (`name`, `point`).
- `[output]`: `vtk` (마지막 장), `vtk_interval` (s: 장면을 `이름_0001.vtk` …로 저장).

보고값: 기체의 질량과 전체 에너지, 가장 큰 Mach 수, 가장 큰 압력, 몸이 압력으로 받는 힘, 점마다의 압력, 온도, 밀도, 속도, Mach 수.
"""
function run_flow3d_compressible(params::AbstractDict; base_directory::AbstractString=".",
                                 log::NuriCore.DecisionLog=NuriCore.DecisionLog(), monitor=nothing)
    unknown = setdiff(keys(params), GAS_TABLES)
    if !isempty(unknown)
        throw(ArgumentError("compressible flow does not support the table(s) $(join(sort(collect(unknown)), ", ")); it solves an inviscid ideal gas"))
    end
    for name in ("domain", "initial")
        if !haskey(params, name)
            throw(ArgumentError("compressible flow needs a [$(name)] table"))
        end
    end
    gas = gas_from_table(params["gas"], log)
    lower = Float64.(params["domain"]["lower"])
    upper = Float64.(params["domain"]["upper"])
    extent = upper .- lower
    if any(extent .<= 0)
        throw(ArgumentError("domain upper must be larger than lower, got $(lower) .. $(upper)"))
    end
    shape = haskey(params, "geometry") ? shape_from_table(params["geometry"]; base_directory=base_directory, log=log) : nothing
    h_target = NuriCore.decide_setting!(log, get(params, "grid", Dict{String, Any}()), "cell_size"; name="grid.cell_size") do
        automatic_gas_cell_size(shape, lower, upper)
    end
    grid = fit_gas_grid(lower, upper, Float64(h_target), log)

    lower_conditions, upper_conditions = gas_boundaries(get(params, "boundary", Dict{String, Any}()))
    initial = initial_gas_state(params["initial"])
    time_table = get(params, "time", Dict{String, Any}())
    cfl = NuriCore.decide_setting!(log, time_table, "cfl"; name="time.cfl") do
        (AUTO_GAS_CFL, "축마다의 파 속도를 더한 안정 한계 1보다 작게")
    end
    if cfl <= 0 || cfl > 1
        throw(ArgumentError("time.cfl must be between 0 and 1 for compressible flow, got $(cfl)"))
    end
    simulation = CompressibleSimulation(grid, gas, lower_conditions, upper_conditions, initial; shape=shape, cfl=Float64(cfl))
    end_time = Float64(NuriCore.decide_setting!(log, time_table, "end_time"; name="time.end_time") do
        crossing = maximum(extent) / (Float64(cfl) * grid.h / stable_gas_time_step(simulation))
        (AUTO_GAS_CROSSINGS * crossing, "처음 상태의 가장 빠른 파가 영역을 건너는 시간 $(round(crossing; sigdigits=3)) s의 $(AUTO_GAS_CROSSINGS)배")
    end)
    output = get(params, "output", Dict{String, Any}())
    output_times, on_output = snapshot_plan(output, base_directory, end_time, monitor)
    run_gas!(simulation, end_time, output_times, on_output)
    if haskey(output, "vtk")
        write_flow_vtk(joinpath(base_directory, output["vtk"]), simulation)
    end
    status = (steady=false, time=simulation.time, steps=simulation.steps, residual=NaN)
    return FlowCaseResult(simulation, log, status, gas_report(simulation, get(params, "report", Dict{String, Any}())), nothing)
end

function run_gas!(simulation::CompressibleSimulation, end_time::Float64, output_times, on_output)
    stops = vcat(filter(time -> time < end_time, output_times), end_time)
    for stop in stops
        while simulation.time < stop * (1 - 1e-12)
            step!(simulation; dt=min(stable_gas_time_step(simulation), stop - simulation.time))
        end
        if on_output !== nothing && any(time -> isapprox(time, stop), output_times)
            on_output(simulation)
        end
    end
    return simulation
end

function gas_from_table(table::AbstractDict, log)
    gas_constant = NuriCore.decide_setting!(() -> (AIR_GAS_CONSTANT, "공기"), log, table, "gas_constant"; name="gas.gas_constant")
    ratio = NuriCore.decide_setting!(() -> (AIR_HEAT_CAPACITY_RATIO, "공기"), log, table, "heat_capacity_ratio"; name="gas.heat_capacity_ratio")
    if gas_constant <= 0 || ratio <= 1
        throw(ArgumentError("gas.gas_constant must be positive and gas.heat_capacity_ratio larger than 1, got $(gas_constant) and $(ratio)"))
    end
    return IdealGas(Float64(gas_constant), Float64(ratio))
end

function automatic_gas_cell_size(shape, lower, upper)
    longest = maximum(upper .- lower)
    h = longest / GAS_CELLS_ACROSS_DOMAIN
    if shape === nothing
        return (h, "가장 긴 영역 변 $(round(longest; sigdigits=4)) m에 칸 $(GAS_CELLS_ACROSS_DOMAIN)개")
    end
    box = bounding_box(shape)
    # 두께가 한 칸인 축은 몸의 크기를 정하지 않으므로, 영역의 가장 얇은 축은 뺀다.
    thin_axis = argmin(upper .- lower)
    thinnest = minimum(min(upper[a], box.hi[a]) - max(lower[a], box.lo[a]) for a in 1:3 if a != thin_axis)
    if thinnest <= 0
        throw(ArgumentError("the body lies outside the domain"))
    end
    return (min(h, thinnest / AUTO_CELLS_ACROSS_BODY), "가장 긴 영역 변에 칸 $(GAS_CELLS_ACROSS_DOMAIN)개, 몸의 영역 안 가장 얇은 변 $(round(thinnest; sigdigits=4)) m에 칸 $(AUTO_CELLS_ACROSS_BODY)개 가운데 가는 쪽")
end

# 가장 긴 변을 정확히 나누고, 다른 변은 칸 수를 반올림한다. 옮긴 끝은 판단 기록에 남긴다.
function fit_gas_grid(lower, upper, h_target::Float64, log)
    if h_target <= 0
        throw(ArgumentError("grid.cell_size must be positive, got $(h_target)"))
    end
    extent = upper .- lower
    h = maximum(extent) / max(2, round(Int, maximum(extent) / h_target))
    dims = max.(1, round.(Int, extent ./ h))
    for a in 1:3
        moved = lower[a] + dims[a] * h
        if abs(moved - upper[a]) > 1e-6 * h
            push!(log, NuriCore.SettingDecision("grid.domain_$(AXIS_NAMES[a])_max", moved, :auto, "칸 $(dims[a])개에 맞추어 위쪽 끝을 $(upper[a]) → $(round(moved; sigdigits=6)) m로 옮김"))
        end
    end
    push!(log, NuriCore.SettingDecision("grid.dims", Tuple(dims), :auto, "h = $(round(h; sigdigits=4)) m, 칸 $(prod(dims))개"))
    return StaggeredGrid(Tuple(lower), h, Tuple(dims))
end

function gas_boundaries(table::AbstractDict)
    condition(axis, ending) = gas_boundary(get(table, AXIS_NAMES[axis] * ending, "slip"), AXIS_NAMES[axis] * ending)
    return (ntuple(axis -> condition(axis, "_min"), 3), ntuple(axis -> condition(axis, "_max"), 3))
end

function gas_boundary(entry, key::AbstractString)
    table = entry isa AbstractString ? Dict{String, Any}("type" => entry) : entry
    kind = get(table, "type", nothing)
    pressure = haskey(table, "pressure") ? Float64(table["pressure"]) : nothing
    if pressure !== nothing && pressure <= 0
        throw(ArgumentError("boundary.$(key).pressure must be positive, got $(pressure)"))
    end
    if kind == "slip"
        return SlipBC()
    elseif kind == "outflow"
        return GasOutflow(pressure)
    elseif kind == "inflow"
        if !haskey(table, "velocity") || !haskey(table, "temperature")
            throw(ArgumentError("boundary.$(key) needs velocity (m/s) and temperature (K)"))
        end
        return GasInflow(Tuple(Float64.(table["velocity"])), positive_temperature(table, "boundary.$(key)"), pressure)
    end
    throw(ArgumentError("unknown boundary type $(repr(kind)) on $(key) for compressible flow; available: slip, inflow, outflow"))
end

function positive_temperature(table::AbstractDict, name::AbstractString)
    temperature = Float64(table["temperature"])
    if temperature <= 0
        throw(ArgumentError("$(name).temperature must be positive (K), got $(temperature)"))
    end
    return temperature
end

function initial_gas_state(table::AbstractDict)
    background = gas_state_from_table(table, "initial")
    regions = [(Float64.(region["lower"]), Float64.(region["upper"]), gas_state_from_table(region, "initial.regions")) for region in get(table, "regions", Any[])]
    return function (x)
        position = findlast(region -> all(region[1] .<= x .<= region[2]), regions)
        return position === nothing ? background : regions[position][3]
    end
end

function gas_state_from_table(table::AbstractDict, name::AbstractString)
    for key in ("pressure", "temperature")
        if !haskey(table, key)
            throw(ArgumentError("$(name) needs $(key)"))
        end
    end
    pressure = Float64(table["pressure"])
    if pressure <= 0
        throw(ArgumentError("$(name).pressure must be positive (Pa), got $(pressure)"))
    end
    return (pressure, positive_temperature(table, name), Tuple(Float64.(get(table, "velocity", [0.0, 0.0, 0.0]))))
end

function gas_report(simulation::CompressibleSimulation, table::AbstractDict)
    totals = gas_totals(simulation)
    open_cells = [cell for cell in gas_cells(simulation.grid) if simulation.fraction[cell] > 0]
    report = Pair{String, Float64}[
        "gas_mass_kg" => totals.mass,
        "gas_energy_J" => totals.energy,
        "max_mach" => maximum(cell -> mach_number(simulation.gas, simulation.primitive[cell]), open_cells),
        "max_pressure_Pa" => maximum(cell -> simulation.primitive[cell][5], open_cells),
    ]
    if !isempty(simulation.wall_area)
        for (axis, force) in zip(AXIS_NAMES, gas_body_force(simulation))
            push!(report, "body_force_$(axis)_N" => force)
        end
    end
    for probe in get(table, "probes", Any[])
        state = gas_state_at(simulation, Float64.(probe["point"]))
        name = probe["name"]
        push!(report, "$(name)_pressure_Pa" => state.pressure, "$(name)_temperature_K" => state.temperature, "$(name)_density_kg_m3" => state.density,
              "$(name)_speed_m_s" => norm3(state.velocity), "$(name)_mach" => state.mach)
    end
    return report
end

"""
    write_flow_vtk(path, simulation::CompressibleSimulation) -> path

칸 중심 값을 VTK STRUCTURED_POINTS (ASCII)로 쓴다: 속도 (m/s), 압력 (Pa), 온도 (K), 밀도 (kg/m³), Mach 수, 기체 부피 비율. 몸 안의 값은 0이다.
"""
function write_flow_vtk(path::AbstractString, simulation::CompressibleSimulation)
    (; grid, gas, primitive, fraction) = simulation
    cells = gas_cells(grid)
    open_value(value, cell) = fraction[cell] > 0 ? value(primitive[cell]) : 0.0
    open(path, "w") do io
        println(io, "# vtk DataFile Version 3.0")
        println(io, "NuriFlow3D result t=$(simulation.time)")
        println(io, "ASCII\nDATASET STRUCTURED_POINTS")
        println(io, "DIMENSIONS ", join(grid.dims, " "))
        println(io, "ORIGIN ", join(gas_cell_center(grid, first(cells)), " "))
        println(io, "SPACING $(grid.h) $(grid.h) $(grid.h)")
        println(io, "POINT_DATA $(length(cells))\nVECTORS velocity double")
        for cell in cells
            println(io, join(primitive[cell][2:4], " "))
        end
        for (name, value) in ("pressure" => (state -> state[5]), "temperature" => (state -> gas_temperature(gas, state)),
                              "density" => (state -> state[1]), "mach" => (state -> mach_number(gas, state)))
            println(io, "SCALARS $(name) double 1\nLOOKUP_TABLE default")
            for cell in cells
                println(io, open_value(value, cell))
            end
        end
        println(io, "SCALARS fluid_fraction double 1\nLOOKUP_TABLE default")
        for cell in cells
            println(io, fraction[cell])
        end
    end
    return path
end
