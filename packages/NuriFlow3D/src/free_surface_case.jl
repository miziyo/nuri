# 케이스 파일의 자유 수면 유동: `flow3d` 케이스에 [free_surface] 표가 있으면 이 경로로 푼다.

const WATER_DENSITY = 1000.0
const WATER_KINEMATIC_VISCOSITY = 1.0e-6
const AIR_DENSITY = 1.2
const AIR_KINEMATIC_VISCOSITY = 1.5e-5
const WATER_SURFACE_TENSION = 0.072
const STANDARD_GRAVITY = 9.81
const AUTO_CELLS_IN_LIQUID_DEPTH = 16
const AUTO_CELLS_ACROSS_OBSTACLE = 8
const AUTO_FREE_SURFACE_CFL = 0.4
const AUTO_FALL_TIMES = 10
const SMALL_BOND_NUMBER = 100.0

"""
    run_flow3d_free_surface(params; base_directory=".", log=DecisionLog(), monitor=nothing) -> FlowCaseResult

닫힌 수조 안 물과 공기의 자유 수면 유동을 `end_time`까지 푼다. 표:

- `[free_surface]`: 처음 물의 자리. `level` (m, 이 높이까지 물) 또는 `[[free_surface.shapes]]`
  (`NuriGeometry.shape_from_table`과 같은 도형 목록, 안쪽이 물). `gravity` (m/s², 기본 "auto" = [0, 0, −9.81]),
  `gas_density` (kg/m³), `gas_viscosity` (동점성 계수 m²/s). 기본 "auto" = 공기.
- `[fluid]`: `density` (kg/m³), `viscosity` (동점성 계수 m²/s). 기본 "auto" = 물.
- `[domain]`, `[geometry]` (정지한 장애물), `[grid]` (`cell_size`): `run_flow3d`와 같다.
- `[boundary]`: `"wall"` (기본) 또는 `"slip"`만 쓴다. 유입·유출은 아직 없다.
- `[time]`: `end_time` (s), `cfl` (0.5 이하).
- `[report]`: `front_axis` ("x", "y", "z": 물 앞끝을 기록), `[[report.gauges]]`과 `[[report.probes]]`
  (`name`, `point`: 수위계와 압력계).
- `[output]`: `history` (CSV), `vtk` (마지막 장), `vtk_interval` (s: 장면을 `이름_0001.vtk` …로 저장).

보고값: 물 부피와 부피의 상대 변화, 마지막 에너지, 수위와 압력의 마지막 값·최댓값과 그 시각, 몸 힘의 최댓값.
"""
function run_flow3d_free_surface(params::AbstractDict; base_directory::AbstractString=".",
                                 log::NuriCore.DecisionLog=NuriCore.DecisionLog(), monitor=nothing)
    check_free_surface_tables(params)
    surface_table = params["free_surface"]
    fluids = free_surface_fluids(params, surface_table, log)
    gravity_value = NuriCore.decide_setting!(log, surface_table, "gravity"; name="free_surface.gravity") do
        ([0.0, 0.0, -STANDARD_GRAVITY], "z축이 위쪽인 지구 중력")
    end
    gravity = Tuple(Float64.(gravity_value))
    if length(gravity) != 3 || all(gravity .== 0)
        throw(ArgumentError("free_surface.gravity needs three components that are not all zero, got $(gravity_value)"))
    end
    lower = Float64.(params["domain"]["lower"])
    upper = Float64.(params["domain"]["upper"])
    extent = upper .- lower
    if any(extent .<= 0)
        throw(ArgumentError("domain upper must be larger than lower, got $(lower) .. $(upper)"))
    end
    shape = haskey(params, "geometry") ? shape_from_table(params["geometry"]; base_directory=base_directory) : nothing
    liquid, depth = initial_liquid(surface_table, gravity, lower, upper, base_directory)

    grid_table = get(params, "grid", Dict{String, Any}())
    h_target = NuriCore.decide_setting!(log, grid_table, "cell_size"; name="grid.cell_size") do
        automatic_free_surface_cell_size(shape, extent, depth)
    end
    grid, _ = fit_grid(lower, upper, Float64(h_target), log)
    boundaries = free_surface_boundaries(get(params, "boundary", Dict{String, Any}()), lower, upper)

    time_table = get(params, "time", Dict{String, Any}())
    cfl = NuriCore.decide_setting!(log, time_table, "cfl"; name="time.cfl") do
        (AUTO_FREE_SURFACE_CFL, "부피 비율 수송이 0과 1 사이를 지키는 한계 0.5보다 작게")
    end
    gravity_size = sqrt(gravity[1]^2 + gravity[2]^2 + gravity[3]^2)
    end_time = NuriCore.decide_setting!(log, time_table, "end_time"; name="time.end_time") do
        fall_time = sqrt(depth / gravity_size)
        (AUTO_FALL_TIMES * fall_time, "물 깊이의 낙하 시간 √(d/g) = $(round(fall_time; sigdigits=3)) s의 $(AUTO_FALL_TIMES)배")
    end
    record_surface_tension_decision!(log, fluids, gravity_size, min(depth, minimum(extent)))

    if shape !== nothing
        push!(log, NuriCore.SettingDecision("free_surface.obstacle_wall", "slip", :auto,
            "경계층이 칸 $(round(grid.h; sigdigits=3)) m보다 훨씬 얇다고 보고, 장애물 벽은 뚫는 속도만 막는다. 벽 마찰 힘은 계산하지 않는다"))
    end
    simulation = FreeSurfaceSimulation(grid, boundaries, liquid; fluids=fluids, gravity=gravity, shape=shape, cfl=Float64(cfl))
    if liquid_volume(simulation) <= 0
        throw(ArgumentError("the initial liquid region holds no liquid inside the domain"))
    end
    recorder = recorder_from_table(get(params, "report", Dict{String, Any}()), shape)
    output = get(params, "output", Dict{String, Any}())
    output_times, on_output = snapshot_plan(output, base_directory, Float64(end_time), monitor)
    run_free_surface!(simulation; end_time=Float64(end_time), recorder=recorder, output_times=output_times, on_output=on_output)
    if haskey(output, "vtk")
        write_flow_vtk(joinpath(base_directory, output["vtk"]), simulation)
    end
    if haskey(output, "history")
        write_free_surface_history(joinpath(base_directory, output["history"]), recorder)
    end
    status = (steady=false, time=simulation.time, steps=simulation.steps, residual=NaN)
    return FlowCaseResult(simulation, log, status, free_surface_report(recorder), recorder)
end

# 자유 수면에서 아직 쓸 수 없는 표는 조용히 무시하지 않고 오류를 낸다.
function check_free_surface_tables(params::AbstractDict)
    if !haskey(params, "domain")
        throw(ArgumentError("flow3d needs a [domain] table with lower and upper corners"))
    end
    if haskey(params, "motion")
        throw(ArgumentError("free surface flow does not support a moving body yet"))
    end
    grid_type = get(get(params, "grid", Dict{String, Any}()), "type", "uniform")
    if grid_type != "uniform"
        throw(ArgumentError("free surface flow supports only grid.type = \"uniform\", got $(repr(grid_type))"))
    end
    mode = get(get(params, "time", Dict{String, Any}()), "mode", "transient")
    if mode != "transient" && !NuriCore.is_auto_value(mode)
        throw(ArgumentError("free surface flow is always transient, got time.mode = $(repr(mode))"))
    end
    return nothing
end

function free_surface_fluids(params::AbstractDict, surface_table::AbstractDict, log)
    fluid_table = get(params, "fluid", Dict{String, Any}())
    liquid_density = NuriCore.decide_setting!(log, fluid_table, "density"; name="fluid.density") do
        (WATER_DENSITY, "액체를 정하지 않음: 물 (kg/m³)")
    end
    liquid_nu = NuriCore.decide_setting!(log, fluid_table, "viscosity"; name="fluid.viscosity") do
        (WATER_KINEMATIC_VISCOSITY, "액체를 정하지 않음: 20 °C 물의 동점성 계수 (m²/s)")
    end
    gas_density = NuriCore.decide_setting!(log, surface_table, "gas_density"; name="free_surface.gas_density") do
        (AIR_DENSITY, "기체를 정하지 않음: 20 °C 공기 (kg/m³)")
    end
    gas_nu = NuriCore.decide_setting!(log, surface_table, "gas_viscosity"; name="free_surface.gas_viscosity") do
        (AIR_KINEMATIC_VISCOSITY, "기체를 정하지 않음: 20 °C 공기의 동점성 계수 (m²/s)")
    end
    return FluidPair(Float64(liquid_density), Float64(gas_density),
                     Float64(liquid_density) * Float64(liquid_nu), Float64(gas_density) * Float64(gas_nu))
end

# 처음 물 영역과 물 깊이 (중력 방향 길이, m).
function initial_liquid(table::AbstractDict, gravity, lower, upper, base_directory)
    vertical = argmax(abs.(gravity))
    has_level = haskey(table, "level")
    has_shapes = haskey(table, "shapes")
    if has_level == has_shapes
        throw(ArgumentError("[free_surface] needs exactly one of `level` or [[free_surface.shapes]]"))
    end
    if has_level
        along_axis = count(!=(0), gravity) == 1 && gravity[vertical] < 0
        if !along_axis
            throw(ArgumentError("free_surface.level needs gravity along a negative axis direction; use [[free_surface.shapes]] instead"))
        end
        level = Float64(table["level"])
        if level <= lower[vertical] || level >= upper[vertical]
            throw(ArgumentError("free_surface.level $(level) must be inside the domain ($(lower[vertical]) .. $(upper[vertical]))"))
        end
        return (liquid_below_level(vertical, level), level - lower[vertical])
    end
    region = shape_from_table(Dict{String, Any}("shapes" => table["shapes"]); base_directory=base_directory)
    box = bounding_box(region)
    depth = min(box.hi[vertical], upper[vertical]) - max(box.lo[vertical], lower[vertical])
    if depth <= 0
        throw(ArgumentError("the initial liquid region is outside the domain"))
    end
    return (region, depth)
end

function automatic_free_surface_cell_size(shape, extent, depth::Float64)
    from_domain = minimum(extent) / AUTO_CELLS_ACROSS_DOMAIN
    from_depth = depth / AUTO_CELLS_IN_LIQUID_DEPTH
    h = min(from_domain, from_depth)
    reason = h == from_depth ?
        "물 깊이 $(round(depth; sigdigits=4)) m에 칸 $(AUTO_CELLS_IN_LIQUID_DEPTH)개 (출렁임 주기 오차 약 1%)" :
        "가장 짧은 영역 변 $(round(minimum(extent); sigdigits=4)) m에 칸 $(AUTO_CELLS_ACROSS_DOMAIN)개"
    if shape !== nothing
        thinnest = minimum(box_extent(bounding_box(shape)))
        from_body = thinnest / AUTO_CELLS_ACROSS_OBSTACLE
        if from_body < h
            h = from_body
            reason = "장애물의 가장 얇은 변 $(round(thinnest; sigdigits=4)) m에 칸 $(AUTO_CELLS_ACROSS_OBSTACLE)개"
        end
    end
    return (h, reason)
end

function free_surface_boundaries(table::AbstractDict, lower, upper)
    lower_conditions = BoundaryCondition[]
    upper_conditions = BoundaryCondition[]
    for axis in 1:3
        for side in (:lower, :upper)
            key = AXIS_NAMES[axis] * (side == :lower ? "_min" : "_max")
            condition, _ = boundary_from_table(get(table, key, "wall"), axis, side, lower, upper)
            push!(side == :lower ? lower_conditions : upper_conditions, condition)
        end
    end
    return DomainBoundaries(Tuple(lower_conditions), Tuple(upper_conditions))
end

"""
    record_surface_tension_decision!(log, fluids, gravity_size, length_scale)

표면 장력을 뺀 판단을 남긴다. 중력과 표면 장력의 비는 Bond 수 Bo = (ρ_l − ρ_g) g L²/σ다 (σ는 물 0.072 N/m).
Bo < 100이면 표면 장력이 흐름을 바꿀 수 있다고 알린다.
"""
function record_surface_tension_decision!(log, fluids::FluidPair, gravity_size::Float64, length_scale::Float64)
    bond = (fluids.liquid_density - fluids.gas_density) * gravity_size * length_scale^2 / WATER_SURFACE_TENSION
    size_text = "Bond 수 $(round(bond; sigdigits=3)) (길이 $(round(length_scale; sigdigits=3)) m, σ = $(WATER_SURFACE_TENSION) N/m)"
    reason = bond < SMALL_BOND_NUMBER ?
        "주의: $(size_text)가 작아 표면 장력이 중요하다. 이 해석은 표면 장력을 풀지 않으므로 결과를 믿기 어렵다" :
        "$(size_text): 중력이 표면 장력보다 훨씬 커서 표면 장력을 뺀다"
    push!(log, NuriCore.SettingDecision("free_surface.surface_tension", "none", :auto, reason))
    return bond
end

function named_points(entries)
    points = Tuple{String, NTuple{3, Float64}}[]
    for entry in entries
        push!(points, (String(entry["name"]), Tuple(Float64.(entry["point"]))))
    end
    return points
end

function recorder_from_table(table::AbstractDict, shape)
    front_axis = 0
    if haskey(table, "front_axis")
        position = findfirst(==(table["front_axis"]), AXIS_NAMES)
        if position === nothing
            throw(ArgumentError("report.front_axis must be \"x\", \"y\" or \"z\", got $(repr(table["front_axis"]))"))
        end
        front_axis = position
    end
    return FreeSurfaceRecorder(front_axis=front_axis, gauges=named_points(get(table, "gauges", Any[])),
                               probes=named_points(get(table, "probes", Any[])), with_body=shape !== nothing)
end

# 장면을 저장할 시각과 저장 함수.
function snapshot_plan(output::AbstractDict, base_directory, end_time::Float64, monitor)
    if !haskey(output, "vtk_interval")
        return (Float64[], nothing)
    end
    if !haskey(output, "vtk")
        throw(ArgumentError("output.vtk_interval needs output.vtk (the file name)"))
    end
    interval = Float64(output["vtk_interval"])
    if interval <= 0
        throw(ArgumentError("output.vtk_interval must be positive, got $(interval)"))
    end
    stem, extension = splitext(joinpath(base_directory, output["vtk"]))
    counter = Ref(0)
    function save_snapshot(simulation)
        counter[] += 1
        write_flow_vtk(@sprintf("%s_%04d%s", stem, counter[], extension), simulation)
        if monitor !== nothing
            monitor(simulation, NaN)
        end
        return nothing
    end
    return (collect(interval:interval:end_time), save_snapshot)
end

"""
    write_free_surface_history(path, recorder) -> path

시간 기록을 CSV로 쓴다. 첫 줄은 열 이름 (단위 포함)이다.
"""
function write_free_surface_history(path::AbstractString, recorder::FreeSurfaceRecorder)
    open(path, "w") do io
        println(io, join(recorder.names, ","))
        for row in recorder.rows
            println(io, join([@sprintf("%.8g", value) for value in row], ","))
        end
    end
    return path
end

function free_surface_report(recorder::FreeSurfaceRecorder)
    times = recorded_column(recorder, "time_s")
    volume = recorded_column(recorder, "liquid_volume_m3")
    report = Pair{String, Float64}[]
    push!(report, "liquid_volume_m3" => volume[end])
    push!(report, "liquid_volume_relative_change" => volume[end] / volume[1] - 1)
    for name in recorder.names[3:end]
        values = recorded_column(recorder, name)
        push!(report, name => values[end])
        if endswith(name, "_height_m") || endswith(name, "_pressure_Pa") || startswith(name, "body_force")
            peak = argmax(abs.(values))
            push!(report, "$(name)_peak" => values[peak])
            push!(report, "$(name)_peak_time_s" => times[peak])
        end
    end
    return report
end
