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
const AUTO_WAVE_PERIODS = 10
const AUTO_CELLS_IN_WAVE_HEIGHT = 2
const AUTO_CELLS_IN_WAVE_LENGTH = 60
# Bond 수가 이보다 작으면 표면 장력을 켠다. 그보다 크면 힘의 비가 1/1000보다 작다.
const LARGEST_CAPILLARY_BOND = 1000.0

"""
    run_flow3d_free_surface(params; base_directory=".", log=DecisionLog(), monitor=nothing) -> FlowCaseResult

물과 공기의 자유 수면 유동을 `end_time`까지 푼다. 표:

- `[free_surface]`: 처음 물의 자리. `level` (m, 이 높이까지 물) 또는 `[[free_surface.shapes]]`
  (`NuriGeometry.shape_from_table`과 같은 도형 목록, 안쪽이 물). 도형마다 `velocity = [u, v, w]` (m/s)로 처음 속도를 줄 수 있다
  (기본 0, 도형이 겹치면 뒤에 적은 도형의 속도). `gravity` (m/s², 기본 "auto" = [0, 0, −9.81]),
  `gas_density` (kg/m³), `gas_viscosity` (동점성 계수 m²/s). 기본 "auto" = 공기.
  `surface_tension` (N/m, 0이면 끔). 기본 "auto" = Bond 수가 1000보다 작을 때만 물의 값 0.072.
  `contact_angle_deg` (도, 기본 90): 물이 `"wall"` 면과 만나는 각. 90보다 작으면 물이 벽을 타고 오른다. `"slip"` 면과 몸에서는 늘 90°다.
- `[fluid]`: `density` (kg/m³), `viscosity` (동점성 계수 m²/s). 기본 "auto" = 물.
- `[domain]`, `[geometry]` (정지한 장애물), `[grid]` (`cell_size`): `run_flow3d`와 같다.
- `[floating]`: 물에 떠 있는 강체 하나. 도형 (`shapes`, `stl`, `step`은 `[geometry]`와 같다)과 `density` (kg/m³, 몸 전체의 평균 밀도)
  또는 `mass` (kg). 부피, 무게 중심, 관성 모멘트는 툴이 잰다. `center_of_mass` (m), `inertia` (kg m², 3 × 3 목록)로 바꿀 수 있다.
  `free`는 움직일 방향 목록 (기본 "auto" = ["x", "y", "z", "rx", "ry", "rz"])이다. `pivot` (m)을 주면 무게 중심이 아니라 그 점을 지나는 축 둘레로 돈다 (매인 몸). 몸이 영역 경계에 닿으면 그때까지의 결과를 남기고 멈춘다.
- `[tank_motion]`: 정해진 대로 흔들리는 닫힌 수조. `axis` ("x", "y", "z")와 `center` (m, 기본 [0, 0, 0])로 회전축을 정한다.
  `angle_deg` (도)와 `displacement_x`, `displacement_y`, `displacement_z` (m, 바깥 좌표)는 시간의 함수다:
  `{type = "sine", frequency_hz, amplitude, mean}` 또는 `{type = "table", times, values}` (점 사이는 3차 스플라인).
  대신 `motion_csv`에 표 파일 (첫 줄 `time_s`와 `angle_deg`, `displacement_x_m`, `displacement_y_m`, `displacement_z_m` 가운데 쓸 열)을 준다.
  물은 처음에 바깥에서 멈춰 있다. 모든 자리, 속도, 에너지는 수조에 붙은 좌표의 값이다. 물의 부피 중심을 함께 기록한다.
- `[boundary]`: `x_min`, `x_max`, … 마다
  - `"wall"` (기본), `"slip"`.
  - `{type = "liquid_inflow", velocity = U}` 또는 `flow_rate = Q` (m³/s): 액체가 들어온다. `level` (m)을 주면 바닥부터 그 높이까지,
    `window = [[x, y, z], [x, y, z]]`를 주면 두 모서리로 정한 창으로 들어온다. `follow_surface = true`를 주면 바닥부터
    그때의 수면까지 고른 속도로 들어온다 (셋 중 하나. `flow_rate`와 함께 쓴다). `level`이 실제 물 깊이보다 낮으면 바닥에 빠른 물줄기가 생긴다.
  - `"open"` 또는 `{type = "open", level = z}`: 열린 경계. `level`은 바깥 물의 높이다 (`OpenBC`).
  - `{type = "wave", height = H, period = T}` (옆면): 규칙파 (`WaveBC`)를 만든다. H는 골에서 마루까지의 높이 (m), T는 주기 (s)다.
  - `"absorb"` 또는 `{type = "absorb", period = T}` (옆면): 파도를 흡수한다 (`AbsorbingBC`). `period`의 기본값은 파도 경계의 주기다.
  - 파도와 흡수 경계는 `level` (멈춘 물의 높이, 기본값은 `[free_surface]`의 `level`)과 `zone_length` (m, 완화 구역, 기본 "auto" = 한 파장)를 받는다.
    영역은 두 구역보다 길어야 하고, 몸은 구역 밖에 두어야 한다.
  유입, 파도, 열린 경계가 있고 위쪽 면을 적지 않으면 위쪽 면을 열린 경계로 둔다 (공기가 드나들 길).
  유입이 있으면 `[free_surface]`의 `level`과 `shapes`를 모두 빼서 빈 상태로 시작할 수 있다.
- `[time]`: `end_time` (s), `cfl` (0.5 이하).
- `[report]`: `front_axis` ("x", "y", "z": 물 앞끝을 기록), `[[report.gauges]]`과 `[[report.probes]]`
  (`name`, `point`: 수위계와 압력계).
- `[output]`: `history` (CSV), `vtk` (마지막 장), `vtk_interval` (s: 장면을 `이름_0001.vtk` …로 저장).

보고값: 물 부피와 부피의 상대 변화 (유입·유출이 있으면 부피 수지 오차와 마지막 10% 시간의 평균 유량), 마지막 에너지, 수위와 압력의 마지막 값·최댓값과 그 시각, 몸 힘의 최댓값, 떠 있는 몸의 마지막 자리와 기울기.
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
    floating = floating_from_table(params, base_directory, log)
    boundary_table = resolve_wave_tables(get(params, "boundary", Dict{String, Any}()), surface_table, lower, upper, gravity, log)
    boundaries = free_surface_boundaries(boundary_table, lower, upper, gravity, log)
    check_zone_room(boundaries, lower, upper, shape, floating)
    tank_motion = tank_motion_from_table(params, base_directory)
    has_inflow = any(condition -> condition isa LiquidInflowBC, (boundaries.lower..., boundaries.upper...))
    liquid, depth = initial_liquid(surface_table, gravity, lower, upper, base_directory, boundaries)

    grid_table = get(params, "grid", Dict{String, Any}())
    h_target = NuriCore.decide_setting!(log, grid_table, "cell_size"; name="grid.cell_size") do
        automatic_free_surface_cell_size(shape, extent, depth; floating_shape=floating === nothing ? nothing : floating.shape,
                                         waves=boundary_waves(boundaries))
    end
    grid, _ = fit_grid(lower, upper, Float64(h_target), log, boundary_table)

    time_table = get(params, "time", Dict{String, Any}())
    cfl = NuriCore.decide_setting!(log, time_table, "cfl"; name="time.cfl") do
        (AUTO_FREE_SURFACE_CFL, "부피 비율 수송이 0과 1 사이를 지키는 한계 0.5보다 작게")
    end
    gravity_size = sqrt(gravity[1]^2 + gravity[2]^2 + gravity[3]^2)
    end_time = NuriCore.decide_setting!(log, time_table, "end_time"; name="time.end_time") do
        waves = boundary_waves(boundaries)
        if !isempty(waves)
            period = maximum(wave.period for wave in waves)
            crossing = maximum(extent) / minimum(group_velocity(wave) for wave in waves)
            return (crossing + AUTO_WAVE_PERIODS * period, "파도가 영역을 건너는 시간 $(round(crossing; sigdigits=3)) s + 주기 $(AUTO_WAVE_PERIODS)번")
        end
        fall_time = sqrt(depth / gravity_size)
        (AUTO_FALL_TIMES * fall_time, "물 깊이의 낙하 시간 √(d/g) = $(round(fall_time; sigdigits=3)) s의 $(AUTO_FALL_TIMES)배")
    end
    check_motion_length(tank_motion, Float64(end_time))
    surface_tension = decide_surface_tension!(log, surface_table, fluids, gravity_size, min(depth, minimum(extent)))

    if shape !== nothing
        push!(log, NuriCore.SettingDecision("free_surface.obstacle_wall", "slip", :auto,
            "경계층이 칸 $(round(grid.h; sigdigits=3)) m보다 훨씬 얇다고 보고, 장애물 벽은 뚫는 속도만 막는다. 벽 마찰 힘은 계산하지 않는다"))
    end
    simulation = FreeSurfaceSimulation(grid, boundaries, liquid; fluids=fluids, gravity=gravity, shape=shape, cfl=Float64(cfl),
                                       floating=floating, surface_tension=surface_tension, tank_motion=tank_motion,
                                       contact_angle_deg=Float64(get(surface_table, "contact_angle_deg", 90.0)),
                                       initial_velocity=initial_liquid_velocity(surface_table, base_directory, grid.h))
    if liquid_volume(simulation) <= 0 && !has_inflow
        throw(ArgumentError("the initial liquid region holds no liquid inside the domain"))
    end
    recorder = recorder_from_table(get(params, "report", Dict{String, Any}()), shape, !isempty(open_sides(boundaries)) || !isempty(relaxation_zones(boundaries)), floating !== nothing, tank_motion !== nothing)
    output = get(params, "output", Dict{String, Any}())
    output_times, on_output = snapshot_plan(output, base_directory, Float64(end_time), monitor)
    try
        run_free_surface!(simulation; end_time=Float64(end_time), recorder=recorder, output_times=output_times, on_output=on_output)
    catch problem
        if !isa(problem, BodyContactError)
            rethrow()
        end
        push!(log, NuriCore.SettingDecision("time.stopped", simulation.time, :auto, "주의: 몸이 영역 경계에 닿아 멈췄다. $(problem.message)"))
    end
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
        throw(ArgumentError("free surface flow does not support a body with prescribed motion; use [floating] for a body moved by the water, or [tank_motion] for a shaken tank"))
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

# `[floating]` 표에서 떠 있는 몸을 만들고, 툴이 잰 값을 기록한다. 표가 없으면 `nothing`이다.
function floating_from_table(params::AbstractDict, base_directory, log)
    if !haskey(params, "floating")
        return nothing
    end
    table = params["floating"]
    if haskey(table, "density") == haskey(table, "mass")
        throw(ArgumentError("[floating] needs exactly one of density (kg/m³) or mass (kg)"))
    end
    shape = shape_from_table(table; base_directory=base_directory, log=log)
    free = NuriCore.decide_setting!(log, table, "free"; name="floating.free") do
        (collect(FREE_DIRECTIONS), "막은 방향이 없음: 이동 3개와 회전 3개를 모두 푼다")
    end
    inertia = haskey(table, "inertia") ? permutedims(reduce(hcat, [Float64.(row) for row in table["inertia"]])) : nothing
    body = FloatingBody(shape; density=get(table, "density", nothing), mass=get(table, "mass", nothing),
                        center_of_mass=get(table, "center_of_mass", nothing), inertia=inertia, free=Tuple(free),
                        pivot=get(table, "pivot", nothing))
    rounded(values) = [round(value; sigdigits=5) for value in values]
    measured = "도형 부피 $(round(body.volume; sigdigits=5)) m³에서 쟀다"
    if !haskey(table, "mass")
        push!(log, NuriCore.SettingDecision("floating.mass", round(body.mass; sigdigits=5), :auto, "$(measured) (kg)"))
    end
    if !haskey(table, "center_of_mass")
        push!(log, NuriCore.SettingDecision("floating.center_of_mass", rounded(body.reference), :auto, "질량이 고르게 퍼진 몸: 도심 (m)"))
    end
    if !haskey(table, "inertia")
        push!(log, NuriCore.SettingDecision("floating.inertia", rounded(body.inertia[a, a] for a in 1:3), :auto,
                                            "질량이 고르게 퍼진 몸: 무게 중심 둘레 x, y, z축 값 (kg m²)"))
    end
    return body
end

const TANK_SIGNALS = ["angle_deg", "displacement_x", "displacement_y", "displacement_z"]

# `[tank_motion]` 표에서 수조의 운동을 만든다. 표가 없으면 `nothing`이다.
function tank_motion_from_table(params::AbstractDict, base_directory)
    if !haskey(params, "tank_motion")
        return nothing
    end
    table = params["tank_motion"]
    given = [name for name in TANK_SIGNALS if haskey(table, name)]
    if haskey(table, "motion_csv") == !isempty(given)
        throw(ArgumentError("[tank_motion] needs either motion_csv or at least one of $(join(TANK_SIGNALS, ", "))"))
    end
    signals = haskey(table, "motion_csv") ? read_tank_motion(joinpath(base_directory, table["motion_csv"])) :
              Dict{String, Any}(name => tank_signal(table[name], "tank_motion.$(name)") for name in given)
    angle = get(signals, "angle_deg", ConstantSignal())
    if haskey(signals, "angle_deg") && !haskey(table, "axis")
        throw(ArgumentError("[tank_motion] with angle_deg needs axis = \"x\", \"y\" or \"z\""))
    end
    axis = findfirst(==(get(table, "axis", "x")), AXIS_NAMES)
    if axis === nothing
        throw(ArgumentError("tank_motion.axis must be \"x\", \"y\" or \"z\", got $(repr(table["axis"]))"))
    end
    return TankMotion(axis=axis, center=Tuple(Float64.(get(table, "center", [0.0, 0.0, 0.0]))), angle=signal_in_radians(angle),
                      displacement=Tuple(get(signals, name, ConstantSignal()) for name in TANK_SIGNALS[2:4]))
end

function tank_signal(entry, label::AbstractString)
    signal = signal_from_table(entry, label; values_key="values")
    if signal isa SineSignal
        return signal
    end
    if signal.repeat
        throw(ArgumentError("$(label): a tank motion table cannot repeat"))
    end
    return SmoothCurve(signal.times, signal.factors)
end

signal_in_radians(signal::ConstantSignal) = signal
signal_in_radians(signal::SineSignal) = SineSignal(signal.frequency_hz, deg2rad(signal.amplitude); mean=deg2rad(signal.mean))
signal_in_radians(curve::SmoothCurve) = SmoothCurve(curve.times, deg2rad.(curve.values))

# 운동 표 파일을 읽는다: 신호 이름 → 스플라인.
function read_tank_motion(path::AbstractString)
    lines = [split(line, ",") for line in eachline(path) if !isempty(strip(line))]
    header = strip.(lines[1])
    known = Dict("angle_deg" => "angle_deg", "displacement_x_m" => "displacement_x",
                 "displacement_y_m" => "displacement_y", "displacement_z_m" => "displacement_z")
    unknown = [name for name in header[2:end] if !haskey(known, name)]
    if header[1] != "time_s" || length(header) < 2 || !isempty(unknown)
        throw(ArgumentError("$(path): the first line must be time_s and some of $(join(sort(collect(keys(known))), ", ")); got $(join(header, ","))"))
    end
    if any(line -> length(line) != length(header), lines)
        throw(ArgumentError("$(path): every line needs $(length(header)) values"))
    end
    columns = [[parse(Float64, line[index]) for line in lines[2:end]] for index in eachindex(header)]
    return Dict{String, Any}(known[header[index]] => SmoothCurve(columns[1], columns[index]) for index in 2:length(header))
end

# 표가 계산 시간을 모두 덮는지 본다.
function check_motion_length(motion, end_time::Float64)
    if motion === nothing
        return nothing
    end
    for curve in (motion.angle, motion.displacement...)
        if curve isa SmoothCurve && (curve.times[1] > 0 || curve.times[end] < end_time)
            throw(ArgumentError("the tank motion table covers $(curve.times[1]) to $(curve.times[end]) s, but the run needs 0 to $(end_time) s"))
        end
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
function initial_liquid(table::AbstractDict, gravity, lower, upper, base_directory, boundaries)
    vertical = argmax(abs.(gravity))
    has_level = haskey(table, "level")
    has_shapes = haskey(table, "shapes")
    if !has_level && !has_shapes
        inflow_depth = inflow_window_depth(boundaries, vertical, lower, upper)
        if inflow_depth > 0
            return ((center, size) -> 0.0, inflow_depth)
        end
    end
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
    region = shape_from_table(Dict{String, Any}("shapes" => [without_velocity(entry) for entry in table["shapes"]]); base_directory=base_directory)
    box = bounding_box(region)
    depth = min(box.hi[vertical], upper[vertical]) - max(box.lo[vertical], lower[vertical])
    if depth <= 0
        throw(ArgumentError("the initial liquid region is outside the domain"))
    end
    return (region, depth)
end

# 도형 표에서 유동만 쓰는 `velocity`를 뺀다.
function without_velocity(entry::AbstractDict)
    return Dict{String, Any}(key => value for (key, value) in entry if key != "velocity")
end

# 물 도형마다 적은 처음 속도 (m/s). 도형 안의 점에 그 속도를 준다. 어느 도형에도 들지 않는 점은 한 칸 (h) 안에 있는 가장 가까운
# 도형의 속도를 받는다. 수면에 걸친 면은 중심이 도형 밖이어도 물을 나르기 때문이다. 나머지는 0이다.
function initial_liquid_velocity(table::AbstractDict, base_directory, h::Float64)
    moving = Tuple{Shape, NTuple{3, Float64}}[]
    for entry in get(table, "shapes", [])
        velocity = get(entry, "velocity", [0.0, 0.0, 0.0])
        if length(velocity) != 3
            throw(ArgumentError("free_surface.shapes velocity needs three components, got $(velocity)"))
        end
        shape = shape_from_table(Dict{String, Any}("shapes" => [without_velocity(entry)]); base_directory=base_directory)
        push!(moving, (shape, Tuple(Float64.(velocity))))
    end
    if all(((_, velocity),) -> velocity == (0.0, 0.0, 0.0), moving)
        return (0.0, 0.0, 0.0)
    end
    return function (point)
        nearest = h
        chosen = (0.0, 0.0, 0.0)
        for (shape, velocity) in reverse(moving)
            distance = signed_distance(shape, point)
            if distance <= 0
                return velocity
            elseif distance < nearest
                nearest = distance
                chosen = velocity
            end
        end
        return chosen
    end
end

# 유입 창의 높이 (m). 옆면 유입이면 중력 방향 길이, 위아래 면 유입이면 창의 짧은 변이다. 유입이 없으면 0.
function inflow_window_depth(boundaries::DomainBoundaries, vertical::Integer, lower, upper)
    depth = 0.0
    for axis in 1:3
        for condition in (boundaries.lower[axis], boundaries.upper[axis])
            if condition isa LiquidInflowBC
                spans = [min(condition.window_upper[d], upper[d]) - max(condition.window_lower[d], lower[d]) for d in 1:3]
                size = axis == vertical ? minimum(spans[d] for d in 1:3 if d != axis) : spans[vertical]
                depth = depth == 0.0 ? size : min(depth, size)
            end
        end
    end
    return depth
end

function automatic_free_surface_cell_size(shape, extent, depth::Float64; floating_shape=nothing, waves=StokesWave[])
    from_domain = minimum(extent) / AUTO_CELLS_ACROSS_DOMAIN
    from_depth = depth / AUTO_CELLS_IN_LIQUID_DEPTH
    h = min(from_domain, from_depth)
    reason = h == from_depth ?
        "물 깊이 $(round(depth; sigdigits=4)) m에 칸 $(AUTO_CELLS_IN_LIQUID_DEPTH)개 (출렁임 주기 오차 약 1%)" :
        "가장 짧은 영역 변 $(round(minimum(extent); sigdigits=4)) m에 칸 $(AUTO_CELLS_ACROSS_DOMAIN)개"
    for (name, solid) in (("장애물", shape), ("떠 있는 몸", floating_shape))
        if solid === nothing
            continue
        end
        thinnest = minimum(box_extent(bounding_box(solid)))
        from_body = thinnest / AUTO_CELLS_ACROSS_OBSTACLE
        if from_body < h
            h = from_body
            reason = "$(name)의 가장 얇은 변 $(round(thinnest; sigdigits=4)) m에 칸 $(AUTO_CELLS_ACROSS_OBSTACLE)개"
        end
    end
    for wave in waves
        from_wave = min(wave.height / AUTO_CELLS_IN_WAVE_HEIGHT, wave_length(wave) / AUTO_CELLS_IN_WAVE_LENGTH)
        if from_wave < h
            h = from_wave
            reason = "파도 높이에 칸 $(AUTO_CELLS_IN_WAVE_HEIGHT)개, 파장에 칸 $(AUTO_CELLS_IN_WAVE_LENGTH)개 이상"
        end
    end
    return (h, reason)
end

boundary_waves(boundaries::DomainBoundaries) =
    StokesWave[condition.wave for condition in (boundaries.lower..., boundaries.upper...) if condition isa WaveBC]

boundary_kind(entry) = entry isa AbstractString ? entry : get(entry, "type", nothing)

# 파도와 흡수 경계 표에 물 높이, 주기, 구역 길이의 기본값을 채운다.
function resolve_wave_tables(table::AbstractDict, surface_table::AbstractDict, lower, upper, gravity, log)
    keys_with_zone = sort!([key for (key, entry) in table if boundary_kind(entry) in ("wave", "absorb")])
    if isempty(keys_with_zone)
        return table
    end
    vertical = argmax(abs.(gravity))
    if count(!=(0), gravity) != 1 || gravity[vertical] >= 0
        throw(ArgumentError("wave and absorb boundaries need gravity along a negative axis direction, got $(gravity)"))
    end
    periods = Float64[table[key]["period"] for key in keys_with_zone if !isa(table[key], AbstractString) && haskey(table[key], "period")]
    resolved = Dict{String, Any}(table)
    for key in keys_with_zone
        entry = table[key] isa AbstractString ? Dict{String, Any}("type" => table[key]) : Dict{String, Any}(table[key])
        if !haskey(entry, "level")
            if !haskey(surface_table, "level")
                throw(ArgumentError("boundary.$(key) needs `level`, the height of the still water, because [free_surface] has no level"))
            end
            entry["level"] = surface_table["level"]
        end
        if !haskey(entry, "period")
            if entry["type"] == "wave" || isempty(periods)
                throw(ArgumentError("boundary.$(key) needs `period`, the wave period in seconds"))
            end
            entry["period"] = maximum(periods)
        end
        depth = Float64(entry["level"]) - lower[vertical]
        if depth <= 0 || entry["period"] <= 0
            throw(ArgumentError("boundary.$(key) needs positive water depth and period, got $(depth) m and $(entry["period"]) s"))
        end
        entry["zone_length"] = NuriCore.decide_setting!(log, entry, "zone_length"; name="boundary.$(key).zone_length") do
            length = 2 * pi / wave_number(2 * pi / Float64(entry["period"]), depth, -Float64(gravity[vertical]))
            (length, "주기 $(entry["period"]) s, 물 깊이 $(round(depth; sigdigits=4)) m인 파도의 한 파장. 이 구역이 되돌아오는 파도를 흡수한다")
        end
        if entry["type"] == "wave"
            wave = wave_from_table(entry, lower[vertical], -Float64(gravity[vertical]), key)
            if ursell_number(wave) > LARGEST_SECOND_ORDER_URSELL
                push!(log, NuriCore.SettingDecision("boundary.$(key).ursell", round(ursell_number(wave); sigdigits=3), :auto,
                    "주의: 얕은 물의 큰 파도다. H L²/d³이 $(LARGEST_SECOND_ORDER_URSELL)보다 커서 Stokes 2차 식이 실제 파도 모양과 다르다"))
            end
        end
        resolved[key] = entry
    end
    return resolved
end

function wave_from_table(entry::AbstractDict, bottom::Float64, gravity::Float64, key)
    if !haskey(entry, "height")
        throw(ArgumentError("boundary.$(key) needs `height`, the wave height from trough to crest in metres"))
    end
    return StokesWave(height=entry["height"], period=entry["period"], still_level=entry["level"], bottom=bottom, gravity=gravity)
end

# 완화 구역이 영역 안에 들고 몸과 겹치지 않는지 본다.
function check_zone_room(boundaries::DomainBoundaries, lower, upper, shape, floating)
    zones = relaxation_zones(boundaries)
    for axis in 1:3
        taken = sum(Float64[condition.zone_length for (condition, zone_axis, _) in zones if zone_axis == axis])
        if taken >= upper[axis] - lower[axis]
            throw(ArgumentError("the wave zones need $(round(taken; sigdigits=4)) m along $(AXIS_NAMES[axis]) but the domain is only $(upper[axis] - lower[axis]) m long; make the domain longer"))
        end
    end
    for (condition, axis, side) in zones
        for solid in (shape, floating === nothing ? nothing : floating.shape)
            if solid === nothing
                continue
            end
            box = bounding_box(solid)
            gap = side == :lower ? box.lo[axis] - lower[axis] : upper[axis] - box.hi[axis]
            if gap < condition.zone_length
                throw(ArgumentError("a body lies inside the $(round(condition.zone_length; sigdigits=4)) m long wave zone at $(AXIS_NAMES[axis])_$(side == :lower ? "min" : "max"); move it or make the domain longer"))
            end
        end
    end
    return nothing
end

function free_surface_boundaries(table::AbstractDict, lower, upper, gravity, log)
    vertical = argmax(abs.(gravity))
    top_key = AXIS_NAMES[vertical] * (gravity[vertical] > 0 ? "_min" : "_max")
    kinds = [entry isa AbstractString ? entry : get(entry, "type", nothing) for entry in values(table)]
    if !haskey(table, top_key) && any(kind -> kind in ("liquid_inflow", "open", "wave"), kinds)
        table = merge(table, Dict{String, Any}(top_key => "open"))
        push!(log, NuriCore.SettingDecision("boundary.$(top_key)", "open", :auto, "물이 드나들 때 공기도 드나들 수 있게 위쪽 면을 연다"))
    end
    lower_conditions = BoundaryCondition[]
    upper_conditions = BoundaryCondition[]
    for axis in 1:3
        for side in (:lower, :upper)
            key = AXIS_NAMES[axis] * (side == :lower ? "_min" : "_max")
            condition = free_surface_boundary(get(table, key, "wall"), key, axis, side, lower, upper, gravity)
            push!(side == :lower ? lower_conditions : upper_conditions, condition)
        end
    end
    return DomainBoundaries(Tuple(lower_conditions), Tuple(upper_conditions))
end

# 경계 표 하나를 자유 수면 조건으로 바꾼다. 유입과 열린 경계가 아니면 `boundary_from_table`을 쓴다.
function free_surface_boundary(entry, key, axis::Integer, side::Symbol, lower, upper, gravity)
    vertical = argmax(abs.(gravity))
    kind = entry isa AbstractString ? entry : get(entry, "type", nothing)
    if kind == "open"
        level = entry isa AbstractString ? -Inf : Float64(get(entry, "level", -Inf))
        return OpenBC(level)
    elseif kind == "wave"
        return WaveBC(wave_from_table(entry, lower[vertical], -Float64(gravity[vertical]), key), entry["zone_length"]; vertical=vertical)
    elseif kind == "absorb"
        return AbsorbingBC(Float64(entry["level"]), Float64(entry["zone_length"]), Float64(entry["period"]))
    elseif kind != "liquid_inflow"
        condition, _ = boundary_from_table(entry, axis, side, lower, upper)
        reject_periodic(condition, "free surface flow")
        return condition
    end
    follow_surface = entry isa AbstractDict && Bool(get(entry, "follow_surface", false))
    if entry isa AbstractString || count((haskey(entry, "level"), haskey(entry, "window"), follow_surface)) != 1 ||
       haskey(entry, "velocity") == haskey(entry, "flow_rate")
        throw(ArgumentError("boundary.$(key) liquid_inflow needs exactly one of level/window/follow_surface and exactly one of velocity/flow_rate"))
    end
    if follow_surface && haskey(entry, "velocity")
        throw(ArgumentError("boundary.$(key) follow_surface needs flow_rate instead of velocity"))
    end
    first_corner = Float64.(lower)
    second_corner = Float64.(upper)
    if haskey(entry, "level")
        if axis == vertical
            throw(ArgumentError("boundary.$(key) is horizontal: use window instead of level"))
        end
        second_corner[vertical] = min(second_corner[vertical], Float64(entry["level"]))
    elseif haskey(entry, "window")
        corners = [Float64.(corner) for corner in entry["window"]]
        first_corner = max.(first_corner, min.(corners[1], corners[2]))
        second_corner = min.(second_corner, max.(corners[1], corners[2]))
    end
    area = prod(max(second_corner[d] - first_corner[d], 0.0) for d in 1:3 if d != axis)
    if area <= 0
        throw(ArgumentError("boundary.$(key) liquid_inflow opening has no area inside the domain"))
    end
    speed = haskey(entry, "velocity") ? Float64(entry["velocity"]) : Float64(entry["flow_rate"]) / area
    if speed <= 0
        throw(ArgumentError("boundary.$(key) liquid_inflow velocity or flow_rate must be positive"))
    end
    return LiquidInflowBC(speed, Tuple(first_corner), Tuple(second_corner); follow_surface=follow_surface)
end

"""
    decide_surface_tension!(log, table, fluids, gravity_size, length_scale) -> Float64

표면 장력 σ (N/m)를 정하고 이유를 남긴다. 중력과 표면 장력의 비는 Bond 수 Bo = (ρ_l − ρ_g) g L²/σ다.
"auto"는 Bo < 1000이면 물과 공기의 값 0.072 N/m를 쓰고, 그보다 크면 끈다 (계산이 빨라진다).
"""
function decide_surface_tension!(log, table::AbstractDict, fluids::FluidPair, gravity_size::Float64, length_scale::Float64)
    value = NuriCore.decide_setting!(log, table, "surface_tension"; name="free_surface.surface_tension") do
        bond = (fluids.liquid_density - fluids.gas_density) * gravity_size * length_scale^2 / WATER_SURFACE_TENSION
        size_text = "Bond 수 $(round(bond; sigdigits=3)) (길이 $(round(length_scale; sigdigits=3)) m, σ = $(WATER_SURFACE_TENSION) N/m)"
        if bond < LARGEST_CAPILLARY_BOND
            return (WATER_SURFACE_TENSION, "$(size_text)가 $(LARGEST_CAPILLARY_BOND)보다 작아 표면 장력을 넣는다. 20 °C 물과 공기의 값이다")
        end
        return (0.0, "$(size_text): 중력이 표면 장력보다 훨씬 커서 표면 장력을 뺀다")
    end
    return Float64(value)
end

function named_points(entries)
    points = Tuple{String, NTuple{3, Float64}}[]
    for entry in entries
        push!(points, (String(entry["name"]), Tuple(Float64.(entry["point"]))))
    end
    return points
end

function recorder_from_table(table::AbstractDict, shape, with_flow::Bool, with_floating::Bool, with_center::Bool)
    front_axis = 0
    if haskey(table, "front_axis")
        position = findfirst(==(table["front_axis"]), AXIS_NAMES)
        if position === nothing
            throw(ArgumentError("report.front_axis must be \"x\", \"y\" or \"z\", got $(repr(table["front_axis"]))"))
        end
        front_axis = position
    end
    return FreeSurfaceRecorder(front_axis=front_axis, gauges=named_points(get(table, "gauges", Any[])),
                               probes=named_points(get(table, "probes", Any[])), with_body=shape !== nothing, with_flow=with_flow,
                               with_floating=with_floating, with_center=with_center)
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
    if "entered_volume_m3" in recorder.names
        entered = recorded_column(recorder, "entered_volume_m3")
        left = recorded_column(recorder, "left_volume_m3")
        scale = max(volume[1], volume[end], entered[end])
        push!(report, "liquid_balance_error" => (volume[end] - volume[1] - entered[end] + left[end]) / scale)
        start = searchsortedfirst(times, 0.9 * times[end])
        if start < length(times)
            duration = times[end] - times[start]
            push!(report, "liquid_inflow_m3_s" => (entered[end] - entered[start]) / duration)
            push!(report, "liquid_outflow_m3_s" => (left[end] - left[start]) / duration)
        end
    else
        push!(report, "liquid_volume_relative_change" => volume[end] / volume[1] - 1)
    end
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
