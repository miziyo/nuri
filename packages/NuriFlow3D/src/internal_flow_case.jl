# 케이스 파일로 내부 유동을 푼다. `[[port]]`나 `[[wall]]` 표가 있으면 `run_flow3d`가 이 풀이를 부른다.
# STEP·STL 형상의 안쪽이 유체이고, 유입과 유출은 면 번호로 고른다.

const AUTO_CELLS_ACROSS_PORT = 16
const LARGEST_AUTO_CELL_COUNT = 3_000_000
const AUTO_INTERNAL_STEADY_TOLERANCE = 1e-4
# 둥근 관에서 난류가 생기기 시작하는 레이놀즈 수
const PIPE_TRANSITION_REYNOLDS = 2300.0
const PORT_KEYS = Set(["name", "faces", "type", "velocity", "flow_rate", "profile", "pressure"])
const SLIDING_WALL_KEYS = Set(["faces", "velocity", "angular_velocity", "center"])

"""
    run_flow3d_internal(params; base_directory=".", log=DecisionLog(), monitor=nothing) -> FlowCaseResult

형상 안쪽을 흐르는 정상 유동 (관, 밸브, 매니폴드). 표:

- `[fluid]`: `viscosity` (동점성 계수 m²/s), `density` (kg/m³, 기본 1).
- `[geometry]`: 유체가 차지하는 형상 (STEP 또는 STL). 면 번호는 `nuri.jl faces <파일>`로 본다.
- `[[port]]`: 유체가 드나드는 면. `faces` (번호나 이름 목록), `name` (기본 port1, port2, …),
  `type = "inflow"` (`velocity`: 평균 속도 m/s, 또는 `flow_rate`: m³/s; `profile`: "auto", "developed", "uniform"),
  `type = "pressure"` 또는 `"outflow"` (`pressure`: Pa, 기본 0).
- `[[wall]]` (선택): 미끄러지는 벽. `faces`와 `velocity` (m/s), 또는 `angular_velocity` (rad/s)와 `center` (m).
  표에 없는 면은 모두 멈춘 벽이다.
- `[grid]`: `cell_size` (m 또는 "auto").
- `[time]`: `cfl`, `scheme`, `end_time` (s), `steady_tolerance`.
- `[report]` (선택): `[[report.probes]]` (`name`, `point`), `[[report.pressure_differences]]` (`name`, `first`, `second`).
- `[output]` (선택): `vtk`.

보고값: 포트마다 유량 (`<이름>_flow_rate_m3_s`, 들어오면 양수)과 면 평균 압력 (`<이름>_pressure_Pa`),
첫 포트에서 다른 포트까지의 압력 강하 (`pressure_drop_<첫 포트>_to_<이름>_Pa`).
"""
function run_flow3d_internal(params::AbstractDict; base_directory::AbstractString=".",
                             log::NuriCore.DecisionLog=NuriCore.DecisionLog(), monitor=nothing)
    check_internal_flow_tables(params)
    fluid = params["fluid"]
    nu = Float64(fluid["viscosity"])
    density = Float64(get(fluid, "density", 1.0))
    if nu <= 0 || density <= 0
        throw(ArgumentError("fluid viscosity and density must be positive, got $(nu) and $(density)"))
    end
    shape = shape_from_table(params["geometry"]; base_directory=base_directory, log=log)
    catalog = boundary_faces(shape)
    ports = FlowPort[port_from_table(catalog, entry, index, nu, density, log) for (index, entry) in enumerate(get(params, "port", Any[]))]
    if !allunique(port.name for port in ports)
        throw(ArgumentError("port names must be different, got $([port.name for port in ports])"))
    end
    if !isempty(ports) && all(is_inflow, ports)
        throw(ArgumentError("internal flow needs at least one port with a pressure (type = \"pressure\" or \"outflow\")"))
    end
    walls = SlidingWall[sliding_wall_from_table(catalog, entry, index, log) for (index, entry) in enumerate(get(params, "wall", Any[]))]
    region = FluidRegion(catalog, ports, walls)

    extent = box_extent(bounding_box(shape))
    length_scale = isempty(ports) ? minimum(extent) : minimum(hydraulic_diameter, ports)
    reference_velocity = internal_reference_velocity(catalog, ports, walls, length_scale, maximum(extent), nu)
    if reference_velocity == 0
        throw(ArgumentError("nothing drives the flow: give an inflow, a pressure difference between ports or a moving wall"))
    end
    warn_turbulence!(log, reference_velocity, length_scale, nu)
    cell_size = NuriCore.decide_setting!(log, get(params, "grid", Dict{String, Any}()), "cell_size"; name="grid.cell_size") do
        automatic_internal_cell_size(length_scale, extent, !isempty(ports))
    end

    time_table = get(params, "time", Dict{String, Any}())
    scheme_name = NuriCore.decide_setting!(log, time_table, "scheme"; name="time.scheme") do
        peclet = reference_velocity * Float64(cell_size) / nu
        choice = peclet > 2 ? "quick" : "central"
        (choice, "칸 Péclet 수 U h/ν = $(round(peclet; sigdigits=3)): 2보다 크면 진동을 막는 QUICK, 아니면 중심 보간")
    end
    schemes = Dict("quick" => QuickScheme(), "central" => CentralScheme())
    if !haskey(schemes, scheme_name)
        throw(ArgumentError("unknown scheme $(repr(scheme_name)); available: quick, central, auto"))
    end
    cfl = NuriCore.decide_setting!(log, time_table, "cfl"; name="time.cfl") do
        (AUTO_CFL, "명시적 2단 전진의 대류·확산 안정 한계의 절반")
    end
    end_time = NuriCore.decide_setting!(log, time_table, "end_time"; name="time.end_time") do
        passing = maximum(extent) / reference_velocity
        value = max(5 * passing, min(length_scale^2 / nu, 20 * passing))
        (value, "통과 시간 L/U = $(round(passing; sigdigits=3)) s의 5배와 점성 시간 중 긴 쪽 (통과 시간 20배 이하). 정상에 먼저 닿으면 멈춤")
    end
    steady_tolerance = NuriCore.decide_setting!(log, time_table, "steady_tolerance"; name="time.steady_tolerance") do
        (AUTO_INTERNAL_STEADY_TOLERANCE, "속도 변화율을 U²/L로 나눈 값의 한계")
    end

    simulation = InternalFlowSimulation(region, Float64(cell_size); nu=nu, density=density, scheme=schemes[scheme_name], cfl=Float64(cfl),
                                        reference_velocity=reference_velocity, reference_length=length_scale)
    push!(log, NuriCore.SettingDecision("grid.dims", simulation.grid.dims, :auto,
        "형상의 상자를 두 칸 넘게 넓혀 덮음. 유체가 지나는 면 $(sum(length, simulation.cuts.faces))개"))
    status = run_until_steady!(simulation; end_time=Float64(end_time), steady_tolerance=Float64(steady_tolerance), monitor=monitor)
    if !status.steady
        push!(log, NuriCore.SettingDecision("result.steady", false, :auto,
            "주의: end_time까지 정상에 닿지 않음 (변화율 $(round(status.residual; sigdigits=3))). 비정상 흐름이거나 end_time이 짧음"))
    end
    output = get(params, "output", Dict{String, Any}())
    if haskey(output, "vtk")
        write_flow_vtk(joinpath(base_directory, output["vtk"]), simulation)
    end
    return FlowCaseResult(simulation, log, status, internal_flow_report(simulation, get(params, "report", Dict{String, Any}())), nothing)
end

# 내부 유동에서 쓸 수 없는 표는 조용히 무시하지 않고 오류를 낸다.
function check_internal_flow_tables(params::AbstractDict)
    for name in ("domain", "boundary", "motion", "floating")
        if haskey(params, name)
            throw(ArgumentError("[$(name)] cannot be used with [[port]] or [[wall]]: the fluid region is the inside of [geometry]"))
        end
    end
    if get(get(params, "grid", Dict{String, Any}()), "type", "uniform") != "uniform"
        throw(ArgumentError("internal flow supports only grid.type = \"uniform\""))
    end
    mode = get(get(params, "time", Dict{String, Any}()), "mode", "auto")
    if mode ∉ ("auto", "steady")
        throw(ArgumentError("internal flow supports only time.mode = \"steady\", got $(repr(mode))"))
    end
    if haskey(get(params, "output", Dict{String, Any}()), "history")
        throw(ArgumentError("output.history is not available for internal flow"))
    end
    if !haskey(get(params, "fluid", Dict{String, Any}()), "viscosity")
        throw(ArgumentError("flow3d needs [fluid] viscosity (kinematic, m^2/s)"))
    end
    if !haskey(params, "geometry")
        throw(ArgumentError("[[port]] and [[wall]] need a [geometry] with a STEP or STL file"))
    end
    return nothing
end

function check_entry_keys(entry::AbstractDict, allowed, label)
    unknown = sort([key for key in keys(entry) if key ∉ allowed])
    if !isempty(unknown)
        throw(ArgumentError("$(label) has unknown keys $(join(unknown, ", ")); available: $(join(sort(collect(allowed)), ", "))"))
    end
    if !haskey(entry, "faces")
        throw(ArgumentError("$(label) needs faces = [1, 2]; run `nuri.jl faces <file>` to list the faces"))
    end
    return nothing
end

"""
    port_from_table(catalog, entry, index, nu, density, log) -> FlowPort

`[[port]]` 표 하나를 포트로 바꾸고, 고른 면과 유입 모양을 판단 기록에 남긴다.
"""
function port_from_table(catalog::FaceCatalog, entry::AbstractDict, index::Integer, nu::Real, density::Real, log::NuriCore.DecisionLog)
    name = String(get(entry, "name", "port$(index)"))
    label = "port $(repr(name))"
    check_entry_keys(entry, PORT_KEYS, label)
    kind = get(entry, "type", nothing)
    if kind in ("pressure", "outflow")
        if any(key -> haskey(entry, key), ("velocity", "flow_rate", "profile"))
            throw(ArgumentError("$(label): velocity, flow_rate and profile need type = \"inflow\""))
        end
        port = FlowPort(name, catalog, entry["faces"]; pressure=Float64(get(entry, "pressure", 0.0)) / density)
    elseif kind == "inflow"
        if haskey(entry, "pressure") || haskey(entry, "velocity") == haskey(entry, "flow_rate")
            throw(ArgumentError("$(label): an inflow needs either velocity (m/s) or flow_rate (m^3/s); for a given pressure use type = \"pressure\""))
        end
        area = FlowPort(name, catalog, entry["faces"]; velocity=1.0)
        value = haskey(entry, "velocity") ? entry["velocity"] : entry["flow_rate"]
        if !isa(value, Real) || value <= 0
            throw(ArgumentError("$(label): velocity and flow_rate are one positive number (mean value, into the fluid), got $(repr(value))"))
        end
        velocity = haskey(entry, "velocity") ? Float64(value) : Float64(value) / area.area_m2
        profile = NuriCore.decide_setting!(log, entry, "profile"; name="port.$(name).profile") do
            reynolds = velocity * hydraulic_diameter(area) / nu
            text = "레이놀즈 수 $(round(reynolds; sigdigits=3))"
            if reynolds < PIPE_TRANSITION_REYNOLDS
                ("developed", "$(text): 앞에 긴 관이 이어진 층류로 보고, 단면에서 완전히 발달한 속도를 준다")
            else
                ("uniform", "$(text): 난류 범위라 층류의 발달한 속도를 쓰지 않고 고른 속도를 준다")
            end
        end
        port = FlowPort(name, catalog, entry["faces"]; velocity=velocity, profile=Symbol(profile))
    else
        throw(ArgumentError("$(label): unknown type $(repr(kind)); available: inflow, pressure, outflow"))
    end
    push!(log, NuriCore.SettingDecision("port.$(name).faces", entry["faces"], :user, faces_text(catalog, port.faces)))
    return port
end

function sliding_wall_from_table(catalog::FaceCatalog, entry::AbstractDict, index::Integer, log::NuriCore.DecisionLog)
    check_entry_keys(entry, SLIDING_WALL_KEYS, "wall $(index)")
    if haskey(entry, "angular_velocity") && !haskey(entry, "center")
        throw(ArgumentError("wall $(index): angular_velocity needs a center (a point on the axis, m)"))
    end
    vectors = map(("velocity", "angular_velocity", "center")) do key
        value = get(entry, key, [0.0, 0.0, 0.0])
        if !isa(value, AbstractVector) || length(value) != 3
            throw(ArgumentError("wall $(index): $(key) needs three components, got $(repr(value))"))
        end
        value
    end
    wall = SlidingWall(catalog, entry["faces"]; velocity=vectors[1], angular_velocity=vectors[2], center=vectors[3])
    push!(log, NuriCore.SettingDecision("wall.$(index).faces", entry["faces"], :user, faces_text(catalog, wall.region.numbers)))
    return wall
end

"""
    internal_reference_velocity(catalog, ports, walls, length_scale, longest, nu) -> Float64

흐름의 대표 속도 (m/s): 유입 평균 속도, 벽 속도, 포트 압력 차이가 만드는 속도 가운데 큰 값.
압력 차이 Δp (p/ρ)의 속도는 마찰 없는 값 √(2 Δp)와 긴 관의 층류 값 Δp D²/(32 ν L) 중 작은 쪽이다.
"""
function internal_reference_velocity(catalog::FaceCatalog, ports, walls, length_scale::Real, longest::Real, nu::Real)
    velocity = maximum((port.velocity for port in ports if is_inflow(port)); init=0.0)
    for wall in walls, (triangle, face) in zip(catalog.triangles, catalog.triangle_face)
        if face in wall.region.numbers
            velocity = max(velocity, maximum(vertex -> norm3(wall_velocity(wall, catalog.vertices[vertex])), triangle))
        end
    end
    pressures = [port.pressure for port in ports if port.pressure !== nothing]
    if length(pressures) > 1
        difference = maximum(pressures) - minimum(pressures)
        velocity = max(velocity, min(sqrt(2 * difference), difference * length_scale^2 / (32 * nu * longest)))
    end
    return velocity
end

function warn_turbulence!(log::NuriCore.DecisionLog, velocity::Real, length_scale::Real, nu::Real)
    reynolds = velocity * length_scale / nu
    if reynolds > PIPE_TRANSITION_REYNOLDS
        push!(log, NuriCore.SettingDecision("flow.reynolds_number", round(reynolds; sigdigits=3), :auto,
            "주의: 관에서 난류가 생기는 $(round(Int, PIPE_TRANSITION_REYNOLDS))보다 크다. 난류 모형이 없으므로 압력 강하를 믿기 어렵다"))
    end
    return log
end

function automatic_internal_cell_size(length_scale::Real, extent, has_ports::Bool)
    wanted = length_scale / AUTO_CELLS_ACROSS_PORT
    smallest = cbrt(prod(extent) / LARGEST_AUTO_CELL_COUNT)
    subject = has_ports ? "가장 좁은 포트의 수력 지름" : "가장 짧은 변"
    if smallest > wanted
        return (smallest, "주의: 칸 수를 $(LARGEST_AUTO_CELL_COUNT)개로 제한함. $(subject) $(round(length_scale; sigdigits=4)) m에 칸 " *
                          "$(round(length_scale / smallest; sigdigits=3))개뿐이라 (권장 $(AUTO_CELLS_ACROSS_PORT)개) 정확도가 낮다")
    end
    return (wanted, "$(subject) $(round(length_scale; sigdigits=4)) m에 칸 $(AUTO_CELLS_ACROSS_PORT)개 (곧은 관 압력 기울기 오차 0.2%)")
end

function internal_flow_report(simulation::InternalFlowSimulation, table::AbstractDict)
    report = Pair{String, Float64}["max_divergence_1_per_s" => max_divergence(simulation)]
    names = [opening.port.name for opening in simulation.openings]
    pressures = [port_pressure(simulation, number) for number in eachindex(names)]
    for (number, name) in enumerate(names)
        push!(report, "$(name)_flow_rate_m3_s" => port_flow_rate(simulation, number))
        push!(report, "$(name)_pressure_Pa" => pressures[number])
    end
    for number in 2:length(names)
        push!(report, "pressure_drop_$(names[1])_to_$(names[number])_Pa" => pressures[1] - pressures[number])
    end
    for probe in get(table, "probes", Any[])
        point = fluid_point(simulation, probe["point"], probe["name"])
        push!(report, "$(probe["name"])_pressure" => simulation.density * pressure_at(simulation, point))
        for (axis, value) in zip(AXIS_NAMES, velocity_at(simulation, point))
            push!(report, "$(probe["name"])_u$(axis)" => value)
        end
    end
    for pair in get(table, "pressure_differences", Any[])
        first_point = fluid_point(simulation, pair["first"], pair["name"])
        second_point = fluid_point(simulation, pair["second"], pair["name"])
        push!(report, String(pair["name"]) =>
            simulation.density * (pressure_at(simulation, first_point) - pressure_at(simulation, second_point)))
    end
    return report
end

# 벽 밖의 칸에는 압력과 속도가 없으므로, 유체 밖의 점은 오류를 낸다.
function fluid_point(simulation::InternalFlowSimulation, entry, name)
    point = (Float64(entry[1]), Float64(entry[2]), Float64(entry[3]))
    if signed_distance(simulation.region.shape, point) > 0
        throw(ArgumentError("report point $(repr(name)) at $(point) is outside the fluid"))
    end
    return point
end
