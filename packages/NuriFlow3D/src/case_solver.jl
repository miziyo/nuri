# 케이스 파일로 3D 비압축성 유동 해석 (솔버 이름 "flow3d")을 실행한다.
# 설정마다 "auto"를 쓸 수 있고, 툴이 고른 값과 이유를 NuriCore.DecisionLog에 남긴다.

const AXIS_NAMES = ("x", "y", "z")
const AUTO_CELLS_ACROSS_BODY = 16
const AUTO_CELLS_ACROSS_DOMAIN = 32
const AUTO_CFL = 0.5
const AUTO_STEADY_TOLERANCE = 1e-5
const AUTO_FLOW_THROUGHS = 3
const MULTIGRID_BLOCK = 8

"""
    ParabolicChannelProfile(axis, lower, upper, peak_velocity)

사각 단면 관로의 유입 속도 (Schäfer·Turek 1996 3D 경우):

    u_axis = 16 U_m (s₁ − a₁)(b₁ − s₁)(s₂ − a₂)(b₂ − s₂) / ((b₁ − a₁)²(b₂ − a₂)²)

s₁, s₂는 유입 면의 두 접선 좌표, [a, b]는 영역 범위, U_m (m/s)은 단면 중심의 최대 속도다.
"""
struct ParabolicChannelProfile
    axis::Int
    lower::NTuple{3, Float64}
    upper::NTuple{3, Float64}
    peak_velocity::Float64
end

function (profile::ParabolicChannelProfile)(x, t)
    value = 16 * profile.peak_velocity
    for a in 1:3
        if a == profile.axis
            continue
        end
        width = profile.upper[a] - profile.lower[a]
        value *= (x[a] - profile.lower[a]) * (profile.upper[a] - x[a]) / width^2
    end
    return (profile.axis == 1 ? value : 0.0, profile.axis == 2 ? value : 0.0, profile.axis == 3 ? value : 0.0)
end

"""
    FlowCaseResult

`flow3d` 솔버의 결과: 해석 상태, 판단 기록, 정상 판정, 보고값 (`report`: 이름 → 값).
"""
struct FlowCaseResult
    simulation::FlowSimulation
    decisions::NuriCore.DecisionLog
    run_status::NamedTuple
    report::Vector{Pair{String, Float64}}
end

# 경계 표 하나를 조건으로 바꾼다. 유입 속도의 최댓값 (m/s)도 돌려준다.
function boundary_from_table(entry, axis::Integer, side::Symbol, lower, upper)
    kind = entry isa AbstractString ? entry : get(entry, "type", nothing)
    if kind == "wall"
        velocity = entry isa AbstractString ? (0.0, 0.0, 0.0) : Tuple(Float64.(get(entry, "velocity", [0.0, 0.0, 0.0])))
        return (VelocityBC(velocity), maximum(abs, velocity))
    elseif kind == "slip"
        return (SlipBC(), 0.0)
    elseif kind == "outflow"
        return (OutflowBC(), 0.0)
    elseif kind == "inflow"
        velocity = Tuple(Float64.(entry["velocity"]))
        return (VelocityBC(velocity), maximum(abs, velocity))
    elseif kind == "inflow_parabolic"
        peak = Float64(entry["peak_velocity"])
        profile = ParabolicChannelProfile(axis, Tuple(Float64.(lower)), Tuple(Float64.(upper)), side == :lower ? peak : -peak)
        return (VelocityBC(profile), abs(peak))
    end
    throw(ArgumentError("unknown boundary type $(repr(kind)) on $(side) $(AXIS_NAMES[axis]); available: wall, slip, inflow, inflow_parabolic, outflow"))
end

"""
    run_flow3d(params; base_directory=".", log=DecisionLog(), monitor=nothing, initial_field=nothing) -> FlowCaseResult

케이스 표 (TOML을 읽은 사전)로 해석한다. `initial_field`에 이전 해석 상태 (`FlowSimulation`, 보통 거친 격자)를 주면
그 속도를 보간해 시작한다 (격자 차례 풀기: 정상 해는 시작값과 무관하므로 정상에 빨리 닿는다). 표:

- `[fluid]`: `viscosity` (동점성 계수 m²/s), `density` (kg/m³, 기본 1).
- `[domain]`: `lower`, `upper` (m).
- `[boundary]`: `x_min`, `x_max`, `y_min`, … 마다 `"wall"`, `"slip"`, `"outflow"` 또는 표
  `{type = "wall", velocity = [...]}`, `{type = "inflow", velocity = [...]}`, `{type = "inflow_parabolic", peak_velocity = U_m}`.
- `[geometry]` (선택): 몸 (`NuriGeometry.shape_from_table`).
- `[grid]`: `cell_size` (m 또는 "auto").
- `[time]`: `cfl`, `end_time` (s), `steady_tolerance`, `scheme` ("quick", "central", "auto"),
  `initial` ("rest", "inflow", "auto").
- `[report]` (선택): `reference_area` (m²), `reference_velocity` (m/s), `force_method`
  ("control_volume" 기본: 몸을 둘러싼 상자의 운동량 수지, 2D DFG D/7.8에서 기준값과 0.7%;
  "surface": 표면 적분, 같은 경우 −3%), `force_box_margin` (칸 수, 기본 4),
  `[[report.probes]]` (`name`, `point`), `[[report.pressure_differences]]` (`name`, `first`, `second`).
"""
function run_flow3d(params::AbstractDict; base_directory::AbstractString=".",
                    log::NuriCore.DecisionLog=NuriCore.DecisionLog(), monitor=nothing, initial_field=nothing)
    fluid = get(params, "fluid", Dict{String, Any}())
    if !haskey(fluid, "viscosity")
        throw(ArgumentError("flow3d needs [fluid] viscosity (kinematic, m^2/s)"))
    end
    nu = Float64(fluid["viscosity"])
    density = Float64(get(fluid, "density", 1.0))
    domain = get(params, "domain", nothing)
    if domain === nothing
        throw(ArgumentError("flow3d needs a [domain] table with lower and upper corners"))
    end
    lower = Float64.(domain["lower"])
    upper = Float64.(domain["upper"])
    extent = upper .- lower
    if any(extent .<= 0)
        throw(ArgumentError("domain upper must be larger than lower, got $(lower) .. $(upper)"))
    end
    shape = haskey(params, "geometry") ? shape_from_table(params["geometry"]; base_directory=base_directory) : nothing

    grid_table = get(params, "grid", Dict{String, Any}())
    h_target = NuriCore.decide_setting!(log, grid_table, "cell_size"; name="grid.cell_size") do
        automatic_cell_size(shape, extent)
    end
    grid, adjusted_upper = fit_grid(lower, upper, Float64(h_target), log)

    boundary_table = get(params, "boundary", Dict{String, Any}())
    lower_conditions = BoundaryCondition[]
    upper_conditions = BoundaryCondition[]
    reference_velocity = 0.0
    inflow = nothing
    for axis in 1:3
        for side in (:lower, :upper)
            key = AXIS_NAMES[axis] * (side == :lower ? "_min" : "_max")
            entry = get(boundary_table, key, "wall")
            condition, speed = boundary_from_table(entry, axis, side, lower, adjusted_upper)
            reference_velocity = max(reference_velocity, speed)
            push!(side == :lower ? lower_conditions : upper_conditions, condition)
            is_inflow = !(entry isa AbstractString) && startswith(String(get(entry, "type", "")), "inflow")
            if is_inflow && inflow === nothing
                inflow = (condition, axis, side == :lower ? lower[axis] : adjusted_upper[axis], key)
            end
        end
    end
    if reference_velocity == 0
        throw(ArgumentError("flow3d needs at least one moving wall or inflow (all boundary velocities are zero)"))
    end
    boundaries = DomainBoundaries(Tuple(lower_conditions), Tuple(upper_conditions))

    time_table = get(params, "time", Dict{String, Any}())
    length_scale = shape === nothing ? minimum(extent) : minimum(box_extent(bounding_box(shape)))
    scheme_name = NuriCore.decide_setting!(log, time_table, "scheme"; name="time.scheme") do
        peclet = reference_velocity * grid.h / nu
        if peclet > 2
            ("quick", "칸 Péclet 수 U h/ν = $(round(peclet; sigdigits=3)) > 2: 중심 보간은 진동하므로 QUICK")
        else
            ("central", "칸 Péclet 수 U h/ν = $(round(peclet; sigdigits=3)) ≤ 2: 중심 보간이 진동 없이 2차 정확")
        end
    end
    scheme = scheme_name == "quick" ? QuickScheme() : (scheme_name == "central" ? CentralScheme() :
        throw(ArgumentError("unknown scheme $(repr(scheme_name)); available: quick, central, auto")))
    cfl = NuriCore.decide_setting!(log, time_table, "cfl"; name="time.cfl") do
        (AUTO_CFL, "명시적 2단 전진의 대류·확산 안정 한계의 절반")
    end
    end_time = NuriCore.decide_setting!(log, time_table, "end_time"; name="time.end_time") do
        longest = maximum(extent)
        viscous_time = length_scale^2 / nu
        value = max(AUTO_FLOW_THROUGHS * longest / reference_velocity, min(viscous_time, 20 * longest / reference_velocity))
        (value, "영역 통과 시간 L/U = $(round(longest / reference_velocity; sigdigits=3)) s의 $(AUTO_FLOW_THROUGHS)배와 점성 시간 중 긴 쪽 (통과 시간 20배 이하). 정상에 먼저 닿으면 멈춤")
    end
    steady_tolerance = NuriCore.decide_setting!(log, time_table, "steady_tolerance"; name="time.steady_tolerance") do
        (AUTO_STEADY_TOLERANCE, "무차원 시간 미분 max|∂u/∂t| L/U² 한계")
    end

    if initial_field !== nothing
        time_table = merge(time_table, Dict{String, Any}("initial" => "previous"))
    end
    initial_name = NuriCore.decide_setting!(log, time_table, "initial"; name="time.initial") do
        if inflow === nothing
            ("rest", "유입 면이 없음: 정지 상태에서 시작")
        else
            ("inflow", "유입 면 $(inflow[4])의 속도를 영역 전체로 늘여 시작: 정지에서 시작하는 것보다 정상에 빨리 닿음 (정상 해는 시작값과 무관)")
        end
    end
    initial_velocity = (0.0, 0.0, 0.0)
    if initial_name == "inflow"
        if inflow === nothing
            throw(ArgumentError("time.initial = \"inflow\" needs an inflow boundary"))
        end
        condition, inflow_axis, inflow_coordinate, _ = inflow
        initial_velocity = x -> condition.velocity(replace_coordinate(x, inflow_axis, inflow_coordinate), 0.0)
    elseif initial_name == "previous"
        if initial_field === nothing
            throw(ArgumentError("time.initial = \"previous\" is only available through the Julia API (initial_field)"))
        end
        initial_velocity = x -> velocity_at(initial_field, x)
    elseif initial_name != "rest"
        throw(ArgumentError("unknown time.initial $(repr(initial_name)); available: rest, inflow, auto"))
    end
    simulation = FlowSimulation(grid, boundaries; nu=nu, density=density, shape=shape, scheme=scheme,
                                cfl=Float64(cfl), reference_velocity=reference_velocity,
                                initial_velocity=initial_velocity)
    status = run_until_steady!(simulation; end_time=Float64(end_time), steady_tolerance=Float64(steady_tolerance),
                               length_scale=length_scale, monitor=monitor)
    if !status.steady
        push!(log, NuriCore.SettingDecision("result.steady", false, :auto,
            "end_time까지 정상에 닿지 않음 (잔차 $(round(status.residual; sigdigits=3))). 비정상 흐름이거나 end_time이 짧음"))
    end
    report = build_report(simulation, shape, get(params, "report", Dict{String, Any}()))
    output = get(params, "output", Dict{String, Any}())
    if haskey(output, "vtk")
        write_flow_vtk(joinpath(base_directory, output["vtk"]), simulation)
    end
    return FlowCaseResult(simulation, log, status, report)
end

replace_coordinate(x, axis, value) = (axis == 1 ? value : x[1], axis == 2 ? value : x[2], axis == 3 ? value : x[3])

# 자동 칸 크기: 몸이 있으면 가장 얇은 변에 칸 16개, 없으면 가장 짧은 영역 변에 칸 32개.
function automatic_cell_size(shape, extent)
    if shape === nothing
        h = minimum(extent) / AUTO_CELLS_ACROSS_DOMAIN
        return (h, "몸이 없음: 가장 짧은 영역 변 $(round(minimum(extent); sigdigits=4)) m에 칸 $(AUTO_CELLS_ACROSS_DOMAIN)개")
    end
    thinnest = minimum(box_extent(bounding_box(shape)))
    h = thinnest / AUTO_CELLS_ACROSS_BODY
    return (h, "몸의 가장 얇은 변 $(round(thinnest; sigdigits=4)) m에 칸 $(AUTO_CELLS_ACROSS_BODY)개 (BDIM 전이 폭 2h가 몸 크기의 1/8)")
end

"""
    fit_grid(lower, upper, h_target, log) -> (StaggeredGrid, adjusted_upper)

다중격자가 여러 층을 쓰도록 칸 수를 8의 배수로 맞춘다.
가장 짧은 변은 길이를 지키고 h를 정한다 (h = L_min / N_min). 다른 변은 칸 수를 반올림하고 위쪽 끝을 옮긴다.
옮긴 길이는 판단 기록에 남긴다.
"""
function fit_grid(lower, upper, h_target::Float64, log::NuriCore.DecisionLog)
    extent = upper .- lower
    shortest_axis = argmin(extent)
    shortest_cells = max(MULTIGRID_BLOCK, MULTIGRID_BLOCK * round(Int, extent[shortest_axis] / h_target / MULTIGRID_BLOCK))
    h = extent[shortest_axis] / shortest_cells
    dims = zeros(Int, 3)
    adjusted_upper = copy(upper)
    for a in 1:3
        cells = extent[a] / h
        rounded = max(MULTIGRID_BLOCK, MULTIGRID_BLOCK * round(Int, cells / MULTIGRID_BLOCK))
        if abs(cells - round(cells)) < 1e-6 && round(Int, cells) % 2 == 0
            rounded = round(Int, cells)
        end
        dims[a] = rounded
        adjusted_upper[a] = lower[a] + rounded * h
        if abs(adjusted_upper[a] - upper[a]) > 1e-9 * max(1.0, abs(upper[a]))
            push!(log, NuriCore.SettingDecision("grid.domain_$(AXIS_NAMES[a])_max", adjusted_upper[a], :auto,
                "칸 수를 다중격자에 맞게 $(rounded)개로 맞추어 위쪽 끝을 $(upper[a]) → $(round(adjusted_upper[a]; sigdigits=6)) m로 옮김"))
        end
    end
    push!(log, NuriCore.SettingDecision("grid.dims", Tuple(dims), :auto,
        "h = $(round(h; sigdigits=4)) m, 칸 $(prod(dims))개"))
    return (StaggeredGrid(Tuple(lower), h, Tuple(dims)), adjusted_upper)
end

function build_report(simulation::FlowSimulation, shape, table::AbstractDict)
    report = Pair{String, Float64}[]
    push!(report, "max_divergence_1_per_s" => max_divergence(simulation))
    if shape !== nothing
        grid = simulation.grid
        margin = Int(get(table, "force_box_margin", 4)) * grid.h
        body_box = bounding_box(shape)
        # 상자가 영역 경계를 넘으면 경계 면에서 자른다. 벽 면의 응력은 상자 면 적분에 들어가므로 몸의 힘만 남는다.
        box_lower = [max(body_box.lo[a] - margin, grid.origin[a]) for a in 1:3]
        box_upper = [min(body_box.hi[a] + margin, domain_upper(grid)[a]) for a in 1:3]
        method = get(table, "force_method", "control_volume")
        if method == "surface"
            pressure_part, viscous_part, _ = surface_force(simulation, shape)
            force = pressure_part .+ viscous_part
        elseif method == "control_volume"
            force = control_volume_force(simulation, box_lower, box_upper)
        else
            throw(ArgumentError("unknown report.force_method $(repr(method)); available: surface, control_volume"))
        end
        for d in 1:3
            push!(report, "force_$(AXIS_NAMES[d])_N" => force[d])
        end
        if haskey(table, "reference_area") && haskey(table, "reference_velocity")
            dynamic = 0.5 * simulation.density * Float64(table["reference_velocity"])^2 * Float64(table["reference_area"])
            for d in 1:3
                push!(report, "force_coefficient_$(AXIS_NAMES[d])" => force[d] / dynamic)
            end
        end
    end
    for probe in get(table, "probes", Any[])
        point = Tuple(Float64.(probe["point"]))
        velocity = velocity_at(simulation, point)
        push!(report, "$(probe["name"])_pressure" => simulation.density * pressure_at(simulation, point))
        for d in 1:3
            push!(report, "$(probe["name"])_u$(AXIS_NAMES[d])" => velocity[d])
        end
    end
    for pair in get(table, "pressure_differences", Any[])
        first = Tuple(Float64.(pair["first"]))
        second = Tuple(Float64.(pair["second"]))
        # 몸 표면 위의 점이면 표면 압력 (유체 쪽 외삽)을 쓴다.
        first_pressure = surface_or_field_pressure(simulation, shape, first)
        second_pressure = surface_or_field_pressure(simulation, shape, second)
        difference = simulation.density * (first_pressure - second_pressure)
        push!(report, String(pair["name"]) => difference)
    end
    return report
end

function surface_or_field_pressure(simulation, shape, point)
    if shape !== nothing && abs(signed_distance(shape, point)) < simulation.grid.h
        return surface_pressure(simulation, shape, point)
    end
    return pressure_at(simulation, point)
end

"""
    run_flow3d_case(case) -> FlowCaseResult

등록된 CLI 솔버 `flow3d`의 실행 함수.
"""
run_flow3d_case(case::NuriCore.Case) = run_flow3d(case.params)

"""
    flow3d_summary(result) -> String

격자, 정상 판정, 보고값, 판단 기록을 사람이 읽는 문자열로 만든다.
"""
function flow3d_summary(result::FlowCaseResult)
    simulation = result.simulation
    lines = String[
        "Grid: $(simulation.grid.dims) cells, h = $(round(simulation.grid.h; sigdigits=4)) m",
        "Steady: $(result.run_status.steady) at t = $(round(result.run_status.time; sigdigits=5)) s after $(result.run_status.steps) steps (residual $(round(result.run_status.residual; sigdigits=3)))",
    ]
    for (name, value) in result.report
        push!(lines, @sprintf("%s = %.6g", name, value))
    end
    push!(lines, "Decisions:")
    push!(lines, NuriCore.decision_report(result.decisions))
    return join(lines, "\n")
end

function __init__()
    NuriCore.register_solver!("flow3d", run_flow3d_case; summary=flow3d_summary)
end
