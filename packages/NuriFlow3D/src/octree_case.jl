# 케이스 파일로 옥트리 격자 유동을 푼다 (`[grid] type = "octree"`, 작업 107).
# 정지한 몸 주위 정상·비정상 흐름을 다룬다. 움직이는 몸은 아직 균일 격자 풀이기만 쓴다.

const AUTO_OCTREE_LEVELS = 3
const AUTO_BAND_CELLS = 4

"""
    run_flow3d_octree(params; base_directory=".", log=DecisionLog(), monitor=nothing) -> FlowCaseResult

`[grid] type = "octree"` 케이스. 표 (균일 격자 케이스와 같은 키에 더해):

- `[grid]`: `cell_size` (몸 근처 가장 가는 칸 h, m 또는 "auto"), `cells_across_body` (몸의 가장 얇은 변에 둘 칸 수, 자동: 32, 24, 16),
  `max_hours` (자동으로 고를 때 예상 계산 시간의 한계, 기본 0.5시간), `levels` (뿌리 칸 = h × 2^levels, 자동: 3이나 4),
  `band_cells` (몸 둘레에 가장 가는 칸을 몇 겹 둘지, 기본 4),
  `body_surface` ("cut": 몸의 표면으로 칸을 자른다, 2차 정확. "smooth": 표면을 두 칸 폭으로 번지게 한다 (BDIM), 1차 정확.
  자동: 쓸 수 있으면 cut),
  `[[grid.refine_boxes]]` (`lower`, `upper`, `cell_size`): 후류처럼 사용자가 더 잘게 나눌 상자.

뿌리 칸으로 영역을 덮고, 상자와 몸 근처를 나눈 뒤 2:1 균형을 맞춘다. 영역 위쪽 끝은 뿌리 칸 수에 맞춰 옮긴다.
보고값은 균일 격자 케이스와 같다 (검사 체적 힘, 힘 계수, 탐침, 압력 차이) + `cells` (칸 수).
"""
function run_flow3d_octree(params::AbstractDict; base_directory::AbstractString=".",
                           log::NuriCore.DecisionLog=NuriCore.DecisionLog(), monitor=nothing)
    fluid = get(params, "fluid", Dict{String, Any}())
    if !haskey(fluid, "viscosity")
        throw(ArgumentError("flow3d needs [fluid] viscosity (kinematic, m^2/s)"))
    end
    nu = Float64(fluid["viscosity"])
    density = Float64(get(fluid, "density", 1.0))
    domain = params["domain"]
    lower = Float64.(domain["lower"])
    upper = Float64.(domain["upper"])
    extent = upper .- lower
    if any(extent .<= 0)
        throw(ArgumentError("domain upper must be larger than lower, got $(lower) .. $(upper)"))
    end
    if haskey(params, "motion")
        throw(ArgumentError("grid.type = \"octree\" does not support moving bodies yet; use grid.type = \"uniform\""))
    end
    shape = haskey(params, "geometry") ? shape_from_table(params["geometry"]; base_directory=base_directory, log=log) : nothing
    grid_table = get(params, "grid", Dict{String, Any}())
    band = Float64(NuriCore.decide_setting!(log, grid_table, "band_cells"; name="grid.band_cells") do
        (AUTO_BAND_CELLS, "몸 둘레 가장 가는 칸 $(AUTO_BAND_CELLS)겹: BDIM 전이층 (2h)과 표면 힘 표본점 (3h)이 모두 가는 칸에 든다")
    end)
    boxes = get(grid_table, "refine_boxes", Any[])
    fine_size = octree_fine_size!(log, params, shape, lower, upper, nu, band, boxes)
    across = shape === nothing ? 0.0 : minimum(box_extent(bounding_box(shape))) / fine_size
    levels = Int(NuriCore.decide_setting!(log, grid_table, "levels"; name="grid.levels") do
        count = automatic_octree_levels(across)
        (count, "뿌리 칸 = 가장 가는 칸 × 2^$(count): 몸에서 먼 곳은 칸이 $(2^count)배 크다")
    end)
    warn_coarse_body!(log, shape, fine_size)
    root_size = fine_size * 2^levels
    root_dims = octree_root_dims(extent, root_size)
    adjusted_upper = [lower[a] + root_dims[a] * root_size for a in 1:3]
    for a in 1:3
        if abs(adjusted_upper[a] - upper[a]) > 1e-9 * max(1.0, abs(upper[a]))
            push!(log, NuriCore.SettingDecision("grid.domain_$(AXIS_NAMES[a])_max", adjusted_upper[a], :auto,
                "뿌리 칸 수를 $(root_dims[a])개로 맞추어 위쪽 끝을 $(upper[a]) → $(round(adjusted_upper[a]; sigdigits=6)) m로 옮김"))
        end
    end

    lower_conditions, upper_conditions, reference_velocity, inflow = octree_boundaries(params, lower, adjusted_upper)
    boundaries = DomainBoundaries(Tuple(lower_conditions), Tuple(upper_conditions))
    cuts_body = choose_body_surface!(log, params, shape, boundaries, lower, adjusted_upper)
    if cuts_body
        region = cut_body_region(shape, boundaries, lower, adjusted_upper)
        tree = cut_body_octree(region, fine_size, levels, band, boxes)
    else
        mesh = OctreeFlowMesh(first(build_flow_tree(lower, extent, fine_size, levels, band, boxes, shape)))
    end

    time_table = get(params, "time", Dict{String, Any}())
    mode = NuriCore.decide_setting!(log, time_table, "mode"; name="time.mode") do
        ("steady", "몸이 움직이지 않음: 정상 상태까지 풀고 그 해를 보고한다")
    end
    if mode != "steady" && mode != "transient"
        throw(ArgumentError("unknown time.mode $(repr(mode)); available: steady, transient, auto"))
    end
    length_scale = shape === nothing ? minimum(extent) : minimum(box_extent(bounding_box(shape)))
    scheme_name = NuriCore.decide_setting!(log, time_table, "scheme"; name="time.scheme") do
        peclet = reference_velocity * fine_size / nu
        if peclet > 2
            ("quick", "칸 Péclet 수 U h/ν = $(round(peclet; sigdigits=3)) > 2: QUICK (상류 쪽 3점 보간)")
        else
            ("central", "칸 Péclet 수 U h/ν = $(round(peclet; sigdigits=3)) ≤ 2: 중심 보간")
        end
    end
    scheme = scheme_name == "quick" ? QuickScheme() : (scheme_name == "central" ? CentralScheme() :
        throw(ArgumentError("unknown scheme $(repr(scheme_name)); available: quick, central, auto")))
    cfl = NuriCore.decide_setting!(log, time_table, "cfl"; name="time.cfl") do
        (AUTO_CFL, "명시적 2단 전진의 대류·확산 안정 한계의 절반 (가장 작은 칸 기준)")
    end
    end_time = NuriCore.decide_setting!(log, time_table, "end_time"; name="time.end_time") do
        (automatic_end_time(extent, length_scale, reference_velocity, nu), "영역 통과 시간의 $(AUTO_FLOW_THROUGHS)배와 점성 시간 중 긴 쪽. 정상에 먼저 닿으면 멈춤")
    end
    steady_tolerance = NuriCore.decide_setting!(log, time_table, "steady_tolerance"; name="time.steady_tolerance") do
        (AUTO_STEADY_TOLERANCE, "무차원 시간 미분 max|∂u/∂t| L/U² 한계")
    end
    initial_name = NuriCore.decide_setting!(log, time_table, "initial"; name="time.initial") do
        inflow === nothing ? ("rest", "유입 면이 없음: 정지 상태에서 시작") : ("inflow", "유입 면 $(inflow[4])의 속도를 영역 전체로 늘여 시작")
    end
    initial_velocity = (0.0, 0.0, 0.0)
    if initial_name == "inflow"
        if inflow === nothing
            throw(ArgumentError("time.initial = \"inflow\" needs an inflow boundary"))
        end
        condition, inflow_axis, inflow_coordinate, _ = inflow
        initial_velocity = x -> condition.velocity(replace_coordinate(x, inflow_axis, inflow_coordinate), 0.0)
    elseif initial_name != "rest"
        throw(ArgumentError("unknown time.initial $(repr(initial_name)); available: rest, inflow, auto"))
    end
    if cuts_body
        simulation = InternalOctreeSimulation(region, tree; nu=nu, density=density, scheme=scheme, cfl=Float64(cfl), reference_velocity=reference_velocity,
                                              reference_length=length_scale)
        start_body_flow!(simulation, initial_velocity)
    else
        simulation = OctreeFlowSimulation(mesh, boundaries; nu=nu, density=density, shape=shape, scheme=scheme,
                                          cfl=Float64(cfl), reference_velocity=reference_velocity, initial_velocity=initial_velocity)
    end
    cells = cuts_body ? count(simulation.grid.active_cells) : cell_count(mesh)
    push!(log, NuriCore.SettingDecision("grid.cells", cells, :auto,
        "옥트리 잎 칸 $(cells)개 (가장 가는 h = $(round(fine_size; sigdigits=4)) m, 뿌리 h = $(round(root_size; sigdigits=4)) m)"))
    report_table = get(params, "report", Dict{String, Any}())
    force_method = get(report_table, "force_method", "control_volume")
    if force_method != "control_volume"
        throw(ArgumentError("octree grid supports only report.force_method = \"control_volume\" (got $(repr(force_method)))"))
    end
    output_table = get(params, "output", Dict{String, Any}())
    if haskey(output_table, "vtk")
        throw(ArgumentError("output.vtk is not supported on the octree grid yet; use output.history or grid.type = \"uniform\""))
    end
    recorder = nothing
    if mode == "steady"
        limits = cuts_body ? (;) : (length_scale=length_scale,)
        status = run_until_steady!(simulation; end_time=Float64(end_time), steady_tolerance=Float64(steady_tolerance), monitor=monitor, limits...)
        if !status.steady
            push!(log, NuriCore.SettingDecision("result.steady", false, :auto,
                "end_time까지 정상에 닿지 않음 (잔차 $(round(status.residual; sigdigits=3)))"))
        end
    else
        if cuts_body
            recorder = BodyForceRecorder(simulation, BodyForceBox(simulation, shape, force_box_margin(report_table, simulation)))
        elseif shape !== nothing
            box_lower, box_upper = octree_force_box(shape, report_table, fine_size)
            recorder = OctreeForceRecorder(simulation, box_lower, box_upper)
        end
        transient_monitor = monitor === nothing ? nothing : (current -> monitor(current, NaN))
        progress = run_transient!(simulation; end_time=Float64(end_time), recorder=recorder, monitor=transient_monitor)
        status = (steady=false, time=progress.time, steps=progress.steps, residual=NaN)
    end
    statistics_start = Float64(get(time_table, "statistics_start", 0.0))
    report = cuts_body ? body_flow_report(simulation, shape, report_table; recorder=recorder, statistics_start=statistics_start) :
             build_octree_report(simulation, shape, report_table, fine_size; recorder=recorder, statistics_start=statistics_start)
    output = get(params, "output", Dict{String, Any}())
    if haskey(output, "history")
        if recorder === nothing
            throw(ArgumentError("output.history needs time.mode = \"transient\" and a body"))
        end
        write_force_history(joinpath(base_directory, output["history"]), recorder, simulation, report_table)
    end
    return FlowCaseResult(simulation, log, status, report, recorder)
end

"""
    octree_fine_size!(log, params, shape, lower, upper, nu, band, boxes) -> Float64

가장 가는 칸 h (m)를 정한다. 사용자가 `cell_size`나 `cells_across_body`를 적었으면 그대로 쓴다.
둘 다 자동이면 예상 계산 시간이 `max_hours` 안인 가장 가는 칸을 고르고 (`choose_cells_across`), 고른 값과 이유, 예상 시간을 기록한다.
예상 시간이 1분을 넘으면 계산 전에 화면에도 알린다.
"""
function octree_fine_size!(log::NuriCore.DecisionLog, params::AbstractDict, shape, lower, upper, nu::Real, band::Real, boxes)
    grid_table = get(params, "grid", Dict{String, Any}())
    extent = upper .- lower
    if !NuriCore.is_auto_value(get(grid_table, "cell_size", "auto")) || shape === nothing
        size = Float64(NuriCore.decide_setting!(log, grid_table, "cell_size"; name="grid.cell_size") do
            automatic_cell_size(shape, extent)
        end)
        if size <= 0
            throw(ArgumentError("grid.cell_size must be positive, got $(size)"))
        end
        return size
    end
    thinnest = minimum(box_extent(bounding_box(shape)))
    _, _, velocity, _ = octree_boundaries(params, lower, upper)
    time_table = get(params, "time", Dict{String, Any}())
    raw_cfl = get(time_table, "cfl", "auto")
    cfl = NuriCore.is_auto_value(raw_cfl) ? AUTO_CFL : Float64(raw_cfl)
    duration = expected_duration(time_table, extent, thinnest, velocity, nu)
    raw_levels = get(grid_table, "levels", "auto")
    hours_for = function (across)
        levels = NuriCore.is_auto_value(raw_levels) ? automatic_octree_levels(across) : Int(raw_levels)
        tree, _, _ = build_flow_tree(lower, extent, thinnest / across, levels, band, boxes, shape)
        return estimated_hours(length(tree.leaves), thinnest / across, duration, velocity, nu, cfl)
    end
    hours = 0.0
    across = Float64(if NuriCore.is_auto_value(get(grid_table, "cells_across_body", "auto"))
        max_hours = Float64(NuriCore.decide_setting!(log, grid_table, "max_hours"; name="grid.max_hours") do
            (AUTO_MAX_HOURS, "예상 계산 시간의 한계 (시간). 늘리면 더 가는 칸을 고를 수 있다")
        end)
        if max_hours <= 0
            throw(ArgumentError("grid.max_hours must be positive, got $(max_hours)"))
        end
        NuriCore.decide_setting!(log, grid_table, "cells_across_body"; name="grid.cells_across_body") do
            chosen, hours, skipped = choose_cells_across(hours_for, max_hours)
            reason = "예상 계산 시간 약 $(duration_text(hours))"
            if skipped === nothing
                reason *= ". 원기둥에서 항력과 양력을 확인한 칸 수다"
            else
                reason *= ". 칸 $(skipped[1])개는 약 $(duration_text(skipped[2]))이 걸려 한계 ($(duration_text(max_hours)))보다 길다"
            end
            if hours > max_hours
                reason *= ". 고른 칸도 한계보다 길지만 이보다 굵게 하지 않는다"
            end
            (chosen, reason)
        end
    else
        given = NuriCore.decide_setting!(() -> nothing, log, grid_table, "cells_across_body"; name="grid.cells_across_body")
        if given <= 0
            throw(ArgumentError("grid.cells_across_body must be positive, got $(given)"))
        end
        hours = hours_for(given)
        given
    end)
    if hours > 1 / 60
        @info "예상 계산 시간 약 $(duration_text(hours)) (몸의 가장 얇은 변에 칸 $(round(across; sigdigits=3))개). 바꾸려면 [grid]의 cells_across_body나 max_hours를 적는다."
    end
    size = thinnest / across
    push!(log, NuriCore.SettingDecision("grid.cell_size", size, :auto, "몸의 가장 얇은 변 $(round(thinnest; sigdigits=4)) m에 칸 $(round(across; sigdigits=3))개"))
    return size
end

# `[boundary]` 표를 읽는다: 아래쪽·위쪽 조건, 기준 속도 (가장 빠른 경계 속도), 첫 유입 면.
function octree_boundaries(params::AbstractDict, lower, adjusted_upper)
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
            reject_periodic(condition, "grid.type = \"octree\"")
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
    return (lower_conditions, upper_conditions, reference_velocity, inflow)
end

# 예상 시간을 재는 데 쓰는 풀 시간 (s). 정상 해석은 보통 end_time 전에 멈춘다.
function expected_duration(time_table::AbstractDict, extent, length_scale::Real, velocity::Real, nu::Real)
    raw = get(time_table, "end_time", "auto")
    end_time = NuriCore.is_auto_value(raw) ? automatic_end_time(extent, length_scale, velocity, nu) : Float64(raw)
    if get(time_table, "mode", "auto") == "transient"
        return end_time
    end
    return min(end_time, STEADY_FLOW_THROUGHS * maximum(extent) / velocity)
end

# 자동 끝 시각: 영역 통과 시간의 배수와 점성 시간 중 긴 쪽.
function automatic_end_time(extent, length_scale::Real, velocity::Real, nu::Real)
    longest = maximum(extent)
    return max(AUTO_FLOW_THROUGHS * longest / velocity, min(length_scale^2 / nu, 20 * longest / velocity))
end

# 힘 상자: 몸 상자를 `force_box_margin` 칸 (가장 가는 칸)만큼 넓힌다. 중심이 상자 안인 칸의 합집합이 검사 체적이다.
function octree_force_box(shape, table::AbstractDict, fine_size::Float64)
    margin = Int(get(table, "force_box_margin", 4)) * fine_size
    body_box = bounding_box(shape)
    return ([body_box.lo[a] - margin for a in 1:3], [body_box.hi[a] + margin for a in 1:3])
end

function build_octree_report(simulation::OctreeFlowSimulation, shape, table::AbstractDict, fine_size::Float64;
                             recorder=nothing, statistics_start::Float64=0.0)
    report = Pair{String, Float64}[]
    push!(report, "cells" => Float64(cell_count(simulation.mesh)))
    push!(report, "max_divergence_1_per_s" => max_divergence(simulation))
    dynamic = dynamic_force_scale(simulation, table)
    if shape !== nothing && recorder === nothing
        box_lower, box_upper = octree_force_box(shape, table, fine_size)
        force = control_volume_force(simulation, box_lower, box_upper)
        push_force_report!(report, force, dynamic)
    end
    if recorder !== nothing && !isempty(recorder.times)
        push_transient_report!(report, recorder, table, dynamic, "control_volume", statistics_start)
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
        first_pressure = octree_surface_or_field_pressure(simulation, shape, first, fine_size)
        second_pressure = octree_surface_or_field_pressure(simulation, shape, second, fine_size)
        push!(report, String(pair["name"]) => simulation.density * (first_pressure - second_pressure))
    end
    return report
end

# 몸 표면 위 점은 유체 쪽 두 점 (1.5h, 3h)의 압력으로 선형 외삽한다 (균일 격자 `surface_pressure`와 같은 식).
function octree_surface_or_field_pressure(simulation::OctreeFlowSimulation, shape, point, h::Float64)
    if shape === nothing || abs(signed_distance(shape, point)) >= h
        return pressure_at(simulation, point)
    end
    normal = distance_gradient(shape, point, h / 4)
    distance = signed_distance(shape, point)
    surface = (point[1] - distance * normal[1], point[2] - distance * normal[2], point[3] - distance * normal[3])
    first = SURFACE_SAMPLE_FIRST * h
    second = SURFACE_SAMPLE_SECOND * h
    p_first = pressure_at(simulation, offset_point(surface, normal, first))
    p_second = pressure_at(simulation, offset_point(surface, normal, second))
    return (second * p_first - first * p_second) / (second - first)
end
