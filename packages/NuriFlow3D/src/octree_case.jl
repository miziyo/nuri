# 케이스 파일로 옥트리 격자 유동을 푼다 (`[grid] type = "octree"`, 작업 107).
# 정지한 몸 주위 정상·비정상 흐름을 다룬다. 움직이는 몸은 아직 균일 격자 풀이기만 쓴다.

const AUTO_OCTREE_LEVELS = 3
const AUTO_BAND_CELLS = 4

"""
    run_flow3d_octree(params; base_directory=".", log=DecisionLog(), monitor=nothing) -> FlowCaseResult

`[grid] type = "octree"` 케이스. 표 (균일 격자 케이스와 같은 키에 더해):

- `[grid]`: `cell_size` (몸 근처 가장 가는 칸 h, m 또는 "auto"), `levels` (뿌리 칸 = h × 2^levels, 기본 3),
  `band_cells` (몸 둘레에 가장 가는 칸을 몇 겹 둘지, 기본 4),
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
    fine_size = Float64(NuriCore.decide_setting!(log, grid_table, "cell_size"; name="grid.cell_size") do
        automatic_cell_size(shape, extent)
    end)
    levels = Int(NuriCore.decide_setting!(log, grid_table, "levels"; name="grid.levels") do
        (AUTO_OCTREE_LEVELS, "뿌리 칸 = 가장 가는 칸 × 2^$(AUTO_OCTREE_LEVELS): 몸에서 먼 곳은 칸이 8배 크다")
    end)
    band = Float64(NuriCore.decide_setting!(log, grid_table, "band_cells"; name="grid.band_cells") do
        (AUTO_BAND_CELLS, "몸 둘레 가장 가는 칸 $(AUTO_BAND_CELLS)겹: BDIM 전이층 (2h)과 표면 힘 표본점 (3h)이 모두 가는 칸에 든다")
    end)
    root_size = fine_size * 2^levels
    root_dims = ntuple(a -> max(1, round(Int, extent[a] / root_size)), 3)
    adjusted_upper = [lower[a] + root_dims[a] * root_size for a in 1:3]
    for a in 1:3
        if abs(adjusted_upper[a] - upper[a]) > 1e-9 * max(1.0, abs(upper[a]))
            push!(log, NuriCore.SettingDecision("grid.domain_$(AXIS_NAMES[a])_max", adjusted_upper[a], :auto,
                "뿌리 칸 수를 $(root_dims[a])개로 맞추어 위쪽 끝을 $(upper[a]) → $(round(adjusted_upper[a]; sigdigits=6)) m로 옮김"))
        end
    end
    tree = Octree(Tuple(lower), root_size, root_dims)
    for box in get(grid_table, "refine_boxes", Any[])
        box_size = Float64(box["cell_size"])
        box_level = clamp(round(Int, log2(root_size / box_size)), 0, levels)
        refine_box!(tree, Tuple(Float64.(box["lower"])), Tuple(Float64.(box["upper"])); level=box_level)
    end
    if shape !== nothing
        refine_near_body(tree, shape; max_level=levels, band_cells=band)
    end
    mesh = OctreeFlowMesh(tree)
    push!(log, NuriCore.SettingDecision("grid.cells", cell_count(mesh), :auto,
        "옥트리 잎 칸 $(cell_count(mesh))개 (가장 가는 h = $(round(fine_size; sigdigits=4)) m, 뿌리 h = $(round(root_size; sigdigits=4)) m)"))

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
            ("quick", "칸 Péclet 수 U h/ν = $(round(peclet; sigdigits=3)) > 2: 옥트리 격자에서는 선형 풍상 보간 (QUICK 자리)")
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
        longest = maximum(extent)
        value = max(AUTO_FLOW_THROUGHS * longest / reference_velocity, min(length_scale^2 / nu, 20 * longest / reference_velocity))
        (value, "영역 통과 시간의 $(AUTO_FLOW_THROUGHS)배와 점성 시간 중 긴 쪽. 정상에 먼저 닿으면 멈춤")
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
    simulation = OctreeFlowSimulation(mesh, boundaries; nu=nu, density=density, shape=shape, scheme=scheme,
                                      cfl=Float64(cfl), reference_velocity=reference_velocity, initial_velocity=initial_velocity)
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
        status = run_until_steady!(simulation; end_time=Float64(end_time), steady_tolerance=Float64(steady_tolerance),
                                   length_scale=length_scale, monitor=monitor)
        if !status.steady
            push!(log, NuriCore.SettingDecision("result.steady", false, :auto,
                "end_time까지 정상에 닿지 않음 (잔차 $(round(status.residual; sigdigits=3)))"))
        end
    else
        if shape !== nothing
            box_lower, box_upper = octree_force_box(shape, report_table, fine_size)
            recorder = OctreeForceRecorder(simulation, box_lower, box_upper)
        end
        transient_monitor = monitor === nothing ? nothing : (current -> monitor(current, NaN))
        progress = run_transient!(simulation; end_time=Float64(end_time), recorder=recorder, monitor=transient_monitor)
        status = (steady=false, time=progress.time, steps=progress.steps, residual=NaN)
    end
    statistics_start = Float64(get(time_table, "statistics_start", 0.0))
    report = build_octree_report(simulation, shape, report_table, fine_size; recorder=recorder, statistics_start=statistics_start)
    output = get(params, "output", Dict{String, Any}())
    if haskey(output, "history")
        if recorder === nothing
            throw(ArgumentError("output.history needs time.mode = \"transient\" and a body"))
        end
        write_force_history(joinpath(base_directory, output["history"]), recorder, simulation, report_table)
    end
    return FlowCaseResult(simulation, log, status, report, recorder)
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
