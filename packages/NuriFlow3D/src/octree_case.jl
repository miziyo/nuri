# 케이스 파일로 옥트리 격자 유동을 푼다 (`[grid] type = "octree"`, 작업 107).
# 정지한 몸 주위 정상·비정상 흐름을 다룬다. 움직이는 몸은 아직 균일 격자 풀이기만 쓴다.

const AUTO_OCTREE_LEVELS = 3
const AUTO_BAND_CELLS = 4

function prepare_octree_case(params::AbstractDict; base_directory::AbstractString=".",
                           log::NuriCore.DecisionLog=NuriCore.DecisionLog())
    fluid = get(params, "fluid", Dict{String, Any}())
    if !haskey(fluid, "viscosity")
        throw(ArgumentError("flow3d needs [fluid] viscosity (kinematic, m^2/s)"))
    end
    # 값의 크기로 단위를 추정하거나 자동 변환하지 않는다.
    for table in (params, get(params,"case",Dict()), fluid, get(params,"domain",Dict()),
                  get(params,"grid",Dict()), get(params,"time",Dict()), get(params,"report",Dict()))
        get(table,"units","SI") == "SI" || throw(ArgumentError("flow3d expects SI units (m, s, kg)"))
    end
    for (table, names) in (("fluid", ("viscosity","density")), ("report", ("reference_area","reference_length","reference_velocity")),
                          ("time", ("cfl","end_time","steady_tolerance")), ("grid", ("cell_size","band_cells","levels")))
        section = get(params,table,Dict())
        for key in names
            haskey(section,key) || continue
            value = section[key]
            if value == "auto" && table in ("time","grid")
                continue
            end
            value isa Real && !(value isa Bool) && isfinite(value) ||
                throw(ArgumentError("$table.$key must be a finite SI number"))
        end
    end
    nu = Float64(fluid["viscosity"])
    density = Float64(get(fluid, "density", 1.0))
    check_flow_scales(params,nu,density)
    lower,upper,extent = checked_flow_domain(params)
    if haskey(params, "motion")
        throw(ArgumentError("grid.type = \"octree\" does not support moving bodies yet; use grid.type = \"uniform\""))
    end
    shape = haskey(params, "geometry") ? shape_from_table(params["geometry"]; base_directory=base_directory) : nothing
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
    if levels < 0 || levels >= 8 * sizeof(Int) - 1
        throw(ArgumentError("grid.levels is outside the grid index range"))
    end
    if !isfinite(band) || band < 0 || !isfinite(fine_size) || fine_size <= 0
        throw(ArgumentError("grid needs finite, positive cell_size and nonnegative band_cells"))
    end
    get(grid_table,"type","octree") == "octree" || throw(ArgumentError("requires grid.type=octree"))
    wall = get(grid_table, "wall_model", "cell_bdim")
    if wall ∉ ("cell_bdim", "linear_shear", "balanced_shear", "face_bdim")
        throw(ArgumentError("unknown grid.wall_model"))
    end
    if wall != "cell_bdim" && shape === nothing
        throw(ArgumentError("experimental wall models require a body"))
    end
    timing = get(grid_table, "gradient_time", "legacy")
    if timing ∉ ("legacy", "stage")
        throw(ArgumentError("grid.gradient_time must be legacy or stage"))
    end
    method = get(grid_table,"inflow_quadrature","midpoint")
    method in ("midpoint","integrated") || throw(ArgumentError("grid.inflow_quadrature must be midpoint or integrated"))
    quadrature = Symbol(method)
    pressure_method = get(grid_table,"pressure_scheme","two_point")
    if pressure_method ∉ ("two_point","grouped","paired")
        throw(ArgumentError("grid.pressure_scheme must be two_point, grouped or paired"))
    end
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
        isfinite(box_size) && box_size > 0 || throw(ArgumentError("refinement cell_size must be positive in m"))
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
    for key in keys(boundary_table)
        key in ("x_min","x_max","y_min","y_max","z_min","z_max") || throw(ArgumentError("unknown boundary $key"))
    end
    lower_conditions = BoundaryCondition[]
    upper_conditions = BoundaryCondition[]
    reference_velocity = 0.0
    inflow = nothing
    for axis in 1:3
        for side in (:lower, :upper)
            key = AXIS_NAMES[axis] * (side == :lower ? "_min" : "_max")
            entry = get(boundary_table, key, "wall")
            if entry isa AbstractDict
                haskey(entry,"axis") && throw(ArgumentError("boundary axis is set by $key"))
                if haskey(entry,"profile_axes") && get(entry,"type","") != "inflow_parabolic"
                    throw(ArgumentError("profile_axes requires inflow_parabolic"))
                end
            end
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
        if varying_inflow(boundaries)
            return ("transient", "유입 속도가 시간에 따라 변하므로 시간 이력을 계산합니다.")
        end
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
    statistics_start = checked_statistics_start(time_table, end_time)
    if haskey(time_table, "statistics_start") && (mode != "transient" || shape === nothing)
        throw(ArgumentError("time.statistics_start에는 물체가 있는 비정상 해석이 필요합니다."))
    end
    statistics_end = haskey(time_table, "statistics_start") ? Float64(end_time) : Inf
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
    0 < cfl <= 1 || throw(ArgumentError("time.cfl must be in (0,1]"))
    steady_tolerance > 0 || throw(ArgumentError("steady_tolerance must be positive"))
    report_table = get(params,"report",Dict{String,Any}())
    if wall_reconstruction(report_table) != "standard" && shape === nothing
        throw(ArgumentError("wall reconstruction requires a body"))
    end
    force_method = get(report_table,"force_method","control_volume")
    force_method in ("control_volume","heun_balance") ||
        throw(ArgumentError("octree force_method must be control_volume or heun_balance"))
    output = get(params,"output",Dict{String,Any}())
    haskey(output,"vtk") && throw(ArgumentError("octree VTK output is not supported"))
    format = get(output,"history_format","standard")
    format in ("standard","coefficients") || throw(ArgumentError("unknown output.history_format"))
    if haskey(output,"history") || force_method == "heun_balance"
        mode == "transient" && shape !== nothing || throw(ArgumentError("force history needs a transient body"))
    end
    if haskey(output,"history")
        output["history"] isa AbstractString && !isempty(strip(output["history"])) ||
            throw(ArgumentError("output.history requires a file name"))
    end
    if format == "coefficients"
        # 계수 이력에서 CD, CL, CZ는 고정된 직교 축을 가리킨다.
        for (key,axis) in (("drag_axis","x"),("lift_axis","y"))
            get(report_table,key,axis) == axis || throw(ArgumentError("$key must be $axis for coefficient history"))
        end
        haskey(output,"history") && force_method == "heun_balance" ||
            throw(ArgumentError("coefficient history needs output.history and heun_balance"))
        all(k -> haskey(report_table,k), ("reference_area","reference_velocity")) ||
            throw(ArgumentError("coefficient history needs reference_area (m²) and reference_velocity (m/s)"))
    end
    options = (; nu, density, shape, scheme, wall_model=Symbol(wall), gradient_time=Symbol(timing),
               inflow_quadrature=quadrature, pressure_scheme=Symbol(pressure_method),
               cfl=Float64(cfl), reference_velocity, initial_velocity)
    return (; mesh, boundaries, options, shape, fine_size, mode, end_time, steady_tolerance,
            length_scale, report_table, output, force_method, format, statistics_start, statistics_end,
            root_dims, root_size, upper, adjusted_upper, initial_name, scheme_name)
end

function make_octree_recorder(simulation, lower, upper, method)
    method == "heun_balance" && return HeunOctreeRecorder(simulation, lower, upper)
    return OctreeForceRecorder(simulation, lower, upper)
end

# 기준 면적(m²)과 속도(m/s)를 사용한다. 간격은 단계 중앙 시각에서 역산하지 않는다.
function write_octree_coefficients(path, recorder::HeunOctreeRecorder, scale)
    open(path,"w") do io
        println(io,"step,t_mid_s,dt_s,CD,CL,CZ,iters")
        for i in eachindex(recorder.times)
            c = recorder.forces[i] .* inv(scale)
            println(io,join((i,recorder.times[i],recorder.intervals[i],c...,recorder.iterations[i]),","))
        end
    end
end

# 격자만 생성한다. 안정 시간 간격은 속도가 증가하면 작아질 수 있다.
function octree_plan(params)
    get(get(params,"grid",Dict()),"type","uniform") == "octree" ||
        throw(ArgumentError("plan supports flow3d octree only"))
    c = prepare_octree_case(params)
    h = minimum(c.mesh.sizes)
    u = c.options.reference_velocity
    dt = c.options.cfl / (3*(u/sqrt(3.0))/h + 6*c.options.nu/h^2)
    data = Dict{String,Any}("cells"=>cell_count(c.mesh), "faces"=>face_count(c.mesh),
        "root_dims"=>collect(c.root_dims), "root_h_m"=>c.root_size, "fine_h_m"=>h,
        "requested_upper_m"=>collect(c.upper), "actual_upper_m"=>c.adjusted_upper,
        "end_s"=>c.end_time, "mode"=>c.mode, "scheme"=>c.scheme_name, "initial"=>c.initial_name,
        "cfl"=>c.options.cfl, "dt_ceiling_s"=>dt, "steps_at_dt_ceiling"=>ceil(Int,c.end_time/dt),
        "note"=>"격자만 생성. 전 구간 기준 단계 수이며 속도 증가 또는 정상 조기 종료에 따라 달라집니다.",
        "inflow_quadrature"=>String(c.options.inflow_quadrature), "force_method"=>c.force_method)
    if c.options.wall_model !== :cell_bdim
        data["wall_model"] = String(c.options.wall_model)
    end
    if c.options.gradient_time === :stage
        data["gradient_time"] = "stage"
    end
    if c.options.pressure_scheme===:grouped
        data["pressure_scheme"]="grouped"
        data["pressure_note"]="실험용 2:1 묶음 보정. 부분 차단면은 기존 두 점 방식을 사용합니다."
    elseif c.options.pressure_scheme === :paired
        data["pressure_scheme"] = "paired"
        data["pressure_note"] = "실험용 2:1 대각선 쌍 보정. 동차 경계에서 수정 메트릭만 수축합니다."
    end
    scale = dynamic_force_scale(c.options,c.report_table)
    scale === nothing || (data["force_scale_N"] = scale)
    return data
end

"""
    run_flow3d_octree(params; base_directory=".", log=DecisionLog(), monitor=nothing) -> FlowCaseResult

`[grid] type = "octree"` 케이스. 표 (균일 격자 케이스와 같은 키에 더해):

- `[grid]`: `cell_size` (몸 근처 가장 가는 칸 h, m 또는 "auto"), `levels` (뿌리 칸 = h × 2^levels, 기본 3),
  `band_cells` (몸 둘레에 가장 가는 칸을 몇 겹 둘지, 기본 4),
  `[[grid.refine_boxes]]` (`lower`, `upper`, `cell_size`): 후류처럼 사용자가 더 잘게 나눌 상자.

뿌리 칸으로 영역을 덮고, 상자와 몸 근처를 나눈 뒤 2:1 균형을 맞춘다. 영역 위쪽 끝은 뿌리 칸 수에 맞춰 옮긴다.
비정상 물체의 report.force_method="heun_balance"는 예측·보정 충격량을 합하고,
양 끝의 완전 고체 면적이 일치하는 축은 해당 외부 면의 압력 하중을 빼고 계산한다.
output.history_format="coefficients"는 이 방법에서만 쓰며 CD, CL, CZ 순서가 +x, +y, +z로 고정된다.
기본 control_volume 방법과 기본 CSV 형식은 종전과 같다.
보고값은 균일 격자 케이스와 같다 (검사 체적 힘, 힘 계수, 탐침, 압력 차이) + `cells` (칸 수).
"""
function run_flow3d_octree(params::AbstractDict; base_directory::AbstractString=".",
                           log::NuriCore.DecisionLog=NuriCore.DecisionLog(), monitor=nothing)
    cfg = prepare_octree_case(params; base_directory, log)
    (; shape, fine_size, mode, end_time, steady_tolerance, length_scale, report_table, output,
       force_method, format, statistics_start, statistics_end) = cfg
    simulation = OctreeFlowSimulation(cfg.mesh, cfg.boundaries; cfg.options...)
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
            recorder = make_octree_recorder(simulation, box_lower, box_upper, force_method)
        end
        transient_monitor = monitor === nothing ? nothing : (current -> monitor(current, NaN))
        progress = run_transient!(simulation; end_time=Float64(end_time), recorder=recorder, monitor=transient_monitor)
        status = (steady=false, time=progress.time, steps=progress.steps, residual=NaN)
    end
    report = build_octree_report(simulation, shape, report_table, fine_size; recorder=recorder, statistics_start=statistics_start, statistics_end=statistics_end)
    if haskey(output, "history")
        path = joinpath(base_directory,output["history"])
        if format == "coefficients"
            write_octree_coefficients(path, recorder, dynamic_force_scale(simulation,report_table))
        else
            write_force_history(path, recorder, simulation, report_table)
        end
    end
    return FlowCaseResult(simulation, log, status, report, recorder)
end

# 힘 상자: 몸 상자를 `force_box_margin` 칸 (가장 가는 칸)만큼 넓힌다. 중심이 상자 안인 칸의 합집합이 검사 체적이다.
function octree_force_box(shape, table::AbstractDict, fine_size::Float64)
    margin = Int(get(table, "force_box_margin", 4)) * fine_size
    body_box = bounding_box(shape)
    return ([body_box.lo[a] - margin for a in 1:3], [body_box.hi[a] + margin for a in 1:3])
end

function wall_reconstruction(table)
    method = get(table,"wall_reconstruction","standard")
    if method ∉ ("standard","fluid_fit","constrained_fit")
        throw(ArgumentError("report.wall_reconstruction must be standard, fluid_fit or constrained_fit"))
    end
    return method
end

function build_octree_report(simulation::OctreeFlowSimulation, shape, table::AbstractDict, fine_size::Float64;
                             recorder=nothing, statistics_start::Float64=0.0, statistics_end::Float64=Inf)
    report = Pair{String, Float64}[]
    push!(report, "cells" => Float64(cell_count(simulation.mesh)))
    push!(report, "max_divergence_1_per_s" => max_divergence(simulation))
    dynamic = dynamic_force_scale(simulation, table)
    if shape !== nothing && recorder === nothing
        box_lower, box_upper = octree_force_box(shape, table, fine_size)
        force = control_volume_force(simulation, box_lower, box_upper)
        push_force_report!(report, force, dynamic)
    end
    if recorder !== nothing
        push_transient_report!(report, recorder, table, dynamic, "control_volume", statistics_start, statistics_end)
    end
    reconstruction = wall_reconstruction(table)
    use_fit = reconstruction != "standard" && shape !== nothing
    fit_method = reconstruction == "constrained_fit" ? constrained_wall_state : fluid_side_state
    for probe in get(table, "probes", Any[])
        point = Tuple(Float64.(probe["point"]))
        if use_fit && signed_distance(shape, point) <= fine_size
            state = fit_method(simulation, point)
            velocity = state.velocity
            pressure = state.pressure
        else
            velocity = velocity_at(simulation, point)
            pressure = pressure_at(simulation, point)
        end
        push!(report, "$(probe["name"])_pressure" => simulation.density * pressure)
        for d in 1:3
            push!(report, "$(probe["name"])_u$(AXIS_NAMES[d])" => velocity[d])
        end
    end
    for pair in get(table, "pressure_differences", Any[])
        first = Tuple(Float64.(pair["first"]))
        second = Tuple(Float64.(pair["second"]))
        first_pressure = octree_surface_or_field_pressure(simulation, shape, first, fine_size; use_fit=use_fit, fit_method=fit_method)
        second_pressure = octree_surface_or_field_pressure(simulation, shape, second, fine_size; use_fit=use_fit, fit_method=fit_method)
        push!(report, String(pair["name"]) => simulation.density * (first_pressure - second_pressure))
    end
    return report
end

# 몸 표면 위 점은 유체 쪽 두 점 (1.5h, 3h)의 압력으로 선형 외삽한다 (균일 격자 `surface_pressure`와 같은 식).
function octree_surface_or_field_pressure(simulation::OctreeFlowSimulation, shape, point, h::Float64; use_fit=false, fit_method=fluid_side_state)
    if shape === nothing || abs(signed_distance(shape, point)) >= h
        return pressure_at(simulation, point)
    end
    normal = distance_gradient(shape, point, h / 4)
    distance = signed_distance(shape, point)
    surface = (point[1] - distance * normal[1], point[2] - distance * normal[2], point[3] - distance * normal[3])
    if use_fit
        return fit_method(simulation, surface).pressure
    end
    first = SURFACE_SAMPLE_FIRST * h
    second = SURFACE_SAMPLE_SECOND * h
    p_first = pressure_at(simulation, offset_point(surface, normal, first))
    p_second = pressure_at(simulation, offset_point(surface, normal, second))
    return (second * p_first - first * p_second) / (second - first)
end
