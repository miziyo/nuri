# 케이스 파일로 3D 열전도 (정상·비정상)를 실행한다.
# 격자, 목표 기준 세분화, defeaturing 설정마다 "auto"를 쓸 수 있고, 툴이 고른 값과 이유를 기록한다.

"""
    Heat3DMeshSettings

격자 설정: 뿌리 칸 크기 (m), 몸 안 단계, 경계 단계, 최대 단계.
"""
struct Heat3DMeshSettings
    root_size_m::Float64
    interior_level::Int
    surface_level::Int
    max_level::Int
end

"""
    Heat3DCaseResult

`heat3d_steady`, `heat3d_transient` 솔버의 결과.

- `problem`: 마지막에 푼 문제 (defeaturing을 적용했으면 지운 형상).
  부품이 여럿이면 (`[[part]]`) `HeatAssembly`이고, `space`는 `AssemblySpace`, `mesh_settings`는 부품마다의 설정이다 (`run_heat_assembly_case`).
- `space`: 마지막 격자의 Q1 공간. `temperature_K`: 마지막 (정상) 또는 끝 시각 (비정상) 절점 온도.
- `steady`: 정상이면 `HeatSolution`, 비정상이면 `nothing`. `mesh_settings`: 처음 격자의 설정.
- `transient`: 비정상이면 `TransientHeatResult`, 정상이면 `nothing`. `time_step_change`: 시간 간격을 두 배로 했을 때의 변화 (재지 않았으면 `nothing`).
- `goal`: 목표값 계산 (목표가 없으면 `nothing`). `adaptive_steps`: 목표 기준 세분화 단계 기록.
- `defeaturing`: `DefeaturingPlan` (목표가 없거나 꺼졌으면 `nothing`).
- `probe_names`, `probe_points_m`, `probe_values_K`: 측정점의 이름, 자리, 온도 (비정상이면 끝 시각).
- `decisions`: 판단 기록.
"""
struct Heat3DCaseResult
    problem::Union{HeatProblem3D, HeatAssembly}
    space::Union{Q1Space, AssemblySpace}
    temperature_K::Vector{Float64}
    steady::Union{Nothing, HeatSolution}
    transient::Union{Nothing, TransientHeatResult}
    time_step_change::Union{Nothing, TimeStepChange}
    goal::Union{Nothing, GoalEvaluation}
    adaptive_steps::Vector{AdaptiveStep}
    defeaturing::Union{Nothing, DefeaturingPlan}
    probe_names::Vector{String}
    probe_points_m::Vector{NTuple{3, Float64}}
    probe_values_K::Vector{Float64}
    mesh_settings::Union{Heat3DMeshSettings, Vector{Heat3DMeshSettings}}
    decisions::NuriCore.DecisionLog
end

const HEAT3D_ROOT_CELLS = 8
const HEAT3D_SURFACE_CELLS_ACROSS = 4
const HEAT3D_EXTRA_LEVELS = 3

"""
    decide_heat3d_mesh!(log, shape, params) -> Heat3DMeshSettings

`params`는 케이스 파일 `[mesh]` 표다. 키마다 `"auto"` (기본)이면 툴이 정한다.

- `root_cells`: 가장 긴 변의 뿌리 칸 수. 자동: 8.
- `surface_level`: 몸 두께 t (상자의 가장 짧은 변과 2 × 가장 깊은 안 점 깊이 중 작은 값)에 칸이 4개 이상 들어가는 단계 h ≤ t / 4.
- `interior_level`: 몸 안 단계. 자동: `surface_level`. 온도가 매끄러우면 오차는 가장 큰 칸이 정하므로 몸 안을 굵게 두지 않는다.
- `max_level`: 곡률·목표 기준 세분화의 상한. 자동: `surface_level + 3`.
"""
function decide_heat3d_mesh!(log::NuriCore.DecisionLog, shape::Shape, params::AbstractDict)
    extent = box_extent(bounding_box(shape))
    longest_m = maximum(extent)
    if minimum(extent) <= 0
        throw(ArgumentError("shape bounding box must have positive size, got $(extent)"))
    end
    # 몸 두께: 담는 상자의 가장 짧은 변과 2 × (가장 깊은 안 점의 깊이) 중 작은 값.
    # 판에 핀이 붙으면 상자는 두껍지만 판 자체는 얇으므로 깊이로 잰다.
    thinnest_m = min(minimum(extent), 2 * deepest_interior_depth(shape))
    root_cells = NuriCore.decide_setting!(log, params, "root_cells"; name="mesh.root_cells") do
        (HEAT3D_ROOT_CELLS, "가장 긴 변 $(round(longest_m; sigdigits=4)) m를 뿌리 칸 $(HEAT3D_ROOT_CELLS)개로 나눔")
    end
    root_size_m = longest_m / root_cells
    surface_level = NuriCore.decide_setting!(log, params, "surface_level"; name="mesh.surface_level") do
        level = 0
        while root_size_m / 2^level > thinnest_m / HEAT3D_SURFACE_CELLS_ACROSS
            level += 1
        end
        h = root_size_m / 2^level
        (level, "몸 두께 $(round(thinnest_m; sigdigits=4)) m에 칸이 $(HEAT3D_SURFACE_CELLS_ACROSS)개 이상 (h = $(round(h; sigdigits=4)) m)")
    end
    interior_level = NuriCore.decide_setting!(log, params, "interior_level"; name="mesh.interior_level") do
        (surface_level, "온도 오차는 가장 큰 칸이 정하므로 몸 안도 경계와 같은 크기로 둠")
    end
    max_level = NuriCore.decide_setting!(log, params, "max_level"; name="mesh.max_level") do
        (surface_level + HEAT3D_EXTRA_LEVELS, "곡률·목표 기준 세분화는 경계 단계보다 $(HEAT3D_EXTRA_LEVELS)단계까지")
    end
    if interior_level < 0 || surface_level < 0
        throw(ArgumentError("mesh levels must be nonnegative"))
    end
    if max_level < max(surface_level, interior_level)
        throw(ArgumentError("max_level $(max_level) must be at least surface_level and interior_level"))
    end
    return Heat3DMeshSettings(root_size_m, interior_level, surface_level, max_level)
end

"""
    deepest_interior_depth(shape; samples_per_axis=32) -> Float64

담는 상자 안 격자점에서 −φ(x)의 최댓값 (m). 가장 큰 내접 구의 반지름 근사이므로 2배가 몸 두께다.
"""
function deepest_interior_depth(shape::Shape; samples_per_axis::Integer=32)
    box = bounding_box(shape)
    extent = box_extent(box)
    deepest = 0.0
    for i in 0:(samples_per_axis - 1)
        for j in 0:(samples_per_axis - 1)
            for k in 0:(samples_per_axis - 1)
                fractions = ((i + 0.5) / samples_per_axis, (j + 0.5) / samples_per_axis, (k + 0.5) / samples_per_axis)
                x = ntuple(axis -> box.lo[axis] + fractions[axis] * extent[axis], 3)
                deepest = max(deepest, -signed_distance(shape, x))
            end
        end
    end
    return deepest
end

# 설정으로 처음 옥트리를 만든다. 곡률 세분화는 경계 단계 + 1까지만 (나머지는 목표 기준 세분화가 맡음).
function initial_heat_octree(shape::Shape, settings::Heat3DMeshSettings)
    return heat_octree(shape; root_size_m=settings.root_size_m, interior_level=settings.interior_level,
                       surface_level=settings.surface_level,
                       max_level=min(settings.max_level, settings.surface_level + 1))
end

"""
    boundary_condition_from_table(entry; faces=nothing, label="boundary") -> ThermalBoundaryCondition

`[[boundary]]` 표 하나. `kind`:
- `"temperature"`: `temperature` (K).
- `"heat_flux"`: `flux` (W/m², 몸으로 들어가는 방향이 양).
- `"convection"`: `h` (W/m²K), `ambient` (K).
- `"radiation"`: `emissivity` (방사율 ε, 0~1), `ambient` (K). `h`를 함께 적으면 같은 주위 온도의 대류도 준다.
- `"cavity_radiation"`: `emissivity`, `cavity` (공동의 이름, 기본 `"cavity"`). 이름이 같은 면끼리 복사열을 주고받는다.
  `ambient` (K)를 적으면 다른 면이 보이지 않는 방향으로 이 온도의 주위와 주고받는다 (열린 공동). 적지 않으면 닫힌 공동이다.

자리는 둘 가운데 하나로 고른다. 둘 다 없으면 모든 경계다.
- `region`: 기본 도형 표 (`type`, `center`, `size` …).
- `faces`: STEP·STL 면의 번호나 이름 목록 (예 `[1, 4]`). 번호는 `nuri.jl faces <파일>`로 본다.
  인수 `faces`는 면 목록 (`FaceCatalog`)을 돌려주는 함수다.

시간에 따라 변하는 값은 `time_profile` 표로 준다 (비정상 해석, `NuriCore.signal_from_table`). `label`은 오류 글에 쓰는 자리의 이름이다.
- 온도, 대류, 복사: `temperature`나 `ambient` 대신 적는다. 표의 `values` (K)가 그 온도다.
- 열유속: `flux`에 표의 `factors`를 곱한다.

경계 점은 적힌 순서대로 처음 맞는 조건을 쓴다. 어느 조건에도 맞지 않는 경계는 단열이다.
"""
function boundary_condition_from_table(entry::AbstractDict; faces=nothing, label::AbstractString="boundary")
    selector = boundary_selector_from_table(entry, faces)
    kind = get(entry, "kind", nothing)
    if kind == "temperature"
        return TemperatureBC(selector, timed_temperature(entry, "temperature", label))
    elseif kind == "heat_flux"
        return HeatFluxBC(selector, timed_heat(entry, "flux", label))
    elseif kind == "convection"
        return ConvectionBC(selector, Float64(required_entry(entry, "h")), timed_temperature(entry, "ambient", label))
    elseif kind == "radiation"
        return RadiationBC(selector, Float64(required_entry(entry, "emissivity")), timed_temperature(entry, "ambient", label);
                           coefficient_W_m2K=Float64(get(entry, "h", 0.0)))
    elseif kind == "cavity_radiation"
        is_open = haskey(entry, "ambient") || haskey(entry, "time_profile")
        return CavityRadiationBC(selector, Float64(required_entry(entry, "emissivity")), string(get(entry, "cavity", "cavity"));
                                 ambient_K=is_open ? timed_temperature(entry, "ambient", label) : nothing)
    end
    throw(ArgumentError("unknown boundary kind $(repr(kind)); available: temperature, heat_flux, convection, radiation, cavity_radiation"))
end

# 온도 `entry[key]` (K). `time_profile`이 있으면 그 값이 온도다.
function timed_temperature(entry::AbstractDict, key::AbstractString, label::AbstractString)
    if !haskey(entry, "time_profile")
        return Float64(required_entry(entry, key))
    elseif haskey(entry, key)
        throw(ArgumentError("$(label): write either $(key) or time_profile, not both"))
    end
    return TimedValue(1.0, NuriCore.signal_from_table(entry["time_profile"], label; values_key="values", jumps=true))
end

# 열 `entry[key]`. `time_profile`이 있으면 그 계수를 곱한다.
function timed_heat(entry::AbstractDict, key::AbstractString, label::AbstractString; default=nothing)
    value = Float64(default === nothing ? required_entry(entry, key) : get(entry, key, default))
    return haskey(entry, "time_profile") ? TimedValue(value, NuriCore.signal_from_table(entry["time_profile"], label; jumps=true)) : value
end

function boundary_selector_from_table(entry::AbstractDict, faces)
    if haskey(entry, "faces")
        if haskey(entry, "region")
            throw(ArgumentError("boundary entry can use `faces` or `region`, not both"))
        end
        if faces === nothing
            throw(ArgumentError("`faces` needs a STEP or STL geometry"))
        end
        return RegionSelector(FaceRegion(faces(), entry["faces"]); tolerance_cells=0.0)
    elseif haskey(entry, "region")
        return RegionSelector(NuriGeometry.primitive_from_table(entry["region"]))
    end
    return AllBoundary()
end

function required_entry(table::AbstractDict, key::AbstractString)
    if !haskey(table, key)
        throw(ArgumentError("missing key \"$(key)\" in table $(table)"))
    end
    return table[key]
end

"""
    heat3d_problem_from_case(params; transient=false, log=DecisionLog(), case_shape=nothing) -> (problem, protected, goal)

`[geometry]`, `[material]` (`conductivity`, 비정상이면 `density`, `specific_heat`), `[source]` (`volumetric`, `time_profile`, 선택),
`[[boundary]]`, `[[protect]]`, `[goal]` (`region` 기본 도형 표, `name`, 선택), `[time]` (`initial_temperature`)를 읽는다. `case_shape`를 주면 `[geometry]` 대신 그 형상을 쓴다 (조립품의 부품).
"""
function heat3d_problem_from_case(params::AbstractDict; transient::Bool=false,
                                  log::NuriCore.DecisionLog=NuriCore.DecisionLog(), case_shape::Union{Nothing, Shape}=nothing)
    shape = case_shape === nothing ? shape_from_table(required_entry(params, "geometry"); log=log) : case_shape
    material = required_entry(params, "material")
    conductivity = Float64(required_entry(material, "conductivity"))
    density_heat_capacity = 0.0
    initial_temperature = 0.0
    if transient
        density_heat_capacity = Float64(required_entry(material, "density")) *
                                Float64(required_entry(material, "specific_heat"))
        initial_temperature = Float64(get(required_entry(params, "time"), "initial_temperature", 0.0))
    end
    source = timed_heat(get(params, "source", Dict{String, Any}()), "volumetric", "source"; default=0.0)
    # 면 목록은 `faces`를 쓰는 경계 조건이 있을 때 한 번만 만든다.
    catalog = nothing
    faces = () -> catalog === nothing ? (catalog = boundary_faces(shape)) : catalog
    conditions = ThermalBoundaryCondition[]
    for (position, entry) in enumerate(get(params, "boundary", Any[]))
        index = get(entry, "number", position) # 조립품이면 케이스에 적은 차례
        condition = boundary_condition_from_table(entry; faces=faces, label="boundary $(index)")
        push!(conditions, condition)
        if haskey(entry, "faces")
            push!(log, NuriCore.SettingDecision("boundary.$(index).faces", get(entry, "assembly_faces", entry["faces"]), :user,
                faces_text(faces(), condition.selector.region.numbers)))
        end
    end
    problem = HeatProblem3D(shape; conductivity_W_mK=conductivity, source_W_m3=source,
                            boundary_conditions=conditions, density_heat_capacity_J_m3K=density_heat_capacity,
                            initial_temperature_K=initial_temperature)
    if !transient && isfinite(shortest_change(problem))
        throw(ArgumentError("time_profile needs heat3d_transient; a steady case has no time"))
    end
    protected = ProtectedRegion[]
    for entry in get(params, "protect", Any[])
        name = get(entry, "name", "protect $(length(protected) + 1)")
        push!(protected, ProtectedRegion(name, NuriGeometry.primitive_from_table(entry)))
    end
    goal = nothing
    if haskey(params, "goal")
        table = params["goal"]
        goal = RegionAverageTemperature(NuriGeometry.primitive_from_table(required_entry(table, "region"));
                                        name=get(table, "name", "goal"))
        # 목표 영역은 언제나 보호한다 (목표를 잰 곳의 특징을 지우면 목표가 바뀐다).
        push!(protected, ProtectedRegion("goal '$(goal.name)'", goal.region))
    end
    return problem, protected, goal
end

# 들어오는 열만 정하면 온도의 높이가 정해지지 않는다. 온도나 대류, 복사 경계가 하나는 있어야 정상 상태의 답이 하나다. 닫힌 공동의 복사는 정하지 못한다.
fixes_temperature_level(condition::ThermalBoundaryCondition) = condition isa Union{TemperatureBC, ConvectionBC, RadiationBC}
fixes_temperature_level(condition::CavityRadiationBC) = condition.ambient_K !== nothing
fixes_temperature_level(problem::HeatProblem3D) = any(fixes_temperature_level, problem.boundary_conditions)

"""
    run_heat3d_case(params; transient=false) -> Heat3DCaseResult

1. 문제, 보호 영역, 목표를 읽는다.
2. `[mesh]`로 격자 설정을 정한다 (`decide_heat3d_mesh!`).
3. `[defeaturing]` (`mode` 기본 `"suggest"`, `feature_radius`, `tolerance` 기본 0.01):
   목표가 있으면 `plan_defeaturing_by_impact!`로 영향 기준 판단. 목표가 없으면 영향을 잴 수 없으므로 찾기만 하고 추천도 하지 않는다.
4. 정상: `[mesh] goal_refinement` (자동: 목표가 있으면 켬)과 `goal_tolerance` (기본 0.01)로 `solve_goal_adaptive`.
   비정상: 처음 격자에서 `[time] end_time`, `time_step`, `save_every`로 `solve_with_time_step!`.
5. `[[probe]]` (`name`, `point`)의 온도를 잰다.
"""
function run_heat3d_case(params::AbstractDict; transient::Bool=false)
    log = NuriCore.DecisionLog()
    problem, protected, goal = heat3d_problem_from_case(params; transient=transient, log=log)
    mesh_params = get(params, "mesh", Dict{String, Any}())
    if !transient && !fixes_temperature_level(problem)
        throw(ArgumentError("steady heat conduction needs a temperature, convection or radiation boundary; heat flux alone does not fix the temperature level"))
    end
    settings = decide_heat3d_mesh!(log, problem.shape, mesh_params)

    plan = nothing
    defeaturing = get(params, "defeaturing", Dict{String, Any}())
    mode = get(defeaturing, "mode", "suggest")
    if mode != "off"
        surface_h = settings.root_size_m / 2^settings.surface_level
        radius = NuriCore.decide_setting!(log, defeaturing, "feature_radius"; name="defeaturing.feature_radius") do
            (surface_h, "두께가 경계 칸 2개 ($(round(2 * surface_h; sigdigits=4)) m)보다 얇은 특징을 찾음")
        end
        scan = detect_features(problem.shape; feature_radius_m=radius, protected=protected)
        if goal === nothing
            push!(log, NuriCore.SettingDecision("defeaturing.mode", "off", :auto,
                "목표 ([goal])가 없어 특징 영향을 잴 수 없음: 특징 $(length(scan.features))개를 찾았지만 지우지 않음"))
        elseif has_cavity(problem)
            push!(log, NuriCore.SettingDecision("defeaturing.mode", "off", :auto,
                "면끼리 주고받는 복사 (cavity_radiation)가 있으면 특징 영향을 잴 수 없어 지우지 않음"))
        else
            tolerance = Float64(get(defeaturing, "tolerance", 0.01))
            mesh = shape -> initial_heat_octree(shape, settings)
            plan = plan_defeaturing_by_impact!(log, with_farthest_values(problem), goal, scan; mesh=mesh, tolerance=tolerance, mode=mode)
            if plan.applied
                problem = with_shape(problem, accelerate_shape(plan.shape))
            end
        end
    else
        push!(log, NuriCore.SettingDecision("defeaturing.mode", "off", :user, "사용자가 defeaturing을 끔"))
    end

    tree = initial_heat_octree(problem.shape, settings)
    steps = AdaptiveStep[]
    evaluation = nothing
    solution = nothing
    transient_result, step_change = nothing, nothing
    if transient
        push!(log, NuriCore.SettingDecision("mesh.goal_refinement", false, :auto,
            "비정상 해석은 처음 격자를 그대로 씀 (목표 기준 세분화는 정상 해석만)"))
        time = required_entry(params, "time")
        space = Q1Space(problem, tree)
        transient_result, step_change = solve_with_time_step!(log, problem, space, time)
        temperature = transient_result.temperatures_K[end]
    else
        refine = NuriCore.decide_setting!(log, mesh_params, "goal_refinement"; name="mesh.goal_refinement") do
            goal === nothing ? (false, "목표 ([goal])가 없어 처음 격자로 풂") :
            has_cavity(problem) ? (false, "면끼리 주고받는 복사 (cavity_radiation)가 있으면 목표 기준 세분화를 할 수 없어 처음 격자로 풂") :
                               (true, "목표 '$(goal.name)'가 있어 목표 기준으로 세분화함")
        end
        refine_enabled = refine isa Bool && refine
        if refine_enabled && goal === nothing
            throw(ArgumentError("goal_refinement needs a [goal] table"))
        elseif refine_enabled && has_cavity(problem)
            throw(ArgumentError("goal_refinement cannot be used with cavity_radiation; use smaller mesh cells instead"))
        end
        if refine_enabled
            tolerance = Float64(get(mesh_params, "goal_tolerance", 0.01))
            adaptive = solve_goal_adaptive(problem, goal, tree; tolerance=tolerance, max_level=settings.max_level, log=log)
            solution = adaptive.solution
            space = solution.operator.space
            temperature = solution.temperature_K
            evaluation = adaptive.goal
            steps = adaptive.steps
        else
            space = Q1Space(problem, tree)
            solution = solve_steady(problem, space)
            temperature = solution.temperature_K
            if goal !== nothing
                evaluation = evaluate_goal(goal, solution)
            end
        end
    end

    names = String[]
    points = NTuple{3, Float64}[]
    values = Float64[]
    for entry in get(params, "probe", Any[])
        point = Tuple(Float64.(required_entry(entry, "point")))
        name = get(entry, "name", "probe $(length(names) + 1)")
        field = evaluate_field(space, temperature, point)
        if field === nothing
            throw(ArgumentError("probe '$(name)' at $(point) is outside the body"))
        end
        push!(names, name)
        push!(points, point)
        push!(values, field[1])
    end
    return Heat3DCaseResult(problem, space, temperature, solution, transient_result, step_change, evaluation, steps, plan, names, points, values, settings, log)
end

run_heat3d_steady_case(case::NuriCore.Case) = run_any_heat_case(case.params; transient=false)
run_heat3d_transient_case(case::NuriCore.Case) = run_any_heat_case(case.params; transient=true)
run_any_heat_case(params; transient) = is_heat_assembly(params) ? run_heat_assembly_case(params; transient=transient) : run_heat3d_case(params; transient=transient)

"""
    heat3d_summary(result) -> String

칸 수, 목표값, 측정점 온도, defeaturing 판단, 판단 기록을 사람이 읽는 문자열로 만든다.
"""
function heat3d_summary(result::Heat3DCaseResult)
    lines = String["Elements: $(element_count(result.space)), unknowns: $(free_count(result.space))"]
    if result.transient !== nothing
        push!(lines, "Time: $(round(result.transient.times_s[end]; sigdigits=6)) s ($(length(result.transient.times_s) - 1) saved steps)")
    end
    if result.goal !== nothing
        push!(lines, "Goal: $(round(result.goal.value_K; digits=4)) K")
    end
    for (step_number, step) in enumerate(result.adaptive_steps)
        push!(lines, "  step $(step_number): elements $(step.elements), goal $(round(step.goal_K; digits=4)) K")
    end
    for (name, value) in zip(result.probe_names, result.probe_values_K)
        push!(lines, "Probe $(name): $(round(value; digits=4)) K")
    end
    if result.defeaturing !== nothing
        plan = result.defeaturing
        push!(lines, "Defeaturing: $(plan.applied ? "removed" : "suggested") $(plan.removed), kept $(plan.kept), " *
                     "cumulative bound $(percent_text(plan.total_relative_bound))")
    end
    push!(lines, "Decisions:")
    push!(lines, NuriCore.decision_report(result.decisions))
    return join(lines, "\n")
end

function __init__()
    NuriCore.register_solver!("heat3d_steady", run_heat3d_steady_case; summary=heat3d_summary)
    NuriCore.register_solver!("heat3d_transient", run_heat3d_transient_case; summary=heat3d_summary)
end
