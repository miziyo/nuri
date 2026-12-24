# 케이스 파일로 상자 유동의 온도와 부력을 푼다. `run_flow3d`가 부른다.

# 부력으로 도는 흐름은 열이 퍼지는 시간 L²/α에 정상에 닿는다. 약한 흐름에서 끝없이 풀지 않게 회전 시간의 이 배수로 자른다.
const AUTO_BUOYANT_TURNOVERS = 300
const AUTO_DISTURBANCE_FRACTION = 1e-3
const TEMPERATURE_KEYS = ["initial", "reference", "gravity", "disturbance"]
const HEAT_PATCH_KEYS = ["name", "side", "lower", "upper", "temperature", "heat_flux"]

"""
    solves_box_heat(params) -> Bool

상자 유동에서 온도도 푸는 케이스인가: `[temperature]`, `[[heat]]`, `[fluid]`의 열 물성, 경계의 `temperature`나 `heat_flux` 가운데 하나가 있다.
"""
function solves_box_heat(params::AbstractDict)
    fluid = get(params, "fluid", Dict{String, Any}())
    if haskey(params, "temperature") || haskey(params, "heat") || any(key -> haskey(fluid, key), ("conductivity", "specific_heat", "expansion"))
        return true
    end
    return any(values(get(params, "boundary", Dict{String, Any}()))) do entry
        entry isa AbstractDict && (haskey(entry, "temperature") || haskey(entry, "heat_flux"))
    end
end

function check_known_keys(table::AbstractDict, allowed, label)
    unknown = sort([key for key in keys(table) if key ∉ allowed])
    if !isempty(unknown)
        throw(ArgumentError("$(label) has unknown keys $(join(unknown, ", ")); available: $(join(allowed, ", "))"))
    end
    return nothing
end

# `temperature` (K)나 `heat_flux` (W/m²)를 읽는다. 둘 다 없으면 단열이다.
function side_heat_from_table(entry, conductivity::Float64, label)
    if !(entry isa AbstractDict)
        return SideHeat(:gradient, 0.0)
    end
    if haskey(entry, "temperature") && haskey(entry, "heat_flux")
        throw(ArgumentError("$(label): give either temperature or heat_flux, not both"))
    elseif haskey(entry, "temperature")
        return SideHeat(:temperature, Float64(entry["temperature"]))
    end
    return SideHeat(:gradient, Float64(get(entry, "heat_flux", 0.0)) / conductivity)
end

# 상자 면의 이름 ("x_min")을 (축, 쪽)으로 바꾼다.
function side_from_name(name, label)
    for axis in 1:3
        if name == AXIS_NAMES[axis] * "_min"
            return (axis, :lower)
        elseif name == AXIS_NAMES[axis] * "_max"
            return (axis, :upper)
        end
    end
    throw(ArgumentError("$(label): unknown side $(repr(name)); available: x_min, x_max, y_min, y_max, z_min, z_max"))
end

"""
    box_heat_from_tables(params, grid, nu, density, log) -> NamedTuple

표를 `BoxHeat`로 바꾼다. 결과: `heat`, `heat_capacity` (ρ c, J/(m³ K)), `patches` (이름 → `HeatPatch`).
처음 온도의 기본값은 유입 온도이고, 유입이 없으면 정한 벽 온도의 평균이다.
"""
function box_heat_from_tables(params::AbstractDict, grid::StaggeredGrid, nu::Float64, density::Float64, log::NuriCore.DecisionLog)
    fluid = params["fluid"]
    for key in ("conductivity", "specific_heat", "density")
        if !haskey(fluid, key)
            throw(ArgumentError("the temperature needs [fluid] $(key)"))
        end
    end
    conductivity = Float64(fluid["conductivity"])
    heat_capacity = density * Float64(fluid["specific_heat"])
    if conductivity <= 0 || heat_capacity <= 0
        throw(ArgumentError("fluid conductivity, specific_heat and density must be positive"))
    end
    expansion = Float64(get(fluid, "expansion", 0.0))
    settings = get(params, "temperature", Dict{String, Any}())
    check_known_keys(settings, TEMPERATURE_KEYS, "[temperature]")

    boundary = get(params, "boundary", Dict{String, Any}())
    lower, upper = SideHeat[], SideHeat[]
    inflow_temperatures = Float64[]
    for axis in 1:3, (sides, suffix) in ((lower, "_min"), (upper, "_max"))
        name = AXIS_NAMES[axis] * suffix
        entry = get(boundary, name, "wall")
        condition = side_heat_from_table(entry, conductivity, "boundary $(name)")
        kind = entry isa AbstractDict ? String(get(entry, "type", "")) : String(entry)
        if startswith(kind, "inflow")
            if condition.kind != :temperature
                throw(ArgumentError("boundary $(name) needs the temperature of the entering fluid (K)"))
            end
            push!(inflow_temperatures, condition.value)
        end
        if kind == "outflow" && entry isa AbstractDict && (haskey(entry, "temperature") || haskey(entry, "heat_flux"))
            throw(ArgumentError("boundary $(name): the temperature of an outflow is part of the solution"))
        end
        push!(sides, condition)
    end
    patches = Pair{String, HeatPatch}[]
    for (index, entry) in enumerate(get(params, "heat", Any[]))
        push!(patches, heat_patch_from_table(entry, index, conductivity))
    end

    fixed = [condition.value for condition in [lower; upper; [patch.condition for (_, patch) in patches]] if condition.kind == :temperature]
    initial = NuriCore.decide_setting!(log, settings, "initial"; name="temperature.initial") do
        if !isempty(inflow_temperatures)
            return (inflow_temperatures[1], "들어오는 유체의 온도")
        elseif !isempty(fixed)
            return ((minimum(fixed) + maximum(fixed)) / 2, "정한 벽 온도의 최솟값과 최댓값의 가운데")
        end
        throw(ArgumentError("temperature.initial is needed when no side has a temperature"))
    end
    reference = NuriCore.decide_setting!(log, settings, "reference"; name="temperature.reference") do
        (Float64(initial), "처음 온도. 닫힌 상자에서는 이 값이 속도를 바꾸지 않는다")
    end
    gravity = NuriCore.decide_setting!(log, settings, "gravity"; name="temperature.gravity") do
        ([0.0, 0.0, -STANDARD_GRAVITY], "z축이 위쪽인 지구 중력")
    end
    span = isempty(fixed) ? 0.0 : max(maximum(fixed), initial) - min(minimum(fixed), initial)
    disturbance = NuriCore.decide_setting!(log, settings, "disturbance"; name="temperature.disturbance") do
        if expansion == 0
            return (0.0, "부력이 없음")
        end
        (AUTO_DISTURBANCE_FRACTION * span, "온도 차이의 $(AUTO_DISTURBANCE_FRACTION)배. 아래에서 데운 층은 흔들림이 있어야 돌기 시작한다. 정상 해는 흔들림의 크기와 거의 무관하다")
    end
    heat = BoxHeat(grid; diffusivity=conductivity / heat_capacity, expansion=expansion, reference_temperature=Float64(reference),
                   gravity=Tuple(Float64.(gravity)), initial_temperature=disturbed_temperature(grid, Float64(initial), Float64(disturbance)),
                   lower=lower, upper=upper, patches=last.(patches))
    if expansion != 0
        push!(log, NuriCore.SettingDecision("temperature.boussinesq", round(abs(expansion) * span; sigdigits=3), :auto,
            abs(expansion) * span > 0.1 ? "주의: β ΔT가 0.1보다 크다. 밀도가 부력에서만 변한다는 가정이 맞지 않을 수 있다" :
                                          "β ΔT. 0.1보다 작으므로 밀도가 부력에서만 변한다고 본다"))
    end
    return (heat=heat, heat_capacity=heat_capacity, patches=patches)
end

function heat_patch_from_table(entry::AbstractDict, index::Integer, conductivity::Float64)
    name = String(get(entry, "name", "heat$(index)"))
    label = "heat $(repr(name))"
    check_known_keys(entry, HEAT_PATCH_KEYS, label)
    for key in ("side", "lower", "upper")
        if !haskey(entry, key)
            throw(ArgumentError("$(label) needs $(key)"))
        end
    end
    if !haskey(entry, "temperature") && !haskey(entry, "heat_flux")
        throw(ArgumentError("$(label) needs temperature (K) or heat_flux (W/m^2)"))
    end
    axis, side = side_from_name(entry["side"], label)
    return name => HeatPatch(axis, side, Tuple(Float64.(entry["lower"])), Tuple(Float64.(entry["upper"])),
                             side_heat_from_table(entry, conductivity, label))
end

# 처음 온도 + 흔들림. 흔들림은 칸 자리의 함수라 실행할 때마다 같다. 중력과 관계없이 모든 방향으로 다르고 어떤 대칭도 갖지 않는다.
function disturbed_temperature(grid::StaggeredGrid, initial::Float64, disturbance::Float64)
    if disturbance == 0
        return initial
    end
    top = domain_upper(grid)
    return function (x)
        s = ntuple(a -> (x[a] - grid.origin[a]) / (top[a] - grid.origin[a]), 3)
        return initial + disturbance * sin(7.3 * s[1] + 0.4) * cos(5.1 * s[2] + 1.1) * cos(4.7 * s[3] + 0.7)
    end
end

# 부력으로 도는 흐름을 정상까지 푸는 시간 (s).
function automatic_buoyant_end_time(heat::BoxHeat, nu::Float64, extent, velocity::Float64)
    turnover = maximum(extent) / velocity
    spreading = maximum(extent)^2 / min(nu, heat.diffusivity)
    value = min(max(spreading, AUTO_FLOW_THROUGHS * turnover), AUTO_BUOYANT_TURNOVERS * turnover)
    return (value, "열과 운동량이 영역에 퍼지는 시간 $(round(spreading; sigdigits=3)) s와 부력 속도 $(round(velocity; sigdigits=3)) m/s로 " *
                   "영역을 지나는 시간의 $(AUTO_BUOYANT_TURNOVERS)배 가운데 짧은 쪽. 정상에 먼저 닿으면 멈춤")
end

"""
    box_heat_report(simulation, heat_case, table) -> Vector{Pair{String, Float64}}

온도의 보고값: 칸 온도의 최솟값, 최댓값, 평균 (K), 온도나 열유속을 준 면과 조각에서 유체로 들어간 열 (W), 점의 온도 (K).
"""
function box_heat_report(simulation::FlowSimulation, heat_case, table::AbstractDict)
    heat = simulation.heat
    cells = view(heat.temperature, interior_cells(simulation.grid))
    report = Pair{String, Float64}["temperature_min_K" => minimum(cells), "temperature_max_K" => maximum(cells),
                                   "temperature_mean_K" => sum(cells) / length(cells)]
    for axis in 1:3, (side, suffix) in ((:lower, "_min"), (:upper, "_max"))
        if any(condition -> condition.kind == :temperature || condition.value != 0, heat.side_conditions[(axis, side)])
            push!(report, "$(AXIS_NAMES[axis])$(suffix)_heat_W" => heat_case.heat_capacity * side_heat_flow(simulation, axis, side))
        end
    end
    for (name, patch) in heat_case.patches
        push!(report, "$(name)_heat_W" => heat_case.heat_capacity * side_heat_flow(simulation, patch.axis, patch.side; patch=patch))
    end
    for probe in get(table, "probes", Any[])
        push!(report, "$(probe["name"])_temperature_K" => temperature_at(simulation, Tuple(Float64.(probe["point"]))))
    end
    return report
end

"""
    temperature_at(simulation, point) -> Float64

상자 유동의 점 온도 (K). 칸 중심 값의 3선형 보간이다.
"""
function temperature_at(simulation::FlowSimulation, point)
    if simulation.heat === nothing
        throw(ArgumentError("this flow was solved without temperature"))
    end
    return trilinear(simulation.heat.temperature, simulation.grid, point, 0, nothing)
end
