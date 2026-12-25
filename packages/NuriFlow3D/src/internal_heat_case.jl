# 케이스 파일로 내부 유동의 온도를 푼다. `[[heat]]` 표나 `[fluid]`의 `conductivity`가 있으면 `run_flow3d_internal`이 부른다.

const HEAT_KEYS = Dict("temperature" => ["temperature"], "heat_flux" => ["flux"], "convection" => ["h", "ambient"])
# 벽 근처에서 온도가 변하는 층에 놓을 칸 수. 관에서 이 값이 2.4이면 출구 온도 오차가 1.5 %였다 (보고서 125).
const THERMAL_LAYER_CELLS = 2.5
const SMALLEST_THERMAL_LAYER_CELLS = 2.0
# 발달한 층류 원형 관에서 벽 온도가 고를 때의 누셀 수
const PIPE_NUSSELT = 3.66

solves_heat(params::AbstractDict) =
    haskey(params, "heat") || any(key -> haskey(get(params, "fluid", Dict{String, Any}()), key), ("conductivity", "specific_heat")) ||
    any(entry -> haskey(entry, "temperature"), get(params, "port", Any[]))

"""
    heat_settings(params, catalog, ports, log) -> NamedTuple

온도 풀이에 쓰는 값: `conductivity`, `specific_heat`, 포트 온도, 벽의 열 조건. 표가 모자라면 오류를 낸다.
"""
function heat_settings(params::AbstractDict, catalog::FaceCatalog, ports, log::NuriCore.DecisionLog)
    fluid = params["fluid"]
    for key in ("conductivity", "specific_heat", "density")
        if !haskey(fluid, key)
            throw(ArgumentError("the temperature needs [fluid] $(key)"))
        end
    end
    conductivity, specific_heat = Float64(fluid["conductivity"]), Float64(fluid["specific_heat"])
    if conductivity <= 0 || specific_heat <= 0
        throw(ArgumentError("fluid conductivity and specific_heat must be positive, got $(conductivity) and $(specific_heat)"))
    end
    temperatures = Union{Nothing, Float64}[]
    for (entry, port) in zip(get(params, "port", Any[]), ports)
        value = get(entry, "temperature", nothing)
        if value === nothing && is_inflow(port)
            throw(ArgumentError("port $(repr(port.name)) needs the temperature of the entering fluid (K)"))
        end
        push!(temperatures, value === nothing ? nothing : Float64(value))
    end
    boundaries = HeatBoundary[heat_boundary_from_table(catalog, entry, index, log) for (index, entry) in enumerate(get(params, "heat", Any[]))]
    if !allunique(boundary.name for boundary in boundaries)
        throw(ArgumentError("[[heat]] names must be different, got $([boundary.name for boundary in boundaries])"))
    end
    radiation = radiation_from_table(params, log)
    if radiation !== nothing
        add_insulated_walls!(boundaries, catalog, ports, params, log)
    end
    buoyancy = buoyancy_from_table(params, temperatures, boundaries, log)
    prandtl = Float64(fluid["viscosity"]) * Float64(fluid["density"]) * specific_heat / conductivity
    return (conductivity=conductivity, specific_heat=specific_heat, temperatures=temperatures, boundaries=boundaries, prandtl=prandtl, buoyancy=buoyancy, radiation=radiation)
end

const RADIATION_KEYS = ["absorption", "emissivity", "reradiates"]

"""
    radiation_from_table(params, log) -> NamedTuple 또는 nothing

`[radiation]` 표 (`absorption` 1/m, `emissivity`, `reradiates`)를 읽는다. 표가 없으면 `nothing`이다.
"""
function radiation_from_table(params::AbstractDict, log::NuriCore.DecisionLog)
    if !haskey(params, "radiation")
        return nothing
    end
    table = params["radiation"]
    check_known_keys(table, RADIATION_KEYS, "[radiation]")
    if !haskey(table, "absorption")
        throw(ArgumentError("[radiation] needs the absorption of the gas (1/m)"))
    elseif get(params["fluid"], "expansion", 0.0) == 0
        throw(ArgumentError("[radiation] needs [fluid] expansion (1/K): the radiation is solved together with the flow and the temperature"))
    end
    emissivity = NuriCore.decide_setting!(log, table, "emissivity"; name="radiation.emissivity") do
        (1.0, "빛을 모두 빨아들이는 검은 벽")
    end
    return (absorption=Float64(table["absorption"]), emissivity=Float64(emissivity), reradiates=Bool(get(table, "reradiates", true)))
end

# 복사를 풀 때는 모든 벽이 열을 주고받는다. 표에 없는 벽을 단열 벽 `insulated`로 더한다.
function add_insulated_walls!(boundaries::Vector{HeatBoundary}, catalog::FaceCatalog, ports, params::AbstractDict, log::NuriCore.DecisionLog)
    mirrored = symmetry_from_table(catalog, get(params, "symmetry", nothing), NuriCore.DecisionLog())
    walls = setdiff(FluidRegion(catalog, ports, SlidingWall[], mirrored).wall_region.numbers, (boundary.faces for boundary in boundaries if boundary.within === nothing)...)
    if !isempty(walls)
        push!(boundaries, HeatBoundary("insulated", walls, WallHeatFlux(0.0), nothing))
        push!(log, NuriCore.SettingDecision("radiation.insulated_walls", length(walls), :auto, "[[heat]]에 없는 벽 $(faces_text(catalog, walls))은 단열이다. 받은 복사를 되돌려 준다"))
    end
    return boundaries
end

const BUOYANCY_KEYS = ["initial", "reference", "gravity"]

"""
    buoyancy_from_table(params, port_temperatures, boundaries, log) -> NamedTuple 또는 nothing

`[fluid]`의 `expansion` (부피 팽창률 β, 1/K)과 `[temperature]` 표 (`initial`, `reference`, `gravity`)를 읽는다. β가 없거나 0이면 `nothing`이다.
처음 온도의 기본값은 들어오는 유체의 온도이고, 포트가 없으면 정한 벽 온도의 최솟값과 최댓값의 가운데다 (상자 유동과 같다).
"""
function buoyancy_from_table(params::AbstractDict, port_temperatures, boundaries, log::NuriCore.DecisionLog)
    expansion = Float64(get(params["fluid"], "expansion", 0.0))
    settings = get(params, "temperature", Dict{String, Any}())
    check_known_keys(settings, BUOYANCY_KEYS, "[temperature]")
    if expansion == 0
        if !isempty(settings)
            throw(ArgumentError("[temperature] of internal flow needs [fluid] expansion (1/K); without it the temperature does not change the flow"))
        end
        return nothing
    end
    entering = [value for value in port_temperatures if value !== nothing]
    fixed = [level for boundary in boundaries for level in condition_temperatures(boundary.condition)]
    initial = NuriCore.decide_setting!(log, settings, "initial"; name="temperature.initial") do
        if !isempty(entering)
            return (entering[1], "들어오는 유체의 온도")
        elseif !isempty(fixed)
            return ((minimum(fixed) + maximum(fixed)) / 2, "정한 벽 온도의 최솟값과 최댓값의 가운데")
        end
        throw(ArgumentError("temperature.initial is needed when no wall and no port has a temperature"))
    end
    reference = NuriCore.decide_setting!(log, settings, "reference"; name="temperature.reference") do
        (Float64(initial), "처음 온도. 이 온도의 유체는 떠오르지도 가라앉지도 않는다")
    end
    gravity = NuriCore.decide_setting!(log, settings, "gravity"; name="temperature.gravity") do
        ([0.0, 0.0, -STANDARD_GRAVITY], "z축이 위쪽인 지구 중력")
    end
    levels = Float64[initial; entering; fixed]
    span = maximum(levels) - minimum(levels)
    push!(log, NuriCore.SettingDecision("temperature.boussinesq", round(abs(expansion) * span; sigdigits=3), :auto,
        abs(expansion) * span > 0.1 ? "주의: β ΔT가 0.1보다 크다. 밀도가 부력에서만 변한다는 가정이 맞지 않을 수 있다" :
                                      "β ΔT. 0.1보다 작으므로 밀도가 부력에서만 변한다고 본다"))
    is_gas = is_ideal_gas(expansion, reference)
    push!(log, NuriCore.SettingDecision("temperature.is_ideal_gas", is_gas, :auto,
        is_gas ? "부피 팽창률이 기준 온도의 역수다. 난류에서 벽의 자연 대류는 벽과 유체의 가운데 온도의 성질로 센다" :
                 "부피 팽창률이 기준 온도의 역수가 아니다. 유체의 성질이 온도와 무관하다고 본다"))
    return (expansion=expansion, initial=Float64(initial), reference=Float64(reference), gravity=Tuple(Float64.(gravity)), span=span)
end

"""
    buoyant_velocity(heat, density, height) -> Float64

부력이 만드는 속도의 크기 (m/s): √(g β ΔT H). 벽에서 열유속만 주면 ΔT를 모르므로 (g β Q H/(ρ c A))^⅓을 함께 본다.
"""
function buoyant_velocity(heat, density::Real, height::Real)
    if heat === nothing || heat.buoyancy === nothing
        return 0.0
    end
    strength = norm3(heat.buoyancy.gravity) * abs(heat.buoyancy.expansion)
    flux = maximum((abs(boundary.condition.flux_W_m2) for boundary in heat.boundaries if boundary.condition isa WallHeatFlux); init=0.0)
    return max(sqrt(strength * heat.buoyancy.span * height), cbrt(strength * flux * height / (density * heat.specific_heat)))
end

function heat_boundary_from_table(catalog::FaceCatalog, entry::AbstractDict, index::Integer, log::NuriCore.DecisionLog)
    name = String(get(entry, "name", "heat$(index)"))
    label = "heat $(repr(name))"
    kind = get(entry, "kind", nothing)
    if !haskey(HEAT_KEYS, kind)
        throw(ArgumentError("$(label): unknown kind $(repr(kind)); available: temperature, heat_flux, convection"))
    end
    values = HEAT_KEYS[kind]
    check_entry_keys(entry, Set(["name", "faces", "kind", "within", values...]), label)
    for key in values
        if !haskey(entry, key)
            throw(ArgumentError("$(label): kind = $(repr(kind)) needs $(join(values, " and "))"))
        end
    end
    numbers = NuriGeometry.face_numbers(catalog, entry["faces"])
    push!(log, NuriCore.SettingDecision("heat.$(name).faces", entry["faces"], :user, faces_text(catalog, numbers)))
    arguments = [Float64(entry[key]) for key in values]
    condition = kind == "temperature" ? FixedWallTemperature(arguments...) : kind == "heat_flux" ? WallHeatFlux(arguments...) : WallConvection(arguments...)
    within = nothing
    if haskey(entry, "within")
        corners = entry["within"]
        if length(corners) != 2 || any(corner -> length(corner) != 3, corners)
            throw(ArgumentError("$(label): within needs two corners [[x, y, z], [x, y, z]] in m"))
        end
        first_corner, second_corner = map(corner -> Tuple(Float64.(corner)), corners)
        within = (min.(first_corner, second_corner), max.(first_corner, second_corner))
    end
    return HeatBoundary(name, numbers, condition, within)
end

"""
    thermal_cells_across(settings, velocity, length_scale, path_length, nu) -> Int

포트 지름에 놓을 칸 수. 벽 근처에서 온도가 변하는 층의 두께는 D/Nu쯤이다. 관 입구의 층류에서 Nu ≈ 1.62 (Re Pr D/L)^(1/3)이다 (Lévêque).
"""
function thermal_cells_across(settings, velocity::Real, length_scale::Real, path_length::Real, nu::Real)
    peclet = velocity * length_scale / nu * settings.prandtl
    nusselt = max(PIPE_NUSSELT, 1.62 * cbrt(peclet * length_scale / path_length))
    return max(AUTO_CELLS_ACROSS_PORT, ceil(Int, THERMAL_LAYER_CELLS * nusselt))
end

# `solve(simulation, settings)`가 온도를 푼다. 고체와 이어 풀 때 바꾼다.
function solve_heat_case(solve, simulation::AbstractInternalFlow, settings, log::NuriCore.DecisionLog)
    solution = solve(simulation, settings)
    for (index, boundary) in enumerate(solution.boundaries)
        cells = thermal_layer_cells(solution, index)
        # 난류에서는 얇은 층의 온도 차이를 벽 법칙으로 정하므로 칸 수를 보지 않는다.
        if !solves_turbulence(simulation) && cells < SMALLEST_THERMAL_LAYER_CELLS
            size = smallest_cell_size(simulation) * cells / THERMAL_LAYER_CELLS
            push!(log, NuriCore.SettingDecision("heat.$(boundary.name).layer_cells", round(cells; sigdigits=2), :auto,
                "주의: 벽 근처에서 온도가 변하는 층에 칸이 $(round(cells; sigdigits=2))개뿐이라 열전달을 믿기 어렵다. " *
                "grid.cell_size를 $(round(size; sigdigits=2)) m쯤으로 줄인다"))
        end
    end
    return solution
end

function solve_fluid_heat(simulation::AbstractInternalFlow, settings)
    if settings.buoyancy !== nothing
        return buoyant_solution(simulation)
    end
    return solve_internal_heat(simulation, settings.boundaries; conductivity=settings.conductivity, specific_heat=settings.specific_heat,
                               port_temperatures=settings.temperatures)
end

function heat_report(solution::HeatSolution, table::AbstractDict)
    report = Pair{String, Float64}[]
    for (port, value) in zip(solution.simulation.region.ports, solution.port_temperatures_K)
        push!(report, "$(port.name)_temperature_K" => value)
    end
    for (index, boundary) in enumerate(solution.boundaries)
        mean, lowest, highest = solution.wall_temperatures_K[index]
        push!(report, "$(boundary.name)_heat_W" => solution.wall_heat_W[index], "$(boundary.name)_temperature_mean_K" => mean,
              "$(boundary.name)_temperature_min_K" => lowest, "$(boundary.name)_temperature_max_K" => highest)
    end
    for (boundary, radiated) in zip(solution.boundaries, solution.wall_radiation_W)
        push!(report, "$(boundary.name)_radiation_W" => radiated)
    end
    push!(report, "heat_balance_W" => solution.balance_W)
    for probe in get(table, "probes", Any[])
        push!(report, "$(probe["name"])_temperature_K" => temperature_at(solution, fluid_point(solution.simulation, probe["point"], probe["name"])))
    end
    return report
end
