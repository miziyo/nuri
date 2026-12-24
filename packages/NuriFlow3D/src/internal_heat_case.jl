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
    for (entry, port) in zip(params["port"], ports)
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
    prandtl = Float64(fluid["viscosity"]) * Float64(fluid["density"]) * specific_heat / conductivity
    return (conductivity=conductivity, specific_heat=specific_heat, temperatures=temperatures, boundaries=boundaries, prandtl=prandtl)
end

function heat_boundary_from_table(catalog::FaceCatalog, entry::AbstractDict, index::Integer, log::NuriCore.DecisionLog)
    name = String(get(entry, "name", "heat$(index)"))
    label = "heat $(repr(name))"
    kind = get(entry, "kind", nothing)
    if !haskey(HEAT_KEYS, kind)
        throw(ArgumentError("$(label): unknown kind $(repr(kind)); available: temperature, heat_flux, convection"))
    end
    values = HEAT_KEYS[kind]
    check_entry_keys(entry, Set(["name", "faces", "kind", values...]), label)
    for key in values
        if !haskey(entry, key)
            throw(ArgumentError("$(label): kind = $(repr(kind)) needs $(join(values, " and "))"))
        end
    end
    numbers = NuriGeometry.face_numbers(catalog, entry["faces"])
    push!(log, NuriCore.SettingDecision("heat.$(name).faces", entry["faces"], :user, faces_text(catalog, numbers)))
    arguments = [Float64(entry[key]) for key in values]
    condition = kind == "temperature" ? FixedWallTemperature(arguments...) : kind == "heat_flux" ? WallHeatFlux(arguments...) : WallConvection(arguments...)
    return HeatBoundary(name, numbers, condition)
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

solve_fluid_heat(simulation::AbstractInternalFlow, settings) =
    solve_internal_heat(simulation, settings.boundaries; conductivity=settings.conductivity, specific_heat=settings.specific_heat,
                        port_temperatures=settings.temperatures)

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
    push!(report, "heat_balance_W" => solution.balance_W)
    for probe in get(table, "probes", Any[])
        push!(report, "$(probe["name"])_temperature_K" => temperature_at(solution, fluid_point(solution.simulation, probe["point"], probe["name"])))
    end
    return report
end
