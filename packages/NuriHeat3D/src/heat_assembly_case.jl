# 케이스 파일의 [[part]]로 재료가 다른 부품을 이은 열전도를 푼다.

is_heat_assembly(params::AbstractDict) = !isempty(get(params, "part", Any[]))

const ASSEMBLY_ONLY_ONE_PART = ("geometry", "goal", "defeaturing", "protect")

"""
    heat_assembly_from_case(params; transient=false, log=DecisionLog()) -> (assembly, mesh_settings)

`[[part]]` (`name`, `[part.geometry]`, `[part.material]`, `[part.source]`, `[part.mesh]`)마다 문제와 격자 설정을 만든다. 부품에 없는 표는 전체의 `[material]`, `[source]`, `[mesh]`를 쓴다.
`[[boundary]]`에는 `part`가 있어야 한다. `[[contact]]` (`parts`, `conductance`)는 맞닿은 면의 열전달 계수 (W/(m² K))다. 0이면 열이 넘어가지 않고, 적지 않은 쌍은 빈틈없이 붙은 것으로 본다.
"""
function heat_assembly_from_case(params::AbstractDict; transient::Bool=false, log::NuriCore.DecisionLog=NuriCore.DecisionLog())
    for key in ASSEMBLY_ONLY_ONE_PART
        if haskey(params, key)
            throw(ArgumentError("[$(key)] cannot be used with [[part]] in a heat case"))
        end
    end
    entries = params["part"]
    names = [string(required_entry(entry, "name")) for entry in entries]
    if length(names) < 2 || !allunique(names)
        throw(ArgumentError("[[part]] needs at least two parts with different names, got $(names)"))
    end
    boundaries = get(params, "boundary", Any[])
    owners = [part_position(get(entry, "part", nothing), names, "boundary $(index)") for (index, entry) in enumerate(boundaries)]
    condition_numbers = [findall(==(part), owners) for part in eachindex(names)]
    problems = HeatProblem3D[]
    settings = Heat3DMeshSettings[]
    for (entry, name, numbers) in zip(entries, names, condition_numbers)
        merged(key) = merge(Dict{String, Any}(get(params, key, Dict{String, Any}())), get(entry, key, Dict{String, Any}()))
        part_params = Dict{String, Any}("geometry" => required_entry(entry, "geometry"), "material" => merged("material"), "source" => merged("source"),
                                        "boundary" => boundaries[numbers])
        if haskey(params, "time")
            part_params["time"] = params["time"]
        end
        part_log = NuriCore.DecisionLog()
        problem, _, _ = heat3d_problem_from_case(part_params; transient=transient, log=part_log)
        push!(problems, problem)
        push!(settings, decide_heat3d_mesh!(part_log, problem.shape, merged("mesh")))
        for decision in part_log.decisions
            push!(log, NuriCore.SettingDecision("part.$(name).$(decision.name)", decision.value, decision.mode, decision.reason; estimate=decision.estimate))
        end
    end
    assembly = HeatAssembly(names, problems; resistances=contact_resistances(get(params, "contact", Any[]), names), condition_numbers=condition_numbers)
    return assembly, settings
end

function part_position(name, names, label)
    position = findfirst(==(name), names)
    if position === nothing
        throw(ArgumentError("$(label) needs `part`, one of $(join(repr.(names), ", ")); got $(repr(name))"))
    end
    return position
end

function contact_resistances(entries, names)
    resistances = Dict{Tuple{Int, Int}, Float64}()
    for (index, entry) in enumerate(entries)
        pair = [part_position(name, names, "contact $(index)") for name in required_entry(entry, "parts")]
        if length(pair) != 2 || pair[1] == pair[2]
            throw(ArgumentError("contact $(index): `parts` needs two different parts"))
        end
        key = minmax(pair...)
        conductance_W_m2K = Float64(get(entry, "conductance", Inf))
        if haskey(resistances, key) || conductance_W_m2K < 0
            throw(ArgumentError("contact $(index): list each pair once with a nonnegative conductance"))
        end
        resistances[key] = 1 / conductance_W_m2K
    end
    return resistances
end

assembly_space(assembly::HeatAssembly, settings) =
    AssemblySpace(assembly, [initial_heat_octree(problem.shape, own) for (problem, own) in zip(assembly.problems, settings)])

# 이어진 부품의 묶음마다 온도의 높이를 정하는 조건이 있어야 한다. 같은 공동에서 복사열을 주고받는 부품도 이어진 것이다.
function check_temperature_level(assembly::HeatAssembly, links::Vector{PartLink})
    group = collect(eachindex(assembly.problems))
    for link in links
        if isfinite(link.resistance_m2K_W)
            group[group .== group[link.a]] .= group[link.b]
        end
    end
    cavity_names = [[condition.cavity for condition in problem.boundary_conditions if condition isa CavityRadiationBC] for problem in assembly.problems]
    for name in unique(reduce(vcat, cavity_names))
        members = findall(names -> name in names, cavity_names)
        group[in.(group, Ref(group[members]))] .= group[first(members)]
    end
    for number in unique(group)
        members = findall(==(number), group)
        if !any(member -> fixes_temperature_level(assembly.problems[member]), members)
            throw(ArgumentError("steady heat conduction needs a temperature, convection or radiation boundary on every connected group of parts; missing on $(join(repr.(assembly.names[members]), ", "))"))
        end
    end
    return nothing
end

"""
    run_heat_assembly_case(params; transient=false) -> Heat3DCaseResult

재료가 다른 부품을 이은 케이스. 결과의 `problem`은 `HeatAssembly`, `space`는 `AssemblySpace`, `mesh_settings`는 부품마다의 설정이다.
"""
function run_heat_assembly_case(params::AbstractDict; transient::Bool=false)
    log = NuriCore.DecisionLog()
    assembly, settings = heat_assembly_from_case(params; transient=transient, log=log)
    if !transient && isfinite(shortest_change(assembly))
        throw(ArgumentError("time_profile needs heat3d_transient; a steady case has no time"))
    end
    space = assembly_space(assembly, settings)
    solution, transient_result, step_change = nothing, nothing, nothing
    if transient
        transient_result, step_change = solve_with_time_step!(log, assembly, space, required_entry(params, "time"))
        operator, temperature_K = transient_result.operator, transient_result.temperatures_K[end]
    else
        operator = assemble_operator(assembly, space)
        check_temperature_level(assembly, operator.links)
        solution = solve_steady(operator)
        temperature_K = solution.temperature_K
    end
    for link in operator.links
        text = link.resistance_m2K_W == 0 ? "빈틈없이 붙은 것으로 봄" : isinf(link.resistance_m2K_W) ? "열이 넘어가지 않음" :
               "열전달 계수 $(round(1 / link.resistance_m2K_W; sigdigits=4)) W/(m² K)"
        push!(log, NuriCore.SettingDecision("contact.$(assembly.names[link.a]).$(assembly.names[link.b])", link.area_m2,
                                            haskey(assembly.resistances, (link.a, link.b)) ? :user : :auto, "맞닿은 넓이 (m²). $(text)"))
    end
    names, points, values = assembly_probes(assembly, space, temperature_K, get(params, "probe", Any[]))
    return Heat3DCaseResult(assembly, space, temperature_K, solution, transient_result, step_change, nothing, AdaptiveStep[], nothing, names, points, values, settings, log)
end

# 측정점의 온도. 두 부품이 만나는 자리에서는 `part`로 부품을 고른다.
function assembly_probes(assembly::HeatAssembly, space::AssemblySpace, temperature_K, entries)
    names, points, values = String[], NTuple{3, Float64}[], Float64[]
    for (index, entry) in enumerate(entries)
        point = Tuple(Float64.(required_entry(entry, "point")))
        name = get(entry, "name", "probe $(index)")
        if haskey(entry, "part")
            part = part_position(entry["part"], assembly.names, "probe $(repr(name))")
            value = surface_temperature(space.parts[part], view(temperature_K, part_nodes(space, part)), point)
        else
            value = surface_temperature(space, temperature_K, point)
        end
        if value === nothing
            throw(ArgumentError("probe '$(name)' at $(point) is outside the parts"))
        end
        push!(names, name)
        push!(points, point)
        push!(values, value)
    end
    return names, points, values
end
