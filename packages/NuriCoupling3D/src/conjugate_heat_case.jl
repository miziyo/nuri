# 케이스 파일로 유체와 고체를 이은 정상 열전달을 푼다 (솔버 이름 "conjugate_heat3d").

const SOLID_KEYS = Set(["geometry", "material", "source", "boundary", "mesh", "probe", "output"])

"""
    ConjugateHeatCaseResult

`conjugate_heat3d` 솔버의 결과: 유동 결과 `flow` (`NuriFlow3D.FlowCaseResult`), 온도 `heat` (`ConjugateHeatSolution`),
고체의 보고값 `solid_report`, 판단 기록 `decisions` (고체 쪽. 유동 쪽은 `flow.decisions`).
"""
struct ConjugateHeatCaseResult
    flow::NuriFlow3D.FlowCaseResult
    heat::ConjugateHeatSolution
    solid_report::Vector{Pair{String, Float64}}
    decisions::NuriCore.DecisionLog
end

"""
    run_conjugate_heat_case(params; base_directory=".", monitor=nothing) -> ConjugateHeatCaseResult

- `[flow]`: 내부 유동의 표 (`[flow.fluid]`, `[flow.geometry]`, `[[flow.port]]`, `[flow.grid]`, …). `flow3d` 케이스와 같다.
  `[flow.fluid]`에는 `conductivity`와 `specific_heat`, 들어오는 포트에는 `temperature`가 있어야 한다.
  `[[flow.heat]]`에는 고체와 닿지 않는 벽만 쓴다.
- `[solid]`: 고체 열전도의 표 (`[solid.geometry]`, `[solid.material]`, `[[solid.boundary]]`, `[solid.source]`, `[solid.mesh]`,
  `[[solid.probe]]`). `heat3d_steady` 케이스와 같다. 유체와 닿는 면에는 조건을 주지 않는다. `[solid.output]`의 `vtk`는 온도 파일이다.
- `[interface]` (선택): `flow_faces`: 고체와 닿는 유체 벽 면의 번호. 기본 "auto"는 고체 표면에 닿는 면을 찾는다.

두 형상은 같은 좌표에 있어야 하고, 닿는 면의 모양이 같아야 한다.
"""
function run_conjugate_heat_case(params::AbstractDict; base_directory::AbstractString=".", monitor=nothing)
    if !haskey(params, "flow")
        throw(ArgumentError("conjugate_heat3d needs a [flow] table"))
    end
    log = NuriCore.DecisionLog()
    part = solid_part_from_case(params, base_directory, log)
    coupled = Ref{Union{Nothing, ConjugateHeatSolution}}(nothing)
    function solve_heat(simulation, fluid)
        coupled[] = solve_solid_part(part, simulation, fluid, fluid.temperatures)
        return coupled[].fluid
    end
    flow = NuriFlow3D.run_flow3d_internal(params["flow"]; base_directory=base_directory, monitor=monitor, solve_heat=solve_heat)
    if coupled[] === nothing
        throw(ArgumentError("[flow.fluid] needs conductivity and specific_heat"))
    end
    write_solid_part(part, coupled[], base_directory)
    return ConjugateHeatCaseResult(flow, coupled[], solid_report(coupled[], part.solid), log)
end

# 케이스 파일의 `[solid]`와 `[interface]`로 만든 고체. `interface_faces`는 흐름을 한 번 푼 뒤에 채운다.
# `changes_with_time`은 `time_profile`이 있는 열유속이나 열원이 있는지다.
struct SolidPart{P <: NuriHeat3D.HeatProblem3D, S <: NuriHeat3D.Q1Space}
    solid::Dict{String, Any}
    problem::P
    space::S
    interface::Dict{String, Any}
    interface_faces::Vector{Int}
    changes_with_time::Bool
    log::NuriCore.DecisionLog
end

function solid_part_from_case(params::AbstractDict, base_directory::AbstractString, log::NuriCore.DecisionLog; transient::Bool=false)
    if !haskey(params, "solid")
        throw(ArgumentError("the coupled temperature needs a [solid] table"))
    end
    unknown = sort([key for key in keys(params["solid"]) if key ∉ SOLID_KEYS])
    if !isempty(unknown)
        throw(ArgumentError("[solid] has unknown keys $(join(unknown, ", ")); available: $(join(sort(collect(SOLID_KEYS)), ", "))"))
    end
    if get(get(params["solid"], "mesh", Dict{String, Any}()), "goal_refinement", "auto") ∉ ("auto", false)
        throw(ArgumentError("[solid.mesh] goal_refinement cannot be used with conjugate_heat3d; set surface_level or root_cells"))
    end
    if any(key -> key != "flow_faces", keys(get(params, "interface", Dict{String, Any}())))
        throw(ArgumentError("[interface] has only the key flow_faces"))
    end
    solid = located_geometry(params["solid"], base_directory)
    boundary_factors = take_time_profiles!(solid, "boundary", "solid.boundary", transient)
    source_factors = take_time_profiles!(solid, "source", "solid.source", transient)
    if transient
        # 처음 온도는 시각 0의 정상 온도로 바뀌므로 여기의 값은 쓰이지 않는다.
        solid["time"] = Dict{String, Any}("initial_temperature" => 0.0)
    end
    problem, _, _ = NuriHeat3D.heat3d_problem_from_case(solid; log=log, transient=transient)
    problem = with_time_factors(problem, boundary_factors, get(source_factors, 1, nothing))
    settings = NuriHeat3D.decide_heat3d_mesh!(log, problem.shape, get(solid, "mesh", Dict{String, Any}()))
    space = NuriHeat3D.Q1Space(problem, NuriHeat3D.initial_heat_octree(problem.shape, settings))

    return SolidPart(solid, problem, space, Dict{String, Any}(get(params, "interface", Dict{String, Any}())), Int[],
                     !isempty(boundary_factors) || !isempty(source_factors), log)
end

# 표 `table[key]`의 항목마다 `time_profile`을 꺼내 지우고, 항목의 번호 → 시간의 함수를 돌려준다. 열유속과 열원에만 쓸 수 있다.
function take_time_profiles!(table::AbstractDict, key::AbstractString, label::AbstractString, transient::Bool)
    factors = Dict{Int, Any}()
    given = get(table, key, Any[])
    entries = given isa AbstractDict ? Any[given] : given
    kept = Any[]
    for (index, entry) in enumerate(entries)
        if haskey(entry, "time_profile")
            if !transient
                throw(ArgumentError("$(label) $(index): time_profile needs a [time] table in a circuit_part3d case"))
            elseif key != "source" && get(entry, "kind", nothing) != "heat_flux"
                throw(ArgumentError("$(label) $(index): time_profile needs kind = \"heat_flux\""))
            end
            factors[index] = NuriFlow3D.signal_from_table(entry["time_profile"], "$(label) $(index)")
        end
        push!(kept, Dict{String, Any}(name => value for (name, value) in entry if name != "time_profile"))
    end
    if haskey(table, key)
        table[key] = given isa AbstractDict ? only(kept) : kept
    end
    return factors
end

function with_time_factors(problem::NuriHeat3D.HeatProblem3D, boundary_factors::AbstractDict, source_factor)
    if isempty(boundary_factors) && source_factor === nothing
        return problem
    end
    conditions = map(enumerate(problem.boundary_conditions)) do (index, condition)
        haskey(boundary_factors, index) ? NuriHeat3D.HeatFluxBC(condition.selector, timed_value(condition.flux_in_W_m2, boundary_factors[index])) : condition
    end
    source = source_factor === nothing ? problem.source_W_m3 : timed_value(problem.source_W_m3, source_factor)
    return NuriHeat3D.HeatProblem3D(problem.shape; conductivity_W_mK=problem.conductivity_W_mK, source_W_m3=source, boundary_conditions=conditions,
                                    density_heat_capacity_J_m3K=problem.density_heat_capacity_J_m3K, initial_temperature_K=problem.initial_temperature_K)
end

timed_value(value::Real, factor) = (x, t) -> value * factor(t)

# 풀어 둔 흐름 `simulation`에서 포트로 들어오는 온도가 `port_temperatures`일 때 유체와 고체의 온도
function solve_solid_part(part::SolidPart, simulation, fluid, port_temperatures)
    return solve_conjugate_heat(simulation, fluid.boundaries, interface_faces!(part, simulation), part.problem, part.space; conductivity=fluid.conductivity,
                                specific_heat=fluid.specific_heat, port_temperatures=port_temperatures)
end

# 고체와 닿는 유체 벽 면의 번호. 처음 부를 때 찾는다.
function interface_faces!(part::SolidPart, simulation)
    if isempty(part.interface_faces)
        faces = NuriCore.decide_setting!(part.log, part.interface, "flow_faces"; name="interface.flow_faces") do
            (touching_faces(simulation, part.problem.shape), "고체 표면에 닿는 유체 벽 면")
        end
        append!(part.interface_faces, NuriGeometry.face_numbers(simulation.region.wall_region.catalog, faces))
    end
    return part.interface_faces
end

function write_solid_part(part::SolidPart, heat::ConjugateHeatSolution, base_directory::AbstractString)
    output = get(part.solid, "output", Dict{String, Any}())
    if haskey(output, "vtk")
        NuriHeat3D.write_heat_vtk(joinpath(base_directory, output["vtk"]), part.space, heat.solid.temperature_K)
    end
    return nothing
end

# 고체의 형상 파일도 유체와 같은 폴더를 기준으로 찾는다.
function located_geometry(solid::AbstractDict, base_directory::AbstractString)
    located = Dict{String, Any}(solid)
    geometry = Dict{String, Any}(NuriHeat3D.required_entry(solid, "geometry"))
    for key in ("step", "stl")
        if haskey(geometry, key)
            geometry[key] = joinpath(base_directory, geometry[key])
        end
    end
    located["geometry"] = geometry
    return located
end

function solid_report(heat::ConjugateHeatSolution, solid::AbstractDict)
    space, temperature = heat.solid.operator.space, heat.solid.temperature_K
    report = Pair{String, Float64}["solid_to_fluid_heat_W" => heat.interface_heat_W]
    for (index, value) in enumerate(heat.solid_heat_W)
        push!(report, "solid_boundary$(index)_heat_W" => value)
    end
    if heat.source_W != 0
        push!(report, "solid_source_heat_W" => heat.source_W)
    end
    push!(report, "solid_heat_balance_W" => heat.solid_balance_W)
    lowest, highest = surface_temperature_range(space, temperature)
    push!(report, "solid_surface_temperature_min_K" => lowest, "solid_surface_temperature_max_K" => highest)
    for (index, entry) in enumerate(get(solid, "probe", Any[]))
        name = get(entry, "name", "probe$(index)")
        field = NuriHeat3D.evaluate_field(space, temperature, Tuple(Float64.(NuriHeat3D.required_entry(entry, "point"))))
        if field === nothing
            throw(ArgumentError("probe $(repr(name)) is outside the solid"))
        end
        push!(report, "$(name)_temperature_K" => field[1])
    end
    return report
end

# 고체 표면 적분점의 온도 범위 (K)
function surface_temperature_range(space::NuriHeat3D.Q1Space, temperature::AbstractVector)
    lowest, highest = Inf, -Inf
    for (number, quadrature) in enumerate(space.quadratures)
        nodal = NuriHeat3D.element_values(space, temperature, number)
        for point in quadrature.surface_points
            value = sum(NuriHeat3D.q1_shape_values(point) .* nodal)
            lowest, highest = min(lowest, value), max(highest, value)
        end
    end
    return lowest, highest
end

"""
    conjugate_heat_summary(result) -> String

유동의 요약, 고체의 보고값, 판단 기록을 사람이 읽는 문자열로 만든다.
"""
function conjugate_heat_summary(result::ConjugateHeatCaseResult)
    space = result.heat.solid.operator.space
    lines = ["Flow", NuriFlow3D.flow3d_summary(result.flow), "Solid",
             "Elements: $(NuriHeat3D.element_count(space)), unknowns: $(NuriHeat3D.free_count(space))",
             "Coupling: $(result.heat.iterations) solves, largest temperature gap $(round(result.heat.temperature_gap_K; sigdigits=2)) K"]
    append!(lines, [@sprintf("%s = %.6g", name, value) for (name, value) in result.solid_report])
    push!(lines, "Decisions:", NuriCore.decision_report(result.decisions))
    return join(lines, "\n")
end

run_conjugate_heat(case::NuriCore.Case) = run_conjugate_heat_case(case.params)

function __init__()
    NuriCore.register_solver!("conjugate_heat3d", run_conjugate_heat; summary=conjugate_heat_summary)
    NuriCore.register_solver!("circuit_part3d", run_circuit_part; summary=circuit_part_summary)
end
