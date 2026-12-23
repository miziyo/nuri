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
    for name in ("flow", "solid")
        if !haskey(params, name)
            throw(ArgumentError("conjugate_heat3d needs a [$(name)] table"))
        end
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
    log = NuriCore.DecisionLog()
    solid = located_geometry(params["solid"], base_directory)
    problem, _, _ = NuriHeat3D.heat3d_problem_from_case(solid; log=log)
    settings = NuriHeat3D.decide_heat3d_mesh!(log, problem.shape, get(solid, "mesh", Dict{String, Any}()))
    space = NuriHeat3D.Q1Space(problem, NuriHeat3D.initial_heat_octree(problem.shape, settings))

    coupled = Ref{Union{Nothing, ConjugateHeatSolution}}(nothing)
    function solve_heat(simulation, fluid)
        faces = NuriCore.decide_setting!(log, get(params, "interface", Dict{String, Any}()), "flow_faces"; name="interface.flow_faces") do
            (touching_faces(simulation, problem.shape), "고체 표면에 닿는 유체 벽 면")
        end
        numbers = NuriGeometry.face_numbers(simulation.region.wall_region.catalog, faces)
        coupled[] = solve_conjugate_heat(simulation, fluid.boundaries, numbers, problem, space; conductivity=fluid.conductivity,
                                         specific_heat=fluid.specific_heat, port_temperatures=fluid.temperatures)
        return coupled[].fluid
    end
    flow = NuriFlow3D.run_flow3d_internal(params["flow"]; base_directory=base_directory, monitor=monitor, solve_heat=solve_heat)
    if coupled[] === nothing
        throw(ArgumentError("[flow.fluid] needs conductivity and specific_heat"))
    end
    heat = coupled[]
    output = get(solid, "output", Dict{String, Any}())
    if haskey(output, "vtk")
        NuriHeat3D.write_heat_vtk(joinpath(base_directory, output["vtk"]), space, heat.solid.temperature_K)
    end
    return ConjugateHeatCaseResult(flow, heat, solid_report(heat, solid), log)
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
end
