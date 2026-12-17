# 케이스 파일로 3D 정적 구조 해석을 실행한다 (솔버 이름 "solid3d_static").
# 요소 크기와 큰 변형 여부에 "auto"를 쓸 수 있고, 툴이 고른 값과 이유를 기록한다.

const AXIS_NAMES = ("x", "y", "z")

function axis_number(name::AbstractString)
    position = findfirst(==(name), AXIS_NAMES)
    if position === nothing
        throw(ArgumentError("axis must be one of $(AXIS_NAMES), got $(repr(name))"))
    end
    return position
end

"""
    automatic_element_size(shape; max_elements=20000) -> (h, reason)

h = min(가장 얇은 변, 가장 긴 변 / 20). 2차 요소는 두께 방향 요소 1개로도 굽힘을 잘 나타낸다
(외팔보 L/t = 20에서 처짐 오차 0.03%). 가장 긴 변에는 요소가 20개 이상 들어간다.
요소 수 (경계 상자 기준)가 `max_elements`를 넘으면 h를 키운다 (이유에 적는다).
"""
function automatic_element_size(shape::Shape; max_elements::Integer=20000)
    extent = box_extent(bounding_box(shape))
    thinnest_m = minimum(extent)
    longest_m = maximum(extent)
    h = min(thinnest_m, longest_m / 20)
    reason = "2차 요소가 가장 얇은 변 $(round(thinnest_m; sigdigits=4)) m에 1개 이상, 가장 긴 변 $(round(longest_m; sigdigits=4)) m에 20개 이상"
    element_estimate = prod(ceil.(extent ./ h))
    if element_estimate > max_elements
        h *= cbrt(element_estimate / max_elements)
        reason *= "; 요소 수 상한 $(max_elements)개 때문에 키움 (얇은 변의 해상도가 낮음)"
    end
    return h, reason * " (h = $(round(h; sigdigits=4)) m)"
end

function face_selector_from_table(shape::Shape, entry::AbstractDict)
    region = nothing
    if haskey(entry, "region_min") || haskey(entry, "region_max")
        region = BoundingBox(entry["region_min"], entry["region_max"])
    end
    if haskey(entry, "face")
        selector = bounding_face(shape, entry["face"])
        return FaceSelector(selector.axis, selector.value_m; region=region)
    end
    if haskey(entry, "axis") && haskey(entry, "value")
        return FaceSelector(axis_number(entry["axis"]), entry["value"]; region=region)
    end
    throw(ArgumentError("boundary entry needs face = \"x_min\" (etc.) or axis and value"))
end

"""
    solid_problem_from_params(params; log=DecisionLog()) -> SolidProblem

케이스 표:
- `[geometry]`: `NuriGeometry.shape_from_table`.
- `[material]`: `youngs_modulus` (Pa), `poisson_ratio`, `density` (kg/m³, 선택).
- `[mesh]`: `element_size` (m 또는 `"auto"`, 기본 `"auto"`), `subdivision_depth` (기본 3).
- `[[fixed]]`: `face` 또는 `axis`·`value`, `components` (기본 `["x", "y", "z"]`), `displacement` (m, 기본 0).
- `[[load]]`: `face` 또는 `axis`·`value`, 그리고 `force` (N, 전체 힘) · `traction` (Pa) · `pressure` (Pa) 가운데 하나.
- `[body]`: `gravity` (m/s²).
- `[analysis]`: `penalty_factor` (기본 1e4).
"""
function solid_problem_from_params(params::AbstractDict; log::NuriCore.DecisionLog=NuriCore.DecisionLog())
    if !haskey(params, "geometry")
        throw(ArgumentError("solid3d_static needs a [geometry] table"))
    end
    if !haskey(params, "material")
        throw(ArgumentError("solid3d_static needs a [material] table"))
    end
    shape = shape_from_table(params["geometry"])
    material_table = params["material"]
    material = LinearElastic(material_table["youngs_modulus"], material_table["poisson_ratio"];
                             density_kg_m3=get(material_table, "density", 0.0))
    mesh_table = get(params, "mesh", Dict{String, Any}())
    element_size = NuriCore.decide_setting!(log, mesh_table, "element_size"; name="mesh.element_size") do
        automatic_element_size(shape)
    end
    mesh = solid_mesh(shape, element_size)

    supports = FixedSupport[]
    for entry in get(params, "fixed", Any[])
        face = face_quadrature(mesh, face_selector_from_table(shape, entry))
        components = [axis_number(name) for name in get(entry, "components", ["x", "y", "z"])]
        push!(supports, FixedSupport(face, components, point3(get(entry, "displacement", [0.0, 0.0, 0.0]))))
    end
    loads = SurfaceLoad[]
    for entry in get(params, "load", Any[])
        face = face_quadrature(mesh, face_selector_from_table(shape, entry))
        if haskey(entry, "force")
            push!(loads, surface_load_from_force(face, entry["force"]))
        elseif haskey(entry, "traction")
            push!(loads, SurfaceLoad(face, point3(entry["traction"])))
        elseif haskey(entry, "pressure")
            push!(loads, surface_load_from_pressure(face, entry["pressure"]))
        else
            throw(ArgumentError("load entry needs force, traction or pressure"))
        end
    end
    body = get(params, "body", Dict{String, Any}())
    analysis = get(params, "analysis", Dict{String, Any}())
    return SolidProblem(mesh, material; supports=supports, loads=loads,
                        gravity_m_s2=point3(get(body, "gravity", [0.0, 0.0, 0.0])),
                        penalty_factor=get(analysis, "penalty_factor", 1e4),
                        subdivision_depth=get(mesh_table, "subdivision_depth", 3))
end

"""
    run_solid3d_static_case(case) -> StaticResult

`solid_problem_from_params`의 표에 더해 `[analysis]`의 `geometric_nonlinearity` (`"auto"`, `"off"`, `"on"`,
기본 `"auto"`), `nonlinearity_tolerance` (기본 0.01), `buckling_check` (`"auto"`, `"off"`, `"on"`, 기본 `"auto"`),
`[output]`의 `vtk` (선택)를 읽는다.
"""
function run_solid3d_static_case(case::NuriCore.Case)
    log = NuriCore.DecisionLog()
    problem = solid_problem_from_params(case.params; log=log)
    analysis = get(case.params, "analysis", Dict{String, Any}())
    result = solve_static(problem; geometric_nonlinearity=get(analysis, "geometric_nonlinearity", "auto"),
                          tolerance=get(analysis, "nonlinearity_tolerance", 0.01),
                          buckling_check=get(analysis, "buckling_check", "auto"), log=log)
    output = get(case.params, "output", Dict{String, Any}())
    if haskey(output, "vtk")
        write_solid_vtk(output["vtk"], result.solution)
    end
    return result
end

"""
    solid3d_summary(result) -> String

요소·절점 수, 최대 변위, 최대 von Mises 응력, 판단 기록을 사람이 읽는 문자열로 만든다.
"""
function solid3d_summary(result::StaticResult)
    solution = result.solution
    mesh = solution.problem.mesh
    displacement_m, _ = max_displacement(solution)
    cut_count = count(element -> mesh.state[element] == :cut, mesh.active_elements)
    lines = String[
        "Elements: $(length(mesh.active_elements)) (cut $(cut_count)), nodes: $(mesh.node_count), h = $(round(mesh.element_size_m; sigdigits=4)) m",
        "Analysis: $(solution.nonlinear ? "large deformation" : "linear")" *
            (solution.nonlinear ? " ($(solution.load_steps) load steps, $(solution.newton_iterations) Newton iterations)" : ""),
        "Max displacement: $(round(displacement_m; sigdigits=6)) m",
        "Max von Mises stress: $(round(max_von_mises(solution); sigdigits=6)) Pa",
        "Decisions:",
        NuriCore.decision_report(result.decisions),
    ]
    return join(lines, "\n")
end

function __init__()
    NuriCore.register_solver!("solid3d_static", run_solid3d_static_case; summary=solid3d_summary)
end
