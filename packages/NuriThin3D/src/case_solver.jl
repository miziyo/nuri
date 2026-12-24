# 케이스 파일의 표를 뼈대의 모델로 바꿔 푼다 (`thin3d_static`).

"""
    ThinPointValues(name, position_m, displacement_m, rotation_rad)

`[[point]]`로 정한 점의 변위와 회전.
"""
struct ThinPointValues
    name::String
    position_m::Point3
    displacement_m::Point3
    rotation_rad::Point3
end

"""
    ThinCaseResult

`thin3d_static`의 결과: `solution` (`ThinSolution`), `beams` (막대 묶음마다의 힘과 응력), `reactions` (받침의 힘),
`columns` (눌린 막대의 좌굴 확인), `points` (정한 점의 변위), `decisions` (자동 설정과 이유).
"""
struct ThinCaseResult
    solution::ThinSolution
    beams::Vector{BeamPartResult}
    reactions::Vector{@NamedTuple{point::Int, force_n::Point3, torque_n_m::Point3}}
    columns::Vector{@NamedTuple{part::String, points::NTuple{2, Int}, compression_n::Float64, critical_n::Float64}}
    points::Vector{ThinPointValues}
    decisions::NuriCore.DecisionLog
end

const SUPPORT_COMPONENTS = ("x", "y", "z", "rx", "ry", "rz")
const SECTION_SIZES = Dict("circle" => ("diameter",), "pipe" => ("diameter", "thickness"), "rectangle" => ("width", "height"))

function required_value(table::AbstractDict, name::AbstractString, owner::AbstractString)
    if !haskey(table, name)
        throw(ArgumentError("$(owner) needs $(name)"))
    end
    return table[name]
end

function section_from_table(table::AbstractDict, owner::AbstractString)
    shape = required_value(table, "shape", owner)
    if !haskey(SECTION_SIZES, shape)
        throw(ArgumentError("$(owner) has an unknown shape $(repr(shape)); use circle, pipe or rectangle"))
    end
    sizes = [required_value(table, name, owner) for name in SECTION_SIZES[shape]]
    build = shape == "circle" ? circle_section : shape == "pipe" ? pipe_section : rectangle_section
    return build(sizes...)
end

function thin_material(shared::AbstractDict, own::AbstractDict, owner::AbstractString)
    table = merge(shared, own)
    return LinearElastic(required_value(table, "youngs_modulus", "the material of $(owner)"), required_value(table, "poisson_ratio", "the material of $(owner)");
                         density_kg_m3=get(table, "density", 0.0))
end

function beam_from_table(entry::AbstractDict, index::Integer, shared_material::AbstractDict)
    name = get(entry, "name", "beam $(index)")
    joints = get(entry, "joints", "rigid")
    if joints ∉ ("rigid", "pinned")
        throw(ArgumentError("joints of $(name) must be rigid or pinned, got $(repr(joints))"))
    end
    return BeamPart(name, required_value(entry, "lines", name), section_from_table(required_value(entry, "section", name), "the section of $(name)"),
                    thin_material(shared_material, get(entry, "material", Dict{String, Any}()), name); up=get(entry, "up", nothing), pinned=joints == "pinned")
end

function support_from_table(entry::AbstractDict, index::Integer)
    components = get(entry, "components", collect(SUPPORT_COMPONENTS))
    wrong = findfirst(name -> name ∉ SUPPORT_COMPONENTS, components)
    if wrong !== nothing
        throw(ArgumentError("fixed $(index) has an unknown component $(repr(components[wrong])); use $(join(SUPPORT_COMPONENTS, ", "))"))
    end
    values = [get(entry, "displacement", [0.0, 0.0, 0.0]); get(entry, "rotation", [0.0, 0.0, 0.0])]
    return PointSupport(collect(Int, required_value(entry, "points", "fixed $(index)")),
                        Tuple(name in components ? Float64(value) : nothing for (name, value) in zip(SUPPORT_COMPONENTS, values)))
end

"""
    thin_model_from_params(params) -> ThinModel

케이스의 표를 읽는다. 길이는 m, 힘은 N이다.
- `[geometry]`: `points` (점의 좌표 목록. 첫 점이 1번이다).
- `[material]`: `youngs_modulus`, `poisson_ratio`, `density`. 막대마다 `[beam.material]`로 바꿀 수 있다.
- `[[beam]]`: `name`, `lines` (두 점 번호의 목록), `[beam.section]` (`shape` = `"circle"`, `"pipe"`, `"rectangle"`와 치수), `up`, `joints` (`"rigid"`, `"pinned"`).
- `[[fixed]]`: `points`, `components` (`"x"`, `"y"`, `"z"`, `"rx"`, `"ry"`, `"rz"`), `displacement`, `rotation`.
- `[[load]]`: `points`와 `force`나 `torque` (점들에 똑같이 나눈다), 또는 `beam`과 `force_per_length`.
- `[body]`: `gravity`.
"""
function thin_model_from_params(params::AbstractDict)
    points = required_value(required_value(params, "geometry", "the case"), "points", "geometry")
    shared_material = get(params, "material", Dict{String, Any}())
    beams = [beam_from_table(entry, index, shared_material) for (index, entry) in enumerate(get(params, "beam", Any[]))]
    supports = [support_from_table(entry, index) for (index, entry) in enumerate(get(params, "fixed", Any[]))]
    point_loads, beam_loads = PointLoad[], BeamLoad[]
    for (index, entry) in enumerate(get(params, "load", Any[]))
        if haskey(entry, "beam")
            push!(beam_loads, BeamLoad(entry["beam"], point3(required_value(entry, "force_per_length", "load $(index)"))))
        elseif haskey(entry, "force") || haskey(entry, "torque")
            push!(point_loads, PointLoad(collect(Int, required_value(entry, "points", "load $(index)")), get(entry, "force", [0.0, 0.0, 0.0]);
                                         torque_n_m=get(entry, "torque", [0.0, 0.0, 0.0])))
        else
            throw(ArgumentError("load $(index) needs points with force or torque, or beam with force_per_length"))
        end
    end
    gravity = get(get(params, "body", Dict{String, Any}()), "gravity", [0.0, 0.0, 0.0])
    return ThinModel(points; beams=beams, supports=supports, point_loads=point_loads, beam_loads=beam_loads, gravity_m_s2=gravity)
end

"""
    run_thin3d_static_case(case) -> ThinCaseResult

케이스의 표 (`thin_model_from_params`)와 `[mesh]` (`element_size`), `[[point]]` (`name`, `position`), `[output]` (`vtk`)를 읽어
K u = f를 푼다.
"""
function run_thin3d_static_case(case::NuriCore.Case)
    params = case.params
    log = NuriCore.DecisionLog()
    model = thin_model_from_params(params)
    entries = get(params, "point", Any[])
    positions = Point3[point3(required_value(entry, "position", "point $(index)")) for (index, entry) in enumerate(entries)]
    mesh = thin_mesh(model; element_size_m=element_size!(log, model, get(params, "mesh", Dict{String, Any}())), extra_points=positions)
    solution = solve_thin(model; mesh=mesh)
    points = map(enumerate(entries)) do (index, entry)
        node = measured_node(mesh, length(model.points) + index)
        return ThinPointValues(get(entry, "name", "point $(index)"), positions[index], node_displacement(solution, node), node_rotation(solution, node))
    end
    columns = column_checks(solution)
    record_columns!(log, columns)
    output = get(params, "output", Dict{String, Any}())
    if haskey(output, "vtk")
        write_thin_vtk(output["vtk"], solution)
    end
    return ThinCaseResult(solution, beam_part_results(solution), support_reactions(solution), columns, points, log)
end

function element_size!(log::NuriCore.DecisionLog, model::ThinModel, mesh_table::AbstractDict)
    size = get(mesh_table, "element_size", "auto")
    if !NuriCore.is_auto_value(size)
        push!(log, NuriCore.SettingDecision("mesh.element_size", size, :user, "케이스에서 정한 값"))
        return Float64(size)
    end
    push!(log, NuriCore.SettingDecision("mesh.element_size", "auto", :auto,
                                        "이음점 사이의 막대를 $(DEFAULT_BEAM_DIVISIONS)개로 나눔 (핀 막대는 1개). 막대 끝의 힘과 변위는 나누는 수와 무관하게 보 이론의 정확한 값임"))
    return nothing
end

# 잴 자리에 놓인 절점: 모델의 점과 같은 자리면 그 점, 막대의 중간이면 거기에 둔 절점.
function measured_node(mesh::ThinMesh, extra_node::Integer)
    used = Set(node for beam in mesh.beams for node in beam.nodes)
    if extra_node in used
        return extra_node
    end
    place = mesh.coordinates_m[extra_node]
    distance(node) = norm3(sub3(mesh.coordinates_m[node], place))
    nearest = argmin(distance, sort(collect(used)))
    size_m = maximum(beam -> beam.length_m, mesh.beams)
    if distance(nearest) > 1e-6 * size_m
        throw(ArgumentError("point $(place) is not on a beam (or it is in the middle of a pinned beam); the nearest node is at $(mesh.coordinates_m[nearest])"))
    end
    return nearest
end

const SAFE_COLUMN_FACTOR = 3.0

# 눌린 막대가 좌굴 하중에 가까우면 알린다.
function record_columns!(log::NuriCore.DecisionLog, columns)
    if isempty(columns)
        return log
    end
    worst = argmin(column -> column.critical_n / column.compression_n, columns)
    factor = worst.critical_n / worst.compression_n
    text = "막대 $(worst.part)의 점 $(worst.points[1])과 $(worst.points[2]) 사이: 미는 힘 $(rounded(worst.compression_n)) N, " *
           "두 끝이 핀인 기둥의 좌굴 하중 $(rounded(worst.critical_n)) N"
    if factor <= 1
        reason = "경고: $(text). 막대가 휘어 무너질 수 있음. 이 결과는 좌굴을 풀지 않은 값임. 단면을 키우거나 막대를 짧게 하십시오"
    elseif factor < SAFE_COLUMN_FACTOR
        reason = "주의: $(text). 여유가 $(SAFE_COLUMN_FACTOR)배보다 작음. 초기 휨이 있으면 더 일찍 휨"
    else
        reason = "$(text): 막대 하나하나의 좌굴 걱정 없음"
    end
    push!(log, NuriCore.SettingDecision("column_check", rounded(factor), :auto, reason))
    return log
end

rounded(value) = round(value; sigdigits=4)
point_text(values) = "(" * join([string(round(value; sigdigits=6)) for value in values], ", ") * ")"

"""
    thin_max_displacement(solution) -> (value_m, point_m)

절점의 변위 가운데 가장 큰 크기와 그 자리.
"""
function thin_max_displacement(solution::ThinSolution)
    node = argmax(node -> norm3(node_displacement(solution, node)), eachindex(solution.mesh.coordinates_m))
    return norm3(node_displacement(solution, node)), solution.mesh.coordinates_m[node]
end

"""
    thin3d_summary(result) -> String

결과를 사람이 읽는 글로 바꾼다.
"""
function thin3d_summary(result::ThinCaseResult)
    mesh = result.solution.mesh
    displacement_m, place = thin_max_displacement(result.solution)
    lines = ["Beam elements: $(length(mesh.beams)), nodes: $(length(mesh.coordinates_m))",
             "Max displacement: $(round(displacement_m; sigdigits=6)) m at $(point_text(place)) m"]
    for beam in result.beams
        push!(lines, "Beam $(beam.name): max von Mises $(rounded(beam.stress_pa)) Pa at $(point_text(beam.stress_at_m)) m, tension $(rounded(beam.tension_n)) N, " *
                     "compression $(rounded(beam.compression_n)) N, bending $(rounded(beam.bending_n_m)) N·m, torsion $(rounded(beam.torsion_n_m)) N·m")
    end
    for point in result.points
        push!(lines, "Point $(point.name) $(point_text(point.position_m)) m: displacement $(point_text(point.displacement_m)) m, rotation $(point_text(point.rotation_rad)) rad")
    end
    for reaction in result.reactions
        push!(lines, "Support at point $(reaction.point): force $(point_text(reaction.force_n)) N, torque $(point_text(reaction.torque_n_m)) N·m")
    end
    return join([lines; "Decisions:"; NuriCore.decision_report(result.decisions)], "\n")
end

function __init__()
    NuriCore.register_solver!("thin3d_static", run_thin3d_static_case; summary=thin3d_summary)
end
