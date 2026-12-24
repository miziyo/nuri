# 케이스 파일의 표를 막대와 껍질의 모델로 바꿔 푼다 (`thin3d_static`).

"""
    ThinPointValues(name, position_m, displacement_m, rotation_rad, layers)

`[[point]]`로 정한 점의 변위와 회전. 껍질의 점이면 `layers`에 층마다 (법선 쪽 면, 반대쪽 면)의 응력 텐서 (전체 좌표, Pa)가 있다. 막대의 점이면 비어 있다.
"""
struct ThinPointValues
    name::String
    position_m::Point3
    displacement_m::Point3
    rotation_rad::Point3
    layers::Vector{NTuple{2, Matrix{Float64}}}
end

"""
    ThinCaseResult

`thin3d_static`의 결과: `solution` (`ThinSolution`), `beams` (막대 묶음마다의 힘과 응력), `shells` (껍질마다의 응력과 처짐), `reactions` (받침의 힘),
`contacts` (닿은 껍질이 서로 미는 힘), `reinforcements` (필요한 철근),
`columns` (눌린 막대의 좌굴 확인), `points` (정한 점의 변위), `decisions` (자동 설정과 이유).
"""
struct ThinCaseResult
    solution::ThinSolution
    beams::Vector{BeamPartResult}
    shells::Vector{ShellPartResult}
    reactions::Vector{SupportReaction}
    contacts::Vector{ContactResult}
    reinforcements::Vector{ReinforcementResult}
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

function shell_from_table(entry::AbstractDict, index::Integer, shared_material::AbstractDict)
    name = get(entry, "name", "shell $(index)")
    if haskey(entry, "corners") == haskey(entry, "cylinder")
        throw(ArgumentError("$(name) needs either corners or cylinder"))
    end
    if haskey(entry, "layer") == haskey(entry, "thickness")
        throw(ArgumentError("$(name) needs either thickness or layer"))
    end
    tables = haskey(entry, "layer") ? entry["layer"] : [entry]
    own_material = merge(shared_material, get(entry, "material", Dict{String, Any}()))
    layers = map(enumerate(tables)) do (number, table)
        owner = haskey(entry, "layer") ? "layer $(number) of $(name)" : name
        return ShellLayer(required_value(table, "thickness", owner), thin_material(own_material, get(table, "material", Dict{String, Any}()), owner);
                          behavior=Symbol(get(table, "behavior", "elastic")))
    end
    if haskey(entry, "corners")
        return ShellPart(name, entry["corners"], layers)
    end
    tube = entry["cylinder"]
    owner = "the cylinder of $(name)"
    return ShellPart(name, CylinderFace(required_value(tube, "start", owner), required_value(tube, "stop", owner), required_value(tube, "radius", owner)), layers)
end

# 관의 끝은 `"이름.start"`, `"이름.stop"`으로 적는다.
function tube_end(text::AbstractString, owner::AbstractString)
    parts = rsplit(text, '.'; limit=2)
    if length(parts) != 2 || parts[2] ∉ ("start", "stop")
        throw(ArgumentError("$(owner) has an unknown end $(repr(text)); write \"name.start\" or \"name.stop\""))
    end
    return (String(parts[1]), Symbol(parts[2]))
end

place_from_table(entry::AbstractDict, owner::AbstractString) =
    ThinPlace(; points=get(entry, "points", Int[]), edges=get(entry, "edges", []), surfaces=get(entry, "shells", String[]),
              ends=[tube_end(text, owner) for text in get(entry, "ends", String[])])

function support_from_table(entry::AbstractDict, index::Integer)
    components = get(entry, "components", collect(SUPPORT_COMPONENTS))
    wrong = findfirst(name -> name ∉ SUPPORT_COMPONENTS, components)
    if wrong !== nothing
        throw(ArgumentError("fixed $(index) has an unknown component $(repr(components[wrong])); use $(join(SUPPORT_COMPONENTS, ", "))"))
    end
    values = [get(entry, "displacement", [0.0, 0.0, 0.0]); get(entry, "rotation", [0.0, 0.0, 0.0])]
    return ThinSupport(place_from_table(entry, "fixed $(index)"),
                       Tuple(name in components ? Float64(value) : nothing for (name, value) in zip(SUPPORT_COMPONENTS, values)))
end

function reinforcement_from_table(entry::AbstractDict, index::Integer)
    owner = "reinforcement $(index)"
    return ShellReinforcement(required_value(entry, "shell", owner), required_value(entry, "yield_stress", owner), required_value(entry, "compressive_strength", owner);
                              friction_angle_rad=deg2rad(get(entry, "friction_angle_deg", 30.0)), direction=get(entry, "direction", nothing))
end

"""
    thin_model_from_params(params) -> ThinModel

케이스의 표를 읽는다. 길이는 m, 힘은 N이다.
- `[geometry]`: `points` (점의 좌표 목록. 첫 점이 1번이다).
- `[material]`: `youngs_modulus`, `poisson_ratio`, `density`. 막대마다 `[beam.material]`로 바꿀 수 있다.
- `[[beam]]`: `name`, `lines` (두 점 번호의 목록), `[beam.section]` (`shape` = `"circle"`, `"pipe"`, `"rectangle"`와 치수), `up`, `joints` (`"rigid"`, `"pinned"`).
- `[[shell]]`: `name`, `corners` (네 점 번호의 목록)나 `[shell.cylinder]` (`start`, `stop`, `radius`), `thickness`와 `behavior` (`"elastic"`, `"tension_only"`, `"compression_only"`).
  층이 여럿이면 `[[shell.layer]]`마다 `thickness`, `behavior`, `[shell.layer.material]`을 적는다. 첫 층이 법선 쪽이다.
- `[[fixed]]`: 자리 (`points`, `edges` (두 점 번호의 목록), `shells` (이름), `ends` (`"이름.start"`, `"이름.stop"`) 가운데 하나), `components` (`"x"`, `"y"`, `"z"`, `"rx"`, `"ry"`, `"rz"`), `displacement`, `rotation`.
- `[[load]]`: 자리와 `force`나 `torque`, `shells`와 `pressure`, `beam`과 `force_per_length` 가운데 하나.
- `[[contact]]`: `first`, `second` (서로 밀 수만 있는 두 껍질의 이름).
- `[body]`: `gravity`.
"""
function thin_model_from_params(params::AbstractDict)
    points = required_value(required_value(params, "geometry", "the case"), "points", "geometry")
    shared_material = get(params, "material", Dict{String, Any}())
    beams = [beam_from_table(entry, index, shared_material) for (index, entry) in enumerate(get(params, "beam", Any[]))]
    supports = [support_from_table(entry, index) for (index, entry) in enumerate(get(params, "fixed", Any[]))]
    shells = [shell_from_table(entry, index, shared_material) for (index, entry) in enumerate(get(params, "shell", Any[]))]
    loads, beam_loads, pressures = ThinLoad[], BeamLoad[], ShellPressure[]
    for (index, entry) in enumerate(get(params, "load", Any[]))
        owner = "load $(index)"
        if haskey(entry, "beam")
            push!(beam_loads, BeamLoad(entry["beam"], point3(required_value(entry, "force_per_length", owner))))
        elseif haskey(entry, "pressure")
            append!(pressures, [ShellPressure(name, entry["pressure"]) for name in required_value(entry, "shells", owner)])
        elseif haskey(entry, "force") || haskey(entry, "torque")
            push!(loads, ThinLoad(place_from_table(entry, owner), get(entry, "force", [0.0, 0.0, 0.0]); torque_n_m=get(entry, "torque", [0.0, 0.0, 0.0])))
        else
            throw(ArgumentError("$(owner) needs a place with force or torque, shells with pressure, or beam with force_per_length"))
        end
    end
    contacts = [ShellContact(required_value(entry, "first", "contact $(index)"), required_value(entry, "second", "contact $(index)"))
                for (index, entry) in enumerate(get(params, "contact", Any[]))]
    gravity = get(get(params, "body", Dict{String, Any}()), "gravity", [0.0, 0.0, 0.0])
    return ThinModel(points; beams=beams, shells=shells, supports=supports, loads=loads, beam_loads=beam_loads, pressures=pressures, contacts=contacts,
                     gravity_m_s2=gravity)
end

"""
    run_thin3d_static_case(case) -> ThinCaseResult

케이스의 표 (`thin_model_from_params`)와 `[mesh]` (`element_size`), `[[point]]` (`name`, `position`),
`[[reinforcement]]` (`shell`, `yield_stress`, `compressive_strength`, `friction_angle_deg`, `direction`), `[output]` (`vtk`)를 읽어 푼다.
"""
function run_thin3d_static_case(case::NuriCore.Case)
    params = case.params
    log = NuriCore.DecisionLog()
    model = thin_model_from_params(params)
    reinforcements = [reinforcement_from_table(entry, index) for (index, entry) in enumerate(get(params, "reinforcement", Any[]))]
    entries = get(params, "point", Any[])
    positions = Point3[point3(required_value(entry, "position", "point $(index)")) for (index, entry) in enumerate(entries)]
    solution = solve_with_size!(log, model, get(get(params, "mesh", Dict{String, Any}()), "element_size", "auto"), positions)
    stresses, stress_numbers = indexed_shell_stresses(solution)
    points = map(enumerate(entries)) do (index, entry)
        return measure_point(solution, stresses, stress_numbers, get(entry, "name", "point $(index)"), length(model.points) + index)
    end
    columns = column_checks(solution)
    shells = shell_part_results(solution, stresses)
    record_columns!(log, columns)
    record_deflection!(log, model, shells)
    output = get(params, "output", Dict{String, Any}())
    if haskey(output, "vtk")
        write_thin_vtk(output["vtk"], solution; stresses=stresses)
    end
    return ThinCaseResult(solution, beam_part_results(solution), shells, support_reactions(solution), contact_results(solution),
                          [reinforcement_result(solution, stresses, reinforcement) for reinforcement in reinforcements], columns, points, log)
end

# 자동 크기에서 요소를 반으로 줄였을 때 최대 변위가 이 비율보다 적게 바뀌면 멈춘다.
const SIZE_TOLERANCE = 0.01
# 자동으로 나누는 껍질 요소의 가장 큰 수
const LARGEST_AUTO_ELEMENTS = 8000

"""
    solve_with_size!(log, model, size, positions) -> ThinSolution

요소 크기를 정해 푼다. `size`가 `"auto"`이고 껍질이 있으면, 최대 변위가 $(round(Int, 100 * SIZE_TOLERANCE))%보다 적게 바뀔 때까지 크기를 반으로 줄인다.
"""
function solve_with_size!(log::NuriCore.DecisionLog, model::ThinModel, size, positions::Vector{Point3})
    solve_at(size_m) = solve_thin(model; mesh=thin_mesh(model; element_size_m=size_m, extra_points=positions))
    if !NuriCore.is_auto_value(size)
        push!(log, NuriCore.SettingDecision("mesh.element_size", size, :user, "케이스에서 정한 값"))
        return solve_at(Float64(size))
    elseif isempty(model.shells)
        push!(log, NuriCore.SettingDecision("mesh.element_size", "auto", :auto,
                                            "이음점 사이의 막대를 $(DEFAULT_BEAM_DIVISIONS)개로 나눔 (핀 막대는 1개). 막대 끝의 힘과 변위는 나누는 수와 무관하게 보 이론의 정확한 값임"))
        return solve_at(nothing)
    end
    size_m = default_shell_size(model)
    solution = solve_at(size_m)
    while true
        coarse_m = first(thin_max_displacement(solution))
        finer = thin_mesh(model; element_size_m=size_m / 2, extra_points=positions)
        if length(finer.shells) > LARGEST_AUTO_ELEMENTS
            push!(log, NuriCore.SettingDecision("mesh.element_size", rounded(size_m), :auto,
                                                "주의: 껍질 요소 $(length(solution.mesh.shells))개. 더 나누면 $(LARGEST_AUTO_ELEMENTS)개를 넘어 멈춤. 변위가 수렴했는지 확인하지 못했음"))
            return solution
        end
        solution = solve_thin(model; mesh=finer)
        size_m /= 2
        fine_m = first(thin_max_displacement(solution))
        change = fine_m > 0 ? abs(fine_m - coarse_m) / fine_m : 0.0
        if change <= SIZE_TOLERANCE
            push!(log, NuriCore.SettingDecision("mesh.element_size", rounded(size_m), :auto,
                                                "껍질 요소 $(length(finer.shells))개. 요소를 반으로 줄였을 때 최대 변위가 $(round(100 * change; sigdigits=2))% 바뀜. " *
                                                "응력은 변위보다 천천히 수렴하므로, 응력이 몰리는 자리는 element_size를 줄여 다시 확인하십시오"))
            return solution
        end
    end
end

# 껍질의 점으로 보는 거리: 두께의 절반이나 요소 크기의 이 비율 (굽은 면을 나눈 오차) 가운데 큰 것
const SURFACE_TOLERANCE = 1e-3

"""
    measure_point(solution, stresses, stress_numbers, name, extra_node) -> ThinPointValues

잴 자리의 변위, 회전, 응력. 껍질 위면 요소 안의 자리를 찾아 형상 함수로 절점 값을 잇는다. 막대 위면 거기에 둔 절점의 값이다.
"""
function measure_point(solution::ThinSolution, stresses, stress_numbers, name::AbstractString, extra_node::Integer)
    (; model, mesh) = solution
    place = mesh.coordinates_m[extra_node]
    places = [shell_places(mesh, shell) for shell in mesh.shells]
    number, r, s, distance_m = locate_on_shell(mesh, places, place, eachindex(model.shells))
    if number == 0
        node = measured_node(mesh, extra_node)
        return ThinPointValues(name, place, node_displacement(solution, node), node_rotation(solution, node), NTuple{2, Matrix{Float64}}[])
    end
    shell = mesh.shells[number]
    size_m = maximum(corner -> norm3(sub3(corner, places[number][9])), places[number])
    if distance_m > max(total_thickness(model.shells[shell.part].layers) / 2 * (1 + 1e-6), SURFACE_TOLERANCE * size_m)
        node = isempty(mesh.beams) ? 0 : measured_node(mesh, extra_node; other="$(rounded(distance_m)) m away from the nearest shell and ")
        if node == 0
            throw(ArgumentError("point $(place) is $(rounded(distance_m)) m away from the nearest shell"))
        end
        return ThinPointValues(name, place, node_displacement(solution, node), node_rotation(solution, node), NTuple{2, Matrix{Float64}}[])
    end
    shares = shell_shape(r, s).values
    average(value_at) = reduce(add3, [scale3(value_at(solution, node), share) for (node, share) in zip(shell.nodes, shares)])
    own = [stresses[stress_numbers[stress_key(shell, k)]].layers for k in 1:SHELL_NODES]
    layers = [ntuple(side -> sum(shares[k] .* own[k][layer][side] for k in 1:SHELL_NODES), 2) for layer in eachindex(first(own))]
    return ThinPointValues(name, place, average(node_displacement), average(node_rotation), layers)
end

# 잴 자리에 놓인 막대의 절점: 모델의 점과 같은 자리면 그 점, 막대의 중간이면 거기에 둔 절점.
function measured_node(mesh::ThinMesh, extra_node::Integer; other::AbstractString="")
    used = Set(node for beam in mesh.beams for node in beam.nodes)
    if extra_node in used
        return extra_node
    end
    place = mesh.coordinates_m[extra_node]
    distance(node) = norm3(sub3(mesh.coordinates_m[node], place))
    nearest = argmin(distance, sort(collect(used)))
    size_m = maximum(beam -> beam.length_m, mesh.beams)
    if distance(nearest) > 1e-6 * size_m
        throw(ArgumentError("point $(place) is $(other)not on a beam (or it is in the middle of a pinned beam); the nearest node is at $(mesh.coordinates_m[nearest])"))
    end
    return nearest
end

# 처짐이 두께만큼 크면 작은 변형의 답은 실제보다 무르다 (늘어난 면이 버티는 몫이 빠진다).
function record_deflection!(log::NuriCore.DecisionLog, model::ThinModel, shells)
    if isempty(shells)
        return log
    end
    ratios = [result.deflection_m / total_thickness(part.layers) for (result, part) in zip(shells, model.shells)]
    worst = argmax(ratios)
    text = "껍질 $(shells[worst].name)의 처짐은 두께의 $(rounded(ratios[worst]))배"
    reason = ratios[worst] > 1 ? "주의: $(text)임. 이 풀이는 큰 변형을 보지 않음. 가장자리를 잡은 판은 실제로 이보다 덜 처짐" : "$(text): 작은 변형의 풀이로 충분함"
    push!(log, NuriCore.SettingDecision("deflection_check", rounded(ratios[worst]), :auto, reason))
    return log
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
    lines = ["Beam elements: $(length(mesh.beams)), shell elements: $(length(mesh.shells)), nodes: $(length(mesh.coordinates_m))",
             "Max displacement: $(round(displacement_m; sigdigits=6)) m at $(point_text(place)) m"]
    for beam in result.beams
        push!(lines, "Beam $(beam.name): max von Mises $(rounded(beam.stress_pa)) Pa at $(point_text(beam.stress_at_m)) m, tension $(rounded(beam.tension_n)) N, " *
                     "compression $(rounded(beam.compression_n)) N, bending $(rounded(beam.bending_n_m)) N·m, torsion $(rounded(beam.torsion_n_m)) N·m")
    end
    for shell in result.shells
        push!(lines, "Shell $(shell.name): max von Mises $(rounded(shell.stress_pa)) Pa at $(point_text(shell.stress_at_m)) m (layer $(shell.layer), $(shell.side)), " *
                     "max deflection $(rounded(shell.deflection_m)) m")
    end
    for contact in result.contacts
        push!(lines, "Contact $(contact.first)-$(contact.second): force on $(contact.second) $(point_text(contact.force_n)) N, touching area $(rounded(contact.area_m2)) m²")
    end
    for bars in result.reinforcements
        push!(lines, "Reinforcement of $(bars.shell): ratio $(rounded(bars.along)) along at $(point_text(bars.along_at_m)) m, $(rounded(bars.across)) across at " *
                     "$(point_text(bars.across_at_m)) m, concrete $(rounded(bars.concrete_pa)) Pa, Mohr-Coulomb excess $(rounded(bars.excess_pa)) Pa")
    end
    for point in result.points
        push!(lines, "Point $(point.name) $(point_text(point.position_m)) m: displacement $(point_text(point.displacement_m)) m, rotation $(point_text(point.rotation_rad)) rad" *
                     (isempty(point.layers) ? "" : ", von Mises $(rounded(maximum(tensor_von_mises, Iterators.flatten(point.layers)))) Pa"))
    end
    for reaction in result.reactions
        push!(lines, "Support $(reaction.name): force $(point_text(reaction.force_n)) N, torque $(point_text(reaction.torque_n_m)) N·m")
    end
    return join([lines; "Decisions:"; NuriCore.decision_report(result.decisions)], "\n")
end

function __init__()
    NuriCore.register_solver!("thin3d_static", run_thin3d_static_case; summary=thin3d_summary)
end
