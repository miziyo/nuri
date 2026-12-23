# STEP 파일의 케이스 표를 읽어 부품 하나나 여러 개의 충돌 문제를 만든다. 입체 하나가 부품 하나다.

# 부품 하나의 재료, 격자, 속도 표. `[material]`과 `[mesh]`는 모든 부품의 기본값이고 `[[part]]`의 표가 그 위에 덮인다.
struct PartTables
    name::String
    material::PowerLawPlastic
    mesh::Dict{String, Any}
    speed_m_s::Float64
end

function part_tables(params::AbstractDict, solid_names)
    entries = [Dict{String, Any}() for _ in solid_names]
    for (index, entry) in enumerate(get(params, "part", Any[]))
        check_keys(entry, "part $(index)", ("solid", "name", "speed", "material", "mesh"))
        number = solid_number(required_value(entry, "part $(index)", "solid"), solid_names)
        if !isempty(entries[number])
            throw(ArgumentError("solid $(repr(entry["solid"])) is listed in two [[part]] entries"))
        end
        entries[number] = entry
    end
    default_speed_m_s = required_value(params["impact"], "impact", "speed")
    tables = map(zip(solid_names, entries)) do (solid_name, entry)
        merged(key) = merge(Dict{String, Any}(get(params, key, Dict{String, Any}())), get(entry, key, Dict{String, Any}()))
        mesh_table = merged("mesh")
        check_keys(mesh_table, "mesh", ("type", "element_size", "gmsh_path", "imperfection"))
        PartTables(string(get(entry, "name", solid_name)), plastic_material_from_table(merged("material")), mesh_table,
                   get(entry, "speed", default_speed_m_s))
    end
    names = [table.name for table in tables]
    if !allunique(names)
        throw(ArgumentError("part names must differ, got $(names)"))
    end
    return tables
end

# 조립품 전체의 면 번호를 입체마다 나눈다. 면 번호는 입체 순서대로 이어진다.
function faces_by_solid(catalogs, numbers)
    first_number = cumsum([0; [length(catalog.faces) for catalog in catalogs]])
    return [[number - first_number[k] for number in numbers if first_number[k] < number <= first_number[k + 1]]
            for k in eachindex(catalogs)]
end

# 입체 하나의 격자를 만들고 (부품, 질량을 단 절점, (처음 휨, 휘는 길이))를 돌려준다.
function mesh_step_solid(step_path, catalog::FaceCatalog, tables::PartTables, mass_faces, number, solid_total, log)
    mesh_table = tables.mesh
    prefix = solid_total == 1 ? "" : "$(tables.name): "
    gmsh = find_gmsh(get(mesh_table, "gmsh_path", nothing))
    wall = choose_wall(catalog, mesh_table, log, prefix)
    element_limit = div(ELEMENT_COUNT_LIMIT, solid_total)
    element_size_m = NuriCore.decide_setting!(log, mesh_table, "element_size"; name=prefix * "mesh.element_size") do
        wall === nothing ? automatic_solid_size(catalog, element_limit) : automatic_shell_size(catalog, wall, element_limit)
    end
    check_positive(element_size=element_size_m)
    imperfection_m = 0.0
    fold_length_m = 0.0
    if wall !== nothing
        width_m, thickness_m = representative_wall(catalog, wall)
        imperfection_m = NuriCore.decide_setting!(log, mesh_table, "imperfection"; name=prefix * "mesh.imperfection") do
            automatic_imperfection(thickness_m)
        end
        fold_length_m = box_tube_fold_length(width_m, thickness_m)
    elseif haskey(mesh_table, "imperfection")
        throw(ArgumentError("mesh.imperfection works with shell meshes only"))
    end
    mesh, mass_nodes = step_crash_mesh(step_path, catalog, wall, element_size_m; mass_faces=mass_faces, gmsh=gmsh,
                                       solid=number, solid_total=solid_total)
    part = CrashPart(tables.name, mesh, tables.material, tables.speed_m_s, element_size_m)
    return part, mass_nodes, (imperfection_m, fold_length_m)
end

"""
    bonded_pairs!(log, params, parts) -> Vector{Tuple{Int, Int}}

붙일 부품 쌍을 정한다. `[[contact]]`에 적은 쌍은 `type`을 따른다: `"bonded"` (붙음), `"friction"` (밀고 미끄러짐),
`"spot_weld"` (`spot_welds_from_params`).
적지 않은 쌍은 처음 속도가 같고 맞닿은 절점이 3개 이상이면 붙이고 기록한다. 맞닿은 거리는 `find_tie`의 d ≤ t_a/2 + t_b/2 + $(TIE_SEARCH_RATIO) h다.
"""
function bonded_pairs!(log::NuriCore.DecisionLog, params::AbstractDict, parts::Vector{CrashPart})
    names = [part.name for part in parts]
    requested = Dict{Tuple{Int, Int}, String}()
    for (index, entry) in enumerate(get(params, "contact", Any[]))
        place = "contact $(index)"
        check_keys(entry, place, ("parts", "type", SPOT_WELD_KEYS...))
        pair = [findfirst(==(name), names) for name in required_value(entry, place, "parts")]
        if length(pair) != 2 || nothing in pair || pair[1] == pair[2]
            throw(ArgumentError("$(place): `parts` must name two different parts of $(join(repr.(names), ", "))"))
        end
        kind = required_value(entry, place, "type")
        if kind ∉ ("bonded", "friction", "spot_weld")
            throw(ArgumentError("$(place): type must be \"bonded\", \"friction\" or \"spot_weld\", got $(repr(kind))"))
        end
        if kind != "spot_weld" && any(key -> haskey(entry, key), SPOT_WELD_KEYS)
            throw(ArgumentError("$(place): $(join(SPOT_WELD_KEYS, ", ")) work with type = \"spot_weld\" only"))
        end
        key = minmax(pair[1], pair[2])
        if haskey(requested, key)
            throw(ArgumentError("$(place): this pair is listed twice"))
        end
        requested[key] = kind
    end
    pairs = Tuple{Int, Int}[]
    for a in eachindex(parts), b in a+1:lastindex(parts)
        kind = get(requested, (a, b), "auto")
        if kind == "bonded"
            push!(pairs, (a, b))
        elseif kind == "auto" && parts[a].speed_m_s == parts[b].speed_m_s
            touching = touching_nodes(parts[b].mesh, parts[a].mesh, tie_reach(parts[a], parts[b]))
            if length(touching) >= 3
                push!(pairs, (a, b))
                push!(log, NuriCore.SettingDecision("contact: $(names[a]), $(names[b])", "bonded", :auto,
                    "처음부터 맞닿아 있어서 붙임. 미끄러지는 부품이면 [[contact]]에 type = \"friction\"을 적는다"))
            end
        end
    end
    return pairs
end

const SPOT_WELD_KEYS = ("diameter", "points", "lines", "pitch", "tension_strength", "shear_strength")

"""
    spot_welds_from_params(params, parts) -> 점 용접 목록 (`assembly_impact`의 `spot_welds`)

`type = "spot_weld"`인 `[[contact]]`를 읽는다. 좌표는 STEP 파일의 좌표를 m로 바꾼 값이고, 툴이 가까운 판의 가운데 면으로 옮긴다.
- `diameter` (m).
- `points` (`[[x, y, z], …]`), 또는 `lines` (`[[[x, y, z], [x, y, z]], …]`)와 `pitch` (m). 둘 다 적어도 된다.
- `tension_strength`, `shear_strength` (N): 떨어지는 힘. (N / N_max)² + (S / S_max)² ≥ 1. 적지 않으면 그 힘으로는 떨어지지 않는다.
"""
function spot_welds_from_params(params::AbstractDict, parts::Vector{CrashPart})
    names = [part.name for part in parts]
    welds = []
    for (index, entry) in enumerate(get(params, "contact", Any[]))
        if entry["type"] != "spot_weld"
            continue
        end
        place = "contact $(index)"
        lines = get(entry, "lines", Any[])
        if haskey(entry, "pitch") != !isempty(lines)
            throw(ArgumentError("$(place): `lines` and `pitch` must be given together"))
        end
        columns = Vector{Float64}[collect(Float64, point) for point in get(entry, "points", Any[])]
        for line in lines
            if length(line) != 2
                throw(ArgumentError("$(place): each spot weld line needs a start point and an end point"))
            end
            append!(columns, eachcol(weld_line_points(line[1], line[2], entry["pitch"])))
        end
        if isempty(columns) || any(column -> length(column) != 3, columns)
            throw(ArgumentError("$(place): spot welds need `points` or `lines` with 3 coordinates per point"))
        end
        a, b = [findfirst(==(name), names) for name in entry["parts"]]
        push!(welds, (a, b, reduce(hcat, columns), required_value(entry, place, "diameter"),
                      get(entry, "tension_strength", Inf), get(entry, "shear_strength", Inf)))
    end
    return welds
end

"""
    step_parts_from_params(params; frame_count, base_directory, log) -> WallImpact

STEP 파일의 부품들을 벽이나 서로에게 부딪히는 문제로 만든다. E₀ = M v² / 2 + Σ ρ V v² / 2.
- `[geometry]`: `step` (파일), `step_tolerance`.
- `[impact]`: `speed`, `direction` (날아가는 방향, 기본 `[0, 0, -1]`), `mass`와 `mass_faces` (질량을 단 면의 번호나 이름,
  둘 다 있거나 둘 다 없음), `wall` (기본 참. 거짓이면 벽이 없고 `end_time`을 숫자로 적는다).
- `[mesh]`: `type` (`"auto"`, `"shell"`, `"solid"`), `element_size`, `gmsh_path` (없으면 `NURI_GMSH_PATH`, `gmsh` 순서로 찾음),
  `imperfection` (m, 셸의 앞 끝에 넣는 처음 휨, 기본 두께의 0.2배).
- `[[part]]`: `solid` (입체의 번호나 이름)와, 그 부품만 바꿀 `name`, `speed`, `[part.material]`, `[part.mesh]`.
- `[[contact]]`: `parts` (부품 이름 두 개), `type` (`bonded_pairs!`).
"""
function step_parts_from_params(params::AbstractDict; frame_count, base_directory, log)
    geometry = params["geometry"]
    impact = params["impact"]
    check_keys(geometry, "geometry", ("step", "step_tolerance"))
    if haskey(impact, "mass") != haskey(impact, "mass_faces")
        throw(ArgumentError("impact.mass and impact.mass_faces must be given together"))
    end
    has_wall = get(impact, "wall", true)
    if !has_wall && is_automatic(impact, "end_time")
        throw(ArgumentError("impact.end_time must be a number when impact.wall = false"))
    end
    shape = shape_from_table(geometry; base_directory=base_directory, log=log)
    solids = assembly_solids(shape)
    tables = part_tables(params, unique_solid_names(solids))
    catalogs = [boundary_faces(solid) for solid in solids]
    mass_faces = haskey(impact, "mass_faces") ? face_numbers(boundary_faces(shape), impact["mass_faces"]) : Int[]
    solid_mass_faces = faces_by_solid(catalogs, mass_faces)

    parts = CrashPart[]
    mass_nodes = Int[]
    imperfections = Tuple{Float64, Float64}[]
    step_path = joinpath(base_directory, geometry["step"])
    for number in eachindex(solids)
        part, nodes, imperfection = mesh_step_solid(step_path, catalogs[number], tables[number], solid_mass_faces[number],
                                                    number, length(solids), log)
        append!(mass_nodes, sum(node_count(earlier.mesh) for earlier in parts; init=0) .+ nodes)
        push!(parts, part)
        push!(imperfections, imperfection)
    end
    pairs = bonded_pairs!(log, params, parts)
    spot_welds = spot_welds_from_params(params, parts)
    build(end_time_s) = assembly_impact(parts; direction=get(impact, "direction", [0.0, 0.0, -1.0]), end_time_s=end_time_s,
                                        bonded_pairs=pairs, spot_welds=spot_welds, has_wall=has_wall, mass_kg=get(impact, "mass", 0.0),
                                        mass_nodes=mass_nodes, imperfections=imperfections,
                                        friction=get(impact, "friction", 0.2), frame_count=frame_count,
                                        continue_until_stopped=is_automatic(impact, "end_time"))
    end_time_s = NuriCore.decide_setting!(log, impact, "end_time"; name="impact.end_time") do
        automatic_part_end_time(build(1.0))
    end
    problem = build(end_time_s)
    if any(number -> meets_solid(problem, number), eachindex(parts))
        push!(log, NuriCore.SettingDecision("solid contact: element formulation", "small strain when crushed", :auto,
            "솔리드끼리 부딪히면 눌린 요소가 계산을 멈추게 해서 이 식을 쓴다. 구리 막대 시험에서 짧아진 길이가 비교 값보다 3~7% 컸다"))
    end
    return problem
end
