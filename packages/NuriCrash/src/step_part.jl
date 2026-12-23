# STEP 부품의 충돌 문제를 만든다: 얇은 판인지 보고, 요소 크기를 정하고, Gmsh로 격자를 만든다.

# 자동 격자의 요소 수 한계. 이보다 많으면 요소를 키운다.
const ELEMENT_COUNT_LIMIT = 40_000

# 넓이를 무게로 준 중앙값
function weighted_median(values, weights)
    order = sortperm(values)
    half = sum(weights) / 2
    running = 0.0
    for position in order
        running += weights[position]
        if running >= half
            return values[position]
        end
    end
    return values[order[end]]
end

# 판의 대표 치수: 면 폭과 두께의 넓이 가중 중앙값
function representative_wall(catalog::FaceCatalog, wall::ThinWall)
    areas_m2 = [catalog.faces[face].area_m2 for face in wall.skin]
    width_m = weighted_median([face_width(catalog, face) for face in wall.skin], areas_m2)
    return width_m, weighted_median(wall.thickness_m[wall.skin], areas_m2)
end

"""
    automatic_shell_size(catalog, wall) -> (h, reason)

판 두께 t와 면 폭 b의 넓이 가중 중앙값으로 접힘 길이 λ = 1.966 t^(1/3) b^(2/3)를 구하고 h = max(λ / 12, t)로 한다.
요소가 $(ELEMENT_COUNT_LIMIT)개를 넘으면 h = √(A / $(ELEMENT_COUNT_LIMIT))으로 키운다.
"""
function automatic_shell_size(catalog::FaceCatalog, wall::ThinWall)
    width_m, thickness_m = representative_wall(catalog, wall)
    fold_length_m = box_tube_fold_length(width_m, thickness_m)
    h = max(fold_length_m / ELEMENTS_PER_FOLD, thickness_m)
    reason = "면 폭 $(rounded(1e3 * width_m)) mm, 두께 $(rounded(1e3 * thickness_m)) mm의 이론 접힘 길이 " *
             "$(rounded(1e3 * fold_length_m)) mm에 요소 약 $(ELEMENTS_PER_FOLD)개, 판 두께 이상"
    limited = sqrt(sum(catalog.faces[face].area_m2 for face in wall.skin) / ELEMENT_COUNT_LIMIT)
    if h < limited
        h = limited
        reason *= ". 요소 수를 약 $(ELEMENT_COUNT_LIMIT)개로 막으려고 키움. 접힘이 뻣뻣하게 나올 수 있다"
    end
    return h, reason
end

"""
    automatic_solid_size(catalog) -> (h, reason)

가장 얇은 곳에 요소를 두 겹 넣는다: h = t_min / 2. 변이 h인 사면체의 부피는 약 h³ / 8.5다.
요소가 $(ELEMENT_COUNT_LIMIT)개를 넘으면 h = (8.5 V / $(ELEMENT_COUNT_LIMIT))^(1/3)로 키운다.
"""
function automatic_solid_size(catalog::FaceCatalog)
    thickness_m, _, _ = face_thickness(catalog)
    areas_m2 = [face.area_m2 for face in catalog.faces]
    # 전체 넓이의 1 %보다 작은 면은 격자를 정하는 데 쓰지 않는다.
    large = findall(>(0.01 * sum(areas_m2)), areas_m2)
    smallest_m = min(minimum(thickness_m[large]), minimum(box_extent(bounding_box(catalog.shape))))
    h = smallest_m / 2
    reason = "가장 얇은 곳 $(rounded(1e3 * smallest_m)) mm에 요소 두 겹"
    limited = cbrt(8.5 * enclosed_volume(catalog.shape) / ELEMENT_COUNT_LIMIT)
    if h < limited
        h = limited
        reason *= ". 요소 수를 약 $(ELEMENT_COUNT_LIMIT)개로 막으려고 키움. 얇은 곳이 뻣뻣하게 나올 수 있다"
    end
    return h, reason
end

"""
    step_crash_mesh(step_path, catalog, wall, element_size_m; mass_faces=Int[], gmsh=find_gmsh()) -> (mesh, mass_nodes)

Gmsh로 격자를 만든다. `wall`이 `ThinWall`이면 판의 가운데 면 (x_mid = x − t n / 2)에 셸을, `nothing`이면 솔리드를 만든다.
`mass_nodes`는 `mass_faces` 면에 놓인 절점이다.
"""
function step_crash_mesh(step_path::AbstractString, catalog::FaceCatalog, wall::Union{Nothing, ThinWall},
                         element_size_m::Real; mass_faces=Int[], gmsh::AbstractString=find_gmsh())
    dimension = wall === nothing ? 3 : 2
    raw = mktempdir(folder -> run_gmsh(gmsh, step_path, element_size_m, dimension, folder))
    if wall === nothing
        mesh, new_number = tetra_mesh_from_gmsh(catalog.shape, raw)
        mass_nodes = isempty(mass_faces) ? Int[] : solid_face_nodes(catalog, raw, new_number, mass_faces)
    else
        mesh = shell_mesh_from_gmsh(catalog, wall, raw)
        mass_nodes = isempty(mass_faces) ? Int[] : shell_face_nodes(catalog, mesh, mass_faces)
    end
    if !isempty(mass_faces) && length(mass_nodes) < 3
        throw(ArgumentError("impact.mass_faces $(mass_faces) touch fewer than 3 mesh nodes; choose other faces or smaller elements"))
    end
    return mesh, mass_nodes
end

# `[mesh] type`에 따라 셸로 할지 솔리드로 할지 정하고 이유를 기록한다.
function choose_wall(catalog::FaceCatalog, mesh_table::AbstractDict, log)
    requested = get(mesh_table, "type", "auto")
    if requested ∉ ("auto", "shell", "solid")
        throw(ArgumentError("mesh.type must be \"auto\", \"shell\" or \"solid\", got $(repr(requested))"))
    end
    if requested == "solid"
        push!(log, NuriCore.SettingDecision("mesh.type", "solid", :user, "사용자가 정함"))
        return nothing
    end
    wall, reason = find_thin_wall(catalog)
    if requested == "shell" && wall === nothing
        throw(ArgumentError("mesh.type = \"shell\" does not fit this part ($(reason)); use \"solid\""))
    end
    push!(log, NuriCore.SettingDecision("mesh.type", wall === nothing ? "solid" : "shell",
                                        requested == "auto" ? :auto : :user, reason))
    return wall
end

"""
    automatic_part_end_time(problem) -> (t_end, reason)

부품의 첫 계산 구간이다. 멈추는 거리를 δ = E₀ L / (η σ₀ V)로 어림하고 (최대 L), t = 1.6 · 2δ/v + 4 L / c로 한다.
c = √(E/ρ)는 탄성파의 속도다. η는 솔리드 1, 셸 0.3 (판은 접히면서 항복 힘의 일부만 낸다)이다.
이 값은 어림이다. 부품이 멈추지 않았으면 같은 길이의 구간을 이어 푼다.
"""
function automatic_part_end_time(problem::WallImpact)
    material = problem.material
    efficiency = is_shell(problem.mesh) ? 0.3 : 1.0
    crush_m = initial_kinetic_energy(problem) * problem.length_m /
              (efficiency * mean_flow_stress(material) * material_volume(problem.mesh))
    crush_m = min(crush_m, problem.length_m)
    wave_speed_m_s = sqrt(material.youngs_modulus_Pa / material.density_kg_m3)
    end_time_s = 1.6 * 2 * crush_m / problem.speed_m_s + 4 * problem.length_m / wave_speed_m_s
    reason = "멈추는 거리의 어림값 $(rounded(1e3 * crush_m)) mm로 정한 첫 구간. 멈추지 않으면 이어서 푼다"
    return end_time_s, reason
end

"""
    step_part_from_tables(geometry, material, impact, mesh_table; frame_count, base_directory, log) -> WallImpact

STEP 부품 하나를 벽에 부딪히는 문제로 만든다. E₀ = (M + ρ V) v² / 2.
- `[geometry]`: `step` (파일), `step_tolerance`.
- `[impact]`: `direction` (날아가는 방향, 기본 `[0, 0, -1]`), `mass`와 `mass_faces` (질량을 단 면의 번호나 이름, 둘 다 있거나 둘 다 없음).
- `[mesh]`: `type` (`"auto"`, `"shell"`, `"solid"`), `element_size`, `gmsh_path` (없으면 `NURI_GMSH_PATH`, `gmsh` 순서로 찾음),
  `imperfection` (m, 셸의 앞 끝에 넣는 처음 휨, 기본 두께의 0.2배).
"""
function step_part_from_tables(geometry, material, impact, mesh_table; frame_count, base_directory, log)
    check_keys(geometry, "geometry", ("step", "step_tolerance"))
    check_keys(mesh_table, "mesh", ("type", "element_size", "gmsh_path", "imperfection"))
    if haskey(impact, "mass") != haskey(impact, "mass_faces")
        throw(ArgumentError("impact.mass and impact.mass_faces must be given together"))
    end
    gmsh = find_gmsh(get(mesh_table, "gmsh_path", nothing))
    shape = shape_from_table(geometry; base_directory=base_directory, log=log)
    if !isa(shape, Union{NuriGeometry.StepSolid, NuriGeometry.PlacedSolid})
        throw(ArgumentError("crash3d supports a STEP file with exactly one solid for now"))
    end
    catalog = boundary_faces(shape)
    mass_faces = haskey(impact, "mass_faces") ? face_numbers(catalog, impact["mass_faces"]) : Int[]
    wall = choose_wall(catalog, mesh_table, log)
    element_size_m = NuriCore.decide_setting!(log, mesh_table, "element_size"; name="mesh.element_size") do
        wall === nothing ? automatic_solid_size(catalog) : automatic_shell_size(catalog, wall)
    end
    check_positive(element_size=element_size_m)
    mesh, mass_nodes = step_crash_mesh(joinpath(base_directory, geometry["step"]), catalog, wall, element_size_m;
                                       mass_faces=mass_faces, gmsh=gmsh)
    imperfection_m = 0.0
    fold_length_m = 0.0
    if wall !== nothing
        width_m, thickness_m = representative_wall(catalog, wall)
        imperfection_m = NuriCore.decide_setting!(log, mesh_table, "imperfection"; name="mesh.imperfection") do
            automatic_imperfection(thickness_m)
        end
        fold_length_m = box_tube_fold_length(width_m, thickness_m)
    elseif haskey(mesh_table, "imperfection")
        throw(ArgumentError("mesh.imperfection works with shell meshes only"))
    end
    build(end_time_s) = part_impact(mesh, material; direction=get(impact, "direction", [0.0, 0.0, -1.0]),
                                    speed_m_s=required_value(impact, "impact", "speed"), element_size_m=element_size_m,
                                    end_time_s=end_time_s, mass_kg=get(impact, "mass", 0.0), mass_nodes=mass_nodes,
                                    friction=get(impact, "friction", 0.2), frame_count=frame_count,
                                    imperfection_m=imperfection_m, fold_length_m=fold_length_m,
                                    continue_until_stopped=is_automatic(impact, "end_time"))
    end_time_s = NuriCore.decide_setting!(log, impact, "end_time"; name="impact.end_time") do
        automatic_part_end_time(build(1.0))
    end
    return build(end_time_s)
end
