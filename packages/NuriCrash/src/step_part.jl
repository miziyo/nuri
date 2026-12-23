# STEP 파일의 입체마다 충돌용 부품을 만든다: 얇은 판인지 보고, 요소 크기를 정하고, Gmsh로 격자를 만든다.

# 자동 격자의 요소 수 한계 (모든 부품의 합). 이보다 많으면 요소를 키운다. 부품이 여럿이면 똑같이 나눈다.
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
    automatic_shell_size(catalog, wall, element_limit=$(ELEMENT_COUNT_LIMIT)) -> (h, reason)

판 두께 t와 면 폭 b의 넓이 가중 중앙값으로 접힘 길이 λ = 1.966 t^(1/3) b^(2/3)를 구하고 h = max(λ / 12, t)로 한다.
요소가 `element_limit`개 N을 넘으면 h = √(A / N)으로 키운다.
"""
function automatic_shell_size(catalog::FaceCatalog, wall::ThinWall, element_limit::Integer=ELEMENT_COUNT_LIMIT)
    width_m, thickness_m = representative_wall(catalog, wall)
    fold_length_m = box_tube_fold_length(width_m, thickness_m)
    h = max(fold_length_m / ELEMENTS_PER_FOLD, thickness_m)
    reason = "면 폭 $(rounded(1e3 * width_m)) mm, 두께 $(rounded(1e3 * thickness_m)) mm의 이론 접힘 길이 " *
             "$(rounded(1e3 * fold_length_m)) mm에 요소 약 $(ELEMENTS_PER_FOLD)개, 판 두께 이상"
    limited = sqrt(sum(catalog.faces[face].area_m2 for face in wall.skin) / element_limit)
    if h < limited
        h = limited
        reason *= ". 요소 수를 약 $(element_limit)개로 막으려고 키움. 접힘이 뻣뻣하게 나올 수 있다"
    end
    return h, reason
end

"""
    automatic_solid_size(catalog, element_limit=$(ELEMENT_COUNT_LIMIT)) -> (h, reason)

가장 얇은 곳에 요소를 두 겹 넣는다: h = t_min / 2. 변이 h인 사면체의 부피는 약 h³ / 8.5다.
요소가 `element_limit`개 N을 넘으면 h = (8.5 V / N)^(1/3)로 키운다.
"""
function automatic_solid_size(catalog::FaceCatalog, element_limit::Integer=ELEMENT_COUNT_LIMIT)
    thickness_m, _, _ = face_thickness(catalog)
    areas_m2 = [face.area_m2 for face in catalog.faces]
    # 전체 넓이의 1 %보다 작은 면은 격자를 정하는 데 쓰지 않는다.
    large = findall(>(0.01 * sum(areas_m2)), areas_m2)
    smallest_m = min(minimum(thickness_m[large]), minimum(box_extent(bounding_box(catalog.shape))))
    h = smallest_m / 2
    reason = "가장 얇은 곳 $(rounded(1e3 * smallest_m)) mm에 요소 두 겹"
    limited = cbrt(8.5 * enclosed_volume(catalog.shape) / element_limit)
    if h < limited
        h = limited
        reason *= ". 요소 수를 약 $(element_limit)개로 막으려고 키움. 얇은 곳이 뻣뻣하게 나올 수 있다"
    end
    return h, reason
end

"""
    step_crash_mesh(step_path, catalog, wall, element_size_m; mass_faces=Int[], gmsh=find_gmsh(), solid=1, solid_total=1) -> (mesh, mass_nodes)

Gmsh로 격자를 만든다. `wall`이 `ThinWall`이면 판의 가운데 면 (x_mid = x − t n / 2)에 셸을, `nothing`이면 솔리드를 만든다.
`mass_nodes`는 `mass_faces` 면에 놓인 절점이다. 파일에 입체가 여럿이면 `solid`번째 입체만 만든다.
Gmsh가 입체를 다른 순서로 읽으면 넓이, 부피, 위치 검사가 오류를 낸다.
"""
function step_crash_mesh(step_path::AbstractString, catalog::FaceCatalog, wall::Union{Nothing, ThinWall},
                         element_size_m::Real; mass_faces=Int[], gmsh::AbstractString=find_gmsh(),
                         solid::Integer=1, solid_total::Integer=1)
    dimension = wall === nothing ? 3 : 2
    raw = mktempdir(folder -> run_gmsh(gmsh, step_path, element_size_m, dimension, folder;
                                          solid=solid, solid_total=solid_total))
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
function choose_wall(catalog::FaceCatalog, mesh_table::AbstractDict, log, prefix::AbstractString)
    requested = get(mesh_table, "type", "auto")
    if requested ∉ ("auto", "shell", "solid")
        throw(ArgumentError("mesh.type must be \"auto\", \"shell\" or \"solid\", got $(repr(requested))"))
    end
    if requested == "solid"
        push!(log, NuriCore.SettingDecision(prefix * "mesh.type", "solid", :user, "사용자가 정함"))
        return nothing
    end
    wall, reason = find_thin_wall(catalog)
    if requested == "shell" && wall === nothing
        throw(ArgumentError("mesh.type = \"shell\" does not fit this part ($(reason)); use \"solid\""))
    end
    push!(log, NuriCore.SettingDecision(prefix * "mesh.type", wall === nothing ? "solid" : "shell",
                                        requested == "auto" ? :auto : :user, reason))
    return wall
end

"""
    automatic_part_end_time(problem) -> (t_end, reason)

벽에 부딪히는 부품들의 첫 계산 구간이다. 멈추는 거리를 δ = E₀ L / Σ(η σ₀ V)로 어림하고 (최대 L), t = 1.6 · 2δ/v + 4 L / c로 한다.
c = √(E/ρ)는 탄성파의 속도다. η는 솔리드 1, 셸 0.3 (판은 접히면서 항복 힘의 일부만 낸다)이다.
이 값은 어림이다. 부품이 멈추지 않았으면 같은 길이의 구간을 이어 푼다.
"""
function automatic_part_end_time(problem::WallImpact)
    strength_J = sum(problem.parts) do part
        (is_shell(part.mesh) ? 0.3 : 1.0) * mean_flow_stress(part.material) * material_volume(part.mesh)
    end
    crush_m = min(initial_kinetic_energy(problem) / strength_J, 1.0) * problem.length_m
    wave_speed_m_s = minimum(part -> sqrt(part.material.youngs_modulus_Pa / part.material.density_kg_m3), problem.parts)
    end_time_s = 1.6 * 2 * crush_m / impact_speed(problem) + 4 * problem.length_m / wave_speed_m_s
    reason = "멈추는 거리의 어림값 $(rounded(1e3 * crush_m)) mm로 정한 첫 구간. 멈추지 않으면 이어서 푼다"
    return end_time_s, reason
end
