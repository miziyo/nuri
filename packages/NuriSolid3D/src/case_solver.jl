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

# `faces`는 면 목록 (`FaceCatalog`)을 돌려주는 함수다. 면 번호를 쓰는 조건이 있을 때만 부른다.
function face_selector_from_table(shape::Shape, entry::AbstractDict, faces)
    if haskey(entry, "faces")
        if any(key -> haskey(entry, key), ("face", "axis", "value", "region_min", "region_max"))
            throw(ArgumentError("boundary entry can use `faces` or a plane (face, axis, region_min), not both"))
        end
        return CadFaceSelector(faces(), entry["faces"])
    end
    if haskey(entry, "edge")
        return EdgeSelector(entry["edge"])
    end
    if haskey(entry, "point")
        return PointSelector(point3(entry["point"]))
    end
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
    throw(ArgumentError("boundary entry needs faces = [1, 2], face = \"x_min\" (etc.), axis and value, edge or point"))
end

# 형상의 면 목록을 처음 부를 때 한 번만 만드는 함수를 돌려준다.
function face_catalog_reader(shape::Shape)
    catalog = nothing
    return () -> catalog === nothing ? (catalog = boundary_faces(shape)) : catalog
end

record_faces!(log::NuriCore.DecisionLog, name, entry, selector::SurfaceSelector) = log

function record_faces!(log::NuriCore.DecisionLog, name, entry, selector::CadFaceSelector)
    region = selector.region
    return push!(log, NuriCore.SettingDecision(name, get(entry, "assembly_faces", entry["faces"]), :user, faces_text(region.catalog, region.numbers)))
end

"""
    solid_problem_from_params(params; log=DecisionLog(), shape=nothing, origin=nothing) -> SolidProblem

케이스 표:
- `[geometry]`: `NuriGeometry.shape_from_table`. `shape`를 주면 그 형상을 쓴다 (defeaturing으로 지운 형상. 고정과 하중을 준 STEP·STL 면에 닿는 특징은 지우지 않은 것이어야 한다).
- `[material]`: `youngs_modulus` (Pa), `poisson_ratio`, `density` (kg/m³, 선택), `thermal_expansion` (1/K, `[temperature]`가 있으면 필요).
  `plastic_stress` (Pa)와 `plastic_strain`은 항복 곡선의 점들이다 (`YieldCurve`). `allows_plasticity=true`일 때만 받는다.
- `[mesh]`: `element_size` (m 또는 `"auto"`, 기본 `"auto"`), `subdivision_depth` (기본 2),
  `fictitious_weight` (요소의 빈 자리에 둔 강성의 비율 α, 기본 $(DEFAULT_FICTITIOUS_WEIGHT), 소성이면 $(PLASTIC_FICTITIOUS_WEIGHT)). 요소보다 아주 얇은 판의 선형 해석과 좌굴에서는 줄이면 더 정확하다.
  최대 응력 근처의 요소를 나누는 설정은 `refined_problem`이 읽는다.
- 면은 다음 가운데 하나로 고른다: `faces` (STEP·STL 면의 번호나 이름 목록, 굽은 면도 됨. 번호는 `nuri.jl faces <파일>`),
  `face` (경계 상자의 면 이름), `axis`·`value` (좌표축에 수직인 평면).
  표면의 선분은 `edge = [[x, y, z], [x, y, z]]` (점을 더 적으면 꺾은선), 점은 `point = [x, y, z]`로 고른다. 그 둘레의 응력은 이론에서 무한대다.
- `[[fixed]]`: 면, `components` (기본 `["x", "y", "z"]`. `["normal"]`이면 면의 법선 방향만 잡는다: `normal_support`), `displacement` (m, 기본 0).
- `[[load]]`: 면, 그리고 `force` (N, 전체 힘) · `traction` (Pa) · `pressure` (Pa) · `torque` (N·m, `[Mx, My, Mz]`) 가운데 하나.
  토크는 면의 넓이 중심 둘레로 준다. 다른 점이면 `torque_center`를 적는다 (`surface_load_from_torque`).
- `[body]`: `gravity` (m/s²), 도는 물체의 `rotation_speed` (rad/s), `rotation_axis` (기본 z), `rotation_center` (축 위의 점, 기본 원점).
- `[temperature]`: 응력이 없던 때보다 오른 온도 (`TemperatureRise`). `rise` (K), `gradient` (K/m), `radial_gradient` (축에서 1 m 멀어질 때, K/m),
  `axis` (기본 z), `center` (기울기의 기준점이자 축 위의 점, 기본 원점).
- `[analysis]`: `penalty_factor` (기본 1e4).

면 이름 (`face`)과 자동 요소 크기는 언제나 케이스의 원래 형상으로 정한다 (지운 형상도 같은 면과 격자를 쓰도록).
`origin`은 격자 원점이다 (기본: 원래 형상 경계 상자의 최소점). `mesh`를 주면 그 격자를 쓴다 (나눈 격자).
`case_shape`를 주면 `[geometry]`를 다시 읽지 않는다. `previous`는 요소를 나누기 전의 문제다 (`SolidProblem`).
`allow_free=true`면 `[[fixed]]`가 없어도 된다 (진동 해석).
`uses_load`는 `[[load]]` 항목이나 `[body]` 표를 받아 그 하중을 넣을지 정하는 함수다 (기본: 모두 넣는다).
`uses_displacement=false`면 `[[fixed]]`의 `displacement`를 0으로 본다 (흔들리는 몫만 푸는 문제).
"""
function solid_problem_from_params(params::AbstractDict; log::NuriCore.DecisionLog=NuriCore.DecisionLog(),
                                   shape::Union{Nothing, Shape}=nothing, origin=nothing,
                                   mesh::Union{Nothing, SolidMesh}=nothing, case_shape::Union{Nothing, Shape}=nothing,
                                   previous::Union{Nothing, SolidProblem}=nothing, allow_free::Bool=false, uses_load=_ -> true,
                                   uses_displacement::Bool=true, allows_plasticity::Bool=false)
    if !haskey(params, "geometry")
        throw(ArgumentError("solid3d_static needs a [geometry] table"))
    end
    if !haskey(params, "material")
        throw(ArgumentError("solid3d_static needs a [material] table"))
    end
    if case_shape === nothing
        case_shape = shape_from_table(params["geometry"]; log=log)
    end
    solved_shape = shape === nothing ? case_shape : shape
    material_table = params["material"]
    material = LinearElastic(material_table["youngs_modulus"], material_table["poisson_ratio"];
                             density_kg_m3=get(material_table, "density", 0.0),
                             thermal_expansion_1_K=get(material_table, "thermal_expansion", 0.0))
    yield_curve = yield_curve_from_table(material_table)
    if yield_curve !== nothing && !allows_plasticity
        throw(ArgumentError("plastic_stress works only in solid3d_contact and in solid3d_static without [defeaturing]"))
    end
    temperature_rise = temperature_rise_from_table(params, material_table, case_shape)
    mesh_table = get(params, "mesh", Dict{String, Any}())
    element_size = NuriCore.decide_setting!(log, mesh_table, "element_size"; name="mesh.element_size") do
        automatic_element_size(case_shape)
    end
    mesh_origin = origin === nothing ? bounding_box(case_shape).lo : point3(origin)
    if mesh === nothing
        mesh = solid_mesh(solved_shape, element_size; origin=mesh_origin)
    end

    faces = face_catalog_reader(case_shape)
    # 작은 특징을 지운 형상 (`shape`)에서도 고정과 하중을 준 면은 그대로다: 그 면에 닿는 특징은 보호하므로 지우지 않는다.
    quadrature_on(selector) = selector isa CadFaceSelector ? face_quadrature(mesh, selector; is_untouched=shape !== nothing) : face_quadrature(mesh, selector)
    supports = FixedSupport[]
    for (index, entry) in enumerate(get(params, "fixed", Any[]))
        selector = face_selector_from_table(case_shape, entry, faces)
        record_faces!(log, "fixed.$(index).faces", entry, selector)
        face = quadrature_on(selector)
        displacement = uses_displacement ? get(entry, "displacement", [0.0, 0.0, 0.0]) : [0.0, 0.0, 0.0]
        component_names = get(entry, "components", ["x", "y", "z"])
        if "normal" in component_names
            if length(component_names) > 1
                throw(ArgumentError("components = [\"normal\"] cannot be mixed with x, y or z"))
            end
            push!(supports, normal_support(mesh, face; displacement_m=displacement))
            continue
        end
        components = [axis_number(name) for name in component_names]
        push!(supports, FixedSupport(face, components, point3(displacement)))
    end
    loads = SurfaceLoad[]
    for (index, entry) in enumerate(get(params, "load", Any[]))
        if !uses_load(entry)
            continue
        end
        selector = face_selector_from_table(case_shape, entry, faces)
        record_faces!(log, "load.$(index).faces", entry, selector)
        face = quadrature_on(selector)
        if haskey(entry, "force")
            push!(loads, surface_load_from_force(face, entry["force"]))
        elseif haskey(entry, "traction")
            push!(loads, SurfaceLoad(face, point3(entry["traction"])))
        elseif haskey(entry, "pressure")
            push!(loads, surface_load_from_pressure(face, entry["pressure"]))
        elseif haskey(entry, "torque")
            push!(loads, surface_load_from_torque(mesh, face, entry["torque"]; center=get(entry, "torque_center", nothing)))
        else
            throw(ArgumentError("load entry needs force, traction, pressure or torque"))
        end
    end
    body = get(params, "body", Dict{String, Any}())
    gravity = uses_load(body) ? get(body, "gravity", [0.0, 0.0, 0.0]) : [0.0, 0.0, 0.0]
    analysis = get(params, "analysis", Dict{String, Any}())
    return SolidProblem(mesh, material; supports=supports, loads=loads,
                        gravity_m_s2=point3(gravity), rotation=rotation_from_table(body), temperature_rise=temperature_rise,
                        penalty_factor=get(analysis, "penalty_factor", 1e4),
                        subdivision_depth=get(mesh_table, "subdivision_depth", DEFAULT_SUBDIVISION_DEPTH),
                        fictitious_weight=get(mesh_table, "fictitious_weight", default_fictitious_weight(yield_curve !== nothing)),
                        previous=previous, allow_free=allow_free, yield_curve=yield_curve)
end

# `[body]`의 회전. 빠르기가 없거나 0이면 `nothing`.
function rotation_from_table(body::AbstractDict)
    speed_rad_s = get(body, "rotation_speed", 0.0)
    if speed_rad_s == 0
        return nothing
    end
    return Rotation(speed_rad_s, get(body, "rotation_axis", [0.0, 0.0, 1.0]), get(body, "rotation_center", [0.0, 0.0, 0.0]))
end

# `[material]`의 `plastic_stress` (Pa)와 `plastic_strain` 목록. 없으면 탄성이므로 `nothing`.
function yield_curve_from_table(material_table::AbstractDict)
    if !haskey(material_table, "plastic_stress")
        if haskey(material_table, "plastic_strain")
            throw(ArgumentError("plastic_strain needs plastic_stress"))
        end
        return nothing
    end
    stresses = material_table["plastic_stress"]
    strains = get(material_table, "plastic_strain", [0.0])
    if length(stresses) != length(strains)
        throw(ArgumentError("plastic_stress has $(length(stresses)) values but plastic_strain has $(length(strains))"))
    end
    return YieldCurve(collect(zip(stresses, strains)))
end

has_temperature(params::AbstractDict) = !isempty(get(params, "temperature", Dict{String, Any}()))

# `[temperature]` 표의 온도 변화. 표가 없으면 `nothing`.
function temperature_rise_from_table(params::AbstractDict, material_table::AbstractDict, shape::Shape)
    if !has_temperature(params)
        return nothing
    end
    if !haskey(material_table, "thermal_expansion")
        throw(ArgumentError("[temperature] needs thermal_expansion in [material]"))
    end
    table = with_heat_case(params, NuriCore.DecisionLog())["temperature"]
    if haskey(table, "solved")
        return HeatCaseRise(table["solved"], table["reference"], shape)
    end
    return TemperatureRise(; rise_K=get(table, "rise", 0.0), gradient_K_m=get(table, "gradient", [0.0, 0.0, 0.0]),
                           radial_gradient_K_m=get(table, "radial_gradient", 0.0), axis=get(table, "axis", [0.0, 0.0, 1.0]),
                           center=get(table, "center", [0.0, 0.0, 0.0]))
end

"""
    solid_goal_from_table(table) -> SolidGoal

`[goal]` 표: `type` (`"displacement"` 또는 `"stress_pnorm"`), `region` (기본 도형 표), `name` (선택).
- `"displacement"`: `direction` (단위 방향, 예 `[0, 0, 1]`) → `RegionAverageDisplacement`.
- `"stress_pnorm"`: `exponent` (기본 8) → `RegionStressPNorm`.
"""
function solid_goal_from_table(table::AbstractDict)
    if !haskey(table, "region")
        throw(ArgumentError("[goal] needs a region table"))
    end
    region = NuriGeometry.primitive_from_table(table["region"])
    goal_type = get(table, "type", "displacement")
    name = get(table, "name", "goal")
    if goal_type == "displacement"
        if !haskey(table, "direction")
            throw(ArgumentError("displacement goal needs direction"))
        end
        return RegionAverageDisplacement(region, table["direction"]; name=name)
    elseif goal_type == "stress_pnorm"
        return RegionStressPNorm(region; exponent=get(table, "exponent", 8), name=name)
    end
    throw(ArgumentError("goal type must be \"displacement\" or \"stress_pnorm\", got $(repr(goal_type))"))
end

# 고정·하중 평면 근처를 보호 영역으로 만든다: 평면 위 얇은 판 (경계 상자 크기, `region`이 있으면 그 상자).
function face_protection(shape::Shape, selector::FaceSelector, name::AbstractString)
    box = selector.region === nothing ? expand_box(bounding_box(shape), 1e-3) : selector.region
    lo = collect(box.lo)
    hi = collect(box.hi)
    lo[selector.axis] = selector.value_m
    hi[selector.axis] = selector.value_m
    center = ((lo[1] + hi[1]) / 2, (lo[2] + hi[2]) / 2, (lo[3] + hi[3]) / 2)
    size = (max(hi[1] - lo[1], 1e-12), max(hi[2] - lo[2], 1e-12), max(hi[3] - lo[3], 1e-12))
    return ProtectedRegion(name, Box(center, size))
end

face_protection(shape::Shape, selector::CadFaceSelector, name::AbstractString) =
    ProtectedRegion(name, FaceNeighborhood(selector.region))

# 꺾은선과 점은 그것을 담는 가는 상자를 보호한다.
function face_protection(shape::Shape, selector::Union{EdgeSelector, PointSelector}, name::AbstractString)
    points = selector isa EdgeSelector ? selector.points : [selector.point]
    lo = reduce((first, second) -> min.(first, second), points)
    hi = reduce((first, second) -> max.(first, second), points)
    return ProtectedRegion(name, Box(scale3(add3(lo, hi), 0.5), max.(sub3(hi, lo), 1e-12)))
end

"""
    solid_defeaturing!(log, params) -> Union{Nothing, SolidDefeaturingPlan}

`[defeaturing]` (`mode` 기본 `"suggest"`, `feature_radius`, `tolerance` 기본 0.01)과 `[goal]`을 읽어
`plan_solid_defeaturing!`로 영향 기준 판단을 한다. 목표가 없으면 영향을 잴 수 없으므로 찾기만 하고 지우지 않는다.
보호: 고정·하중 면, 목표 영역, `[[protect]]` (기본 도형 표, `name`).
특징 반지름 자동값은 요소 크기 h의 1.2배다 (h보다 가는 특징은 격자가 나타내지 못함).
"""
function solid_defeaturing!(log::NuriCore.DecisionLog, params::AbstractDict)
    if !haskey(params, "defeaturing")
        return nothing
    end
    defeaturing = params["defeaturing"]
    mode = get(defeaturing, "mode", "suggest")
    if mode == "off"
        push!(log, NuriCore.SettingDecision("defeaturing.mode", "off", :user, "사용자가 defeaturing을 끔"))
        return nothing
    end
    if has_temperature(params)
        throw(ArgumentError("[defeaturing] does not support [temperature] yet; set defeaturing mode = \"off\""))
    end
    shape = shape_from_table(params["geometry"])
    scratch = NuriCore.DecisionLog()
    mesh_table = get(params, "mesh", Dict{String, Any}())
    element_size = NuriCore.decide_setting!(scratch, copy(mesh_table), "element_size"; name="mesh.element_size") do
        automatic_element_size(shape)
    end
    radius = NuriCore.decide_setting!(log, defeaturing, "feature_radius"; name="defeaturing.feature_radius") do
        (1.2 * element_size, "요소 크기 h = $(round(element_size; sigdigits=4)) m의 1.2배보다 가는 특징을 찾음")
    end
    protected = ProtectedRegion[]
    faces = face_catalog_reader(shape)
    for (key, label) in (("fixed", "고정 면"), ("load", "하중 면"))
        for entry in get(params, key, Any[])
            push!(protected, face_protection(shape, face_selector_from_table(shape, entry, faces), label))
        end
    end
    for entry in get(params, "protect", Any[])
        name = get(entry, "name", "protect $(length(protected) + 1)")
        push!(protected, ProtectedRegion(name, NuriGeometry.primitive_from_table(entry)))
    end
    goal = nothing
    if haskey(params, "goal")
        goal = solid_goal_from_table(params["goal"])
        # 목표 영역은 언제나 보호한다 (목표를 잰 곳의 특징을 지우면 목표가 바뀐다).
        push!(protected, ProtectedRegion("goal '$(goal.name)'", goal.region))
    end
    scan = detect_features(shape; feature_radius_m=radius, protected=protected)
    if goal === nothing
        push!(log, NuriCore.SettingDecision("defeaturing.mode", "off", :auto,
            "목표 ([goal])가 없어 특징 영향을 잴 수 없음: 특징 $(length(scan.features))개를 찾았지만 지우지 않음"))
        return nothing
    end
    tolerance = Float64(get(defeaturing, "tolerance", 0.01))
    problem_for = candidate -> solid_problem_from_params(params; shape=candidate)
    return plan_solid_defeaturing!(log, problem_for, goal, scan; tolerance=tolerance, mode=mode)
end

"""
    wants_stress_refinement!(log, mesh_table) -> Bool

`[mesh]`의 `stress_refinement` (`true`, `false`, `"auto"`, 기본 `"auto"`)를 읽는다. 자동: 요소 크기도 자동이면 켠다.
사용자가 요소 크기를 정했으면 그 크기를 그대로 쓴다.
"""
function wants_stress_refinement!(log::NuriCore.DecisionLog, mesh_table::AbstractDict)
    wanted = NuriCore.decide_setting!(log, mesh_table, "stress_refinement"; name="mesh.stress_refinement") do
        if NuriCore.is_auto_value(get(mesh_table, "element_size", "auto"))
            return true, "요소 크기도 자동이므로 최대 응력 근처의 요소를 나누며 응력을 확인함"
        end
        return false, "사용자가 정한 요소 크기를 그대로 씀. 최대 응력을 확인하려면 [mesh] stress_refinement = true"
    end
    if wanted ∉ (true, false)
        throw(ArgumentError("stress_refinement must be true, false or \"auto\", got $(repr(wanted))"))
    end
    return wanted
end

"""
    wants_part_refinement!(log, params) -> Bool

조립품에서 최대 응력 근처의 요소를 나눌지 정한다. `[mesh]`의 `stress_refinement`를 읽는다.
자동: 모든 접촉이 붙임이고 모든 부품의 요소 크기가 자동이면 켠다. 떨어질 수 있는 접촉은 나눌 때마다 접촉의 반복 풀이를 다시 해야 해서 오래 걸린다.
"""
function wants_part_refinement!(log::NuriCore.DecisionLog, params::AbstractDict)
    mesh_table = get(params, "mesh", Dict{String, Any}())
    can_open = any(entry -> get(entry, "type", "bonded") ∉ ("bonded", "none"), get(params, "contact", Any[]))
    if can_open && NuriCore.is_auto_value(get(mesh_table, "stress_refinement", "auto"))
        push!(log, NuriCore.SettingDecision("mesh.stress_refinement", false, :auto,
            "떨어지거나 미끄러질 수 있는 접촉이 있어서 요소를 나누지 않음. 나눌 때마다 접촉을 다시 풀어야 해서 오래 걸림. 그래도 나누려면 [mesh] stress_refinement = true"))
        return false
    end
    has_size(table) = !NuriCore.is_auto_value(get(get(table, "mesh", Dict{String, Any}()), "element_size", "auto"))
    sized = findfirst(has_size, get(params, "part", Any[]))
    # 크기를 정한 부품이 하나라도 있으면 사용자가 정한 격자를 그대로 쓴다.
    return wants_stress_refinement!(log, sized === nothing ? mesh_table : merge(mesh_table, params["part"][sized]["mesh"]))
end

# 요소를 나눌 때 STEP 곡면의 허용 오차 비율. 거친 다각형이면 작은 요소가 꼭짓점의 응력 집중을 보게 된다.
const REFINED_STEP_TOLERANCE_RATIO = 1e-5

"""
    case_problem!(log, params, shape, solver) -> (SolidProblem, Union{Nothing, StressRefinement}, Union{Nothing, SolidSolution}, Vector{SolidProblem})

케이스의 문제, 요소를 나눈 기록, 마지막 격자의 선형 해 (나누지 않으면 `nothing`), 나누기 전 단계들의 문제 (성긴 것부터, 소성이 쓴다). `stress_refinement`가 켜져 있으면 `solve_stress_refined`로 요소를 나눈 격자를 쓰고 결과를 기록한다.
`[mesh]`: `stress_tolerance` (최대 응력의 변화 한도, 기본 0.03), `max_refinements` (기본 4), `max_dofs` (기본 300000),
`singular_distance` (응력이 무한대인 자리에서 뺄 거리, m 또는 `"auto"`, 기본 `"auto"`: `automatic_singular_distance`).
`shape`는 defeaturing으로 지운 형상이다 (없으면 `nothing`).
"""
function case_problem!(log::NuriCore.DecisionLog, params::AbstractDict, shape::Union{Nothing, Shape}, solver::AbstractLinearSolver)
    mesh_table = get(params, "mesh", Dict{String, Any}())
    if !wants_stress_refinement!(log, mesh_table)
        return solid_problem_from_params(params; log=log, shape=shape, allows_plasticity=true), nothing, nothing, SolidProblem[]
    end
    if !haskey(params, "geometry")
        throw(ArgumentError("solid3d_static needs a [geometry] table"))
    end
    case_shape = shape_from_table(params["geometry"]; log=log, step_tolerance_ratio=REFINED_STEP_TOLERANCE_RATIO)
    first_problem = solid_problem_from_params(params; log=log, shape=shape, case_shape=case_shape, allows_plasticity=true)
    problems = [first_problem]
    function problem_for(mesh)
        if mesh === first_problem.mesh
            return first_problem
        end
        push!(problems, solid_problem_from_params(params; shape=shape, case_shape=case_shape, mesh=mesh, previous=problems[end], allows_plasticity=true))
        return problems[end]
    end
    singular_distance_m = NuriCore.decide_setting!(log, mesh_table, "singular_distance"; name="mesh.singular_distance") do
        automatic_singular_distance(case_shape)
    end
    solution, refinement = solve_stress_refined(problem_for, first_problem.mesh;
                                                singular_distance_m=singular_distance_m,
                                                tolerance=get(mesh_table, "stress_tolerance", 0.03),
                                                max_refinements=get(mesh_table, "max_refinements", 4),
                                                max_dofs=get(mesh_table, "max_dofs", 300_000), solver=solver)
    changes = stress_changes(refinement.steps)
    push!(log, NuriCore.SettingDecision("mesh.stress_refinements", length(refinement.steps) - 1, :auto, refinement.reason;
                                        estimate=isempty(changes) ? nothing : abs(changes[end])))
    for spot in refinement.exclusion.spots
        push!(log, NuriCore.SettingDecision("result.excluded_stress", spot.description, :auto,
                                            excluded_stress_reason(refinement.exclusion, spot)))
    end
    # 자리를 빼고 다시 시작했으면 앞서 푼 격자는 버린다. 마지막 차례의 격자는 처음 것과 끝의 (단계 수 − 1)개다.
    levels = [first_problem; problems[(end - length(refinement.steps) + 2):end]]
    return solution.problem, refinement, solution, levels[1:(end - 1)]
end

"""
    run_solid3d_static_case(case) -> StaticResult

`solid_problem_from_params`의 표에 더해 `[analysis]`의 `geometric_nonlinearity` (`"auto"`, `"off"`, `"on"`,
기본 `"auto"`), `nonlinearity_tolerance` (기본 0.01), `buckling_check` (`"auto"`, `"off"`, `"on"`, 기본 `"auto"`),
`buckling_mode_count` (구할 좌굴 하중 계수의 수, 기본 1), `max_buckling_load_factor` (이보다 큰 계수는 찾지 않는다, 기본 $(BUCKLING_SEARCH_LIMIT)),
`[mesh]`의 `stress_refinement` (`wants_stress_refinement!`), `[goal]`과 `[defeaturing]` (`solid_defeaturing!`), `[output]`의 `vtk` (선택)를 읽는다.
재료에 `plastic_stress`가 있으면 소성을 푼다 (`solve_plastic`). `[analysis] load_factors`는 하중을 차례로 바꿀 배율 (기본 `[1.0]`, `[1.0, 0.0]`이면 하중을 없앤 뒤),
`load_steps`는 처음에 하중을 나눌 수 (기본 10)다. 이때 `[mesh]`의 응력 확인은 탄성 해로 하고,
소성은 성긴 격자부터 풀어 영구 변형이 더 바뀌지 않는 격자를 쓴다 (`solve_plastic_levels`).
`[[point]]` (`name`, `position`)마다 그 점의 변위와 응력 텐서를 낸다 (`point_values`).
`[[section]]` (`name`, `position`, `normal`, `pieces`)마다 부품을 자른 단면에 걸리는 힘과 모멘트를 낸다 (`section_forces`).
defeaturing이 특징을 지웠으면 지운 형상으로 푼다.
"""
function run_solid3d_static_case(case::NuriCore.Case)
    log = NuriCore.DecisionLog()
    params = with_heat_case(case.params, log)
    plan = solid_defeaturing!(log, params)
    shape = plan !== nothing && plan.applied ? plan.shape : nothing
    solver = MultifrontalLDLT()
    problem, refinement, linear_solution, coarser_problems = case_problem!(log, params, shape, solver)
    analysis = get(params, "analysis", Dict{String, Any}())
    result = solve_static(problem; geometric_nonlinearity=get(analysis, "geometric_nonlinearity", "auto"),
                          tolerance=get(analysis, "nonlinearity_tolerance", 0.01),
                          buckling_check=get(analysis, "buckling_check", "auto"),
                          buckling_mode_count=get(analysis, "buckling_mode_count", 1),
                          max_buckling_load_factor=get(analysis, "max_buckling_load_factor", BUCKLING_SEARCH_LIMIT), linear_solution=linear_solution,
                          load_factors=get(analysis, "load_factors", nothing), load_steps=get(analysis, "load_steps", nothing),
                          coarser_problems=coarser_problems, exclusion=refinement === nothing ? nothing : refinement.exclusion, solver=solver, log=log)
    output = get(params, "output", Dict{String, Any}())
    if haskey(output, "vtk")
        write_solid_vtk(output["vtk"], result.solution)
    end
    sections = case_sections(result.solution, get(params, "section", Any[]), last(something(get(analysis, "load_factors", nothing), [1.0])))
    record_sections!(result.decisions, sections)
    return StaticResult(result.solution, result.linear_solution, result.assessment, result.buckling, result.decisions,
                        plan, refinement, case_points(result.solution, get(params, "point", Any[])), sections)
end

# 좌굴 하중 계수가 여럿이면 모두 적은 줄. 하나면 판단 기록에 있으므로 줄이 없다.
buckling_factors_text(::Nothing) = String[]
buckling_factors_text(result::BucklingResult) =
    length(result.load_factors) < 2 ? String[] : ["Buckling load factors: " * join(round.(result.load_factors; sigdigits=6), ", ")]

"""
    solid3d_summary(result) -> String

요소·절점 수, 최대 변위, 최대 von Mises 응력, 판단 기록을 사람이 읽는 문자열로 만든다.
"""
function solid3d_summary(result::StaticResult)
    solution = result.solution
    mesh = solution.problem.mesh
    displacement_m, displacement_point = max_displacement(solution)
    cut_count = count(element -> mesh.state[element] == :cut, mesh.active_elements)
    lines = String[
        "Elements: $(length(mesh.active_elements)) (cut $(cut_count)), nodes: $(mesh.node_count), h = $(element_size_text(mesh)) m",
        "Analysis: $(solution.nonlinear ? "large deformation" : "linear")$(solution.history === nothing ? "" : ", plastic")" *
            (needs_iterations(solution) ? " ($(solution.load_steps) load steps, $(solution.newton_iterations) Newton iterations)" : ""),
        "Max displacement: $(round(displacement_m; sigdigits=6)) m at $(point_text_m(displacement_point)) m",
        stress_summary(solution, result.stress_refinement),
        plastic_strain_text(solution, result.stress_refinement)...,
        point_values_text.(result.points)...,
        section_forces_text.(result.sections)...,
        buckling_factors_text(result.buckling)...,
        defeaturing_summary(result.defeaturing),
        "Decisions:",
        NuriCore.decision_report(result.decisions),
    ]
    return join(lines, "\n")
end

# 선형으로 한 번에 푼 해가 아닌지 (큰 변형이나 소성)
needs_iterations(solution::SolidSolution) = solution.nonlinear || solution.history !== nothing

function plastic_strain_text(solution::SolidSolution, refinement::Union{Nothing, StressRefinement})
    if solution.history === nothing
        return String[]
    end
    strain, point = largest_plastic_strain(solution, refinement === nothing ? nothing : refinement.exclusion)
    return ["Max plastic strain: $(round(strain; sigdigits=4)) at $(point_text_m(point)) m"]
end

# 최대 응력. 응력이 무한대인 자리를 뺐으면 나머지의 최대 응력과 뺀 자리의 값을 따로 적는다.
function stress_summary(solution::SolidSolution, refinement::Union{Nothing, StressRefinement})
    line(name, stress_pa, point) = "$(name): $(round(stress_pa; sigdigits=6)) Pa at $(point_text_m(point)) m"
    if refinement === nothing || (needs_iterations(solution) && isempty(refinement.exclusion.spots))
        return line("Max von Mises stress", largest_von_mises(solution)...)
    elseif isempty(refinement.exclusion.spots)
        return line("Max von Mises stress", refinement.steps[end].stress_pa, refinement.steps[end].point)
    end
    exclusion = refinement.exclusion
    # 선형 해면 마지막 단계에서 이미 잰 값이다.
    stress_pa, point = needs_iterations(solution) ? largest_von_mises(solution, exclusion) : (refinement.steps[end].stress_pa, refinement.steps[end].point)
    note = depends_on_distance(exclusion, point) ? " (경고: 뺀 영역의 경계라서 뺀 거리에 따라 값이 달라짐)" : ""
    lines = [line("Max von Mises stress (뺀 자리 밖)", stress_pa, point) * note]
    for spot in exclusion.spots
        push!(lines, line("Excluded: $(spot.description), within $(round(exclusion.distance_m; sigdigits=3)) m", spot.stress_pa, spot.point) *
                     " (요소를 줄이면 더 커짐)")
    end
    return join(lines, "\n")
end

# 요소 크기. 나눈 격자면 "가장 작은 크기–가장 큰 크기".
function element_size_text(mesh::SolidMesh)
    largest = string(round(mesh.element_size_m; sigdigits=4))
    return mesh.max_level == 0 ? largest : string(round(smallest_element_size(mesh); sigdigits=4), "–", largest)
end

# 자리 (x, y, z). 반올림 오차로 남은 1 nm보다 작은 값은 0으로 보인다.
point_text_m(point) = "(" * join([abs(x) < 1e-9 ? "0" : string(round(x; sigdigits=4)) for x in point], ", ") * ")"

defeaturing_summary(plan::Nothing) = "Defeaturing: none"

function defeaturing_summary(plan::SolidDefeaturingPlan)
    action = plan.applied ? "removed" : "suggested"
    return "Defeaturing: $(action) $(plan.removed), kept $(plan.kept), cumulative bound " *
           "$(solid_percent_text(plan.total_relative_bound))"
end

function __init__()
    NuriCore.register_solver!("solid3d_static", run_solid3d_static_case; summary=solid3d_summary)
    NuriCore.register_solver!("solid3d_modal", run_solid3d_modal_case; summary=solid3d_modal_summary)
    NuriCore.register_solver!("solid3d_harmonic", run_solid3d_harmonic_case; summary=solid3d_harmonic_summary)
    NuriCore.register_solver!("solid3d_random", run_solid3d_random_case; summary=solid3d_random_summary)
    NuriCore.register_solver!("solid3d_contact", run_solid3d_contact_case; summary=solid3d_contact_summary)
end
