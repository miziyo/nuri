# 케이스 파일로 여러 부품의 접촉 해석을 실행한다 (솔버 이름 "solid3d_contact").
# STEP 조립품의 입체마다 부품을 만들고, 맞닿은 부품을 찾아 잇는다.

"""
    ContactCaseResult

- `solution`: 마지막 격자, 마지막 하중 단계의 접촉 해 (`ContactSolution`).
- `history`: 마지막 격자의 모든 하중 단계와 볼트의 축력 (`ContactHistory`).
- `displacement_change`: 요소를 1.5배 크게 했을 때 최대 변위가 바뀐 비율 (오차 어림).
- `stresses`: 부품마다 최대 von Mises 응력, 소성 변형률과, 요소를 1.5배 크게 했을 때의 값 (`PartStress`). 이론 응력이 무한대인 자리는 뺀다.
- `decisions`: 설정 판단 기록.
- `points`: 정한 점 (`[[point]]`)의 변위와 응력 (`PointValues`).
- `sections`: 정한 단면 (`[[section]]`)에 걸리는 힘 (`SectionForces`).
"""
struct ContactCaseResult
    solution::ContactSolution
    history::ContactHistory
    displacement_change::Float64
    stresses::Vector{PartStress}
    decisions::NuriCore.DecisionLog
    points::Vector{PointValues}
    sections::Vector{SectionForces}
end

# 케이스의 부품 하나: 형상, 케이스 표 (재료, 격자, 고정, 하중), 요소 크기.
struct PartCase
    name::String
    shape::Shape
    params::Dict{String, Any}
    element_size_m::Float64
    is_auto_size::Bool
end

# 붙일 면을 찾는 거리 / 요소 크기. 이보다 큰 틈은 진짜 틈으로 본다.
const BONDED_SEARCH_RATIO = 0.02
# CAD 좌표의 반올림이 만든 틈 / 요소 크기. 이보다 작은 틈은 0으로 본다.
const ROUNDING_GAP_RATIO = 1e-6
# 약한 스프링이 받은 힘이 전체 하중의 이 비율을 넘으면 부품이 접촉에서 빠져나간 것으로 본다.
const LOOSE_PART_RATIO = 1e-3
# 회전이 이보다 크면 (rad) 작은 변형 가정이 맞지 않는다. 회전 θ가 만드는 길이 오차는 약 θ²/2다.
const SMALL_ROTATION_LIMIT_RAD = 0.1
# 모든 부품의 자유도 합의 기본 한도. 맞닿은 자리에서 부품이 이어져 분해의 메모리가 빨리 는다: 볼트로 조인 판은 22만에서 12 GB를 넘었다.
const DEFAULT_ASSEMBLY_DOFS = 100_000
# 마찰, 볼트, 소성은 분해를 수십 번 되풀이하므로 더 작게 둔다.
const DEFAULT_FRICTION_DOFS = 40_000

has_yielding_material(params) = haskey(get(params, "material", Dict{String, Any}()), "plastic_stress") ||
                                any(part -> haskey(get(part, "material", Dict{String, Any}()), "plastic_stress"), get(params, "part", Any[]))

function default_contact_dofs(params)
    has_friction = any(entry -> get(entry, "type", "") == "friction", get(params, "contact", Any[]))
    return haskey(params, "bolt") || has_friction || has_yielding_material(params) ? DEFAULT_FRICTION_DOFS : DEFAULT_ASSEMBLY_DOFS
end

# 소성 변형률이 이보다 크면 작은 변형의 식이 맞지 않는다. 응력의 오차는 약 변형률만큼이다.
const SMALL_PLASTIC_STRAIN_LIMIT = 0.05

# 자동으로 붙인 면에서 당겨지는 넓이의 비율이 이보다 크면 알린다.
const BONDED_TENSION_SHARE = 0.1

"""
    run_solid3d_contact_case(case) -> ContactCaseResult

부품:
- `[geometry]`: STEP 조립품. 입체 하나가 부품 하나다. 부품 이름은 파일의 입체 이름이다 (`nuri.jl faces <파일>`이 보인다. 겹치면 번호를 붙인다).
- `[[part]]`: `solid` (조립품의 입체 번호 또는 이름)를 적으면 그 입체의 `name`, `[part.material]`, `[part.mesh]`를 바꾼다.
  `[part.geometry]`를 적으면 새 부품을 더한다 (`name` 필수).
- 재료에 `plastic_stress`와 `plastic_strain`을 적은 부품은 소성으로 푼다 (`solve_plastic_contact`). 나머지 부품은 탄성이다.
  `[part.material]`에 `name`이나 `youngs_modulus`를 적은 부품은 `[material]`의 항복 곡선을 물려받지 않는다.
- `[material]`, `[mesh]`, `[body]`, `[temperature]`, `[analysis]`의 `penalty_factor`는 모든 부품의 기본값이다.

고정과 하중: `[[fixed]]`, `[[load]]`는 정적 해석과 같고 (`solid_problem_from_params`) `part` (부품 이름)를 더 적는다.
조립품의 `faces` 번호는 조립품 전체의 번호 (`nuri.jl faces <파일>`)이고 `part`를 적지 않아도 된다.

`[[contact]]`:
- `parts`: 부품 이름 두 개.
- `type`: `"frictionless"` (밀기만 함, 떨어질 수 있음), `"friction"` (밀기와 마찰, 떨어질 수 있음), `"bonded"` (붙어 있음), `"none"` (잇지 않음).
- `friction_coefficient`: 마찰 계수 μ. `"friction"`에만 쓰고, 꼭 적는다.
- `search_distance`: 이보다 멀거나 깊이 겹친 표면은 잇지 않는다 (m 또는 `"auto"`). 자동: 떨어질 수 있는 접촉은 작은 쪽 요소 크기, 붙임은 그 $(BONDED_SEARCH_RATIO)배.
  붙임이 자동이면 작은 쪽 요소 크기까지 겹친 표면도 붙인다 (볼트와 너트의 나사처럼 일부러 겹쳐 그린 자리).
- `gap_tolerance`: 이보다 작은 틈과 겹침은 0으로 본다 (m 또는 `"auto"`). 자동: 작은 쪽 요소 크기의 $(ROUNDING_GAP_RATIO)배.
- `penalty_factor`: 벌칙 강성의 계수 (`CONTACT_PENALTY_FACTORS`).

`[[bolt]]`: 볼트를 조인 뒤에 하중을 준다 (`solve_contact_history`).
- `part`: 볼트인 부품의 이름. `force`: 조이는 힘 (N, 볼트의 축력).
- `axis`: 볼트 축의 방향 (`[x, y, z]` 또는 `"auto"`). 자동: 볼트가 닿은 면의 법선에서 찾는다.
- `section_point`: 볼트를 자를 면 위의 점 (m, `[x, y, z]` 또는 `"auto"`). 자동: 볼트를 잡는 두 자리의 가운데.
볼트 부품의 변위는 볼트가 늘어난 것만 담는다. 조인 길이 (너트가 나사를 따라 간 길이)는 따로 알린다.

`[analysis]`: `load_factors` (하중에 차례로 곱할 값, 기본 `[1.0]`. 예: `[1.0, 0.0]`은 하중을 주었다가 뺀다. 마찰의 미끄러짐이 이어진다),
`geometric_nonlinearity` (`"auto"`, `"off"`, `"on"`): `"on"`은 큰 변형으로 풀고, 마찰 없는 접촉을 변형한 자리에서 다시 찾는다 (`solve_moving_contact`).
이때 `search_distance`와 `gap_tolerance`는 마찰 없는 접촉에 쓰지 않는다. 마찰, 볼트, 소성이 있으면 쓸 수 없다. `"auto"`는 작은 변형으로 먼저 풀고,
회전이 $(SMALL_ROTATION_LIMIT_RAD) rad보다 크거나 미끄러진 길이가 요소보다 길면 큰 변형으로 다시 푼다,
`find_contacts` (`true`, `false`, `"auto"`, 기본 `"auto"`: `[[contact]]`에 없는 부품 쌍도 맞닿아 있으면 붙인다),
`displacement_tolerance` (최대 변위 변화의 한도, 기본 0.02).
`[mesh]`: `element_size` (m 또는 `"auto"`), `max_dofs` (모든 부품의 자유도 합의 한도, 기본 $(DEFAULT_ASSEMBLY_DOFS), 마찰, 볼트, 소성이 있으면 $(DEFAULT_FRICTION_DOFS)).
`[[point]]` (`name`, `part`, `position`): 그 점의 변위와 응력 텐서를 낸다 (`point_values`).
`[[section]]` (`name`, `part`, `position`, `normal`, `pieces`): 부품을 자른 단면에 걸리는 힘과 모멘트를 낸다 (`section_forces`).
`[output]`의 `vtk`: 부품마다 파일 하나를 쓴다 (`이름_1.vtk`, `이름_2.vtk`, …).

요소 크기 h와 $(SIZE_CHECK_RATIO)h에서 최대 변위를 비교한다. 요소 크기가 자동이면 변화가 한도보다 작아질 때까지 h를 줄인다.
"""
function run_solid3d_contact_case(case::NuriCore.Case)
    log = NuriCore.DecisionLog()
    params = with_heat_case(case.params, log)
    analysis = get(params, "analysis", Dict{String, Any}())
    mesh_table = get(params, "mesh", Dict{String, Any}())
    if haskey(params, "defeaturing") || get(mesh_table, "stress_refinement", "auto") ∉ (false, "auto")
        throw(ArgumentError("solid3d_contact does not support [defeaturing] or stress_refinement"))
    end
    tolerance = Float64(get(analysis, "displacement_tolerance", 0.02))
    max_dofs = get(mesh_table, "max_dofs", default_contact_dofs(params))
    assembly = assembly_case!(log, params, max_dofs)
    motion = MotionChoice(assembly, get(analysis, "geometric_nonlinearity", "auto"))
    solution_with(sizes_m) = solve_assembly!(motion, assembly, even_meshes(assembly, sizes_m), load_factors_of(analysis))

    compared = ContactHistory[]
    function change_between(coarse, fine)
        copy!(compared, [coarse, fine])
        return displacement_change(coarse, fine)
    end

    history, step_log, change = solve_with_size_check(solution_with, change_between, total_dofs, assembly.sizes_m, assembly.adjustable, tolerance, max_dofs)
    append!(log.decisions, step_log.decisions)
    solution = last(history.steps)
    record_motion_choice!(log, motion, assembly)
    record_contact_decisions!(log, solution, assembly.requests, motion.is_large)
    stresses = contact_part_stresses(last.(getfield.(compared, :steps))...)
    for (part, stress) in zip(solution.parts, stresses), spot in stress.exclusion.spots
        push!(log, NuriCore.SettingDecision("result.excluded_stress", "$(part.name): $(spot.description)", :auto, excluded_stress_reason(stress.exclusion, spot)))
    end
    record_motion_warnings!(log, history.steps, motion.is_large)
    record_plastic_warnings!(log, solution.parts, stresses)
    record_bolt_decisions!(log, history)
    record_size_check!(log, part_sizes_text(solution.parts), "최대 변위가", change, tolerance, any(assembly.adjustable))
    output = get(params, "output", Dict{String, Any}())
    if haskey(output, "vtk")
        for (number, part_solution) in enumerate(solution.solutions)
            write_solid_vtk(part_path(output["vtk"], number), part_solution)
        end
    end
    sections = part_sections!(log, solution, get(params, "section", Any[]), last(load_factors_of(analysis)))
    return ContactCaseResult(solution, history, change, stresses, log, part_points(solution, get(params, "point", Any[])), sections)
end

# `[[section]]`마다 부품 `part`를 자른 단면에 걸리는 힘.
function part_sections!(log, solution::ContactSolution, entries, load_factor)
    names = [part.name for part in solution.parts]
    sections = SectionForces[]
    for (index, entry) in enumerate(entries)
        name = get(entry, "name", "section $(index)")
        part = part_number(required_entry(entry, "part", "section $(repr(name))"), names)
        named = merge(entry, Dict{String, Any}("name" => name))
        append!(sections, case_sections(solution.solutions[part], [named], load_factor, contact_point_loads(solution, part)))
    end
    record_sections!(log, sections)
    return sections
end

# 다른 부품이 부품 `part`를 미는 힘. 접촉의 적분점마다 하나다.
function contact_point_loads(solution::ContactSolution, part::Integer)
    loads = PointLoad[]
    for contact in solution.contacts, (patch, pressures_pa, shears_pa) in zip(contact.pair.patches, contact.pressures_pa, contact.shear_pa)
        for point in eachindex(patch.points)
            # A가 B를 미는 힘
            push_n = scale3(add3(scale3(patch.normals[point], pressures_pa[point]), shears_pa[point]), patch.weights_m2[point])
            if contact.pair.part_a == part
                push!(loads, PointLoad(patch.position_a, patch.values_a[:, point], scale3(push_n, -1.0), patch.weights_m2[point], patch.normals[point]))
            end
            if contact.pair.part_b == part
                push!(loads, PointLoad(patch.position_b, patch.values_b[:, point], push_n, patch.weights_m2[point], patch.normals[point]))
            end
        end
    end
    return loads
end

# `[[point]]`마다 그 점이 있는 부품 (`part`)의 값.
function part_points(solution::ContactSolution, entries)
    names = [part.name for part in solution.parts]
    return map(enumerate(entries)) do (index, entry)
        if !haskey(entry, "part")
            throw(ArgumentError("point $(index) needs `part` (one of $(join(repr.(names), ", ")))"))
        end
        return only(case_points(solution.solutions[part_number(entry["part"], names)], [merge(Dict{String, Any}("name" => "point $(index)"), entry)]))
    end
end

# 부품마다 쓰는 파일의 이름: "이름.vtk"의 1번 부품은 "이름_1.vtk".
function part_path(path, number)
    base, extension = splitext(path)
    return "$(base)_$(number)$(extension)"
end

# 찾을 접촉 하나. `is_found`면 사용자가 적지 않은 쌍이라 맞닿지 않아도 된다.
struct ContactRequest
    a::Int
    b::Int
    kind::Symbol
    search_distance_m::Float64
    overlap_distance_m::Float64
    gap_tolerance_m::Float64
    friction_coefficient::Float64
    penalty_factor::Union{Nothing, Float64}
    is_found::Bool
end

# 케이스 파일의 볼트 하나. `axis`와 `section_point`가 없으면 접촉에서 찾는다.
struct BoltRequest
    part::Int
    force_n::Float64
    axis::Union{Nothing, Point3}
    section_point::Union{Nothing, Point3}
end

# 케이스 파일의 조립품: 부품, 찾을 접촉, 볼트, 부품마다의 처음 요소 크기와 그것을 바꿔도 되는지.
struct AssemblyCase
    parts::Vector{PartCase}
    requests::Vector{ContactRequest}
    bolts::Vector{BoltRequest}
    sizes_m::Vector{Float64}
    adjustable::Vector{Bool}
end

function assembly_case!(log::NuriCore.DecisionLog, params::AbstractDict, max_dofs)
    parts = part_cases!(log, params)
    adjustable = [part.is_auto_size for part in parts]
    sizes_m = sizes_within_dofs([part.shape for part in parts], [part.element_size_m for part in parts], adjustable, max_dofs)
    # 접촉을 찾는 거리는 처음 요소 크기로 정한다. 요소를 줄여도 같은 면을 잇는다.
    requests = contact_requests!(log, params, get(params, "analysis", Dict{String, Any}()), parts, sizes_m)
    return AssemblyCase(parts, requests, bolt_requests(params, [part.name for part in parts]), sizes_m, adjustable)
end

# 정한 요소 크기의 고른 격자 (부품마다 하나).
even_meshes(assembly::AssemblyCase, sizes_m) =
    [solid_mesh(part.shape, size_m; origin=bounding_box(part.shape).lo) for (part, size_m) in zip(assembly.parts, sizes_m)]

# 부품마다의 격자로 부품과 접촉을 만든다: (부품, 접촉, 판단 기록).
# `uses_load`는 넣을 하중을 고르는 함수다 (`solid_problem_from_params`). `skips_frictionless`면 마찰 없는 접촉을 찾지 않는다 (큰 변형은 풀면서 찾는다).
# 소성은 `allows_plasticity`일 때만 받는다. 진동은 탄성으로만 푼다.
function build_assembly(assembly::AssemblyCase, meshes::Vector{<:SolidMesh}; uses_load=_ -> true, skips_frictionless=false, allows_plasticity=false)
    log = NuriCore.DecisionLog()
    parts = [solid_part!(log, part, mesh; uses_load=uses_load, allows_plasticity=allows_plasticity) for (part, mesh) in zip(assembly.parts, meshes)]
    pairs = ContactPair[]
    for request in assembly.requests
        if skips_frictionless && request.kind == :frictionless
            continue
        end
        pair = find_contact(parts, request.a, request.b; kind=request.kind, friction_coefficient=request.friction_coefficient,
                            search_distance_m=request.search_distance_m, overlap_distance_m=request.overlap_distance_m, gap_tolerance_m=request.gap_tolerance_m,
                            penalty_factor=request.penalty_factor, allow_empty=request.is_found)
        if !isempty(pair.patches)
            push!(pairs, pair)
        end
    end
    return parts, pairs, log
end

# 하중에 차례로 곱할 값.
load_factors_of(analysis) = Float64.(get(analysis, "load_factors", [1.0]))

# 작은 변형으로 풀지 큰 변형으로 풀지. `setting`은 케이스의 값, `reason`은 자동으로 정한 까닭이다.
mutable struct MotionChoice
    const setting::String
    is_large::Bool
    is_decided::Bool
    reason::String
end

is_small_motion_only(assembly::AssemblyCase) = !isempty(assembly.bolts) || any(request -> request.kind == :friction, assembly.requests) || has_plastic_part(assembly)

has_plastic_part(assembly::AssemblyCase) = any(part -> haskey(part.params["material"], "plastic_stress"), assembly.parts)

function MotionChoice(assembly::AssemblyCase, setting)
    if setting ∉ GEOMETRIC_NONLINEARITY_VALUES
        throw(ArgumentError("geometric_nonlinearity must be one of $(GEOMETRIC_NONLINEARITY_VALUES), got $(repr(setting))"))
    end
    if is_small_motion_only(assembly)
        if setting == "on"
            throw(ArgumentError("geometric_nonlinearity = \"on\" does not support contacts of type \"friction\", [[bolt]] or plastic_stress"))
        end
        return MotionChoice(setting, false, true, "마찰, 볼트, 소성이 있으면 작은 변형으로만 풂")
    end
    return MotionChoice(setting, setting == "on", setting != "auto", "")
end

# 조립품을 한 번 푼다: (`ContactHistory`, 판단 기록). 자동이면 처음 푼 작은 변형의 해에서 부품이 많이 돌거나 미끄러졌을 때 큰 변형으로 바꾼다.
function solve_assembly!(motion::MotionChoice, assembly::AssemblyCase, meshes, load_factors)
    function solve_large()
        parts, pairs, log = build_assembly(assembly, meshes; skips_frictionless=true)
        contacts = [moving_contact(parts, request.a, request.b; penalty_factor=something(request.penalty_factor, CONTACT_PENALTY_FACTORS[:frictionless]))
                    for request in assembly.requests if request.kind == :frictionless]
        return solve_moving_contact(parts, contacts; bonded=pairs, load_factors=load_factors), log
    end
    if motion.is_large
        return solve_large()
    end
    parts, pairs, log = build_assembly(assembly, meshes; allows_plasticity=true)
    bolts = bolt_sections!(log, assembly, parts, pairs)
    solve_history = has_plastic_part(assembly) ? solve_plastic_contact : solve_contact_history
    history = solve_history(parts, pairs; bolts=bolts, load_factors=load_factors)
    if motion.is_decided
        return history, log
    end
    motion.is_decided = true
    motion.reason = large_motion_text(history)
    if isempty(motion.reason)
        motion.reason = "작은 변형의 해에서 회전이 $(SMALL_ROTATION_LIMIT_RAD) rad보다 작고 미끄러진 길이가 요소보다 짧음"
        return history, log
    end
    try
        large = solve_large()
        motion.is_large = true
        return large
    catch failure
        if failure isa ErrorException
            motion.reason *= ". 경고: 큰 변형의 풀이가 수렴하지 않아서 작은 변형의 해를 냄"
            return history, log
        end
        rethrow()
    end
end

# 작은 변형의 해를 믿을 수 없는 까닭. 없으면 빈 문자열. 부품이 접촉에서 빠져나간 해는 큰 변형으로도 풀 수 없으므로 보지 않는다.
function large_motion_text(history::ContactHistory)
    if any(solution -> any(>(LOOSE_PART_RATIO), solution.spring_force_ratio), history.steps)
        return ""
    end
    for solution in history.steps
        rotation_rad, number = findmax(part_solution -> linear_kinematics_extremes(part_solution)[1], solution.solutions)
        if rotation_rad > SMALL_ROTATION_LIMIT_RAD
            return "작은 변형의 해에서 부품 $(solution.parts[number].name)이(가) $(round(rad2deg(rotation_rad); sigdigits=2))° 돌아감"
        end
        for summary in solution.contacts
            if has_long_slip(summary, solution)
                return "작은 변형의 해에서 $(contact_text(summary.pair, solution.parts))이(가) 요소보다 길게 미끄러짐 ($(round(slid_length(summary, solution); sigdigits=2)) m)"
            end
        end
    end
    return ""
end

function record_motion_choice!(log, motion::MotionChoice, assembly::AssemblyCase)
    if motion.setting != "auto"
        return push!(log, NuriCore.SettingDecision("analysis.geometric_nonlinearity", motion.setting, :user, "케이스에 적은 값"))
    end
    return push!(log, NuriCore.SettingDecision("analysis.geometric_nonlinearity", motion.is_large ? "on" : "off", :auto, motion.reason))
end

function bolt_requests(params, names)
    requests = BoltRequest[]
    optional_vector(entry, key) = NuriCore.is_auto_value(get(entry, key, "auto")) ? nothing : point3(entry[key])
    for (index, entry) in enumerate(get(params, "bolt", Any[]))
        part = part_number(required_entry(entry, "part", "bolt $(index)"), names)
        if any(request -> request.part == part, requests)
            throw(ArgumentError("bolt $(index): part $(repr(names[part])) is already listed"))
        end
        force_n = Float64(required_entry(entry, "force", "bolt $(index)"))
        push!(requests, BoltRequest(part, force_n, optional_vector(entry, "axis"), optional_vector(entry, "section_point")))
    end
    return requests
end

# 볼트마다 축과 자를 자리를 정하고, 자동으로 정한 값을 적는다.
function bolt_sections!(log, assembly::AssemblyCase, parts, pairs)
    sections = BoltSection[]
    for request in assembly.bolts
        name = "bolt.$(parts[request.part].name)"
        section = bolt_section(parts, pairs, request.part; force_n=request.force_n, axis=request.axis, section_point=request.section_point)
        if request.axis === nothing
            push!(log, NuriCore.SettingDecision("$(name).axis", round.(section.axis; sigdigits=6), :auto, "볼트가 닿은 면의 법선이 고르게 놓인 가운데 축"))
        end
        if request.section_point === nothing
            push!(log, NuriCore.SettingDecision("$(name).section", section.position_m, :auto,
                "축 방향 좌표 (m). 볼트를 축 방향으로 잡는 자리 사이의 가장 긴 구간의 가운데에서 잘라 당김"))
        end
        push!(sections, section)
    end
    if !isempty(sections) && all(pair -> pair.kind == :bonded, pairs)
        push!(log, NuriCore.SettingDecision("bolt.joint", "bonded", :auto,
            "경고: 모든 부품이 붙어 있어서 조인 힘이 이음을 버티게 하지 않음. 볼트가 누르는 부품 사이의 [[contact]]를 " *
            "type = \"friction\"이나 \"frictionless\"로 적어야 함"))
    end
    return sections
end

part_sizes_text(parts::Vector{SolidPart}) = join(["$(part.name) $(element_size_text(part.problem.mesh))" for part in parts], ", ")

total_dofs(solution::ContactSolution) = sum(part -> dof_count(part.problem), solution.parts)

largest_part_displacement(solution::ContactSolution) = maximum(part -> max_displacement(part)[1], solution.solutions)

total_dofs(history::ContactHistory) = total_dofs(first(history.steps))

# 하중 단계마다 최대 변위의 차이 가운데 가장 큰 것 / 모든 단계의 최대 변위.
function displacement_change(coarse::ContactHistory, fine::ContactHistory)
    coarse_m, fine_m = largest_part_displacement.(coarse.steps), largest_part_displacement.(fine.steps)
    return maximum(fine_m) > 0 ? maximum(abs, coarse_m .- fine_m) / maximum(fine_m) : 0.0
end

function part_cases!(log::NuriCore.DecisionLog, params::AbstractDict)
    parts = assembly_parts(params; log=log, step_tolerance_ratio=REFINED_STEP_TOLERANCE_RATIO)
    names, shapes, tables = parts.names, parts.shapes, parts.tables
    fixed = entries_by_part(get(params, "fixed", Any[]), "fixed", names, parts.solids)
    load = entries_by_part(get(params, "load", Any[]), "load", names, parts.solids)
    return [part_case!(log, params, names[k], shapes[k], tables[k], fixed[k], load[k]) for k in eachindex(shapes)]
end

function required_entry(table::AbstractDict, key::AbstractString, place::AbstractString)
    if !haskey(table, key)
        throw(ArgumentError("$(place) needs `$(key)`"))
    end
    return table[key]
end

# 다른 재질을 적은 부품은 모든 부품의 재질의 항복 곡선을 물려받지 않는다. 재질이 다르면 항복하는 응력도 다르기 때문이다.
function has_other_curve(params, table)
    own = get(table, "material", Dict{String, Any}())
    is_other = any(key -> haskey(own, key), ("name", "youngs_modulus"))
    return is_other && !haskey(own, "plastic_stress") && haskey(get(params, "material", Dict{String, Any}()), "plastic_stress")
end

function part_case!(log, params, name, shape, table, fixed, load)
    merged(key) = merge(Dict{String, Any}(get(params, key, Dict{String, Any}())), get(table, key, Dict{String, Any}()))
    material = merged("material")
    if isempty(material)
        throw(ArgumentError("part $(repr(name)) needs a [material] or [part.material] table"))
    end
    mesh_table = merged("mesh")
    element_size_m = Float64(NuriCore.decide_setting!(() -> automatic_element_size(shape), log, mesh_table, "element_size";
                                                      name="part.$(name).element_size"))
    # solid_problem_from_params는 [geometry]가 있는지만 본다. 형상은 `case_shape`로 준다.
    if has_other_curve(params, table)
        delete!(material, "plastic_stress")
        delete!(material, "plastic_strain")
    end
    part_params = Dict{String, Any}("geometry" => Dict{String, Any}(), "material" => material, "mesh" => mesh_table,
                                    "fixed" => fixed, "load" => load, "body" => get(params, "body", Dict{String, Any}()),
                                    "temperature" => get(params, "temperature", Dict{String, Any}()),
                                    "analysis" => get(params, "analysis", Dict{String, Any}()))
    return PartCase(name, shape, part_params, element_size_m, NuriCore.is_auto_value(get(mesh_table, "element_size", "auto")))
end

# `previous`는 같은 격자로 만든 문제다 (적분점을 다시 쓴다).
function solid_part!(log, part::PartCase, mesh::SolidMesh; uses_load=_ -> true, uses_displacement=true, previous=nothing, allows_plasticity=false)
    part_log = NuriCore.DecisionLog()
    problem = solid_problem_from_params(part.params; log=part_log, case_shape=part.shape, mesh=mesh, allow_free=true, uses_load=uses_load,
                                        uses_displacement=uses_displacement, previous=previous, allows_plasticity=allows_plasticity)
    for decision in part_log.decisions
        # 요소 크기는 부품의 이름으로 따로 적는다.
        if decision.name != "mesh.element_size"
            push!(log, NuriCore.SettingDecision("part.$(part.name).$(decision.name)", decision.value, decision.mode, decision.reason;
                                                estimate=decision.estimate))
        end
    end
    return SolidPart(part.name, problem)
end

function contact_requests!(log, params, analysis, parts::Vector{PartCase}, sizes_m)
    names = [part.name for part in parts]
    requests = ContactRequest[]
    listed = Set{NTuple{2, Int}}()
    facet_error_m(a, b) = surface_tolerance_m(parts[a].shape) + surface_tolerance_m(parts[b].shape)
    bonded_distance_m(a, b) = BONDED_SEARCH_RATIO * min(sizes_m[a], sizes_m[b]) + facet_error_m(a, b)
    rounding_gap_m(a, b) = ROUNDING_GAP_RATIO * min(sizes_m[a], sizes_m[b])
    for (index, entry) in enumerate(get(params, "contact", Any[]))
        pair_names = required_entry(entry, "parts", "contact $(index)")
        is_name_pair = pair_names isa AbstractVector && length(pair_names) == 2 && pair_names[1] != pair_names[2]
        if !is_name_pair
            throw(ArgumentError("contact $(index): parts must be two different part names, got $(repr(pair_names))"))
        end
        a, b = minmax(part_number(pair_names[1], names), part_number(pair_names[2], names))
        if (a, b) in listed
            throw(ArgumentError("contact $(index): parts $(pair_names) are already listed"))
        end
        push!(listed, (a, b))
        contact_type = required_entry(entry, "type", "contact $(index)")
        if contact_type == "none"
            continue
        elseif contact_type ∉ string.(CONTACT_KINDS)
            throw(ArgumentError("contact $(index): type must be \"frictionless\", \"friction\", \"bonded\" or \"none\", got $(repr(contact_type))"))
        end
        is_bonded = contact_type == "bonded"
        if (contact_type == "friction") != haskey(entry, "friction_coefficient")
            throw(ArgumentError("contact $(index): type \"friction\" needs `friction_coefficient`, and other types do not use it"))
        end
        friction_coefficient = Float64(get(entry, "friction_coefficient", 0.0))
        distance_m = NuriCore.decide_setting!(log, entry, "search_distance"; name="contact.$(index).search_distance") do
            is_bonded ? (bonded_distance_m(a, b), "작은 쪽 요소 크기의 $(BONDED_SEARCH_RATIO)배 + 표면 오차. 이보다 먼 면은 붙이지 않음. 겹친 면은 작은 쪽 요소 크기까지 붙임") :
            (min(sizes_m[a], sizes_m[b]), "작은 쪽 요소 크기. 이보다 먼 면은 닿지 않는 것으로 봄")
        end
        takes_overlap = is_bonded && NuriCore.is_auto_value(get(entry, "search_distance", "auto"))
        overlap_m = takes_overlap ? min(sizes_m[a], sizes_m[b]) : distance_m
        tolerance_m = NuriCore.decide_setting!(log, entry, "gap_tolerance"; name="contact.$(index).gap_tolerance") do
            rounding_gap_m(a, b), "작은 쪽 요소 크기의 $(ROUNDING_GAP_RATIO)배. CAD 좌표의 반올림이 만든 틈과 겹침을 0으로 봄"
        end
        factor = haskey(entry, "penalty_factor") ? Float64(entry["penalty_factor"]) : nothing
        push!(requests, ContactRequest(a, b, Symbol(contact_type), distance_m, overlap_m, tolerance_m, friction_coefficient, factor, false))
    end
    finds_contacts = NuriCore.decide_setting!(log, analysis, "find_contacts"; name="analysis.find_contacts") do
        true, "[[contact]]에 없는 부품 쌍도 맞닿아 있으면 붙임"
    end
    if finds_contacts ∉ (true, false)
        throw(ArgumentError("find_contacts must be true, false or \"auto\", got $(repr(finds_contacts))"))
    end
    if finds_contacts
        for a in eachindex(parts), b in (a + 1):length(parts)
            if (a, b) ∉ listed
                push!(requests, ContactRequest(a, b, :bonded, bonded_distance_m(a, b), min(sizes_m[a], sizes_m[b]), rounding_gap_m(a, b), 0.0, nothing, true))
            end
        end
    end
    return requests
end

const FOUND_PAIR_TEXT = "두 부품이 맞닿아 있고 [[contact]]에 없어서 붙임. 떨어지거나 미끄러질 수 있으면 " *
                        "[[contact]]에 type = \"frictionless\"나 \"friction\"으로 적어야 함"

# 미끄러진 길이가 요소보다 길면 처음에 마주 보던 점이 더는 마주 보지 않는다.
function has_long_slip(summary::ContactSummary, solution::ContactSolution)
    size_m(part) = smallest_element_size(solution.parts[part].problem.mesh)
    return slid_length(summary, solution) > min(size_m(summary.pair.part_a), size_m(summary.pair.part_b))
end

# 서로 미는 점이 표면을 따라 어긋난 길이 가운데 가장 큰 것 (m).
function slid_length(summary::ContactSummary, solution::ContactSolution)
    pair = summary.pair
    if pair.kind == :bonded
        return 0.0
    elseif pair.kind == :friction
        return summary.max_slip_m
    end
    values_at(part, position) = element_displacement_matrix(solution.solutions[part].u, solution.parts[part].problem.element_dofs[position])
    longest_m = 0.0
    for (patch, pressures) in zip(pair.patches, summary.pressures_pa)
        values_a, values_b = values_at(pair.part_a, patch.position_a), values_at(pair.part_b, patch.position_b)
        for point in findall(>(0), pressures)
            apart = sub3(weighted_sum(view(patch.values_a, :, point), values_a), weighted_sum(view(patch.values_b, :, point), values_b))
            normal = patch.normals[point]
            longest_m = max(longest_m, norm3(sub3(apart, scale3(normal, dot3(apart, normal)))))
        end
    end
    return longest_m
end

contact_text(pair::ContactPair, parts) = "$(parts[pair.part_a].name) - $(parts[pair.part_b].name)"

function record_contact_decisions!(log, solution::ContactSolution, requests, is_large::Bool=false)
    parts = solution.parts
    found = Set(minmax(request.a, request.b) for request in requests if request.is_found)
    for summary in solution.contacts
        pair = summary.pair
        name = "contact.$(contact_text(pair, parts))"
        is_found = minmax(pair.part_a, pair.part_b) in found
        if is_found
            text = FOUND_PAIR_TEXT
            tension_share = tension_area(summary) / contact_area(pair)
            if tension_share > BONDED_TENSION_SHARE
                text = "주의: 붙인 넓이의 $(solid_percent_text(tension_share))가 당겨짐 (실제로는 떨어질 수 있음). " * text
            end
            push!(log, NuriCore.SettingDecision(name, "bonded", :auto, text))
        elseif pair.kind != :bonded && summary.area_m2 == 0
            push!(log, NuriCore.SettingDecision(name, "open", :auto, "경고: 두 부품이 서로 밀지 않음. 하중 방향과 틈을 확인해야 함"))
        elseif !is_large && has_long_slip(summary, solution)
            push!(log, NuriCore.SettingDecision(name, "long_slip", :auto,
                "경고: 미끄러진 길이가 요소보다 김. 접촉 해석은 처음 자리에서 마주 보던 점끼리만 밀므로 결과가 틀릴 수 있음"; estimate=slid_length(summary, solution)))
        end
    end
    return log
end

# 하중 단계 가운데 하나라도 부품이 빠져나가거나 많이 돌면 알린다 (부품마다 한 번).
function record_motion_warnings!(log, steps::Vector{ContactSolution}, is_large::Bool=false)
    warned = Set{String}()
    for solution in steps, (part, part_solution, ratio) in zip(solution.parts, solution.solutions, solution.spring_force_ratio)
        if part.name in warned
            continue
        elseif ratio > LOOSE_PART_RATIO
            push!(log, NuriCore.SettingDecision("result.loose_part", part.name, :auto,
                "경고: 고정, 접촉, 마찰이 막지 못하는 방향으로 부품이 움직임. 이 결과의 변위는 쓸 수 없음. " *
                "마찰만으로 버티는 부품이면 하중이 마찰의 한도를 넘은 것임. 아니면 [[fixed]]나 [[contact]]를 더해야 함"; estimate=ratio))
            push!(warned, part.name)
            continue
        end
        if is_large
            continue
        end
        rotation_rad, _ = linear_kinematics_extremes(part_solution)
        if rotation_rad > SMALL_ROTATION_LIMIT_RAD
            push!(warned, part.name)
            push!(log, NuriCore.SettingDecision("result.large_rotation", part.name, :auto,
                "경고: 최대 회전 $(round(rad2deg(rotation_rad); sigdigits=2))°. 작은 변형으로 풀었으므로 결과가 틀릴 수 있음"; estimate=rotation_rad))
        end
    end
    return log
end

# 영구 변형이 격자에 따라 달라지거나, 작은 변형의 식으로 풀기에 너무 크면 알린다.
function record_plastic_warnings!(log, parts::Vector{SolidPart}, stresses::Vector{PartStress})
    for (part, stress) in zip(parts, stresses)
        if part.problem.yield_curve === nothing
            continue
        end
        change = plastic_strain_change(part, stress)
        if change > PLASTIC_CHANGE_LIMIT
            push!(log, NuriCore.SettingDecision("part.$(part.name).plastic_change", change, :auto,
                "경고: 요소를 $(SIZE_CHECK_RATIO)배 크게 하면 최대 소성 변형률이 $(solid_percent_text(change)) 바뀜 ($(solid_percent_text(PLASTIC_CHANGE_LIMIT))보다 큼). " *
                "영구 변형의 값이 격자에 따라 달라질 수 있음"; estimate=change))
        end
        if stress.plastic_strain > SMALL_PLASTIC_STRAIN_LIMIT
            push!(log, NuriCore.SettingDecision("part.$(part.name).large_strain", stress.plastic_strain, :auto,
                "경고: 소성 변형률이 $(solid_percent_text(SMALL_PLASTIC_STRAIN_LIMIT))보다 큼. 접촉의 소성은 작은 변형으로 풀므로 결과가 틀릴 수 있음"; estimate=stress.plastic_strain))
        end
    end
    return log
end

function record_bolt_decisions!(log, history::ContactHistory)
    parts = first(history.steps).parts
    for (bolt, section) in enumerate(history.bolts)
        loaded_n = [forces[bolt] for forces in history.bolt_forces_n[2:end]]
        lowest_n, highest_n = extrema(loaded_n)
        push!(log, NuriCore.SettingDecision("bolt.$(parts[section.part].name).loaded_force", loaded_n[end], :auto,
            "N. 조인 힘 $(round(section.force_n; sigdigits=5)) N이 하중 때문에 $(round(lowest_n; sigdigits=5))~$(round(highest_n; sigdigits=5)) N이 됨"))
    end
    return log
end

# 붙인 면에서 당겨지는 넓이 (m²).
tension_area(summary::ContactSummary) =
    sum(sum(patch.weights_m2[pressures .< 0]; init=0.0) for (patch, pressures) in zip(summary.pair.patches, summary.pressures_pa))

"""
    solid3d_contact_summary(result) -> String

부품마다 최대 변위와 최대 응력, 접촉마다 힘·넓이·압력, 판단 기록을 사람이 읽는 문자열로 만든다.
"""
function solid3d_contact_summary(result::ContactCaseResult)
    solution = result.solution
    number(value) = string(round(value; sigdigits=5))
    lines = String["Parts: $(length(solution.parts)), dofs: $(total_dofs(solution)), contact iterations: $(solution.iterations)"]
    for (part, part_solution, stress) in zip(solution.parts, solution.solutions, result.stresses)
        displacement_m, displacement_point = max_displacement(part_solution)
        push!(lines, "  $(part.name): max displacement $(number(displacement_m)) m at $(point_text_m(displacement_point)) m, " *
                     "max von Mises stress $(number(stress.stress_pa)) Pa at $(point_text_m(stress.point)) m")
        if stress.plastic_strain > 0
            push!(lines, "    max plastic strain $(number(stress.plastic_strain)) at $(point_text_m(stress.plastic_point)) m")
        end
    end
    history = result.history
    for (bolt, section) in enumerate(history.bolts)
        forces_text = join(["$(number(factor)): $(number(forces[bolt]))" for (factor, forces) in zip(history.load_factors, history.bolt_forces_n)], ", ")
        push!(lines, "Bolt $(solution.parts[section.part].name): axis ($(join(number.(section.axis), ", "))), shortening $(number(history.shortenings_m[bolt])) m, " *
                     "axial force by load factor (0부터 시작: 조인 직후) {$(forces_text)} N")
    end
    push!(lines, "Contacts (힘: 앞 부품이 뒤 부품을 미는 힘. 접촉 끝 모서리의 최대 압력은 요소를 줄이면 커질 수 있음):")
    for summary in solution.contacts
        text = "  $(contact_text(summary.pair, solution.parts)) ($(summary.pair.kind)): force ($(join(number.(summary.force_n), ", "))) N, " *
               "pressed area $(number(summary.area_m2)) of $(number(contact_area(summary.pair))) m², max pressure $(number(summary.max_pressure_pa)) Pa"
        if summary.pair.kind == :bonded
            text *= ", max tension $(number(summary.max_tension_pa)) Pa"
        else
            text *= ", max penetration $(number(summary.max_penetration_m)) m"
        end
        if summary.pair.kind == :friction
            text *= ", friction coefficient $(summary.pair.friction_coefficient), slipping area $(number(summary.slipping_area_m2)) m², max slip $(number(summary.max_slip_m)) m"
        end
        push!(lines, text)
    end
    append!(lines, section_forces_text.(result.sections))
    push!(lines, "Decisions:", NuriCore.decision_report(result.decisions))
    return join(lines, "\n")
end
