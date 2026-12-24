# 자동 설정의 목록: 어떤 키를 툴이 정하는지, 지금 값과 이유가 무엇인지. 솔버마다 따로 적지 않고 키 표에서 찾는다.

"""
    AutomaticKey(spec, path, group)

자동으로 둘 수 있는 케이스 키 하나와 그 자리. `group`은 그 키가 든 표의 설명이다.
"""
struct AutomaticKey
    spec::KeySpec
    path::CasePath
    group::String
end

can_be_automatic(spec::KeySpec) = spec.auto || (spec.default == "auto" && "auto" in spec.choices)

# 표를 적는 것 자체가 기능을 켜는 표. 없으면 그 안의 설정을 보이지 않는다.
const SWITCHING_TABLES = ("defeaturing", "goal")

function automatic_keys!(found, spec::KeySpec, table::AbstractDict, path::CasePath)
    allowed = usable_keys(spec, table)
    for inner in spec.keys
        inner_path = CasePath([path; inner.name])
        value = get(table, inner.name, nothing)
        if inner.name ∉ allowed
            continue
        elseif inner.kind == :table && (value isa AbstractDict || (value === nothing && inner.name ∉ SWITCHING_TABLES))
            automatic_keys!(found, inner, value === nothing ? Dict{String, Any}() : value, inner_path)
        elseif inner.kind == :tables && value isa AbstractVector
            for (position, item) in enumerate(value)
                if item isa AbstractDict
                    automatic_keys!(found, inner, item, CasePath([inner_path; position]))
                end
            end
        elseif can_be_automatic(inner)
            push!(found, AutomaticKey(inner, inner_path, spec.text))
        end
    end
    return found
end

# 고른 갈래 (예: type)에서 쓸 수 없는 키를 뺀다. STEP이 없으면 STEP의 오차도 뺀다.
function usable_keys(spec::KeySpec, table::AbstractDict)
    names = [inner.name for inner in spec.keys]
    if !isempty(spec.variants)
        selector = only(filter(inner -> inner.name == spec.selector, spec.keys))
        chosen = get(table, spec.selector, selector.default)
        for (value, choice) in spec.variants
            if value != chosen
                position = findfirst(entry -> entry.first == chosen, spec.variants)
                kept = position === nothing ? String[] : variant_keys(spec.variants[position].second)
                setdiff!(names, setdiff(variant_keys(choice), kept))
            end
        end
    end
    return haskey(table, "step") ? names : setdiff(names, ["step_tolerance"])
end

# 툴이 풀기 전에 아는 값과 이유. 자리의 글 (예: "mesh.element_size") → SettingDecision. 규칙이 없는 솔버는 빈 표를 준다.
known_before_run(::Val, project::Project, params) = Dict{String, NuriCore.SettingDecision}()

function known_before_run(::Val{:solid3d_static}, project::Project, params)
    log = NuriCore.DecisionLog()
    automatic_params = Dict{String, Any}("geometry" => merge(params["geometry"], Dict{String, Any}("step_tolerance" => "auto")))
    mesh_table = get(params, "mesh", Dict{String, Any}())
    refines = NuriSolid3D.wants_stress_refinement!(NuriCore.DecisionLog(), mesh_table)
    ratio = refines ? (step_tolerance_ratio=NuriSolid3D.REFINED_STEP_TOLERANCE_RATIO,) : NamedTuple()
    shape = NuriGeometry.shape_from_table(automatic_params["geometry"]; log=log, base_directory=project.root, ratio...)
    NuriCore.decide_setting!(() -> NuriSolid3D.automatic_element_size(shape), log, Dict{String, Any}(), "element_size"; name="mesh.element_size")
    NuriCore.decide_setting!(() -> NuriSolid3D.automatic_singular_distance(shape), log, Dict{String, Any}(), "singular_distance"; name="mesh.singular_distance")
    NuriSolid3D.wants_stress_refinement!(log, Dict{String, Any}(name => value for (name, value) in mesh_table if name != "stress_refinement"))
    return Dict{String, NuriCore.SettingDecision}(decision.name => decision for decision in log.decisions)
end

function known_before_run(solver::Union{Val{:solid3d_modal}, Val{:solid3d_harmonic}, Val{:solid3d_random}}, project::Project, params)
    log = NuriCore.DecisionLog()
    is_random = solver isa Val{:solid3d_random}
    if NuriSolid3D.is_assembly_case(with_full_paths(project, params))
        # 부품이 여럿이면 나머지는 부품마다 풀면서 정한다.
        choose_load_stress! = is_random ? (log, params, analysis) -> NuriSolid3D.wants_joint_stress!(log, params, analysis, NuriSolid3D.has_random_steady_load(params)) :
                              solver isa Val{:solid3d_harmonic} ? (log, params, analysis) -> NuriSolid3D.wants_steady_stress!(log, params, analysis, true) :
                              NuriSolid3D.wants_assembly_load_stress!
        choose_load_stress!(log, params, Dict{String, Any}())
        if is_random || solver isa Val{:solid3d_harmonic}
            mesh_table = Dict{String, Any}(name => value for (name, value) in get(params, "mesh", Dict{String, Any}()) if name != "stress_refinement")
            NuriSolid3D.wants_part_refinement!(log, merge(params, Dict("mesh" => mesh_table)))
        else
            push!(log, NuriCore.SettingDecision("mesh.stress_refinement", false, :auto, "고유 진동에서는 쓰지 않음"),
                  NuriCore.SettingDecision("analysis.geometric_nonlinearity", "off", :auto, "조립품이 하중을 받은 상태는 작은 변형으로 구함"))
        end
        return Dict{String, NuriCore.SettingDecision}(decision.name => decision for decision in log.decisions)
    end
    geometry = merge(params["geometry"], Dict{String, Any}("step_tolerance" => "auto"))
    is_shaking = is_random || solver isa Val{:solid3d_harmonic}
    mesh_table = get(params, "mesh", Dict{String, Any}())
    refines = is_shaking && NuriSolid3D.wants_stress_refinement!(NuriCore.DecisionLog(), mesh_table)
    ratio = refines ? (step_tolerance_ratio=NuriSolid3D.REFINED_STEP_TOLERANCE_RATIO,) : NamedTuple()
    shape = NuriGeometry.shape_from_table(geometry; log=log, base_directory=project.root, ratio...)
    max_dofs = get(mesh_table, "max_dofs", 300_000)
    NuriCore.decide_setting!(log, Dict{String, Any}(), "element_size"; name="mesh.element_size") do
        size_m, reason = NuriSolid3D.automatic_element_size(shape)
        return only(NuriSolid3D.sizes_within_dofs([shape], [size_m], [true], max_dofs)), reason
    end
    uses_load_stress = is_random ? NuriSolid3D.random_load_stress!(log, Dict{String, Any}(), NuriSolid3D.has_random_steady_load(params)) :
                       is_shaking ? NuriSolid3D.wants_steady_stress!(log, params, Dict{String, Any}(), false) : NuriSolid3D.wants_load_stress!(log, params, Dict{String, Any}())
    if is_shaking
        NuriCore.decide_setting!(NuriSolid3D.automatic_damping_ratio, log, Dict{String, Any}(), "damping_ratio"; name="analysis.damping_ratio")
    end
    not_used(name, value, reason) = push!(log, NuriCore.SettingDecision(name, value, :auto, reason))
    if is_shaking
        NuriSolid3D.wants_stress_refinement!(log, Dict{String, Any}(name => value for (name, value) in mesh_table if name != "stress_refinement"))
        NuriCore.decide_setting!(() -> NuriSolid3D.automatic_singular_distance(shape), log, Dict{String, Any}(), "singular_distance"; name="mesh.singular_distance")
    else
        not_used("mesh.stress_refinement", false, "고유 진동에서는 쓰지 않음")
    end
    not_used("analysis.find_contacts", false, "부품이 하나라서 맞닿은 부품이 없음")
    if !uses_load_stress
        not_used("analysis.geometric_nonlinearity", "off", is_shaking ? "일정한 하중이 없어서 쓰지 않음" : "하중을 넣지 않아서 쓰지 않음")
    end
    return Dict{String, NuriCore.SettingDecision}(decision.name => decision for decision in log.decisions)
end

function known_before_run(::Val{:solid3d_contact}, project::Project, params)
    log = NuriSolid3D.contact_settings(with_full_paths(project, params))
    return Dict{String, NuriCore.SettingDecision}(decision.name => decision for decision in log.decisions)
end

function known_before_run(::Val{:heat3d_steady}, project::Project, params)
    full_params = with_full_paths(project, params)
    if NuriHeat3D.is_heat_assembly(full_params)
        return Dict{String, NuriCore.SettingDecision}(decision.name => decision for decision in NuriHeat3D.heat_assembly_settings(full_params).decisions)
    end
    log = NuriCore.DecisionLog()
    geometry = merge(params["geometry"], Dict{String, Any}("step_tolerance" => "auto"))
    shape = NuriGeometry.shape_from_table(geometry; log=log, base_directory=project.root)
    mesh_table = get(params, "mesh", Dict{String, Any}())
    known = Dict{String, NuriCore.SettingDecision}(decision.name => decision for decision in log.decisions)
    function decide(table)
        decisions = NuriCore.DecisionLog()
        NuriHeat3D.decide_heat3d_mesh!(decisions, shape, table)
        return Dict(decision.name => decision for decision in decisions.decisions)
    end
    merge!(known, decide(mesh_table))
    # 사용자가 정한 키는 그 키만 자동으로 되돌렸을 때의 값을 보인다.
    for (name, value) in mesh_table
        if haskey(known, "mesh.$(name)") && !NuriCore.is_auto_value(value)
            without = Dict{String, Any}(key => other for (key, other) in mesh_table if key != name)
            known["mesh.$(name)"] = decide(without)["mesh.$(name)"]
        end
    end
    return known
end

known_before_run(::Val{:heat3d_transient}, project::Project, params) = known_before_run(Val(:heat3d_steady), project, params)

function known_before_run(::Val{:flow3d}, project::Project, params)
    if !NuriFlow3D.is_internal_flow_case(params)
        return Dict{String, NuriCore.SettingDecision}()
    end
    log = NuriCore.DecisionLog()
    geometry = merge(params["geometry"], Dict{String, Any}("step_tolerance" => "auto"))
    NuriGeometry.shape_from_table(geometry; log=log, base_directory=project.root)
    known = Dict{String, NuriCore.SettingDecision}(decision.name => decision for decision in log.decisions)
    # 유체와 흐르게 하는 것 (들어오는 곳)을 아직 정하지 않았으면 칸을 고를 수 없다.
    if !haskey(params, "fluid") || !(haskey(params, "port") || haskey(params, "wall"))
        return known
    end
    function decide(table)
        decisions = NuriCore.DecisionLog()
        NuriFlow3D.plan_internal_flow(table; base_directory=project.root, log=decisions)
        return Dict(decision.name => decision for decision in decisions.decisions if decision.mode == :auto)
    end
    # 사용자가 정한 키는 격자와 시간을 모두 자동으로 되돌렸을 때의 값을 보인다.
    is_set(name) = any(value -> !NuriCore.is_auto_value(value), values(get(params, name, Dict{String, Any}())))
    if is_set("grid") || is_set("time")
        merge!(known, decide(Dict{String, Any}(name => value for (name, value) in params if name ∉ ("grid", "time"))))
    end
    merge!(known, decide(params))
    known["time.steady_tolerance"] = NuriCore.SettingDecision("time.steady_tolerance", NuriFlow3D.AUTO_INTERNAL_STEADY_TOLERANCE, :auto, "속도 변화율을 U²/L로 나눈 값의 한계")
    return known
end

# 지금 내용을 푼 가장 최근 풀이. 없으면 nothing.
function finished_run(project::Project, case_path, params)
    folder = runs_folder(project)
    names = isdir(folder) ? sort!(readdir(folder); rev=true) : String[]
    for name in names
        status = isfile(joinpath(folder, name, "status.json")) ? read_record_file(joinpath(folder, name, "status.json")) : nothing
        if status !== nothing && status["state"] == "done" && status["case"] == case_path && is_current(project, status, params)
            return joinpath(folder, name)
        end
    end
    return nothing
end

function case_settings(project::Project, input)
    full = case_file(project, input["path"])
    text = read_case_text(full)
    params = TOML.tryparse(text)
    if !isa(params, AbstractDict)
        throw(OperationError("invalid_toml", "케이스 파일의 문법이 틀렸습니다"; where=input["path"], hint="case_check로 틀린 줄을 보십시오."))
    end
    solver = check_case_table!(CaseIssue[], params)
    schema = solver === nothing ? nothing : case_schema(solver, params)
    object = record("path" => shown_path(project, full), "revision" => revision_of(text), "solver" => solver)
    if schema === nothing
        return push!(object, "settings" => JsonRecord[], "note" => "이 솔버의 자동 설정은 아직 목록으로 보일 수 없습니다.")
    end
    note = ""
    known = try
        known_before_run(Val(Symbol(solver)), project, params)
    catch exception
        # 고치는 중인 케이스에서는 형상이 없거나 값이 틀릴 수 있다. 목록은 보이고 값만 비운다.
        note = "형상이나 값에 문제가 있어 자동 값을 미리 구하지 못했습니다: $(first(split(sprint(showerror, exception), '\n')))"
        Dict{String, NuriCore.SettingDecision}()
    end
    run = finished_run(project, shown_path(project, full), params)
    decisions = run === nothing ? Any[] : read_record_file(joinpath(run, "result.json"))["decisions"]
    push!(object, "settings" => [setting_record(entry, params, known, decisions) for entry in automatic_keys!(AutomaticKey[], schema.root, params, CasePath())],
          "run_id" => run === nothing ? nothing : basename(run))
    return isempty(note) ? object : push!(object, "note" => note)
end

written_value(params, path::CasePath) = foldl(path; init=params) do holder, part
    holder isa AbstractDict ? get(holder, part, nothing) : holder isa AbstractVector ? holder[part] : nothing
end

# 판단 기록의 이름은 목록의 번호를 점으로 적는다 (contact.1.search_distance). 유동의 포트는 번호 대신 포트의 이름을 적는다 (port.inlet.profile).
function decision_name(params, path::CasePath)
    parts = string.(path)
    if parts[1] == "port"
        parts[2] = get(params["port"][path[2]], "name", "port$(path[2])")
    end
    return join(parts, ".")
end

function setting_record(entry::AutomaticKey, params, known, decisions)
    written = written_value(params, entry.path)
    is_automatic = written === nothing || NuriCore.is_auto_value(written)
    name = decision_name(params, entry.path)
    used = [decision for decision in decisions if decision["name"] == name]
    settled = findlast(decision -> decision["mode"] != "suggest", used)
    advice = findlast(decision -> decision["mode"] == "suggest", used)
    planned = get(known, name, nothing)
    spec = entry.spec
    object = record("path" => path_text(entry.path), "description" => spec.text, "group" => entry.group, "type" => KIND_TEXTS[spec.kind], "unit" => spec.unit)
    if !isempty(spec.choices)
        push!(object, "choices" => filter(!=("auto"), spec.choices))
    end
    push!(object, "automatic" => is_automatic)
    if !is_automatic
        push!(object, "value" => written, "reason" => "사용자가 정한 값")
    elseif settled !== nothing
        push!(object, "value" => used[settled]["value"], "reason" => used[settled]["reason"])
    elseif planned !== nothing
        push!(object, "value" => planned.value, "reason" => planned.reason)
    else
        push!(object, "value" => nothing, "reason" => "풀면서 정한다. 풀이가 끝나면 값과 이유가 여기에 나온다")
    end
    if !is_automatic && planned !== nothing
        push!(object, "automatic_value" => planned.value, "automatic_reason" => planned.reason)
    end
    if advice !== nothing
        push!(object, "advice" => used[advice]["reason"])
    end
    return object
end
