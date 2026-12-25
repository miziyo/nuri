# 케이스 파일로 고유 진동 해석을 실행한다 (솔버 이름 "solid3d_modal").
# 요소 크기를 바꿔 다시 풀어 진동수의 오차를 어림하고, 오차가 크면 요소를 줄인다.

"""
    ModalCaseResult

- `modal`: 마지막 격자의 고유 진동 결과 (`ModalResult`).
- `frequency_change`: 요소를 1.5배 크게 했을 때 진동수가 바뀐 비율 가운데 가장 큰 값 (오차 어림).
- `decisions`: 설정 판단 기록.
"""
struct ModalCaseResult
    modal::ModalResult
    frequency_change::Float64
    decisions::NuriCore.DecisionLog
end

const LOAD_STRESS_VALUES = ("auto", "on", "off")

"""
    run_solid3d_modal_case(case) -> ModalCaseResult

형상, 재료 (`density` 필수), 격자, `[[fixed]]`, `[[load]]`, `[body]`는 정적 해석과 같다 (`solid_problem_from_params`).
`[[fixed]]`가 없으면 떠 있는 물체로 보고 강체 모드를 따로 센다.
`[[part]]`, `[[contact]]`, `[[bolt]]` 가운데 하나라도 있거나 STEP에 입체가 여럿이면 조립품으로 보고 부품을 이어서 푼다 (`run_solid3d_contact_case`의 부품, 접촉, 볼트 설정).
떨어질 수 있는 접촉이 있으면 하중을 받은 정적 해에서 밀고 있는 자리만 잇는다 (`SolidAssembly`).

`[body]`에 `rotation_speed`가 있으면 원심 연화와 코리올리 힘까지 넣어 푼다 (`rotating_matrices`. 부품 하나만). 고정한 면도 물체와 함께 돈다고 본다.

`[analysis]`:
- `mode_count`: 구할 진동수의 수 (기본 6).
- `load_factors`: 조립품에서 하중에 차례로 곱할 값 (기본 `[1.0]`). 마지막 값의 상태에서 밀고 있는 자리를 잇는다.
- `load_stress`: 하중이 만든 응력을 넣을지 (`"auto"`, `"on"`, `"off"`, 기본 `"auto"`: 하중이나 정해진 변위가 있으면 넣는다. 조립품은 `wants_joint_stress!`).
- `geometric_nonlinearity`, `nonlinearity_tolerance`: 하중을 받은 상태를 구하는 정적 해석의 설정 (`solve_static`).
- `frequency_tolerance`: 진동수 변화의 한도 (기본 0.01).
`[mesh]`의 `max_dofs`: 요소 크기가 자동일 때의 자유도 한도 (기본 300000). `[output]`의 `vtk`: 모드 모양 파일.

요소 크기 h와 $(SIZE_CHECK_RATIO)h에서 진동수를 구해 비교한다. 요소 크기가 자동이면 변화가 한도보다 작아질 때까지 h를 줄인다.
"""
function run_solid3d_modal_case(case::NuriCore.Case)
    log = NuriCore.DecisionLog()
    params = with_heat_case(case.params, log)
    mesh_table = get(params, "mesh", Dict{String, Any}())
    if haskey(params, "defeaturing") || get(mesh_table, "stress_refinement", "auto") ∉ (false, "auto")
        throw(ArgumentError("solid3d_modal does not support [defeaturing] or stress_refinement"))
    end
    analysis = get(params, "analysis", Dict{String, Any}())
    rotation = rotation_from_table(get(params, "body", Dict{String, Any}()))
    mode_count = get(analysis, "mode_count", 6)
    tolerance = Float64(get(analysis, "frequency_tolerance", 0.01))
    max_dofs = get(mesh_table, "max_dofs", 300_000)
    if is_assembly_case(params)
        reject_rotation(params, "an assembly")
        assembly = assembly_case!(log, params, max_dofs)
        uses_load_stress = wants_assembly_load_stress!(log, params, analysis)
        modal, step_log, change = solve_with_size_check(sizes_m -> assembly_modes(assembly, sizes_m, analysis, mode_count, uses_load_stress), frequency_change,
                                                        modal -> dof_count(modal.problem), assembly.sizes_m, assembly.adjustable, tolerance, max_dofs)
        append!(log.decisions, step_log.decisions)
        return modal_case_result(log, params, modal, change, tolerance, any(assembly.adjustable))
    end
    if !haskey(params, "geometry")
        throw(ArgumentError("solid3d_modal needs a [geometry] table"))
    end
    shape = shape_from_table(params["geometry"]; log=log)
    element_size_m = Float64(NuriCore.decide_setting!(() -> automatic_element_size(shape), log, mesh_table, "element_size";
                                                      name="mesh.element_size"))
    is_auto_size = NuriCore.is_auto_value(get(mesh_table, "element_size", "auto"))
    if is_auto_size
        element_size_m = only(sizes_within_dofs([shape], [element_size_m], [true], max_dofs))
    end
    uses_load_stress = wants_load_stress!(log, params, analysis)

    # 요소 크기마다 문제를 만들고 푼다. 판단 기록은 요소 크기마다 새로 받아 마지막 것만 남긴다.
    function modes_with(size_m)
        step_log = NuriCore.DecisionLog()
        mesh = solid_mesh(shape, size_m; origin=bounding_box(shape).lo)
        problem = solid_problem_from_params(params; log=step_log, case_shape=shape, mesh=mesh, allow_free=true)
        solver = MultifrontalLDLT()
        state = nothing
        if uses_load_stress
            state = solve_static(problem; geometric_nonlinearity=get(analysis, "geometric_nonlinearity", "auto"),
                                 tolerance=get(analysis, "nonlinearity_tolerance", 0.01), buckling_check="off", solver=solver, log=step_log).solution
        end
        return solve_modes(problem; mode_count=mode_count, loaded_state=state, rotation=rotation, solver=solver), step_log
    end

    modal, step_log, change = solve_with_size_check(sizes_m -> modes_with(only(sizes_m)), frequency_change, modal -> dof_count(modal.problem),
                                                    [element_size_m], [is_auto_size], tolerance, max_dofs)
    for decision in step_log.decisions
        # 요소 크기는 아래에서 최종 값으로 적고, 좌굴 확인을 끈 것은 사용자의 설정이 아니다.
        if decision.name ∉ ("mesh.element_size", "analysis.buckling_check")
            push!(log, decision)
        end
    end
    return modal_case_result(log, params, modal, change, tolerance, is_auto_size)
end

function modal_case_result(log, params, modal, change, tolerance, is_auto_size)
    record_modal_decisions!(log, modal, change, tolerance, is_auto_size, !isempty(get(params, "fixed", Any[])))
    output = get(params, "output", Dict{String, Any}())
    if haskey(output, "vtk")
        write_solid_vtk(output["vtk"], modal)
    end
    return ModalCaseResult(modal, change, log)
end

# 도는 물체의 진동에는 원심력이 만든 응력 말고도 원심 연화와 코리올리 힘이 들어간다. 부품 하나의 고유 진동에만 넣었으므로 나머지는 막는다.
function reject_rotation(params::AbstractDict, what::AbstractString)
    if get(get(params, "body", Dict{String, Any}()), "rotation_speed", 0.0) != 0
        throw(ArgumentError("rotation_speed is not supported for the vibration of $(what); only solid3d_modal with one part supports it"))
    end
end

# 부품, 접촉, 볼트를 적었거나, STEP에 입체가 여럿이면 조립품이다. 화면은 조립품의 해석을 만들 때 STEP만 적는다.
function is_assembly_case(params::AbstractDict)
    if any(key -> haskey(params, key), ("part", "contact", "bolt"))
        return true
    end
    geometry = get(params, "geometry", Dict{String, Any}())
    return haskey(geometry, "step") && length(assembly_solids(shape_from_table(geometry))) > 1
end

# 조립품의 고유 진동. 떨어질 수 있는 접촉이 있으면 먼저 정적 해를 구해 밀고 있는 자리를 찾는다.
# `uses_load_stress`이면 하중이 만든 응력을 강성에 넣는다.
function assembly_modes(assembly::AssemblyCase, sizes_m, analysis, mode_count, uses_load_stress::Bool)
    parts, pairs, log = build_assembly(assembly, even_meshes(assembly, sizes_m))
    contact_state = assembly_state!(log, assembly, parts, pairs, analysis)
    joined = SolidAssembly(parts, pairs; contact_state=contact_state)
    if uses_load_stress
        steady_state = contact_state === nothing ? steady_joint_state(assembly, parts, pairs, analysis) : contact_state
        if steady_state !== nothing
            joined = with_load_stress(joined, steady_state)
        end
    end
    modal = solve_modes(joined; mode_count=mode_count)
    if contact_state !== nothing && !uses_load_stress
        record_left_out_stress!(log, modal, contact_state)
    end
    return modal, log
end

# 넣지 않은 일정한 응력이 진동수를 많이 바꿀 만큼 크면 알린다.
function record_left_out_stress!(log, modal::ModalResult{SolidAssembly}, state)
    share = maximum(abs, load_stiffening(modal, state.solutions); init=0.0)
    warning = share > LARGEST_LOAD_STIFFENING ? "경고: 한도 ($(solid_percent_text(LARGEST_LOAD_STIFFENING)))보다 커서 진동수가 부정확할 수 있음. " : ""
    push!(log, NuriCore.SettingDecision("result.load_stiffening", round(share; sigdigits=2), :auto,
        "$(warning)일정한 하중이 만든 응력이 진동수를 많아야 $(solid_percent_text(share)) 바꿈. 강성에는 넣지 않음"; estimate=share))
    return log
end

# 접촉의 종류. 적지 않으면 붙임이다.
contact_kinds(params::AbstractDict) = [get(entry, "type", "bonded") for entry in get(params, "contact", Any[])]

"""
    wants_joint_stress!(log, params, analysis, is_loaded) -> Bool

조립품에서 일정한 하중이 만든 응력을 강성에 넣을지 정하고 기록한다. `is_loaded`는 일정한 하중이 있는지다.
자동: 일정한 하중, 조인 볼트, 눌러 이은 접촉 가운데 하나라도 있으면 넣는다. 마찰 없는 접촉이 있으면 넣지 못한다 (`with_load_stress`).
"""
function wants_joint_stress!(log::NuriCore.DecisionLog, params::AbstractDict, analysis::AbstractDict, is_loaded::Bool)
    kinds = contact_kinds(params)
    slides = "frictionless" in kinds
    has_stress = is_loaded || !isempty(get(params, "bolt", Any[])) || any(!in(("bonded", "none")), kinds)
    choice = NuriCore.decide_setting!(log, analysis, "load_stress"; name="analysis.load_stress") do
        if !has_stress
            return "off", "일정한 하중이 없음"
        elseif slides
            return "off", "마찰 없는 접촉이 있어서 일정한 하중이 만든 응력을 강성에 넣지 못함. 그 응력은 부품마다의 최대 응력에만 더함"
        end
        return "on", "일정한 하중과 볼트가 만든 응력이 진동수와 응답을 바꾸므로 (당기면 단단해지고 누르면 물러짐) 하중을 받은 상태에서 풂"
    end
    if choice == "on" && slides
        throw(ArgumentError("load_stress = \"on\" is not supported for assemblies with frictionless contacts; use friction or bonded contacts"))
    end
    return choice == "on"
end

# 고유 진동의 하중은 모두 일정한 하중이다.
function wants_assembly_load_stress!(log::NuriCore.DecisionLog, params::AbstractDict, analysis::AbstractDict)
    if get(analysis, "load_stress", "auto") ∉ LOAD_STRESS_VALUES
        throw(ArgumentError("load_stress must be one of $(LOAD_STRESS_VALUES), got $(repr(analysis["load_stress"]))"))
    elseif isempty(get(params, "fixed", Any[]))
        if get(analysis, "load_stress", "auto") == "on"
            throw(ArgumentError("load_stress = \"on\" needs at least one [[fixed]] entry"))
        end
        push!(log, NuriCore.SettingDecision("analysis.load_stress", "off", :auto, "고정이 없어 하중을 받은 상태를 구할 수 없음. 하중이 만든 응력을 빼고 풂"))
        return false
    end
    return wants_joint_stress!(log, params, analysis, has_any_load(params))
end

# 떨어질 수 있는 접촉이 있으면 볼트를 조이고 하중을 준 정적 해를 구해 이음의 상태를 정한다. 붙인 접촉뿐이면 `nothing`이다.
function assembly_state!(log, assembly::AssemblyCase, parts, pairs, analysis)
    contact_state = nothing
    if any(pair -> pair.kind != :bonded, pairs)
        history = solve_contact_history(parts, pairs; bolts=bolt_sections!(log, assembly, parts, pairs), load_factors=load_factors_of(analysis))
        contact_state = last(history.steps)
        record_contact_decisions!(log, contact_state, assembly.requests)
        record_motion_warnings!(log, history.steps)
        record_bolt_decisions!(log, history)
        push!(log, NuriCore.SettingDecision("analysis.contact_state", "pressed", :auto,
            "하중을 받은 정적 해에서 밀고 있는 자리만 이음. 진동이 작아서 떨어지거나 미끄러지지 않는다고 봄"))
    else
        record_found_pairs!(log, parts, pairs, assembly.requests)
        bolt_sections!(log, assembly, parts, pairs)
    end
    return contact_state
end

# 정적 해 없이 붙이기만 한 조립품: 자동으로 붙인 쌍을 알린다.
function record_found_pairs!(log, parts, pairs, requests)
    found = Set(minmax(request.a, request.b) for request in requests if request.is_found)
    for pair in pairs
        if minmax(pair.part_a, pair.part_b) in found
            push!(log, NuriCore.SettingDecision("contact.$(contact_text(pair, parts))", "bonded", :auto, FOUND_PAIR_TEXT))
        end
    end
    return log
end

# 기록과 요약에 쓰는 요소 크기, 요소와 절점의 수.
system_size(problem::SolidProblem) = problem.mesh.element_size_m
system_size(assembly::SolidAssembly) = part_sizes_text(assembly.parts)

mesh_text(problem::SolidProblem) =
    "Elements: $(length(problem.mesh.active_elements)), nodes: $(problem.mesh.node_count), h = $(element_size_text(problem.mesh)) m"

function mesh_text(assembly::SolidAssembly)
    meshes = [problem.mesh for problem in system_problems(assembly)]
    return "Parts: $(length(meshes)), elements: $(sum(mesh -> length(mesh.active_elements), meshes)), nodes: $(sum(mesh -> mesh.node_count, meshes)), " *
           "h = $(part_sizes_text(assembly.parts)) m"
end

# 면의 하중, 무게, 온도 변화, 정해진 변위 가운데 하나라도 있는지.
function has_any_load(params::AbstractDict)
    gravity = get(get(params, "body", Dict{String, Any}()), "gravity", [0.0, 0.0, 0.0])
    return !isempty(get(params, "load", Any[])) || any(!=(0), gravity) || rotation_from_table(get(params, "body", Dict{String, Any}())) !== nothing || has_temperature(params) ||
           any(entry -> any(!=(0), get(entry, "displacement", [0.0, 0.0, 0.0])), get(params, "fixed", Any[]))
end

# 하중이 만든 응력을 넣을지 정하고 기록한다.
function wants_load_stress!(log::NuriCore.DecisionLog, params::AbstractDict, analysis::AbstractDict)
    if get(analysis, "load_stress", "auto") ∉ LOAD_STRESS_VALUES
        throw(ArgumentError("load_stress must be one of $(LOAD_STRESS_VALUES), got $(repr(analysis["load_stress"]))"))
    end
    fixed = get(params, "fixed", Any[])
    is_loaded = has_any_load(params)
    choice = NuriCore.decide_setting!(log, analysis, "load_stress"; name="analysis.load_stress") do
        if !is_loaded
            return "off", "하중이 없음"
        elseif isempty(fixed)
            return "off", "고정이 없어 하중을 받은 상태를 구할 수 없음. 하중을 빼고 풂"
        end
        return "on", "하중이 만든 응력이 진동수를 바꾸므로 (당기면 오르고 누르면 내림) 하중을 받은 상태에서 풂"
    end
    if choice == "on" && isempty(fixed)
        throw(ArgumentError("load_stress = \"on\" needs at least one [[fixed]] entry"))
    end
    return choice == "on"
end

# 같은 순서의 진동수끼리 비교한 가장 큰 상대 변화. 도는 좌표의 진동수는 임계 속도에서 0이 되므로, 도는 빠르기보다 작으면 도는 빠르기에 견준다.
function frequency_change(coarse::ModalResult, fine::ModalResult)
    shared = 1:min(length(coarse.frequencies_hz), length(fine.frequencies_hz))
    turns_hz = fine.rotating === nothing ? 0.0 : abs(fine.rotating.speed_rad_s) / (2 * pi)
    return maximum(k -> abs(coarse.frequencies_hz[k] - fine.frequencies_hz[k]) / max(fine.frequencies_hz[k], turns_hz), shared; init=0.0)
end

function record_modal_decisions!(log, modal::ModalResult, change, tolerance, is_auto_size, has_supports)
    record_size_check!(log, system_size(modal.problem), "진동수가", change, tolerance, is_auto_size)
    if modal.rigid_mode_count > 0
        reason = has_supports ? "경고: 고정이 모자라 물체가 통째로 움직일 수 있음. [[fixed]]를 확인해야 함" :
                 "고정이 없는 물체의 이동과 회전. 진동수 목록에서 뺌"
        push!(log, NuriCore.SettingDecision("result.rigid_modes", modal.rigid_mode_count, :auto, reason))
    end
    if modal.rotating !== nothing
        record_rotating_decisions!(log, modal.rotating)
    end
    return log
end

function record_rotating_decisions!(log, rotating::RotatingModes)
    push!(log, NuriCore.SettingDecision("analysis.rotating_frame", rotating.speed_rad_s, :auto,
        "물체와 함께 도는 좌표에서 원심 연화와 코리올리 힘을 넣어 풂. 고정한 면도 함께 돈다고 봄"))
    growing = findall(>(0), rotating.growth_rates_1_s)
    if !isempty(growing)
        push!(log, NuriCore.SettingDecision("result.unstable_modes", length(growing), :auto,
            "경고: 이 빠르기에서 진동이 저절로 커지는 모드가 있음 (모드 $(join(growing, ", "))). 축에 수직인 두 방향의 강성이 다르면 임계 속도 근처에서 생김"))
    end
    return log
end

rotating_text(::Nothing, frequency_hz, mode) = ""

# 도는 물체의 모드에 덧붙이는 글: 서 있는 사람이 보는 진동수, 물결 수, 커지는 빠르기.
function rotating_text(rotating::RotatingModes, frequency_hz, mode)
    text = ", standing frame $(round(rotating.standing_frequencies_hz[mode]; sigdigits=6)) Hz, " *
           "waves $(rotating.wave_numbers[mode]) ($(solid_percent_text(rotating.wave_shares[mode])))"
    text *= (" backward", "", " forward")[whirl_direction(rotating, frequency_hz, mode) + 2]
    growth = rotating.growth_rates_1_s[mode]
    return growth == 0 ? text : text * ", growth rate $(round(growth; sigdigits=3)) 1/s"
end

# 0.1%보다 작은 비율은 0으로 보인다.
mass_share_text(fraction) = fraction < 1e-3 ? "0%" : solid_percent_text(fraction)

"""
    solid3d_modal_summary(result) -> String

진동수, 모드마다의 유효 질량 비율, 판단 기록을 사람이 읽는 문자열로 만든다.
"""
function solid3d_modal_summary(result::ModalCaseResult)
    modal = result.modal
    lines = String[
        mesh_text(modal.problem) * ", mass: $(round(modal.mass_kg; sigdigits=6)) kg",
        (modal.rotating === nothing ? "Natural frequencies" : "Natural frequencies in the rotating frame") * " (유효 질량 비율: 그 방향으로 흔들 때 모드가 맡는 질량):",
    ]
    for (mode, frequency_hz) in enumerate(modal.frequencies_hz)
        shares = [mass_share_text(modal.effective_mass_fraction[mode, axis]) for axis in 1:3]
        push!(lines, "  $(mode): $(round(frequency_hz; sigdigits=6)) Hz (x $(shares[1]), y $(shares[2]), z $(shares[3]))$(rotating_text(modal.rotating, frequency_hz, mode))")
    end
    push!(lines, "Rigid body modes: $(modal.rigid_mode_count)", "Decisions:", NuriCore.decision_report(result.decisions))
    return join(lines, "\n")
end
