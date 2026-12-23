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

# 오차를 어림할 때 바꾸는 요소 크기의 비율.
const SIZE_CHECK_RATIO = 1.5
const LOAD_STRESS_VALUES = ("auto", "on", "off")

"""
    run_solid3d_modal_case(case) -> ModalCaseResult

형상, 재료 (`density` 필수), 격자, `[[fixed]]`, `[[load]]`, `[body]`는 정적 해석과 같다 (`solid_problem_from_params`).
`[[fixed]]`가 없으면 떠 있는 물체로 보고 강체 모드를 따로 센다.

`[analysis]`:
- `mode_count`: 구할 진동수의 수 (기본 6).
- `load_stress`: 하중이 만든 응력을 넣을지 (`"auto"`, `"on"`, `"off"`, 기본 `"auto"`: 하중이나 정해진 변위가 있으면 넣는다).
- `geometric_nonlinearity`, `nonlinearity_tolerance`: 하중을 받은 상태를 구하는 정적 해석의 설정 (`solve_static`).
- `frequency_tolerance`: 진동수 변화의 한도 (기본 0.01).
`[mesh]`의 `max_dofs`: 요소 크기가 자동일 때의 자유도 한도 (기본 300000). `[output]`의 `vtk`: 모드 모양 파일.

요소 크기 h와 $(SIZE_CHECK_RATIO)h에서 진동수를 구해 비교한다. 요소 크기가 자동이면 변화가 한도보다 작아질 때까지 h를 줄인다.
"""
function run_solid3d_modal_case(case::NuriCore.Case)
    params = case.params
    log = NuriCore.DecisionLog()
    mesh_table = get(params, "mesh", Dict{String, Any}())
    if haskey(params, "defeaturing") || get(mesh_table, "stress_refinement", "auto") ∉ (false, "auto")
        throw(ArgumentError("solid3d_modal does not support [defeaturing] or stress_refinement"))
    end
    if !haskey(params, "geometry")
        throw(ArgumentError("solid3d_modal needs a [geometry] table"))
    end
    analysis = get(params, "analysis", Dict{String, Any}())
    mode_count = get(analysis, "mode_count", 6)
    tolerance = Float64(get(analysis, "frequency_tolerance", 0.01))
    max_dofs = get(mesh_table, "max_dofs", 300_000)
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
        state = nothing
        if uses_load_stress
            state = solve_static(problem; geometric_nonlinearity=get(analysis, "geometric_nonlinearity", "auto"),
                                 tolerance=get(analysis, "nonlinearity_tolerance", 0.01), buckling_check="off", log=step_log).solution
        end
        return solve_modes(problem; mode_count=mode_count, loaded_state=state), step_log
    end

    modal, step_log, change = solve_with_size_check(sizes_m -> modes_with(only(sizes_m)), frequency_change, modal -> dof_count(modal.problem),
                                                    [element_size_m], [is_auto_size], tolerance, max_dofs)
    for decision in step_log.decisions
        # 요소 크기는 아래에서 최종 값으로 적고, 좌굴 확인을 끈 것은 사용자의 설정이 아니다.
        if decision.name ∉ ("mesh.element_size", "analysis.buckling_check")
            push!(log, decision)
        end
    end
    record_modal_decisions!(log, modal, change, tolerance, is_auto_size, !isempty(get(params, "fixed", Any[])))
    output = get(params, "output", Dict{String, Any}())
    if haskey(output, "vtk")
        write_solid_vtk(output["vtk"], modal)
    end
    return ModalCaseResult(modal, change, log)
end

# 요소를 SIZE_CHECK_RATIO배 크게 한 해와 비교하고, 결과의 변화가 `tolerance`보다 크면 `adjustable`인 요소를 줄여 다시 푼다.
# `solve(sizes_m)`는 (결과, 판단 기록)을, `change_between(굵은 결과, 고운 결과)`는 상대 변화를, `dofs_of(결과)`는 자유도를 돌려준다.
function solve_with_size_check(solve, change_between, dofs_of, sizes_m, adjustable, tolerance, max_dofs)
    coarse, _ = solve(SIZE_CHECK_RATIO .* sizes_m)
    result, step_log = solve(sizes_m)
    change = change_between(coarse, result)
    # 요소를 줄이면 자유도가 약 1.5³배가 된다.
    while any(adjustable) && change > tolerance && dofs_of(result) * SIZE_CHECK_RATIO^3 <= max_dofs
        sizes_m = [is_adjustable ? size_m / SIZE_CHECK_RATIO : size_m for (size_m, is_adjustable) in zip(sizes_m, adjustable)]
        coarse = result
        result, step_log = solve(sizes_m)
        change = change_between(coarse, result)
    end
    return result, step_log, change
end

# 요소 크기 확인의 결과를 기록한다. `quantity`는 비교한 값의 이름 (주어)이다.
function record_size_check!(log, size, quantity, change, tolerance, is_auto_size)
    text = "요소를 $(SIZE_CHECK_RATIO)배 크게 하면 $(quantity) 많아야 $(solid_percent_text(change)) 바뀜 (한도 $(solid_percent_text(tolerance)))"
    if change > tolerance
        advice = is_auto_size ? "자유도 한도에서 멈춤. [mesh] max_dofs를 키우면 더 정확함" : "요소 크기를 줄여야 함"
        text = "경고: " * text * ". " * advice
    end
    return push!(log, NuriCore.SettingDecision("mesh.element_size.final", size, is_auto_size ? :auto : :user, text; estimate=change))
end

# 자유도의 합이 한도를 넘지 않는 요소 크기 (형상마다 하나). 넘으면 풀기 전에 `adjustable`인 요소를 같은 비율로 키운다 (자유도는 약 1/h³에 비례한다).
function sizes_within_dofs(shapes, sizes_m, adjustable, max_dofs)
    if max_dofs < 1
        throw(ArgumentError("max_dofs must be at least 1, got $(max_dofs)"))
    end
    # 요소 하나가 형상 전체를 덮으면 더 줄일 자유도가 없다.
    can_grow(k, size_m) = adjustable[k] && size_m < maximum(box_extent(bounding_box(shapes[k])))
    while true
        dofs = sum(3 * solid_mesh(shape, size_m).node_count for (shape, size_m) in zip(shapes, sizes_m))
        if dofs <= max_dofs || !any(can_grow(k, size_m) for (k, size_m) in enumerate(sizes_m))
            return sizes_m
        end
        growth = max(cbrt(dofs / max_dofs), 1.05)
        sizes_m = [can_grow(k, size_m) ? size_m * growth : size_m for (k, size_m) in enumerate(sizes_m)]
    end
end

# 하중이 만든 응력을 넣을지 정하고 기록한다.
function wants_load_stress!(log::NuriCore.DecisionLog, params::AbstractDict, analysis::AbstractDict)
    if get(analysis, "load_stress", "auto") ∉ LOAD_STRESS_VALUES
        throw(ArgumentError("load_stress must be one of $(LOAD_STRESS_VALUES), got $(repr(analysis["load_stress"]))"))
    end
    fixed = get(params, "fixed", Any[])
    gravity = get(get(params, "body", Dict{String, Any}()), "gravity", [0.0, 0.0, 0.0])
    is_loaded = !isempty(get(params, "load", Any[])) || any(!=(0), gravity) ||
                any(entry -> any(!=(0), get(entry, "displacement", [0.0, 0.0, 0.0])), fixed)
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

# 같은 순서의 진동수끼리 비교한 가장 큰 상대 변화.
function frequency_change(coarse::ModalResult, fine::ModalResult)
    shared = 1:min(length(coarse.frequencies_hz), length(fine.frequencies_hz))
    return maximum(k -> abs(coarse.frequencies_hz[k] / fine.frequencies_hz[k] - 1), shared; init=0.0)
end

function record_modal_decisions!(log, modal::ModalResult, change, tolerance, is_auto_size, has_supports)
    record_size_check!(log, modal.problem.mesh.element_size_m, "진동수가", change, tolerance, is_auto_size)
    if modal.rigid_mode_count > 0
        reason = has_supports ? "경고: 고정이 모자라 물체가 통째로 움직일 수 있음. [[fixed]]를 확인해야 함" :
                 "고정이 없는 물체의 이동과 회전. 진동수 목록에서 뺌"
        push!(log, NuriCore.SettingDecision("result.rigid_modes", modal.rigid_mode_count, :auto, reason))
    end
    return log
end

# 0.1%보다 작은 비율은 0으로 보인다.
mass_share_text(fraction) = fraction < 1e-3 ? "0%" : solid_percent_text(fraction)

"""
    solid3d_modal_summary(result) -> String

진동수, 모드마다의 유효 질량 비율, 판단 기록을 사람이 읽는 문자열로 만든다.
"""
function solid3d_modal_summary(result::ModalCaseResult)
    modal = result.modal
    mesh = modal.problem.mesh
    lines = String[
        "Elements: $(length(mesh.active_elements)), nodes: $(mesh.node_count), h = $(element_size_text(mesh)) m, mass: $(round(modal.mass_kg; sigdigits=6)) kg",
        "Natural frequencies (유효 질량 비율: 그 방향으로 흔들 때 모드가 맡는 질량):",
    ]
    for (mode, frequency_hz) in enumerate(modal.frequencies_hz)
        shares = [mass_share_text(modal.effective_mass_fraction[mode, axis]) for axis in 1:3]
        push!(lines, "  $(mode): $(round(frequency_hz; sigdigits=6)) Hz (x $(shares[1]), y $(shares[2]), z $(shares[3]))")
    end
    push!(lines, "Rigid body modes: $(modal.rigid_mode_count)", "Decisions:", NuriCore.decision_report(result.decisions))
    return join(lines, "\n")
end
