# 1D 케이스를 그림의 바꾸기로 고치고 (조작 diagram_edit), 빈 케이스를 만든다 (조작 diagram_create).

"블록의 자리에 영향을 주는 바꾸기. 자리가 없던 블록은 이때 보이던 자리를 적어, 화면에서 튀지 않게 한다."
const PLACING_ACTIONS = ("add", "remove", "move", "connect", "disconnect")

"""
    diagram_edit(project, input) -> JsonRecord

`input["changes"]`를 차례대로 적용한다. 하나라도 틀리면 파일을 바꾸지 않고 `OperationError`를 던진다. `where`에 `changes[2]`처럼 틀린 바꾸기의 번호 (1부터)가 있다.
답은 `diagram_read`의 답에 `added` (새 블록의 id)와 `notes` (저절로 지운 선과 설정)를 더한 것이다.
"""
diagram_edit(project::Project, input) = NuriOperations.change_files(() -> edit_diagram_file(project, input), project)

function edit_diagram_file(project::Project, input)
    full = NuriOperations.case_file(project, input["path"])
    before = NuriOperations.read_case_text(full)
    NuriOperations.check_revision(before, input["revision"], input["path"])
    draft = edited_draft(before, input["changes"], input["path"])
    if draft.text != before
        NuriOperations.replace_case(project, full, before, draft.text, get(input, "author", ""), join(draft.changes, ", "))
    end
    answer = diagram_record(project, full, draft.text, draft.model)
    push!(answer, "added" => draft.added, "notes" => draft.notes)
    return answer
end

function edited_draft(text::AbstractString, changes::AbstractVector, path::AbstractString)
    draft = DiagramDraft(text, diagram_params(text, path))
    if any(change -> any(action -> haskey(change, action), PLACING_ACTIONS), changes)
        draft.places = complete_places(draft.model, draft.places)
    end
    for (number, change) in enumerate(changes)
        try
            apply_change!(draft, change)
        catch exception
            if exception isa OperationError
                place = isempty(exception.where) ? "changes[$(number)]" : "changes[$(number)].$(exception.where)"
                throw(OperationError(exception.code, exception.message, place, exception.hint))
            end
            rethrow()
        end
    end
    write_signals!(draft)
    write_places!(draft)
    return draft
end

# ---- 새 케이스 ----

"""
    diagram_create(project, input) -> JsonRecord

블록이 없는 1D 케이스를 만들고 `diagram_read`와 같은 답을 돌려준다. 폴더가 없으면 만든다. 파일이 이미 있으면 `already_exists` 오류다.
"""
function diagram_create(project::Project, input)
    full = NuriOperations.require_toml(input["path"], NuriOperations.project_path(project, input["path"]))
    name = get(input, "name", splitext(basename(full))[1])
    if isempty(strip(name))
        throw(OperationError("invalid_input", "케이스의 이름이 비었습니다"; where="name"))
    end
    text = """
        [case]
        name = $(json_text(name))
        solver = "system"

        [simulation]
        method = "bdf"
        t_end = 1.0
        n_steps = 200
        relative_tolerance = 1e-6
        absolute_tolerance = 1e-9
        """
    return NuriOperations.change_files(project) do
        if ispath(full)
            throw(OperationError("already_exists", "파일이 이미 있습니다"; where=input["path"], hint="있는 케이스는 diagram_read로 읽고 diagram_edit으로 고치십시오."))
        end
        NuriOperations.write_whole(full, text)
        return diagram_record(project, full, text, diagram_model(diagram_params(text, input["path"])))
    end
end
