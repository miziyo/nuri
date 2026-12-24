# 조립품 파일을 만들고, 읽고, 고치고, STEP으로 만든다. 맞춤은 NuriCAD가 푼다.
# 고치기, revision, 되돌리기 (case_undo)는 케이스 파일과 같은 코드를 쓴다.

# [assembly] 표가 있으면 조립품 파일이다.
function is_assembly_text(text)
    table = TOML.tryparse(text)
    return table isa AbstractDict && haskey(table, "assembly") && !haskey(table, "case")
end

const ASSEMBLY_EXAMPLE = """
[assembly]
name = "covered_box"

[[part]]
id = "box"
file = "box.toml"
fixed = true

[[part]]
id = "cover"
file = "cover.step"
at = [0, 0, "80 mm"]

[[mate]]
id = "seat"
type = "contact"
faces = ["box/body.end", "cover/part.1"]

[[mate]]
id = "center"
type = "coaxial"
faces = ["box/bolt.1.wall", "cover/part.7"]
"""

assembly_describe(project::Project, input) =
    record("part_keys" => [record("name" => "id", "text" => "부품의 이름. 해석에서도 부품의 이름이 된다"),
                           record("name" => "file", "text" => "CAD 모델이나 다른 조립품 (.toml), 또는 STEP. 프로젝트 폴더에서 본 경로다. 모델과 STEP은 입체가 하나여야 한다. 조립품은 그 안의 맞춤을 푼 모습 그대로 한 덩어리로 움직인다"),
                           record("name" => "fixed", "text" => "true면 움직이지 않는다. 고정한 부품이 없으면 첫 부품을 고정한다"),
                           record("name" => "at", "text" => "맞추기 전의 자리 [x, y, z] (길이). 기본 0"),
                           record("name" => "turn", "text" => "맞추기 전에 x, y, z축으로 차례로 돌리는 각 [x, y, z] (도). 기본 0")],
           "mate_keys" => [record("name" => "id", "text" => "맞춤의 이름. 부품의 이름과 겹치지 않는다"),
                           record("name" => "type", "text" => "아래 mate_types 가운데 하나"),
                           record("name" => "faces", "text" => "[\"부품/면 이름\", \"부품/면 이름\"]. 모델의 면은 그 이름, STEP의 면은 part.<면 번호>다 (shape_inspect가 알려 준다). 부품이 조립품이면 \"부품/그 안의 부품/면 이름\"이다"),
                           record("name" => "off", "text" => "true면 쓰지 않는다")],
           "mate_types" => [record("type" => type.name, "faces" => type.faces == "flat" ? "평면 둘" : "둥근 면 둘", "sizes" => type.sizes, "text" => type.text)
                            for type in NuriCAD.mate_types()],
           "notes" => ["맞춤이 모자라면 지금 자리에서 조금만 움직인 답을 씁니다. assembly_read의 freedom이 아직 움직일 수 있는 방향의 수입니다 (0이면 다 정해짐).",
                       "만든 STEP에서 입체의 이름은 부품의 id, 면의 이름은 \"부품/면 이름\"입니다. 접촉 해석의 parts와 faces에 그대로 씁니다.",
                       "[parameters]에 적은 치수를 at, turn, distance, angle의 식에 쓸 수 있습니다."],
           "example" => ASSEMBLY_EXAMPLE)

function assembly_create(project::Project, input)
    if !is_assembly_text(input["text"])
        throw(OperationError("invalid_toml", "조립품 파일에는 [assembly] 표가 있어야 합니다"; where="text", hint="예제는 assembly_describe에 있습니다."))
    end
    return case_create(project, input)
end

function assembly_text(project::Project, path)
    full = case_file(project, path)
    text = read_case_text(full)
    if !is_assembly_text(text)
        throw(OperationError("invalid_path", "조립품 파일이 아닙니다 ([assembly] 표가 없거나 문법이 틀렸습니다)"; where=String(path),
                             hint="예제는 assembly_describe에 있습니다."))
    end
    return full, text
end

# 키와 부품 파일이 있는지 검사한다. 맞춤은 풀지 않는다.
function check_assembly_text(project::Project, text)
    try
        find_file = imported_file(project)
        for part in NuriCAD.assembly_from_text(text).parts
            find_file(part.file, "part.$(part.id).file")
        end
        return record("ok" => true, "errors" => JsonRecord[], "note" => "면 이름과 맞춤은 mate_set과 assembly_build가 확인합니다.")
    catch exception
        if exception isa NuriCAD.ModelError
            return record("ok" => false, "errors" => [error_record(operation_error(exception))])
        end
        rethrow()
    end
end

function assembly_read(project::Project, input)
    full, text = assembly_text(project, input["path"])
    check = check_assembly_text(project, text)
    parts = tables_named(text, "part")
    mates = tables_named(text, "mate")
    result = record("path" => shown_path(project, full), "revision" => revision_of(text), "text" => text,
                    "parts" => [record("id" => get(part, "id", ""), "file" => get(part, "file", ""), "used_by" => mates_of(mates, get(part, "id", "")))
                                for part in parts],
                    "mates" => [record("id" => get(mate, "id", ""), "type" => get(mate, "type", ""), "faces" => get(mate, "faces", []),
                                       "off" => get(mate, "off", false)) for mate in mates],
                    "has_shape" => !isempty(parts))
    if get(input, "data", false)
        push!(result, "data" => TOML.parse(text))
    end
    if check["ok"]
        push!(result, "placement" => placement_record(project, text))
    end
    return push!(result, "check" => check, "step" => step_record(project, full),
                 "can_undo" => can_undo(project, full, text), "can_redo" => next_redo(project, full, text) !== nothing)
end

# 그 부품을 쓰는 맞춤의 id
mates_of(mates, part) = [mate["id"] for mate in mates if haskey(mate, "id") && uses_part(mate, part)]

function uses_part(mate, part)
    faces = get(mate, "faces", [])
    return faces isa AbstractVector && any(face -> face isa AbstractString && startswith(face, "$(part)/"), faces)
end

# 부품의 자리. 읽는 조작은 형상을 만들지 않으므로, 부품의 STEP이 오래되었으면 자리를 풀지 않고 알린다.
function placement_record(project::Project, text)
    assembly = NuriCAD.assembly_from_text(text)
    if isempty(assembly.parts)
        return record("state" => "empty")
    end
    waiting = [part.id for part in assembly.parts if !has_current_step(project, part.file)]
    if !isempty(waiting)
        return record("state" => "not_built", "waiting" => waiting, "note" => "assembly_build가 이 부품을 먼저 만듭니다.")
    end
    try
        plan = NuriCAD.place_parts(assembly; find_file=imported_file(project))
        return record("state" => "placed", "parts" => part_records(plan))
    catch exception
        if exception isa NuriCAD.ModelError
            return record("state" => "failed", "error" => error_record(operation_error(exception)))
        end
        rethrow()
    end
end

# 조립품인 부품은 그 안의 부품을 본다. seen은 이미 본 조립품이다.
function has_current_step(project::Project, file, seen=Set{String}())
    full = existing_file(project, file)
    if lowercase(splitext(full)[2]) != ".toml"
        return true
    end
    text = read_case_text(full)
    if !is_assembly_text(text)
        return step_record(project, full)["state"] == "current"
    end
    if full in seen
        return true
    end
    push!(seen, full)
    files = [part["file"] for part in tables_named(text, "part") if get(part, "file", nothing) isa AbstractString]
    return all(path -> inside_path(project, path) === nothing || !isfile(inside_path(project, path)) || has_current_step(project, path, seen), files)
end

# turn의 행 세 개: 부품 좌표 x는 조립품에서 turn x + shift_mm에 놓인다.
part_records(plan) = [record("id" => part.id, "freedom" => part.freedom, "shift_mm" => part.pose.shift_mm,
                             "turn" => [part.pose.turn[row, :] for row in 1:3]) for part in plan.parts]

# 표 하나를 더하거나 같은 id의 것을 바꾼 글
function text_with_table(text, name, entry)
    if !isa(get(entry, "id", nothing), AbstractString)
        throw(OperationError("missing_key", "id가 필요합니다"; where="$(name).id"))
    end
    number = table_number(text, name, entry["id"])
    edit = number === nothing ? Dict("append" => name, "value" => entry) : Dict("set" => "$(name)[$(number)]", "value" => entry)
    return edit_toml(text, [edit])
end

function part_set(project::Project, input)
    full, text = assembly_text(project, input["path"])
    check_revision(text, input["revision"], input["path"])
    after = text_with_table(text, "part", input["part"])
    return save_model(project, full, text, after, input, "부품 $(input["part"]["id"]) 넣기")
end

function mate_set(project::Project, input)
    full, text = assembly_text(project, input["path"])
    check_revision(text, input["revision"], input["path"])
    after = text_with_table(text, "mate", input["mate"])
    # 풀리지 않는 맞춤은 파일에 넣지 않는다.
    plan = with_model_errors(() -> NuriCAD.place_parts(NuriCAD.assembly_from_text(after); find_file=imported_file(project)))
    result = save_model(project, full, text, after, input, "맞춤 $(input["mate"]["id"]) 넣기")
    return push!(result, "parts" => part_records(plan))
end

function assembly_remove(project::Project, input)
    full, text = assembly_text(project, input["path"])
    check_revision(text, input["revision"], input["path"])
    id = input["id"]
    part = table_number(text, "part", id)
    mate = table_number(text, "mate", id)
    if part === nothing && mate === nothing
        throw(OperationError("not_found", "그 id의 부품이나 맞춤이 없습니다"; where="id"))
    end
    mates = part === nothing ? [id] : mates_of(tables_named(text, "mate"), id)
    numbers = sort!([table_number(text, "mate", name) for name in mates]; rev=true)
    edits = [Dict("remove" => "mate[$(number)]") for number in numbers]
    if part !== nothing
        push!(edits, Dict("remove" => "part[$(part)]"))
    end
    return save_model(project, full, text, edit_toml(text, edits), input, "$(id) 지우기")
end

function assembly_build(project::Project, input)
    full, text = assembly_text(project, input["path"])
    output = build_output(project, full, input)
    build = with_model_errors() do
        NuriCAD.build_assembly(full; step_path=output, find_file=imported_file(project), find_overlaps=get(input, "find_overlaps", true))
    end
    result = push!(build_record(project, output, text, build), "parts" => part_records(build.plan))
    if build.overlaps !== nothing
        push!(result, "overlaps" => [record("parts" => overlap.parts, "volume_mm3" => overlap.volume_mm3) for overlap in build.overlaps])
    end
    return result
end
