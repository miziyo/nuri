# CAD 모델 파일을 만들고, 읽고, 고치고, STEP으로 만든다. 형상은 NuriCAD가 만든다.
# 고치기, revision, 되돌리기 (case_undo)는 케이스 파일과 같은 코드를 쓴다.

# [model] 표가 있으면 CAD 모델 파일이다.
function is_model_text(text)
    table = TOML.tryparse(text)
    return table isa AbstractDict && haskey(table, "model") && !haskey(table, "case")
end

operation_error(error::NuriCAD.ModelError) = OperationError(error.code, error.message; where=error.where, hint=error.hint)

# NuriCAD의 오류를 조작의 오류로 바꾼다.
function with_model_errors(action)
    try
        return action()
    catch exception
        if exception isa NuriCAD.ModelError
            throw(operation_error(exception))
        end
        rethrow()
    end
end

# 모델이 가져오는 STEP을 찾는 함수. 케이스처럼 프로젝트 폴더에서 본 경로이고, 폴더 밖의 파일은 읽지 않는다.
function imported_file(project::Project)
    return function (path, where)
        try
            return existing_file(project, path)
        catch exception
            if !isa(exception, OperationError)
                rethrow()
            end
            code = exception.code == "not_found" ? "no_file" : exception.code
            throw(NuriCAD.ModelError(code, "$(exception.message): $(path)"; where=where, hint=exception.hint))
        end
    end
end

# 형상을 만들지 않고 키와 치수를 검사한다. 처음 찾은 문제 하나를 알린다.
function check_model_text(project::Project, text)
    try
        NuriCAD.plan_model(NuriCAD.model_from_text(text); find_file=imported_file(project))
        return record("ok" => true, "errors" => JsonRecord[], "note" => "면 이름은 model_build가 확인합니다.")
    catch exception
        if exception isa NuriCAD.ModelError
            return record("ok" => false, "errors" => [error_record(operation_error(exception))])
        end
        rethrow()
    end
end

function feature_describe(project::Project, input)
    chosen = [entry for entry in NuriCAD.feature_types() if get(input, "type", entry.name) == entry.name]
    features = [record("type" => entry.name, "text" => entry.description, "faces" => entry.face_names,
                       "keys" => [feature_key_record(key)
                                  for key in entry.keys]) for entry in chosen]
    return record("features" => features,
                  "notes" => ["모든 작업에는 id와 type이 필요합니다. 적은 순서대로 만듭니다.",
                              "길이에는 단위를 씁니다: mm, cm, m, um, in. 0에는 단위가 없어도 됩니다. 식에는 치수 이름과 + - * / ( )를 씁니다.",
                              "둘로 나뉜 면은 같은 이름을 씁니다. 해석 케이스에는 faces = [\"면 이름\"]으로 적습니다."],
                  "sketch_rules" => [record("rule" => rule.name, "of" => rule.forms, "value" => rule.value, "text" => rule.description) for rule in NuriCAD.sketch_rules()],
                  "example" => MODEL_EXAMPLE, "sketch_example" => SKETCH_EXAMPLE)
end

const SKETCH_EXAMPLE = """
[[feature]]
id = "arm"
type = "extrude"
plane = "xy"
distance = "8 mm"
[feature.sketch]
points = { a = [0, "-10 mm"], b = ["50 mm", "-10 mm"], c = ["50 mm", "10 mm"], d = [0, "10 mm"], left = [0, 0], right = ["50 mm", 0] }
edges = [
  { id = "low", from = "a", to = "b" },
  { id = "nose", from = "b", to = "c", center = "right" },
  { id = "up", from = "c", to = "d" },
  { id = "tail", from = "d", to = "a", center = "left" },
]
circles = [{ id = "bore", center = "left", radius = "4 mm" }]
rules = [
  { rule = "tangent", of = ["low", "nose"] },
  { rule = "tangent", of = ["nose", "up"] },
  { rule = "tangent", of = ["up", "tail"] },
  { rule = "tangent", of = ["tail", "low"] },
  { rule = "x", of = ["left"], value = 0 },
  { rule = "y", of = ["left"], value = 0 },
  { rule = "horizontal", of = ["left", "right"] },
  { rule = "distance", of = ["left", "right"], value = "60 mm" },
  { rule = "radius", of = ["nose"], value = "9 mm" },
  { rule = "radius", of = ["tail"], value = "12 mm" },
  { rule = "diameter", of = ["bore"], value = "10 mm" },
]"""

function feature_key_record(key::NuriCAD.FeatureKey)
    result = record("name" => key.name, "kind" => key.kind, "required" => key.required, "default" => key.default, "text" => key.description)
    return isempty(key.choices) ? result : push!(result, "choices" => key.choices)
end

const MODEL_EXAMPLE = """
[model]
name = "plate"

[parameters]
length = "80 mm"
thickness = "8 mm"

[[feature]]
id = "body"
type = "extrude"
plane = "xy"
rectangle = { corner = [0, 0], size = ["length", "50 mm"] }
distance = "thickness"

[[feature]]
id = "bolt"
type = "hole"
face = "body.end"
at = [["length / 4", "25 mm"], ["3 * length / 4", "25 mm"]]
diameter = "9 mm"

[[feature]]
id = "edge"
type = "fillet"
between = [["body.side.left", "body.side.top"], ["body.side.top", "body.side.right"]]
radius = "5 mm"
"""

function model_create(project::Project, input)
    if !is_model_text(input["text"])
        throw(OperationError("invalid_toml", "CAD 모델 파일에는 [model] 표가 있어야 합니다"; where="text", hint="예제는 feature_describe에 있습니다."))
    end
    return case_create(project, input)
end

function model_text(project::Project, path)
    full = case_file(project, path)
    text = read_case_text(full)
    if !is_model_text(text)
        throw(OperationError("invalid_path", "CAD 모델 파일이 아닙니다 ([model] 표가 없거나 문법이 틀렸습니다)"; where=String(path),
                             hint="예제는 feature_describe에 있습니다."))
    end
    return full, text
end

function model_read(project::Project, input)
    full, text = model_text(project, input["path"])
    result = record("path" => shown_path(project, full), "revision" => revision_of(text), "text" => text)
    check = check_model_text(project, text)
    if check["ok"]
        model = NuriCAD.model_from_text(text)
        names = sort!(collect(keys(model.parameters)))
        push!(result, "name" => model.name, "parameters" => [parameter_record(name, model.parameters[name]) for name in names],
              "has_shape" => NuriCAD.has_shape(model))
        if get(input, "data", false)
            push!(result, "sketches" => sketch_records(model), "planes" => plane_records(model))
        end
    end
    # 만들 수 없는 모델도 이력은 준다. 끈 작업을 다시 켜서 고칠 수 있어야 한다.
    features, until = written_features(text)
    push!(result, "features" => feature_records(features, until), "until" => until)
    if get(input, "data", false)
        # 검사를 통과하지 못한 파일도 화면에서 고칠 수 있게, 적힌 그대로 준다.
        push!(result, "data" => TOML.parse(text))
    end
    return push!(result, "check" => check, "step" => step_record(project, full),
                 "can_undo" => can_undo(project, full, text), "can_redo" => next_redo(project, full, text) !== nothing)
end

# 파일에 적힌 작업과 `until`. 검사하지 않은 글이므로 id가 없는 작업은 뺀다.
function written_features(text)
    data = TOML.parse(text)
    listed = get(data, "feature", [])
    features = listed isa AbstractVector ? filter(entry -> entry isa AbstractDict && get(entry, "id", nothing) isa AbstractString, listed) : []
    heading = get(data, "model", Dict())
    until = heading isa AbstractDict ? get(heading, "until", "") : ""
    return features, until isa AbstractString ? until : ""
end

# state: "on", "off" (꺼 둠), "later" (돌아간 자리보다 뒤라서 만들지 않음). used_by: 이 작업에 기대는 뒤 작업
function feature_records(features, until)
    last_number = something(findfirst(feature -> feature["id"] == until, features), length(features))
    return map(enumerate(features)) do (number, feature)
        state = number > last_number ? "later" : get(feature, "off", false) ? "off" : "on"
        return record("id" => feature["id"], "type" => get(feature, "type", ""), "state" => state,
                      "used_by" => NuriCAD.feature_users(features[(number + 1):end], feature["id"]))
    end
end

# 화면이 3D에 그릴 스케치. curves_mm은 평면 위의 좌표로 적은 꺾은선이다.
function sketch_records(model)
    sketches = filter(feature -> feature["type"] == "sketch", NuriCAD.active_features(model))
    return map(sketches) do feature
        curves = if haskey(feature, "sketch")
            sketch = NuriCAD.read_sketch(feature["sketch"], model, "feature.$(feature["id"]).sketch")
            NuriCAD.sketch_curves(sketch, NuriCAD.solve_sketch(sketch))
        else
            NuriCAD.outline_curves(NuriCAD.add_profile!(Dict{String, Any}(), feature, model))
        end
        offset = NuriCAD.length_mm(get(feature, "offset", 0), model, "feature.$(feature["id"]).offset")
        return record("id" => feature["id"], "plane" => get(feature, "plane", ""), "face" => get(feature, "face", ""), "offset_mm" => offset,
                      "curves_mm" => [[collect(point) for point in curve] for curve in curves])
    end
end

# 화면이 자리를 셈할 기준 평면: 처음 자리 (`plane`, `face`, `points_mm` 가운데 하나), 띄우는 거리, 돌리는 축과 각. face는 면의 이름이나 다른 기준 평면의 id다.
function plane_records(model)
    planes = filter(feature -> feature["type"] == "plane", NuriCAD.active_features(model))
    return map(planes) do feature
        step = NuriCAD.plan_feature(Val(:plane), feature, model, false)
        return record("id" => feature["id"], "plane" => get(step, "plane", ""), "face" => get(step, "face", ""),
                      "points_mm" => get(step, "points_mm", Vector{Float64}[]), "lift_mm" => step["lift_mm"],
                      "axis" => get(step, "axis", ""), "through_mm" => get(step, "through_mm", [0.0, 0.0, 0.0]), "angle_deg" => get(step, "angle_deg", 0.0))
    end
end

# 모델이 가져오는 STEP이나 조립품의 부품 파일 (부품이 가져오는 STEP과, 조립품인 부품의 부품까지)의 경로. 프로젝트 폴더 밖의 것은 뺀다.
# 아직 없는 파일도 넣어서, 화면이 생기기를 기다릴 수 있게 한다.
# seen은 이미 연 조립품이다. 서로를 담은 조립품에서 끝없이 돌지 않게 한다.
function imported_paths(project::Project, text, seen=Set{String}())
    if !is_assembly_text(text)
        return filter(path -> inside_path(project, path) !== nothing, input_files(TOML.parse(text)))
    end
    found = String[]
    for part in tables_named(text, "part")
        file = get(part, "file", nothing)
        full = file isa AbstractString ? inside_path(project, file) : nothing
        if full === nothing
            continue
        end
        push!(found, file)
        if lowercase(splitext(full)[2]) == ".toml" && isfile(full)
            part_text = read_case_text(full)
            if is_model_text(part_text) || (is_assembly_text(part_text) && full ∉ seen)
                append!(found, imported_paths(project, part_text, push!(seen, full)))
            end
        end
    end
    return unique!(found)
end

# 프로젝트 폴더 안의 경로. 밖이면 nothing.
function inside_path(project::Project, path)
    try
        return project_path(project, path)
    catch exception
        if !isa(exception, OperationError)
            rethrow()
        end
        return nothing
    end
end

# [[name]] 표의 목록. 검사하지 않은 글이므로 표가 아닌 것은 뺀다.
function tables_named(text, name)
    listed = get(TOML.parse(text), name, [])
    return listed isa AbstractVector ? filter(entry -> entry isa AbstractDict, listed) : []
end

# 모델 옆의 STEP과 그 상태. 모델이나 가져온 STEP이 더 새것이면 "old"다. 고친 시각만 보므로, 복사하거나 내려받은 파일은 "old"로 나올 수 있다.
function step_record(project::Project, full)
    step = splitext(full)[1] * ".step"
    paths = imported_paths(project, read_case_text(full))
    imported = [project_path(project, path) for path in paths]
    newest = maximum(mtime, [full; imported])
    state = !isfile(step) ? "missing" : mtime(step) < newest ? "old" : "current"
    # 가져온 파일이 바뀌었는지는 고친 시각으로 안다.
    imports = [record("path" => path, "modified_s" => mtime(file)) for (path, file) in zip(paths, imported)]
    return record("path" => shown_path(project, step), "state" => state, "imports" => imports)
end

function parameter_record(name, quantity::NuriCAD.Quantity)
    unit = quantity.power == 0 ? "" : quantity.power == 1 ? "mm" : "mm^$(quantity.power)"
    return record("name" => name, "value" => quantity.value, "unit" => unit)
end

# 고치기를 적용하고, 케이스 파일처럼 기록을 남긴다.
edit_model(project::Project, full, text, edits, input) = save_model(project, full, text, edit_toml(text, edits), input, edits_text(edits))

function save_model(project::Project, full, text, after, input, summary)
    if after != text
        replace_case(project, full, text, after, get(input, "author", ""), summary)
    end
    return changed_case_record(project, full, after)
end

function parameter_set(project::Project, input)
    full, text = model_text(project, input["path"])
    if haskey(input, "revision")
        check_revision(text, input["revision"], input["path"])
    end
    if !occursin(r"^[A-Za-z][A-Za-z0-9_]*$", input["name"])
        throw(OperationError("bad_name", "치수의 이름으로 쓸 수 없습니다"; where="name", hint="영문자로 시작하고 영문자, 숫자, _만 씁니다."))
    end
    return edit_model(project, full, text, [Dict("set" => "parameters.$(input["name"])", "value" => input["value"])], input)
end

# 작업의 번호 (1부터). 없으면 nothing.
feature_number(text, id) = table_number(text, "feature", id)

# [[name]] 표 가운데 그 id의 번호 (1부터). 없으면 nothing.
function table_number(text, name, id)
    entries = get(TOML.parse(text), name, Any[])
    return findfirst(entry -> entry isa AbstractDict && get(entry, "id", nothing) == id, entries)
end

function feature_set(project::Project, input)
    full, text = model_text(project, input["path"])
    check_revision(text, input["revision"], input["path"])
    feature = input["feature"]
    if !isa(get(feature, "id", nothing), AbstractString)
        throw(OperationError("missing_key", "작업에는 id가 필요합니다"; where="feature.id"))
    end
    number = feature_number(text, feature["id"])
    if number !== nothing
        return edit_model(project, full, text, [Dict("set" => "feature[$(number)]", "value" => feature)], input)
    end
    after = edit_toml(text, [Dict("append" => "feature", "value" => feature)])
    until = until_of(text)
    if until != "" # 돌아가 있으면 그 자리 뒤에 끼우고, 끼운 작업까지 만든다.
        after = move_section(after, "feature", length(TOML.parse(after)["feature"]), feature_number(after, until) + 1)
        after = edit_toml(after, [Dict("set" => "model.until", "value" => feature["id"])])
    end
    return save_model(project, full, text, after, input, "작업 $(feature["id"]) 더하기")
end

until_of(text) = get(TOML.parse(text)["model"], "until", "")

# id의 작업과, 부탁했으면 그것에 기대는 작업의 번호
function chosen_features(text, input)
    number = feature_number(text, input["id"])
    if number === nothing
        throw(OperationError("not_found", "그 id의 작업이 없습니다"; where="id"))
    end
    if !get(input, "with_users", false)
        return [number]
    end
    features = TOML.parse(text)["feature"]
    users = NuriCAD.feature_users(features[(number + 1):end], input["id"])
    return [number; [feature_number(text, user) for user in users]]
end

function feature_switch(project::Project, input)
    full, text = model_text(project, input["path"])
    check_revision(text, input["revision"], input["path"])
    features = TOML.parse(text)["feature"]
    edits = Dict{String, Any}[]
    for number in chosen_features(text, input)
        if input["off"]
            push!(edits, Dict("set" => "feature[$(number)].off", "value" => true))
        elseif haskey(features[number], "off")
            push!(edits, Dict("remove" => "feature[$(number)].off"))
        end
    end
    return edit_model(project, full, text, edits, input)
end

function feature_move(project::Project, input)
    full, text = model_text(project, input["path"])
    check_revision(text, input["revision"], input["path"])
    from = only(chosen_features(text, Dict("id" => input["id"])))
    target = isempty(input["after"]) ? 0 : only(chosen_features(text, Dict("id" => input["after"])))
    # 뒤로 옮기면, 빠져나온 자리만큼 번호가 하나 준다.
    to = target < from ? target + 1 : target
    after = move_section(text, "feature", from, to)
    return save_model(project, full, text, after, input, "작업 $(input["id"])의 차례 바꾸기")
end

function model_rewind(project::Project, input)
    full, text = model_text(project, input["path"])
    check_revision(text, input["revision"], input["path"])
    edits = Dict{String, Any}[]
    if !isempty(input["id"])
        chosen_features(text, Dict("id" => input["id"])) # 없는 작업이면 오류를 낸다.
        push!(edits, Dict("set" => "model.until", "value" => input["id"]))
    elseif until_of(text) != ""
        push!(edits, Dict("remove" => "model.until"))
    end
    return edit_model(project, full, text, edits, input)
end

function feature_remove(project::Project, input)
    full, text = model_text(project, input["path"])
    check_revision(text, input["revision"], input["path"])
    numbers = chosen_features(text, input)
    edits = Dict{String, Any}[Dict("remove" => "feature[$(number)]") for number in sort(numbers; rev=true)]
    marked = until_of(text)
    if marked != "" && feature_number(text, marked) in numbers
        # 돌아간 자리의 작업을 지우면, 남는 것 가운데 그 앞의 작업으로 옮긴다.
        kept = setdiff(1:feature_number(text, marked), numbers)
        change = isempty(kept) ? Dict("remove" => "model.until") : Dict("set" => "model.until", "value" => TOML.parse(text)["feature"][last(kept)]["id"])
        push!(edits, change)
    end
    return edit_model(project, full, text, edits, input)
end

# 스케치의 자리를 푼다. 파일은 바꾸지 않는다. 치수 이름은 모델 파일에서 찾는다.
function sketch_solve(project::Project, input)
    _, text = model_text(project, input["path"])
    return with_model_errors() do
        model = NuriCAD.model_from_text(text)
        sketch = NuriCAD.read_sketch(input["sketch"], model, "sketch")
        solved = NuriCAD.solve_sketch(sketch; held=get(input, "held", ""))
        names = first.(sketch.points)
        result = record("points_mm" => JsonRecord([name => collect(solved.points[name]) for name in names]),
                        "radii_mm" => JsonRecord([id => solved.radii[id] for id in sort!(collect(keys(solved.radii)))]),
                        "freedom" => solved.freedom, "loose_points" => solved.loose_points, "extra_rules" => solved.extra_rules)
        return push!(result, "outline" => outline_record(sketch, solved))
    end
end

# 돌출하거나 돌릴 수 있는 닫힌 윤곽인지. 그리는 중에는 닫히지 않은 것이 보통이라 오류로 던지지 않는다.
function outline_record(sketch, solved)
    try
        loops = NuriCAD.sketch_loops(sketch, solved)
        return record("ok" => true, "outline_count" => length(loops), "hole_count" => sum(length(inner) for (_, inner) in loops))
    catch exception
        if exception isa NuriCAD.ModelError
            return record("ok" => false, "error" => error_record(operation_error(exception)))
        end
        rethrow()
    end
end

function model_build(project::Project, input)
    full, text = model_text(project, input["path"])
    output = build_output(project, full, input)
    build = with_model_errors(() -> NuriCAD.build_model(full; step_path=output, find_file=imported_file(project)))
    return push!(build_record(project, output, text, build), "warnings" => build.warnings)
end

# 만들 STEP의 경로. 적지 않으면 파일 옆의 같은 이름이다.
function build_output(project::Project, full, input)
    output = project_path(project, get(input, "output", splitext(shown_path(project, full))[1] * ".step"))
    if lowercase(splitext(output)[2]) ∉ (".step", ".stp")
        throw(OperationError("invalid_path", "만들 파일의 이름은 .step으로 끝납니다"; where="output"))
    end
    return output
end

# 만든 STEP의 크기와 면. 모델과 조립품이 함께 쓴다.
build_record(project::Project, output, text, build) =
    record("path" => shown_path(project, output), "model_revision" => revision_of(text), "volume_mm3" => build.volume_mm3,
           "size_mm" => build.upper_mm .- build.lower_mm, "lower_mm" => build.lower_mm, "upper_mm" => build.upper_mm,
           "face_count" => length(build.faces),
           "faces" => [record("number" => number, "name" => face.name, "area_mm2" => face.area_mm2, "center_mm" => face.center_mm)
                       for (number, face) in enumerate(build.faces)])

# 모델이 입체를 만드는지. 읽지 못하는 파일이면 앞에 만든 형상을 보이도록 true다.
function makes_shape(text)
    if is_assembly_text(text)
        return !isempty(tables_named(text, "part"))
    end
    try
        return NuriCAD.has_shape(NuriCAD.model_from_text(text))
    catch exception
        if exception isa NuriCAD.ModelError
            return true
        end
        rethrow()
    end
end
