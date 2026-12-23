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
              "features" => [record("id" => feature["id"], "type" => feature["type"]) for feature in model.features])
    end
    if get(input, "data", false)
        # 검사를 통과하지 못한 파일도 화면에서 고칠 수 있게, 적힌 그대로 준다.
        push!(result, "data" => TOML.parse(text))
    end
    return push!(result, "check" => check, "step" => step_record(project, full))
end

# 모델이 가져오는 STEP의 경로. 프로젝트 폴더 밖의 것은 뺀다. 아직 없는 파일도 넣어서, 화면이 생기기를 기다릴 수 있게 한다.
function imported_paths(project::Project, text)
    return filter(input_files(TOML.parse(text))) do path
        try
            project_path(project, path)
            return true
        catch exception
            if !isa(exception, OperationError)
                rethrow()
            end
            return false
        end
    end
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

# 고치기 하나를 적용하고, 케이스 파일처럼 기록을 남긴다.
function edit_model(project::Project, full, text, edit, input)
    after = edit_toml(text, [edit])
    if after != text
        replace_case(project, full, text, after, get(input, "author", ""), edits_text([edit]))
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
    return edit_model(project, full, text, Dict("set" => "parameters.$(input["name"])", "value" => input["value"]), input)
end

# 작업의 번호 (1부터). 없으면 nothing.
function feature_number(text, id)
    features = get(TOML.parse(text), "feature", Any[])
    return findfirst(feature -> feature isa AbstractDict && get(feature, "id", nothing) == id, features)
end

function feature_set(project::Project, input)
    full, text = model_text(project, input["path"])
    check_revision(text, input["revision"], input["path"])
    feature = input["feature"]
    if !isa(get(feature, "id", nothing), AbstractString)
        throw(OperationError("missing_key", "작업에는 id가 필요합니다"; where="feature.id"))
    end
    number = feature_number(text, feature["id"])
    edit = number === nothing ? Dict("append" => "feature", "value" => feature) : Dict("set" => "feature[$(number)]", "value" => feature)
    return edit_model(project, full, text, edit, input)
end

function feature_remove(project::Project, input)
    full, text = model_text(project, input["path"])
    check_revision(text, input["revision"], input["path"])
    number = feature_number(text, input["id"])
    if number === nothing
        throw(OperationError("not_found", "그 id의 작업이 없습니다"; where="id"))
    end
    return edit_model(project, full, text, Dict("remove" => "feature[$(number)]"), input)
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
        _, inner = NuriCAD.sketch_loops(sketch, solved)
        return record("ok" => true, "hole_count" => length(inner))
    catch exception
        if exception isa NuriCAD.ModelError
            return record("ok" => false, "error" => error_record(operation_error(exception)))
        end
        rethrow()
    end
end

function model_build(project::Project, input)
    full, text = model_text(project, input["path"])
    output = project_path(project, get(input, "output", splitext(shown_path(project, full))[1] * ".step"))
    if lowercase(splitext(output)[2]) ∉ (".step", ".stp")
        throw(OperationError("invalid_path", "만들 파일의 이름은 .step으로 끝납니다"; where="output"))
    end
    build = with_model_errors(() -> NuriCAD.build_model(full; step_path=output, find_file=imported_file(project)))
    return record("path" => shown_path(project, output), "model_revision" => revision_of(text), "volume_mm3" => build.volume_mm3,
                  "size_mm" => build.upper_mm .- build.lower_mm, "lower_mm" => build.lower_mm, "upper_mm" => build.upper_mm,
                  "face_count" => length(build.faces),
                  "faces" => [record("number" => number, "name" => face.name, "area_mm2" => face.area_mm2, "center_mm" => face.center_mm)
                              for (number, face) in enumerate(build.faces)],
                  "warnings" => build.warnings)
end
