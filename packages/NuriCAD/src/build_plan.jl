# 모델의 식을 모두 숫자 (mm)로 바꾸어, 형상 엔진에 넘길 만드는 순서를 정한다.
# 이 꼴에는 엔진의 이름이나 함수가 없다. 그래서 엔진을 바꿔도 모델 파일과 이 파일은 그대로다.

"""
    BuildPlan(name, steps)

형상 엔진에 넘기는 만드는 순서. 단계는 글자, 숫자 (mm), 목록으로만 된 표다.

- 공통: `id`, `type`.
- `sketch`: `plane`과 `offset_mm` 또는 `face`. 이 평면을 뒤의 작업이 `sketch` (id)로 쓴다.
- `extrude`: `operation` (`"new"`, `"add"`, `"cut"`), `plane`과 `offset_mm` 또는 `face` 또는 `sketch`, `edges` 또는 `circle` 또는 `ellipse`, 구멍이 있으면 `inner` (같은 꼴의 목록),
  면의 테두리를 밀면 이것들 대신 `outline`, `direction`, `distance_mm` (끝까지면 `through = true`), 비틀면 `twist_deg`와 `twist_at_mm`.
  만나는 데까지 밀면 `through = true`와 `until` (`"next"`나 면 이름). 윤곽을 띄우면 `widen_mm`, 테두리의 띠만 쓰면 `band_mm`이고, 둘 다 `sharp_corners`가 함께 있다.
- `split`: `plane`과 `offset_mm` 또는 `face`, 남길 쪽 `keep`.
- `plane`: `extrude`와 같은 자리나 지나는 세 점 `points_mm`, 띄우는 거리 `lift_mm`, 돌리면 `axis`, `through_mm`, `angle_deg`. 뒤의 작업이 `face`에 이 `id`를 쓴다.
- `loft`: `operation`, `sections` (스케치마다 `sketch`와 `edges` 또는 `circle`), `smooth`.
- `sweep`: `operation`, `sketch`와 윤곽, `path` (`sketch`, `start_mm`, `edges`) 또는 `helix`.
- `draft`: `faces`, `from`, `angle_deg`. `text`: `text`, `at_mm`, `size_mm`, `depth_mm`, `turn_deg`, `font`, `bold`.
- 윤곽의 변 (`edges`): `to`, 있으면 `through` (원호), `center_mm`와 `radii_mm` (타원), `spline_mm` (지날 점), `bezier_mm`와 `weights`.
- `hole`: `face`, `centers_mm` 또는 `inset_mm` (면의 모퉁이에서 들어온 거리), `radius_mm`, `depth_mm` (끝까지면 `through = true`), 있으면 `seat_radius_mm`와 `seat_depth_mm`, `sink_radius_mm`와 `sink_depth_mm`.
- `revolve`: `extrude`와 같은 스케치, `axis`, `axis_at_mm`, `angle_deg`, `direction`.
- `fillet`, `chamfer`: `between`, `around`, `size_mm`.
- `shell`: `open` (비어 있으면 닫힌 채로), `thickness_mm`, `outside`, `round_corners`.
- `import`: `path` (절대 경로). `build_model`이 `faces` (면 번호 순서의 넓이와 중심)를 더한다.
- `remove`: `faces`.
- `inner_space`: `openings` (비어 있으면 엔진이 찾는다).
- `pattern`: `features`, `count`, `move_mm` 또는 `axis`와 `center_mm`와 `angle_deg`.
- `mirror`: `plane`과 `offset_mm` 또는 `face`, `features` (비어 있으면 형상 전체).
"""
struct BuildPlan
    name::String
    steps::Vector{Dict{String, Any}}
end

"""
    plan_model(model; find_file=find_step_file) -> BuildPlan

모든 치수를 계산하고 검사한다. 형상 엔진이 없어도 된다.
`find_file`은 모델에 적힌 STEP의 경로를 절대 경로로 바꾸는 함수다.
"""
function plan_model(model::CadModel; find_file=find_step_file)
    steps = Dict{String, Any}[]
    for feature in active_features(model)
        step = plan_feature(Val(Symbol(feature["type"])), feature, model, !has_shape(steps))
        step["id"] = feature["id"]
        step["type"] = feature["type"]
        if step["type"] == "import"
            step["path"] = find_file(step["path"], place(feature, "step"))
        end
        push!(steps, step)
    end
    return BuildPlan(model.name, steps)
end

# 끄지 않은 작업 가운데, `until`까지의 것
function active_features(model::CadModel)
    last_number = isempty(model.until) ? length(model.features) : findfirst(feature -> feature["id"] == model.until, model.features)
    return filter(feature -> !get(feature, "off", false), model.features[1:last_number])
end

const SOLID_TYPES = ("extrude", "revolve", "loft", "sweep", "text", "import")

# 입체를 만드는 작업이 있는지
has_shape(steps::AbstractVector) = any(step -> step["type"] in SOLID_TYPES, steps)

"""
    has_shape(model) -> Bool

모델이 입체를 만드는지. 비어 있거나 스케치만 있으면 `false`다.
"""
has_shape(model::CadModel) = has_shape(active_features(model))

"""
    feature_uses(feature) -> Vector{String}

작업이 기대는 앞 작업의 `id`: `profile`, `profiles`, `features`에 적은 것과, 쓰는 면을 만든 작업 (면 이름의 첫 마디).
"""
function feature_uses(feature::AbstractDict)
    uses = String[]
    names(value) = value isa AbstractString ? [value] : value isa AbstractVector ? reduce(vcat, names.(value); init=String[]) : String[]
    for key in ("profile", "profiles", "path", "features")
        append!(uses, names(get(feature, key, nothing)))
    end
    for key in ("face", "faces", "open", "openings", "between", "around", "from", "outline", "until")
        append!(uses, [first(split(name, '.')) for name in names(get(feature, key, nothing))])
    end
    return unique!(uses)
end

"""
    feature_users(features, id) -> Vector{String}

`id`의 작업이 없으면 만들 수 없는 뒤 작업의 `id`. 기대는 작업에 다시 기대는 것도 넣는다.
"""
function feature_users(features::AbstractVector, id::AbstractString)
    gone = Set([String(id)])
    users = String[]
    for feature in features
        if any(in(gone), feature_uses(feature))
            push!(gone, feature["id"])
            push!(users, feature["id"])
        end
    end
    return users
end

# 이름이 name이고 feature보다 앞에 있는 작업. 없거나 꺼졌으면 오류다.
function earlier_feature(name, feature, model::CadModel, where::AbstractString)
    position = findfirst(entry -> entry["id"] == feature["id"], model.features)
    earlier = filter(entry -> !get(entry, "off", false), model.features[1:(position - 1)])
    index = findfirst(entry -> entry["id"] == name, earlier)
    if index === nothing
        is_off = any(entry -> entry["id"] == name && get(entry, "off", false), model.features)
        throw(ModelError("no_feature", is_off ? "the feature $(repr(name)) is off" : "no earlier feature is named $(repr(name))"; where=where,
                         hint="Available: $(join([entry["id"] for entry in earlier], ", "))"))
    end
    return earlier[index]
end

"""
    find_step_file(path, where) -> String

지금 폴더에서 본 STEP 파일의 절대 경로. 없으면 `where`의 자리를 담은 `ModelError`를 던진다.
"""
function find_step_file(path::AbstractString, where::AbstractString)
    if !isfile(path)
        throw(ModelError("no_file", "no STEP file at $(repr(path))"; where=where, hint="The path starts at the project folder ($(pwd()))."))
    end
    return abspath(path)
end

place(feature, key) = "feature.$(feature["id"]).$(key)"

function parameter_lookup(model::CadModel, where::AbstractString)
    return function (name)
        if !haskey(model.parameters, name)
            throw(ModelError("unknown_parameter", "no parameter is named $(repr(name))"; where=where,
                             hint="Available: $(join(sort(collect(keys(model.parameters))), ", "))"))
        end
        return model.parameters[name]
    end
end

# 길이 (mm). 단위가 없는 숫자는 0만 받는다.
function length_mm(value, model::CadModel, where::AbstractString)
    quantity = evaluate_expression(value, parameter_lookup(model, where); where=where)
    is_plain_zero = quantity.power == 0 && quantity.value == 0
    if quantity.power != 1 && !is_plain_zero
        throw(ModelError("missing_unit", "$(repr(value)) is not a length"; where=where,
                         hint="Add a unit, for example \"80 mm\"."))
    end
    return quantity.value
end

# 단위가 없는 숫자 (각도, 개수)
function plain_number(value, model::CadModel, where::AbstractString)
    quantity = evaluate_expression(value, parameter_lookup(model, where); where=where)
    if quantity.power != 0
        throw(ModelError("bad_value", "$(repr(value)) must be a number without a unit"; where=where))
    end
    return quantity.value
end

function positive_length_mm(value, model::CadModel, where::AbstractString)
    result = length_mm(value, model, where)
    if result <= 0
        throw(ModelError("not_positive", "$(repr(value)) = $(result) mm must be larger than 0"; where=where))
    end
    return result
end

function point_mm(value, model::CadModel, where::AbstractString)
    if !isa(value, AbstractVector) || length(value) != 2
        throw(ModelError("bad_value", "expected two lengths [a, b], got $(repr(value))"; where=where))
    end
    return [length_mm(value[1], model, where), length_mm(value[2], model, where)]
end

function face_name(value, where::AbstractString)
    if !isa(value, AbstractString) || isempty(value)
        throw(ModelError("bad_value", "expected a face name, got $(repr(value))"; where=where))
    end
    return String(value)
end

function required_table(value, allowed, where::AbstractString)
    if !isa(value, AbstractDict)
        throw(ModelError("bad_value", "expected a table, got $(repr(value))"; where=where))
    end
    check_keys(value, allowed, where)
    return value
end

function required_entry(table::AbstractDict, key::AbstractString, where::AbstractString)
    if !haskey(table, key)
        throw(ModelError("missing_key", "needs $(repr(key))"; where="$(where).$(key)"))
    end
    return table[key]
end

# "through" 또는 길이를 단계에 적는다.
function add_depth!(step, value, key::AbstractString, model::CadModel, where::AbstractString)
    if value == "through"
        step["through"] = true
    else
        step["through"] = false
        step[key] = positive_length_mm(value, model, where)
    end
    return step
end

function plan_feature(::Val{:sketch}, feature, model::CadModel, is_first::Bool)
    step = add_sketch_plane!(Dict{String, Any}(), feature, model, is_first)
    if haskey(feature, "sketch") && !any(haskey(feature, key) for key in ("lines", "rectangle", "circle", "ellipse"))
        # 윤곽이 닫혔는지는 쓰는 작업이 본다. 여기서는 조건이 서로 맞는지만 본다.
        solve_sketch(read_sketch(feature["sketch"], model, place(feature, "sketch")))
    else
        add_profile!(Dict{String, Any}(), feature, model)
    end
    return step
end

function plan_feature(::Val{:extrude}, feature, model::CadModel, is_first::Bool)
    step = plan_sketch(feature, model, is_first)
    add_reach!(step, feature, model, is_first)
    add_moved_outline!(step, feature, model)
    twist = plain_number(get(feature, "twist", 0), model, place(feature, "twist"))
    if twist != 0
        if haskey(step, "outline")
            throw(ModelError("bad_value", "a twist needs a sketched profile"; where=place(feature, "twist")))
        end
        if step["through"]
            throw(ModelError("bad_value", "a twist needs a length as `distance`"; where=place(feature, "distance")))
        end
        reject_others(step, place(feature, "twist"))
        step["twist_deg"] = twist
        step["twist_at_mm"] = point_mm(get(feature, "twist_at", [0, 0]), model, place(feature, "twist_at"))
    end
    return step
end

# 윤곽을 띄우거나 (`widen`), 바깥 테두리의 띠만 쓴다 (`band`). `widen`은 0이어도 된다.
function add_moved_outline!(step, feature, model::CadModel)
    corners = get(feature, "widen_corners", "round")
    if corners ∉ ("round", "sharp")
        throw(ModelError("bad_value", "widen_corners must be \"round\" or \"sharp\", got $(repr(corners))"; where=place(feature, "widen_corners")))
    end
    if haskey(feature, "widen_corners") && !haskey(feature, "widen") && !haskey(feature, "band")
        throw(ModelError("missing_key", "`widen_corners` needs `widen` or `band`"; where=place(feature, "widen")))
    end
    widen_mm = haskey(feature, "widen") ? length_mm(feature["widen"], model, place(feature, "widen")) : 0.0
    if widen_mm != 0
        step["widen_mm"] = widen_mm
        step["sharp_corners"] = corners == "sharp"
    end
    if haskey(feature, "band")
        step["band_mm"] = length_mm(feature["band"], model, place(feature, "band"))
        step["sharp_corners"] = corners == "sharp"
        if step["band_mm"] == 0
            throw(ModelError("bad_value", "the band has no width"; where=place(feature, "band")))
        end
    end
    return step
end

# 어디까지 미는지: 길이, 끝까지, 다음 면까지 (`distance`), 또는 고른 면까지 (`until`)
function add_reach!(step, feature, model::CadModel, is_first::Bool)
    if haskey(feature, "distance") == haskey(feature, "until")
        throw(ModelError("missing_key", "give exactly one of `distance` and `until`"; where=place(feature, "distance")))
    end
    distance = get(feature, "distance", nothing)
    if distance == "through" && step["operation"] ∉ ("cut", "common")
        throw(ModelError("bad_value", "only a cut can use \"through\""; where=place(feature, "distance")))
    end
    if haskey(feature, "distance") && distance != "next"
        return add_depth!(step, distance, "distance_mm", model, place(feature, "distance"))
    end
    where = place(feature, haskey(feature, "until") ? "until" : "distance")
    if is_first
        throw(ModelError("first_feature", "the first feature needs a length, because there is no face yet"; where=where))
    end
    if step["direction"] == "both"
        throw(ModelError("bad_value", "this extrusion goes one way, not \"both\""; where=place(feature, "direction")))
    end
    if step["operation"] == "common"
        throw(ModelError("bad_value", "give a length or \"through\" to keep the common part"; where=where))
    end
    step["through"] = true
    step["until"] = haskey(feature, "until") ? face_name(feature["until"], where) : "next"
    return step
end

function plan_feature(::Val{:split}, feature, model::CadModel, is_first::Bool)
    reject_first(feature, is_first)
    step = add_sketch_plane!(Dict{String, Any}(), feature, model, is_first)
    choices = haskey(step, "plane") ? ("positive", "negative") : ("inward", "outward")
    step["keep"] = get(feature, "keep", choices[1])
    if step["keep"] ∉ choices
        throw(ModelError("bad_value", "keep must be $(join(repr.(choices), " or ")), got $(repr(step["keep"]))"; where=place(feature, "keep")))
    end
    return step
end

const PLANE_AXIS_NAMES = Dict("xy" => ("x", "y"), "xz" => ("x", "z"), "yz" => ("y", "z"))

function plan_feature(::Val{:revolve}, feature, model::CadModel, is_first::Bool)
    step = plan_sketch(feature, model, is_first)
    # 면 위의 스케치이면 면의 방향을 엔진이 알므로, 축은 엔진이 확인한다.
    axes = (haskey(step, "plane") ? PLANE_AXIS_NAMES[step["plane"]] : ("x", "y", "z"))..., "across", "up"
    if feature["axis"] ∉ axes
        throw(ModelError("bad_value", "axis must be $(join(repr.(axes), " or ")), because the axis must be in the plane of the sketch";
                         where=place(feature, "axis")))
    end
    angle = plain_number(get(feature, "angle", 360), model, place(feature, "angle"))
    if angle <= 0 || angle > 360
        throw(ModelError("bad_value", "angle must be larger than 0 and at most 360 degrees, got $(angle)"; where=place(feature, "angle")))
    end
    step["axis"] = feature["axis"]
    step["axis_at_mm"] = length_mm(get(feature, "axis_at", 0), model, place(feature, "axis_at"))
    step["angle_deg"] = Float64(angle)
    return step
end

# 돌출과 회전의 공통 부분: 더하기와 파내기, 스케치 평면, 윤곽
function plan_sketch(feature, model::CadModel, is_first::Bool)
    step = add_operation!(Dict{String, Any}(), feature, is_first)
    if haskey(feature, "profile")
        return add_drawn_profile!(step, feature, model, is_first)
    elseif haskey(feature, "outline")
        reject_first(feature, is_first)
        reject_keys(feature, PLACED_PROFILE_KEYS, "outline")
        step["outline"] = face_name(feature["outline"], place(feature, "outline"))
        return add_direction!(step, feature)
    end
    add_sketch_plane!(step, feature, model, is_first)
    add_direction!(step, feature)
    return add_profile!(step, feature, model)
end

# 살을 더하는지 파내는지. 첫 입체는 새로 만든다.
function add_operation!(step, feature, is_first::Bool)
    operation = get(feature, "operation", "add")
    if operation ∉ ("add", "cut", "common") || (operation == "common" && feature["type"] == "text")
        throw(ModelError("bad_value", "operation must be \"add\", \"cut\" or \"common\", got $(repr(operation))"; where=place(feature, "operation")))
    end
    if is_first && operation != "add"
        throw(ModelError("first_feature", "the first feature must add material"; where=place(feature, "operation")))
    end
    step["operation"] = is_first ? "new" : operation
    return step
end

function plan_feature(::Val{:loft}, feature, model::CadModel, is_first::Bool)
    where = place(feature, "profiles")
    names = feature["profiles"]
    if !isa(names, AbstractVector) || length(names) < 2 || !allunique(names)
        throw(ModelError("bad_value", "`profiles` needs two or more different sketch ids"; where=where))
    end
    step = add_operation!(Dict{String, Any}(), feature, is_first)
    sections = Dict{String, Any}[]
    for name in names
        source = earlier_sketch(name, feature, model, where)
        section = add_profile!(Dict{String, Any}("sketch" => name), source, model)
        reject_others(section, where)
        if !isempty(pop!(section, "inner", []))
            throw(ModelError("loft_profile", "the sketch $(repr(name)) has a hole"; where=where,
                             hint="Loft the outer outlines first. Then cut with a second loft, or use a shell."))
        end
        push!(sections, section)
    end
    step["sections"] = sections
    step["smooth"] = flag_value(feature, "smooth")
    return step
end

function flag_value(feature, key::AbstractString)
    value = get(feature, key, false)
    if !isa(value, Bool)
        throw(ModelError("bad_value", "`$(key)` must be true or false"; where=place(feature, key)))
    end
    return value
end

function plan_feature(::Val{:sweep}, feature, model::CadModel, is_first::Bool)
    step = add_operation!(Dict{String, Any}(), feature, is_first)
    source = earlier_sketch(feature["profile"], feature, model, place(feature, "profile"))
    add_profile!(step, source, model)
    reject_others(step, place(feature, "profile"))
    step["sketch"] = source["id"]
    if haskey(feature, "path") == haskey(feature, "helix")
        throw(ModelError("sweep_path", "give exactly one of `path` and `helix`"; where=place(feature, "path")))
    end
    if haskey(feature, "helix")
        step["helix"] = helix_table(feature["helix"], model, place(feature, "helix"))
        return step
    end
    where = place(feature, "path")
    drawn = earlier_sketch(feature["path"], feature, model, where)
    if !haskey(drawn, "sketch")
        throw(ModelError("sweep_path", "$(repr(drawn["id"])) is a closed outline, not a path"; where=where,
                         hint="Draw the path with points and edges in `sketch`."))
    end
    sketch = read_sketch(drawn["sketch"], model, place(drawn, "sketch"))
    step["path"] = sketch_path(sketch, solve_sketch(sketch))
    step["path"]["sketch"] = drawn["id"]
    return step
end

function helix_table(value, model::CadModel, where::AbstractString)
    table = required_table(value, ("radius", "pitch", "height", "axis", "center", "start", "from", "left"), where)
    axis = get(table, "axis", "z")
    if axis ∉ ("x", "y", "z")
        throw(ModelError("bad_value", "axis must be \"x\", \"y\" or \"z\", got $(repr(axis))"; where="$(where).axis"))
    end
    left = get(table, "left", false)
    if !isa(left, Bool)
        throw(ModelError("bad_value", "`left` must be true or false"; where="$(where).left"))
    end
    size(key) = positive_length_mm(required_entry(table, key, where), model, "$(where).$(key)")
    return Dict{String, Any}("radius_mm" => size("radius"), "pitch_mm" => size("pitch"), "height_mm" => size("height"), "axis" => axis, "left" => left,
                             "center_mm" => point_mm(get(table, "center", [0, 0]), model, "$(where).center"),
                             "start_mm" => length_mm(get(table, "start", 0), model, "$(where).start"),
                             "from_deg" => Float64(plain_number(get(table, "from", 0), model, "$(where).from")))
end

function point3_mm(value, model::CadModel, where::AbstractString)
    if !isa(value, AbstractVector) || length(value) != 3
        throw(ModelError("bad_value", "expected three lengths [x, y, z], got $(repr(value))"; where=where))
    end
    return [length_mm(entry, model, where) for entry in value]
end

const STRAIGHT_LINE_SINE = 1e-6  # 세 점이 이보다 곧게 놓이면 한 직선으로 본다

function plane_through_points(feature, model::CadModel)
    where = place(feature, "points")
    if haskey(feature, "plane") || haskey(feature, "face")
        throw(ModelError("sketch_plane", "give exactly one of `plane`, `face` and `points`"; where=where))
    end
    points = feature["points"]
    if !isa(points, AbstractVector) || length(points) != 3
        throw(ModelError("bad_value", "a plane goes through three points [[x, y, z], [x, y, z], [x, y, z]]"; where=where))
    end
    places = [point3_mm(point, model, "$(where)[$(number)]") for (number, point) in enumerate(points)]
    first_side, second_side = places[2] - places[1], places[3] - places[1]
    if norm(cross(first_side, second_side)) <= STRAIGHT_LINE_SINE * norm(first_side) * norm(second_side)
        throw(ModelError("bad_value", "the three points lie on one line, so they do not give one plane"; where=where))
    end
    return Dict{String, Any}("points_mm" => places)
end

function plan_feature(::Val{:plane}, feature, model::CadModel, is_first::Bool)
    # 띄우는 거리는 `plane`과 `face`에 모두 쓰므로 따로 읽는다.
    base = filter(entry -> first(entry) != "offset", feature)
    step = haskey(feature, "points") ? plane_through_points(base, model) : add_sketch_plane!(Dict{String, Any}(), base, model, is_first)
    step["lift_mm"] = length_mm(get(feature, "offset", 0), model, place(feature, "offset"))
    if haskey(feature, "axis") != haskey(feature, "angle") || (haskey(feature, "through") && !haskey(feature, "axis"))
        throw(ModelError("missing_key", "`axis` and `angle` go together"; where=place(feature, haskey(feature, "axis") ? "angle" : "axis")))
    end
    if haskey(feature, "axis")
        if feature["axis"] ∉ ("x", "y", "z")
            throw(ModelError("bad_value", "axis must be \"x\", \"y\" or \"z\", got $(repr(feature["axis"]))"; where=place(feature, "axis")))
        end
        step["axis"] = feature["axis"]
        step["through_mm"] = point3_mm(get(feature, "through", [0, 0, 0]), model, place(feature, "through"))
        step["angle_deg"] = Float64(plain_number(feature["angle"], model, place(feature, "angle")))
    end
    return step
end

function plan_feature(::Val{:draft}, feature, model::CadModel, is_first::Bool)
    reject_first(feature, is_first)
    where = place(feature, "faces")
    if !isa(feature["faces"], AbstractVector) || isempty(feature["faces"])
        throw(ModelError("bad_value", "`faces` needs a list of face names"; where=where))
    end
    angle = plain_number(feature["angle"], model, place(feature, "angle"))
    if angle == 0 || abs(angle) >= 80
        throw(ModelError("bad_value", "angle must be between 0 and 80 degrees, got $(angle)"; where=place(feature, "angle")))
    end
    return Dict{String, Any}("faces" => String[face_name(entry, where) for entry in feature["faces"]],
                             "from" => face_name(feature["from"], place(feature, "from")), "angle_deg" => Float64(angle))
end

function plan_feature(::Val{:text}, feature, model::CadModel, is_first::Bool)
    step = add_operation!(Dict{String, Any}(), feature, is_first)
    add_sketch_plane!(step, feature, model, is_first)
    for key in ("text", "font")
        value = get(feature, key, "sans-serif")
        if !isa(value, AbstractString) || isempty(strip(value))
            throw(ModelError("bad_value", "`$(key)` needs some letters"; where=place(feature, key)))
        end
        step[key] = String(value)
    end
    step["at_mm"] = point_mm(feature["at"], model, place(feature, "at"))
    step["size_mm"] = positive_length_mm(feature["size"], model, place(feature, "size"))
    step["depth_mm"] = positive_length_mm(feature["depth"], model, place(feature, "depth"))
    step["turn_deg"] = Float64(plain_number(get(feature, "turn", 0), model, place(feature, "turn")))
    step["bold"] = flag_value(feature, "bold")
    return step
end

function earlier_sketch(name, feature, model::CadModel, where::AbstractString)
    source = earlier_feature(name, feature, model, where)
    if source["type"] != "sketch"
        throw(ModelError("bad_source", "$(repr(source["id"])) is not a sketch"; where=where))
    end
    return source
end

const PLACED_PROFILE_KEYS = ("plane", "offset", "face", "lines", "rectangle", "circle", "ellipse", "sketch")

# user와 함께 쓸 수 없는 키가 있으면 오류다.
# 잇기, 길 따라 밀기, 비틀기는 떨어진 윤곽을 한 번에 다루지 못한다.
function reject_others(step, where::AbstractString)
    if haskey(step, "others")
        throw(ModelError("many_outlines", "the sketch has outlines beside each other"; where=where, hint="Use one sketch for each outline."))
    end
    return nothing
end

function reject_keys(feature, keys, user::AbstractString)
    for key in keys
        if haskey(feature, key)
            throw(ModelError("profile", "`$(key)` does not work with `$(user)`"; where=place(feature, key)))
        end
    end
end

# 윤곽과 평면을 앞의 `sketch` 작업에서 가져온다.
function add_drawn_profile!(step, feature, model::CadModel, is_first::Bool)
    reject_keys(feature, (PLACED_PROFILE_KEYS..., "outline"), "profile")
    where = place(feature, "profile")
    source = earlier_sketch(feature["profile"], feature, model, where)
    add_sketch_plane!(step, source, model, is_first)
    add_direction!(step, feature)
    add_profile!(step, source, model)
    # 스케치를 그린 때의 평면을 쓴다. 그 뒤에 면이 바뀌어도 자리가 같다.
    delete!(step, "face")
    step["sketch"] = source["id"]
    return step
end

# name이 앞에 있는 `plane` 작업의 id인지
function is_plane_feature(name, feature, model::CadModel)
    position = findfirst(entry -> entry["id"] == feature["id"], model.features)
    return any(entry -> entry["id"] == name && entry["type"] == "plane" && !get(entry, "off", false), model.features[1:(position - 1)])
end

function add_sketch_plane!(step, feature, model::CadModel, is_first::Bool)
    if haskey(feature, "plane") == haskey(feature, "face")
        throw(ModelError("sketch_plane", "give exactly one of `plane` and `face`"; where=place(feature, "plane")))
    end
    if haskey(feature, "plane")
        if feature["plane"] ∉ ("xy", "xz", "yz")
            throw(ModelError("bad_value", "plane must be \"xy\", \"xz\" or \"yz\", got $(repr(feature["plane"]))"; where=place(feature, "plane")))
        end
        step["plane"] = feature["plane"]
        step["offset_mm"] = length_mm(get(feature, "offset", 0), model, place(feature, "offset"))
    else
        if is_first && !is_plane_feature(feature["face"], feature, model)
            throw(ModelError("first_feature", "the first feature needs `plane`, because there is no face yet"; where=place(feature, "face")))
        end
        if haskey(feature, "offset")
            throw(ModelError("bad_value", "`offset` works only with `plane`"; where=place(feature, "offset")))
        end
        step["face"] = face_name(feature["face"], place(feature, "face"))
    end
    return step
end

# 평면의 돌출과 모든 회전은 축의 + 방향이 기준이고, 면의 돌출은 부품의 바깥이 기준이다.
function add_direction!(step, feature)
    follows_axis = haskey(step, "plane") || feature["type"] == "revolve"
    choices = follows_axis ? ("positive", "negative", "both") : ("outward", "inward", "both")
    automatic = follows_axis ? "positive" : step["operation"] == "cut" ? "inward" : "outward"
    direction = get(feature, "direction", "auto")
    if haskey(step, "outline") && direction == "both"
        throw(ModelError("bad_value", "`outline` goes one way: \"outward\" or \"inward\""; where=place(feature, "direction")))
    end
    if direction != "auto" && direction ∉ choices
        throw(ModelError("bad_value", "direction must be one of $(join(choices, ", ")), got $(repr(direction))"; where=place(feature, "direction")))
    end
    step["direction"] = direction == "auto" ? automatic : direction
    return step
end

# 윤곽: 선과 원호의 목록 (`edges`), 원 (`circle`), 또는 타원 (`ellipse`). 스케치이면 안쪽 윤곽의 목록 (`inner`)과, 떨어진 윤곽의 목록 (`others`)도 있다.
function add_profile!(step, feature, model::CadModel)
    given = filter(key -> haskey(feature, key), ["lines", "rectangle", "circle", "ellipse", "sketch"])
    if length(given) != 1
        throw(ModelError("profile", "give exactly one of `lines`, `rectangle`, `circle`, `ellipse` and `sketch`"; where=place(feature, "lines")))
    end
    where = place(feature, given[1])
    if given[1] == "lines"
        step["edges"] = profile_edges(feature["lines"], model, where)
    elseif given[1] == "rectangle"
        table = required_table(feature["rectangle"], ("corner", "size"), where)
        corner = point_mm(required_entry(table, "corner", where), model, "$(where).corner")
        size = point_mm(required_entry(table, "size", where), model, "$(where).size")
        if minimum(size) <= 0
            throw(ModelError("not_positive", "size must be larger than 0, got $(size) mm"; where="$(where).size"))
        end
        far = corner .+ size
        step["edges"] = [Dict{String, Any}("id" => "bottom", "to" => [far[1], corner[2]]),
                         Dict{String, Any}("id" => "right", "to" => [far[1], far[2]]),
                         Dict{String, Any}("id" => "top", "to" => [corner[1], far[2]]),
                         Dict{String, Any}("id" => "left", "to" => [corner[1], corner[2]])]
    elseif given[1] == "sketch"
        sketch = read_sketch(feature["sketch"], model, where)
        (outer, inner), others... = sketch_loops(sketch, solve_sketch(sketch))
        merge!(step, outer)
        step["inner"] = inner
        if !isempty(others)
            step["others"] = [merge(loop, Dict{String, Any}("inner" => holes)) for (loop, holes) in others]
        end
    elseif given[1] == "ellipse"
        table = required_table(feature["ellipse"], ("center", "size"), where)
        center = point_mm(required_entry(table, "center", where), model, "$(where).center")
        size = point_mm(required_entry(table, "size", where), model, "$(where).size")
        if minimum(size) <= 0
            throw(ModelError("not_positive", "size must be larger than 0, got $(size) mm"; where="$(where).size"))
        end
        step["ellipse"] = Dict{String, Any}("id" => "round", "center_mm" => center, "radii_mm" => size ./ 2)
    else
        table = required_table(feature["circle"], ("center", "diameter"), where)
        center = point_mm(required_entry(table, "center", where), model, "$(where).center")
        diameter = positive_length_mm(required_entry(table, "diameter", where), model, "$(where).diameter")
        step["circle"] = Dict{String, Any}("id" => "round", "center_mm" => center, "radius_mm" => diameter / 2)
    end
    return step
end

function profile_edges(lines, model::CadModel, where::AbstractString)
    has_formula = lines isa AbstractVector && any(line -> line isa AbstractDict && haskey(line, "formula"), lines)
    if !isa(lines, AbstractVector) || length(lines) < (has_formula ? 1 : 2)
        throw(ModelError("profile", "`lines` needs at least two entries"; where=where))
    end
    edges = Dict{String, Any}[]
    formula_starts = Tuple{Int, Vector{Float64}, String}[] # 식으로 정한 곡선의 (첫 변의 번호, 시작점, 자리)
    for (number, line) in enumerate(lines)
        line_where = "$(where).$(number)"
        table = required_table(line, ("id", "to", "through", "ellipse", "spline", "bezier", "weights", "formula", "range", "corners"), line_where)
        id = check_id(get(table, "id", nothing), "$(line_where).id")
        if haskey(table, "formula") || haskey(table, "range") || haskey(table, "corners")
            start, pieces = formula_edges(id, table, model, line_where)
            repeated = findfirst(piece -> any(edge -> edge["id"] == piece["id"], edges), pieces)
            if repeated !== nothing
                throw(ModelError("duplicate_id", "two lines are named $(repr(pieces[repeated]["id"]))"; where="$(line_where).id"))
            end
            push!(formula_starts, (length(edges) + 1, start, line_where))
            append!(edges, pieces)
            continue
        end
        if any(edge -> edge["id"] == id, edges)
            throw(ModelError("duplicate_id", "two lines are named $(repr(id))"; where="$(line_where).id"))
        end
        edge = Dict{String, Any}("id" => id, "to" => point_mm(required_entry(table, "to", line_where), model, "$(line_where).to"))
        if count(key -> haskey(table, key), ("through", "ellipse", "spline", "bezier")) > 1
            throw(ModelError("bad_value", "give only one of `through`, `ellipse`, `spline` and `bezier`"; where=line_where))
        end
        add_curve!(edge, table, model, line_where)
        if haskey(table, "through")
            edge["through"] = point_mm(table["through"], model, "$(line_where).through")
        end
        if haskey(table, "ellipse")
            edge["center_mm"] = point_mm(table["ellipse"], model, "$(line_where).ellipse")
        end
        push!(edges, edge)
    end
    for (number, start, line_where) in formula_starts
        before = edges[mod1(number - 1, length(edges))]["to"]
        gap = distance2(before, start)
        if gap > FORMULA_GAP_MM
            throw(ModelError("open_profile", "the formula starts at $(start) mm, but the line before it ends at $(before) mm"; where="$(line_where).formula",
                             hint="End the line before it at the start of the formula."))
        end
    end
    # 타원의 호는 앞 선의 끝에서 시작하므로, 끝점을 모두 안 뒤에 반지름을 구한다.
    for (number, edge) in enumerate(edges)
        if haskey(edge, "center_mm")
            from = edges[mod1(number - 1, length(edges))]["to"]
            edge["radii_mm"] = ellipse_radii(from .- edge["center_mm"], edge["to"] .- edge["center_mm"], "$(where).$(number).ellipse")
        end
    end
    return edges
end

# 매끈한 곡선 (`spline`: 지날 점)이나 베지에 곡선 (`bezier`: 조절점, `weights`: 두 끝을 포함한 무게)
function add_curve!(edge, table, model::CadModel, where::AbstractString)
    for key in ("spline", "bezier")
        if !haskey(table, key)
            continue
        end
        points = table[key]
        if !isa(points, AbstractVector) || isempty(points)
            throw(ModelError("bad_value", "`$(key)` needs a list of points [[a, b], ...]"; where="$(where).$(key)"))
        end
        edge["$(key)_mm"] = [point_mm(point, model, "$(where).$(key).$(number)") for (number, point) in enumerate(points)]
    end
    if haskey(table, "weights") && !haskey(table, "bezier")
        throw(ModelError("missing_key", "`weights` needs `bezier`"; where="$(where).bezier"))
    end
    if haskey(table, "bezier")
        point_count = length(edge["bezier_mm"]) + 2
        weights = get(table, "weights", ones(point_count))
        if !isa(weights, AbstractVector) || length(weights) != point_count || !all(weight -> weight isa Real && weight > 0, weights)
            throw(ModelError("bad_value", "`weights` needs $(point_count) numbers larger than 0, one for each point and both ends"; where="$(where).weights"))
        end
        edge["weights"] = Float64.(weights)
    end
    return edge
end

# 축이 가로와 세로인 타원이 중심에서 본 두 점 p, q를 지난다.
#   x² / a² + y² / b² = 1에 두 점을 넣으면 1/a²과 1/b²의 연립 방정식이다.
function ellipse_radii(p, q, where::AbstractString)
    determinant = p[1]^2 * q[2]^2 - q[1]^2 * p[2]^2
    # 두 점의 가로, 세로 비가 같으면 타원이 하나로 정해지지 않는다. 비교하는 값의 크기로 나눠 단위와 상관없게 본다.
    scale = sum(abs2, p) * sum(abs2, q)
    if abs(determinant) <= 1e-9 * scale
        throw(ModelError("bad_arc", "these end points do not give one ellipse"; where=where,
                         hint="Use an arc from an end of one axis to an end of the other axis."))
    end
    inverse_a2 = (q[2]^2 - p[2]^2) / determinant
    inverse_b2 = (p[1]^2 - q[1]^2) / determinant
    if inverse_a2 <= 0 || inverse_b2 <= 0
        throw(ModelError("bad_arc", "no ellipse with this center passes through both end points"; where=where))
    end
    return [1 / sqrt(inverse_a2), 1 / sqrt(inverse_b2)]
end

function plan_feature(::Val{:hole}, feature, model::CadModel, is_first::Bool)
    reject_first(feature, is_first)
    if haskey(feature, "at") == haskey(feature, "inset")
        throw(ModelError("missing_key", "give exactly one of `at` and `inset`"; where=place(feature, "at")))
    end
    step = Dict{String, Any}("face" => face_name(feature["face"], place(feature, "face")),
                             "radius_mm" => positive_length_mm(feature["diameter"], model, place(feature, "diameter")) / 2)
    if haskey(feature, "inset")
        step["inset_mm"] = positive_length_mm(feature["inset"], model, place(feature, "inset"))
    else
        centers = feature["at"]
        if !isa(centers, AbstractVector) || isempty(centers)
            throw(ModelError("bad_value", "`at` needs a list of centers [[a, b], ...]"; where=place(feature, "at")))
        end
        step["centers_mm"] = [point_mm(center, model, "$(place(feature, "at")).$(number)") for (number, center) in enumerate(centers)]
    end
    add_head_room!(step, feature, model)
    return add_depth!(step, get(feature, "depth", "through"), "depth_mm", model, place(feature, "depth"))
end

# 볼트 머리의 자리 (counterbore)와 접시머리의 자리 (countersink)
function add_head_room!(step, feature, model::CadModel)
    has_seat, has_sink = haskey(feature, "counterbore"), haskey(feature, "countersink")
    if has_seat != haskey(feature, "counterbore_depth")
        throw(ModelError("missing_key", "`counterbore` and `counterbore_depth` go together"; where=place(feature, has_seat ? "counterbore_depth" : "counterbore")))
    end
    if has_seat && has_sink
        throw(ModelError("bad_value", "give only one of `counterbore` and `countersink`"; where=place(feature, "countersink")))
    end
    if haskey(feature, "countersink_angle") && !has_sink
        throw(ModelError("missing_key", "`countersink_angle` needs `countersink`"; where=place(feature, "countersink")))
    end
    if !has_seat && !has_sink
        return step
    end
    key = has_seat ? "counterbore" : "countersink"
    radius = positive_length_mm(feature[key], model, place(feature, key)) / 2
    if radius <= step["radius_mm"]
        throw(ModelError("bad_value", "$(key) must be larger than the hole diameter $(2 * step["radius_mm"]) mm"; where=place(feature, key)))
    end
    if has_seat
        step["seat_radius_mm"] = radius
        step["seat_depth_mm"] = positive_length_mm(feature["counterbore_depth"], model, place(feature, "counterbore_depth"))
        return step
    end
    angle = plain_number(get(feature, "countersink_angle", 90), model, place(feature, "countersink_angle"))
    if angle <= 0 || angle >= 180
        throw(ModelError("bad_value", "countersink_angle must be between 0 and 180 degrees, got $(angle)"; where=place(feature, "countersink_angle")))
    end
    step["sink_radius_mm"] = radius
    # 원뿔이 구멍의 지름이 될 때까지의 깊이: (R - r) / tan(각 / 2)
    step["sink_depth_mm"] = (radius - step["radius_mm"]) / tand(angle / 2)
    return step
end

plan_feature(::Val{:fillet}, feature, model::CadModel, is_first::Bool) = plan_edges(feature, "radius", model, is_first)
plan_feature(::Val{:chamfer}, feature, model::CadModel, is_first::Bool) = plan_edges(feature, "distance", model, is_first)

function plan_edges(feature, size_key::AbstractString, model::CadModel, is_first::Bool)
    reject_first(feature, is_first)
    pairs = Vector{String}[]
    between = get(feature, "between", Any[])
    if !isa(between, AbstractVector)
        throw(ModelError("bad_value", "`between` needs a list of face pairs"; where=place(feature, "between")))
    end
    for (number, pair) in enumerate(between)
        where = "$(place(feature, "between")).$(number)"
        if !isa(pair, AbstractVector) || length(pair) != 2 || pair[1] == pair[2]
            throw(ModelError("bad_value", "expected two different face names, got $(repr(pair))"; where=where,
                             hint="Write between = [[\"body.side.top\", \"body.end\"]]."))
        end
        push!(pairs, [face_name(entry, where) for entry in pair])
    end
    around = get(feature, "around", Any[])
    if !isa(around, AbstractVector)
        throw(ModelError("bad_value", "`around` needs a list of face names"; where=place(feature, "around")))
    end
    if isempty(pairs) && isempty(around)
        throw(ModelError("missing_key", "choose edges with `between` or `around`"; where=place(feature, "between")))
    end
    return Dict{String, Any}("between" => pairs,
                             "around" => [face_name(entry, place(feature, "around")) for entry in around],
                             "size_mm" => positive_length_mm(feature[size_key], model, place(feature, size_key)))
end

function plan_feature(::Val{:shell}, feature, model::CadModel, is_first::Bool)
    reject_first(feature, is_first)
    where = place(feature, "open")
    open = get(feature, "open", String[])
    if !isa(open, AbstractVector) || (haskey(feature, "open") && isempty(open))
        throw(ModelError("bad_value", "`open` needs a list of face names"; where=where))
    end
    for (key, choices) in ("side" => ("inside", "outside"), "corners" => ("sharp", "round"))
        if get(feature, key, choices[1]) ∉ choices
            throw(ModelError("bad_value", "$(key) must be $(join(repr.(choices), " or ")), got $(repr(feature[key]))"; where=place(feature, key)))
        end
    end
    return Dict{String, Any}("open" => String[face_name(entry, where) for entry in open],
                             "outside" => get(feature, "side", "inside") == "outside",
                             "round_corners" => get(feature, "corners", "sharp") == "round",
                             "thickness_mm" => positive_length_mm(feature["thickness"], model, place(feature, "thickness")))
end

function plan_feature(::Val{:import}, feature, model::CadModel, is_first::Bool)
    where = place(feature, "step")
    if !is_first
        throw(ModelError("import_first", "a STEP file can only be the first feature"; where="feature.$(feature["id"])"))
    end
    if !isa(feature["step"], AbstractString) || lowercase(splitext(feature["step"])[2]) ∉ (".step", ".stp")
        throw(ModelError("bad_value", "expected the path of a .step or .stp file, got $(repr(feature["step"]))"; where=where))
    end
    return Dict{String, Any}("path" => String(feature["step"]))
end

function plan_feature(::Val{:remove}, feature, model::CadModel, is_first::Bool)
    reject_first(feature, is_first)
    where = place(feature, "faces")
    if !isa(feature["faces"], AbstractVector) || isempty(feature["faces"])
        throw(ModelError("bad_value", "`faces` needs a list of face names"; where=where))
    end
    return Dict{String, Any}("faces" => [face_name(entry, where) for entry in feature["faces"]])
end

function plan_feature(::Val{:inner_space}, feature, model::CadModel, is_first::Bool)
    reject_first(feature, is_first)
    where = place(feature, "openings")
    openings = get(feature, "openings", Any[])
    if !isa(openings, AbstractVector) || !allunique(openings)
        throw(ModelError("bad_value", "`openings` needs a list of different face names"; where=where))
    end
    return Dict{String, Any}("openings" => String[face_name(entry, where) for entry in openings])
end

function plan_feature(::Val{:pattern}, feature, model::CadModel, is_first::Bool)
    reject_first(feature, is_first)
    count = plain_number(feature["count"], model, place(feature, "count"))
    if !isinteger(count) || count < 2
        throw(ModelError("bad_value", "count must be a whole number of at least 2, got $(count)"; where=place(feature, "count")))
    end
    step = Dict{String, Any}("features" => source_features(feature, model), "count" => Int(count))
    if haskey(feature, "move") == haskey(feature, "axis")
        throw(ModelError("pattern_kind", "give exactly one of `move` and `axis`"; where=place(feature, "move")))
    end
    if haskey(feature, "move")
        for key in ("center", "angle")
            if haskey(feature, key)
                throw(ModelError("bad_value", "`$(key)` works only with `axis`"; where=place(feature, key)))
            end
        end
        move = feature["move"]
        where = place(feature, "move")
        step["move_mm"] = point3_mm(move, model, where)
        if all(iszero, step["move_mm"])
            throw(ModelError("bad_value", "the move has no length"; where=where))
        end
        return step
    end
    if feature["axis"] ∉ ("x", "y", "z")
        throw(ModelError("bad_value", "axis must be \"x\", \"y\" or \"z\", got $(repr(feature["axis"]))"; where=place(feature, "axis")))
    end
    angle = haskey(feature, "angle") ? plain_number(feature["angle"], model, place(feature, "angle")) : 360 / count
    if angle == 0 || abs(angle) * (count - 1) >= 360 * (1 - 1e-12)
        throw(ModelError("bad_value", "$(Int(count)) copies at $(angle) degrees overlap"; where=place(feature, "angle"),
                         hint="`angle` is the angle between two neighbours."))
    end
    step["axis"] = feature["axis"]
    step["center_mm"] = point_mm(get(feature, "center", [0, 0]), model, place(feature, "center"))
    step["angle_deg"] = Float64(angle)
    return step
end

function plan_feature(::Val{:mirror}, feature, model::CadModel, is_first::Bool)
    reject_first(feature, is_first)
    step = add_sketch_plane!(Dict{String, Any}(), feature, model, is_first)
    step["features"] = haskey(feature, "features") ? source_features(feature, model) : String[]
    return step
end

const ROUND_TYPES = ("fillet", "chamfer")

# 되풀이하거나 비출 작업의 id. 앞에 있고, 더하거나 파낸 입체가 있는 작업과 그 모서리의 둥글기, 모따기만 된다.
# 둥글기는 모서리가 생긴 뒤에 해야 하므로, 모델에 적힌 차례로 돌려준다.
function source_features(feature, model::CadModel)
    where = place(feature, "features")
    names = feature["features"]
    if !isa(names, AbstractVector) || isempty(names) || !allunique(names)
        throw(ModelError("bad_value", "`features` needs a list of different feature ids"; where=where))
    end
    for name in names
        source = earlier_feature(name, feature, model, where)
        is_whole_mirror = source["type"] == "mirror" && !haskey(source, "features")
        if source["type"] ∉ ("extrude", "revolve", "loft", "sweep", "hole", "text", "pattern", "mirror", ROUND_TYPES...) || is_whole_mirror
            throw(ModelError("bad_source", "$(repr(name)) ($(source["type"])) cannot be copied"; where=where,
                             hint="Copy the extrudes, revolves and holes first, and put the $(source["type"]) after the copies."))
        end
    end
    sources = filter(entry -> entry["id"] in names, model.features)
    if all(source -> source["type"] in ROUND_TYPES, sources)
        throw(ModelError("bad_source", "a $(sources[1]["type"]) can only be copied with the feature that makes its edge"; where=where,
                         hint="Add the extrude, revolve or hole that makes the edge to `features`."))
    end
    return String[source["id"] for source in sources]
end

function reject_first(feature, is_first::Bool)
    if is_first
        throw(ModelError("first_feature", "the first feature must be an extrude, a revolve, a loft or an import"; where="feature.$(feature["id"])"))
    end
end
