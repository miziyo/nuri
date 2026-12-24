# 스케치: 점, 변 (선과 원호), 원, 조건을 적은 표를 읽고 검사한다. 자리는 sketch_solver.jl이 정한다.

"""
    SketchEdge(id, from, to, center, is_helper, via=[])

선이나 원호. `from`, `to`, `center`는 점의 이름이다. `center`가 비어 있으면 선이고, 있으면 `from`에서 `to`까지 시계 반대 방향으로 도는 원호다.
`via`에 점이 있으면 `from`, `via`의 점들, `to`를 차례로 지나는 매끈한 곡선이다.
`is_helper`이면 조건에만 쓰고 윤곽에는 넣지 않는다.
"""
struct SketchEdge
    id::String
    from::String
    to::String
    center::String
    is_helper::Bool
    via::Vector{String}
end

SketchEdge(id, from, to, center, is_helper) = SketchEdge(id, from, to, center, is_helper, String[])

is_arc(edge::SketchEdge) = !isempty(edge.center)
is_curve(edge::SketchEdge) = !isempty(edge.via)

struct SketchCircle
    id::String
    center::String
    radius_mm::Float64
    is_helper::Bool
end

"""
    SketchRule(kind, names, value)

조건 하나. `value`는 길이 (mm)나 각 (도)이고, 값이 없는 조건이면 `nothing`이다.
"""
struct SketchRule
    kind::String
    names::Vector{String}
    value::Union{Nothing, Float64}
end

"""
    Sketch

그린 스케치. `points`는 점의 이름과 그린 자리 (mm), 나머지는 적은 순서대로다. `where`는 모델 파일의 자리다.
"""
struct Sketch
    points::Vector{Pair{String, NTuple{2, Float64}}}
    edges::Vector{SketchEdge}
    circles::Vector{SketchCircle}
    rules::Vector{SketchRule}
    where::String
end

"""
    RuleKind(name, forms, value, description)

조건의 종류. `forms`는 `of`에 올 수 있는 것의 조합이다: `point`, `line`, `round` (원호나 원).
`value`는 값의 종류다: `""` (없음), `"length"` (0보다 큰 길이), `"place"` (음수도 되는 길이), `"angle"` (도).
"""
struct RuleKind
    name::String
    forms::Vector{Vector{String}}
    value::String
    description::String
end

const RULE_KINDS = [
    RuleKind("horizontal", [["line"], ["point", "point"]], "", "선이나 두 점이 가로로 나란하다"),
    RuleKind("vertical", [["line"], ["point", "point"]], "", "선이나 두 점이 세로로 나란하다"),
    RuleKind("parallel", [["line", "line"]], "", "두 선이 나란하다"),
    RuleKind("perpendicular", [["line", "line"]], "", "두 선이 직각이다"),
    RuleKind("equal", [["line", "line"], ["round", "round"]], "", "두 선의 길이나 두 원의 반지름이 같다"),
    RuleKind("tangent", [["line", "round"], ["round", "line"], ["round", "round"]], "", "선과 원, 또는 두 원이 접한다"),
    RuleKind("on", [["point", "line"], ["point", "round"]], "", "점이 선 (늘인 선 포함)이나 원 위에 있다"),
    RuleKind("midpoint", [["point", "line"]], "", "점이 선의 가운데에 있다"),
    RuleKind("symmetric", [["point", "point", "line"]], "", "두 점이 선에 대해 대칭이다"),
    RuleKind("fixed", [["point"]], "", "점이 그린 자리에서 움직이지 않는다"),
    RuleKind("x", [["point"]], "place", "점의 가로 좌표"),
    RuleKind("y", [["point"]], "place", "점의 세로 좌표"),
    RuleKind("length", [["line"]], "length", "선의 길이"),
    RuleKind("distance", [["point", "point"], ["point", "line"]], "length", "두 점, 또는 점과 선 사이의 거리"),
    RuleKind("x_distance", [["point", "point"]], "length", "두 점 사이의 가로 거리"),
    RuleKind("y_distance", [["point", "point"]], "length", "두 점 사이의 세로 거리"),
    RuleKind("radius", [["round"]], "length", "원이나 원호의 반지름"),
    RuleKind("diameter", [["round"]], "length", "원이나 원호의 지름"),
    RuleKind("angle", [["line", "line"]], "angle", "두 선의 방향 (from에서 to) 사이의 각 (도, 0보다 크고 180보다 작음)"),
]

"""
    sketch_rules() -> Vector{RuleKind}

스케치에 쓸 수 있는 조건의 목록.
"""
sketch_rules() = RULE_KINDS

function required_list(table, key, where)
    list = get(table, key, Any[])
    if !isa(list, AbstractVector)
        throw(ModelError("bad_value", "`$(key)` needs a list"; where="$(where).$(key)"))
    end
    return list
end

function helper_flag(table, where)
    flag = get(table, "helper", false)
    if !isa(flag, Bool)
        throw(ModelError("bad_value", "`helper` must be true or false"; where="$(where).helper"))
    end
    return flag
end

"""
    read_sketch(table, model, where) -> Sketch

작업의 `sketch` 표를 읽는다. 식은 모델의 치수로 계산한다.
"""
function read_sketch(table, model::CadModel, where::AbstractString)
    required_table(table, ("points", "edges", "circles", "rules"), where)
    drawn = required_entry(table, "points", where)
    if !isa(drawn, AbstractDict) || isempty(drawn)
        throw(ModelError("bad_value", "`points` needs a table of points"; where="$(where).points"))
    end
    kinds = Dict{String, String}() # 이름마다 point, line, round, curve (조건을 걸 수 없는 매끈한 곡선)
    points = Pair{String, NTuple{2, Float64}}[]
    for name in sort!(collect(keys(drawn)))
        kinds[check_id(name, "$(where).points")] = "point"
        push!(points, name => Tuple(point_mm(drawn[name], model, "$(where).points.$(name)")))
    end
    edges = [read_edge(entry, kinds, "$(where).edges.$(number)") for (number, entry) in enumerate(required_list(table, "edges", where))]
    circles = [read_circle(entry, kinds, model, "$(where).circles.$(number)") for (number, entry) in enumerate(required_list(table, "circles", where))]
    rules = [read_rule(entry, kinds, model, "$(where).rules.$(number)") for (number, entry) in enumerate(required_list(table, "rules", where))]
    return Sketch(points, edges, circles, rules, where)
end

function new_id!(kinds, value, kind, where)
    id = check_id(value, "$(where).id")
    if haskey(kinds, id)
        throw(ModelError("duplicate_id", "the name $(repr(id)) is used twice in this sketch"; where="$(where).id"))
    end
    kinds[id] = kind
    return id
end

function point_name(table, key, kinds, where)
    name = required_entry(table, key, where)
    if get(kinds, name, "") != "point"
        throw(ModelError("no_point", "no point is named $(repr(name))"; where="$(where).$(key)"))
    end
    return String(name)
end

function read_edge(entry, kinds, where)
    table = required_table(entry, ("id", "from", "to", "center", "via", "helper"), where)
    from, to = point_name(table, "from", kinds, where), point_name(table, "to", kinds, where)
    center = haskey(table, "center") ? point_name(table, "center", kinds, where) : ""
    via = required_list(table, "via", where)
    for name in via
        if get(kinds, name, "") != "point"
            throw(ModelError("no_point", "no point is named $(repr(name))"; where="$(where).via"))
        end
    end
    if !isempty(via) && !isempty(center)
        throw(ModelError("bad_value", "`via` does not work with `center`"; where="$(where).via"))
    end
    if from == to || center in (from, to) || !allunique([from; to; via])
        throw(ModelError("bad_value", "an edge needs different points"; where=where, hint="Use `circles` for a full circle."))
    end
    id = new_id!(kinds, get(table, "id", nothing), !isempty(via) ? "curve" : isempty(center) ? "line" : "round", where)
    return SketchEdge(id, from, to, center, helper_flag(table, where), String.(via))
end

function read_circle(entry, kinds, model, where)
    table = required_table(entry, ("id", "center", "radius", "helper"), where)
    center = point_name(table, "center", kinds, where)
    radius = positive_length_mm(required_entry(table, "radius", where), model, "$(where).radius")
    return SketchCircle(new_id!(kinds, get(table, "id", nothing), "round", where), center, radius, helper_flag(table, where))
end

function read_rule(entry, kinds, model, where)
    table = required_table(entry, ("rule", "of", "value"), where)
    name = required_entry(table, "rule", where)
    position = findfirst(kind -> kind.name == name, RULE_KINDS)
    if position === nothing
        throw(ModelError("bad_value", "unknown rule $(repr(name))"; where="$(where).rule", hint="Available: $(join([kind.name for kind in RULE_KINDS], ", "))"))
    end
    rule = RULE_KINDS[position]
    names = required_entry(table, "of", where)
    if !isa(names, AbstractVector) || !allunique(names) || !all(name -> haskey(kinds, name), names)
        throw(ModelError("no_point", "`of` needs different names of points and edges of this sketch, got $(repr(names))"; where="$(where).of"))
    end
    if [kinds[name] for name in names] ∉ rule.forms
        forms = join([join(form, " + ") for form in rule.forms], ", or ")
        throw(ModelError("bad_value", "$(name) needs $(forms)"; where="$(where).of", hint="round is an arc or a circle."))
    end
    if haskey(table, "value") == isempty(rule.value)
        throw(ModelError(isempty(rule.value) ? "bad_value" : "missing_key", "$(name) $(isempty(rule.value) ? "takes no" : "needs a") value"; where="$(where).value"))
    end
    return SketchRule(rule.name, String.(names), rule_value(rule.value, get(table, "value", nothing), model, "$(where).value"))
end

function rule_value(kind, value, model, where)
    if kind == ""
        return nothing
    elseif kind == "length"
        return positive_length_mm(value, model, where)
    elseif kind == "place"
        return length_mm(value, model, where)
    end
    angle = plain_number(value, model, where)
    if angle <= 0 || angle >= 180
        throw(ModelError("bad_value", "an angle must be larger than 0 and smaller than 180 degrees, got $(angle)"; where=where,
                         hint="Use the rule `parallel` for 0 and 180 degrees."))
    end
    return angle
end
