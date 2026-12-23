# 패널의 배치 (layout.json)를 검사하고 처음 배치 위에 겹친다. 틀린 값은 버리고 이유를 알린다.

const PANEL_AREAS = ("left", "right", "top", "bottom", "float")

is_length(value, lowest, highest) = value isa Real && !isa(value, Bool) && isfinite(value) && lowest <= value <= highest

# 키마다 (알맞은지 보는 함수, 틀렸을 때의 글).
const PANEL_RULES = Dict{String, Tuple{Any, String}}(
    "title" => (value -> value isa AbstractString && 1 <= length(value) <= 40, "1~40글자의 이름"),
    "area" => (value -> value in PANEL_AREAS, "$(join(PANEL_AREAS, ", ")) 가운데 하나"),
    "order" => (value -> is_length(value, -1e6, 1e6), "같은 자리 안의 차례 (수)"),
    "hidden" => (value -> value isa Bool, "true나 false"),
    "size" => (value -> is_length(value, 0, 4000), "px. 0이면 내용에 맞춘다"),
    "x" => (value -> is_length(value, 0, 20000), "떠 있을 때 왼쪽 거리 (px)"),
    "y" => (value -> is_length(value, 0, 20000), "떠 있을 때 위쪽 거리 (px)"),
    "width" => (value -> is_length(value, 120, 4000), "떠 있을 때 너비 (px, 120 이상)"),
    "height" => (value -> is_length(value, 60, 4000), "떠 있을 때 높이 (px, 60 이상)"),
)
const AREA_RULES = Dict{String, Tuple{Any, String}}("size" => (value -> is_length(value, 60, 4000), "너비나 높이 (px, 60 이상)"))
const VIEW_RULES = Dict{String, Tuple{Any, String}}(name => (value -> value isa Bool, "true나 false") for name in ("edges", "labels", "axes"))

"""
    merge_layout(base, changes) -> (layout, problems)

배치 `base`에 `changes`를 겹친다. 모르는 이름과 틀린 값은 버리고 `problems`에 `(where, message)`로 적는다.
"""
function merge_layout(base::AbstractDict, changes)
    layout = Dict{String, Any}(name => Dict{String, Any}(key => value isa AbstractDict ? Dict{String, Any}(value) : value for (key, value) in group)
                               for (name, group) in base)
    problems = Tuple{String, String}[]
    if !isa(changes, AbstractDict)
        return layout, [("layout", "객체가 와야 합니다")]
    end
    for (group, items) in changes
        if !haskey(layout, group)
            push!(problems, (group, "없는 이름입니다. 쓸 수 있는 이름: $(name_list(layout))"))
        elseif !isa(items, AbstractDict)
            push!(problems, (group, "객체가 와야 합니다"))
        elseif group == "view"
            merge_keys!(layout["view"], items, VIEW_RULES, "view", problems)
        else
            rules = group == "panels" ? PANEL_RULES : AREA_RULES
            for (name, values) in items
                if !haskey(layout[group], name)
                    push!(problems, ("$(group).$(name)", "없는 이름입니다. 쓸 수 있는 이름: $(name_list(layout[group]))"))
                elseif !isa(values, AbstractDict)
                    push!(problems, ("$(group).$(name)", "객체가 와야 합니다"))
                else
                    merge_keys!(layout[group][name], values, rules, "$(group).$(name)", problems)
                end
            end
        end
    end
    return layout, sort!(problems)
end

name_list(object) = join(sort!(collect(keys(object))), ", ")

function merge_keys!(target, values, rules, where, problems)
    for (key, value) in values
        if !haskey(rules, key)
            push!(problems, ("$(where).$(key)", "없는 이름입니다. 쓸 수 있는 이름: $(name_list(rules))"))
        elseif !rules[key][1](value)
            push!(problems, ("$(where).$(key)", "$(rules[key][2])이(가) 와야 합니다"))
        else
            target[key] = value
        end
    end
end

"""
    layout_difference(layout, base) -> Dict

`base`와 다른 값만 남긴다. 파일에는 이것만 적어, 처음 배치가 나아지면 손대지 않은 값도 따라가게 한다.
"""
function layout_difference(layout::AbstractDict, base::AbstractDict)
    difference = Dict{String, Any}()
    for (key, value) in layout
        if value isa AbstractDict
            inner = layout_difference(value, get(base, key, Dict{String, Any}()))
            if !isempty(inner)
                difference[key] = inner
            end
        elseif !haskey(base, key) || base[key] != value
            difference[key] = value
        end
    end
    return difference
end
