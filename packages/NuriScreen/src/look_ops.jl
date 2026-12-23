# 조작 ui_read, ui_edit: 사람과 에이전트가 같은 방법으로 화면의 배치와 색, 글자를 바꾼다.

const LOOK_LOCK = ReentrantLock()

function ui_read(project::Project, input)
    look = get(input, "default", false) ? LookText("", "") : read_look(project)
    return look_record(project, look)
end

# 사람이 파일을 직접 고쳐 틀린 값이 있어도 화면은 열린다. 틀린 값은 처음 값으로 두고 problems에 알린다.
function look_record(project::Project, look::LookText)
    layout, problems = read_layout(look.layout)
    changed = Dict(entry.name => entry.value for entry in theme_values(look.theme))
    theme = JsonRecord[]
    for entry in default_theme()
        value = get(changed, entry.name, entry.value)
        problem = theme_problem(entry.name, value, entry.value)
        if problem !== nothing
            push!(problems, ("theme.$(entry.name)", problem))
            value = entry.value
        end
        push!(theme, record("name" => entry.name, "text" => entry.text, "value" => value, "default" => entry.value))
    end
    return record("layout" => layout, "theme" => theme, "css" => free_css(look.theme),
                  "presets" => record("own" => preset_names(own_preset_folder(project)), "built_in" => preset_names(built_in_preset_folder())),
                  "can_undo" => !isempty(look_history(project)), "files" => [LAYOUT_FILE, THEME_FILE],
                  "problems" => [record("where" => place, "message" => message) for (place, message) in problems])
end

function read_layout(text)
    if isempty(strip(text))
        return merge_layout(default_layout(), Dict{String, Any}())
    end
    changes = try
        NuriOperations.parse_json(text)
    catch exception
        exception isa OperationError ? nothing : rethrow()
    end
    if changes === nothing
        layout, _ = merge_layout(default_layout(), Dict{String, Any}())
        return layout, [(LAYOUT_FILE, "JSON 문법이 틀려서 처음 배치로 보입니다")]
    end
    return merge_layout(default_layout(), changes)
end

const LOOK_ACTIONS = ("layout", "theme", "css", "use", "reset", "undo", "save_as", "remove_preset")

is_asked(value) = value isa Bool ? value : true

function ui_edit(project::Project, input)
    asked = [name for name in LOOK_ACTIONS if is_asked(get(input, name, false))]
    if isempty(asked)
        throw(OperationError("invalid_input", "바꿀 것을 적습니다: $(join(LOOK_ACTIONS, ", "))"))
    elseif length(asked) > 1 && any(name -> name in asked, ("use", "reset", "undo", "remove_preset"))
        throw(OperationError("invalid_input", "$(join(asked, ", "))은(는) 함께 쓸 수 없습니다"; hint="layout, theme, css, save_as만 함께 쓸 수 있습니다."))
    end
    return lock(LOOK_LOCK) do
        before = read_look(project)
        if asked == ["undo"]
            write_look(project, take_last_look(project))
            return ui_read(project, Dict{String, Any}())
        elseif asked == ["remove_preset"]
            remove_preset(project, input["remove_preset"])
            return ui_read(project, Dict{String, Any}())
        end
        after = asked == ["use"] ? read_preset(project, input["use"], before) : asked == ["reset"] ? LookText("", "") : edited_look(before, input)
        if haskey(input, "save_as")
            write_preset(project, input["save_as"], after)
        end
        if after != before
            keep_look(project, before, after, get(input, "author", ""), join(asked, ", "))
            write_look(project, after)
        end
        return look_record(project, after)
    end
end

Base.:(==)(first_look::LookText, second_look::LookText) = first_look.layout == second_look.layout && first_look.theme == second_look.theme

function edited_look(before::LookText, input)
    layout_after = before.layout
    if haskey(input, "layout")
        current, _ = read_layout(before.layout)
        layout, problems = merge_layout(current, input["layout"])
        if !isempty(problems)
            place, message = problems[1]
            throw(OperationError("invalid_input", message; where="layout.$(place)", hint="지금 배치는 ui_read로 봅니다."))
        end
        layout_after = layout_text(layout_difference(layout, default_layout()))
    end
    theme_after = before.theme
    if haskey(input, "theme")
        theme_after = change_theme(theme_after, checked_theme(input["theme"]))
    end
    if haskey(input, "css")
        theme_after = change_free_css(theme_after, input["css"])
    end
    if isempty(theme_values(theme_after)) && isempty(free_css(theme_after))
        theme_after = ""
    end
    return LookText(layout_after, theme_after)
end

function checked_theme(changes)
    defaults = Dict(entry.name => entry.value for entry in default_theme())
    for name in sort!(collect(keys(changes)))
        if !haskey(defaults, name)
            throw(OperationError("invalid_input", "없는 이름입니다"; where="theme.$(name)", hint="쓸 수 있는 이름: $(name_list(defaults))"))
        elseif changes[name] !== nothing
            problem = theme_problem(name, changes[name], defaults[name])
            if problem !== nothing
                throw(OperationError("invalid_input", problem; where="theme.$(name)"))
            end
        end
    end
    return changes
end

function remove_preset(project::Project, name)
    path = joinpath(own_preset_folder(project), "$(check_preset_name(name)).json")
    if !isfile(path)
        throw(OperationError("not_found", "직접 저장한 모양이 없습니다: $(name)"; where="remove_preset", hint="처음부터 있는 모양은 지울 수 없습니다."))
    end
    rm(path)
end
