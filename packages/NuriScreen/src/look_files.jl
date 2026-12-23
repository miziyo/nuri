# 화면 모양의 파일: 프로젝트 폴더의 ui/layout.json, ui/theme.css, ui/presets/. 고치기 전의 모양은 .nuri/ui_history/에 남긴다.

web_folder() = joinpath(pkgdir(NuriScreen), "web")
default_layout() = NuriOperations.parse_json(read(joinpath(web_folder(), "look", "layout.json"), String))
default_theme() = theme_values(read(joinpath(web_folder(), "look", "theme.css"), String))

const LAYOUT_FILE = "ui/layout.json"
const THEME_FILE = "ui/theme.css"
const LONGEST_LOOK_HISTORY = 100

# 파일 두 개의 글. 파일이 없으면 빈 글이다.
struct LookText
    layout::String
    theme::String
end

look_file(project::Project, path) = NuriOperations.project_path(project, path)

function file_text(path)
    text = isfile(path) ? read(path, String) : ""
    return isvalid(text) ? text : ""
end

read_look(project::Project) = LookText(file_text(look_file(project, LAYOUT_FILE)), file_text(look_file(project, THEME_FILE)))

function write_look(project::Project, look::LookText)
    for (path, text) in (LAYOUT_FILE => look.layout, THEME_FILE => look.theme)
        full = look_file(project, path)
        if isempty(text)
            rm(full; force=true)
        elseif file_text(full) != text
            NuriOperations.write_whole(full, text)
        end
    end
end

# ---- 저장한 모양 ----

const PRESET_NAME = r"^[\p{L}\p{N}][\p{L}\p{N} _-]{0,39}$"

own_preset_folder(project::Project) = look_file(project, "ui/presets")
built_in_preset_folder() = joinpath(web_folder(), "look", "presets")

preset_names(folder) = isdir(folder) ? sort!([splitext(name)[1] for name in readdir(folder) if endswith(name, ".json")]) : String[]

function check_preset_name(name)
    if !occursin(PRESET_NAME, name)
        throw(OperationError("invalid_input", "모양의 이름에는 글자, 숫자, 빈칸, _, -만 40글자까지 쓸 수 있습니다"; where="name"))
    end
    return name
end

# 모양에 배치나 색이 빠져 있으면 지금 것을 그대로 둔다. 예를 들어 "어둡게"는 색만 바꾼다.
function read_preset(project::Project, name, current::LookText)
    for folder in (own_preset_folder(project), built_in_preset_folder())
        path = joinpath(folder, "$(check_preset_name(name)).json")
        if isfile(path)
            saved = NuriOperations.parse_json(read(path, String))
            return LookText(haskey(saved, "layout") ? layout_text(saved["layout"]) : current.layout, get(saved, "theme_css", current.theme))
        end
    end
    names = vcat(preset_names(own_preset_folder(project)), preset_names(built_in_preset_folder()))
    throw(OperationError("not_found", "저장한 모양이 없습니다: $(name)"; where="use", hint="있는 모양: $(join(names, ", "))"))
end

function write_preset(project::Project, name, look::LookText)
    layout = isempty(look.layout) ? Dict{String, Any}() : NuriOperations.parse_json(look.layout)
    text = NuriOperations.json_text(record("layout" => layout, "theme_css" => look.theme); indent=2)
    NuriOperations.write_whole(joinpath(own_preset_folder(project), "$(check_preset_name(name)).json"), text * "\n")
end

layout_text(layout) = isempty(layout) ? "" : NuriOperations.json_text(layout; indent=2) * "\n"

# ---- 되돌리기 ----

look_history_folder(project::Project) = NuriOperations.project_path(project, ".nuri/ui_history")

function look_history(project::Project)
    folder = look_history_folder(project)
    return isdir(folder) ? sort!(filter!(name -> occursin(r"^[0-9]{8}\.json$", name), readdir(folder))) : String[]
end

look_mark(look::LookText) = NuriOperations.revision_of("$(look.layout)\0$(look.theme)")

function keep_look(project::Project, look::LookText, after::LookText, author, change)
    names = look_history(project)
    number = isempty(names) ? 1 : parse(Int, splitext(names[end])[1]) + 1
    entry = record("time" => string(now(UTC)) * "Z", "author" => author, "change" => change, "after" => look_mark(after),
                   "layout" => look.layout, "theme" => look.theme)
    NuriOperations.ignore_own_folder(NuriOperations.project_path(project, ".nuri"))
    NuriOperations.write_whole(joinpath(look_history_folder(project), lpad(number, 8, '0') * ".json"), NuriOperations.json_text(entry; indent=1))
    for old in names[1:max(0, length(names) + 1 - LONGEST_LOOK_HISTORY)]
        rm(joinpath(look_history_folder(project), old); force=true)
    end
end

function take_last_look(project::Project)
    names = look_history(project)
    if isempty(names)
        throw(OperationError("nothing_to_undo", "되돌릴 모양이 없습니다"; where="undo"))
    end
    path = joinpath(look_history_folder(project), names[end])
    entry = NuriOperations.parse_json(read(path, String))
    if entry["after"] != look_mark(read_look(project))
        throw(OperationError("conflict", "마지막 바꾸기 뒤에 누군가 ui/ 파일을 직접 고쳐서 되돌릴 수 없습니다"; where="undo",
                             hint="그 파일을 직접 고치거나, reset으로 처음 모양을 쓰십시오."))
    end
    rm(path)
    return LookText(entry["layout"], entry["theme"])
end
