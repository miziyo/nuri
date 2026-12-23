# 풀이의 한 부분 (예: 유동의 대류 계산식)을 바꿔 끼우는 틀.
# 새 방법은 폴더 하나다: solvers/<이름>/solver.toml과 solver.jl. 있던 풀이 코드는 고치지 않는다.

using SHA: sha256

"""
    MethodSlot(name, part_type, text, guide, baseline, builtin)

바꿔 끼울 수 있는 자리 하나.

- `part_type`: 이 자리에 끼우는 값의 타입. `guide`: 새 방법을 쓰는 사람에게 보일 설명.
- `baseline`: 비교할 때 기준이 되는 있던 방법의 이름. `builtin`: 처음부터 있는 방법 (이름 → 값).
"""
struct MethodSlot
    name::String
    part_type::Type
    text::String
    guide::String
    baseline::String
    builtin::Dict{String, Any}
end

const METHOD_SLOTS = Dict{String, MethodSlot}()

# (자리, 이름) → 폴더에서 읽은 값과 그때의 폴더 내용 번호
const LOADED_METHODS = Dict{Tuple{String, String}, Tuple{Any, String}}()

"""
    register_method_slot!(slot::MethodSlot)

방법을 바꿔 끼울 자리를 등록한다. 자리를 쓰는 솔버의 패키지가 부른다.
"""
function register_method_slot!(slot::MethodSlot)
    METHOD_SLOTS[slot.name] = slot
    return nothing
end

"""
    method_slots() -> Vector{MethodSlot}

등록된 자리를 이름 순서로 돌려준다.
"""
method_slots() = [METHOD_SLOTS[name] for name in sort!(collect(keys(METHOD_SLOTS)))]

function method_slot(name::AbstractString)
    if !haskey(METHOD_SLOTS, name)
        throw(ArgumentError("unknown method slot $(repr(name)); available: $(join(sort!(collect(keys(METHOD_SLOTS))), ", "))"))
    end
    return METHOD_SLOTS[name]
end

"""
    OutOfRangeError(message)

그 방법이 풀 수 없는 문제다. 방법의 코드도 던질 수 있다. 비교표에는 "범위 밖"으로 적힌다.
"""
struct OutOfRangeError <: Exception
    message::String
end

Base.showerror(io::IO, error::OutOfRangeError) = print(io, "범위 밖: ", error.message)

"""
    PaperCheck(problem, quantity, value, tolerance, source)

논문에 적힌 수 하나. 비교 문제 `problem`에서 얻은 `quantity`가 `value ± tolerance`에 들어야 한다.
"""
struct PaperCheck
    problem::String
    quantity::String
    value::Float64
    tolerance::Float64
    source::String
end

"""
    SolverFolder

방법 하나가 든 폴더의 내용 (`solver.toml`). `cases`는 풀 수 있는 케이스의 종류다 (예: `"flow3d.internal"`).
`fingerprint`는 폴더에 든 모든 파일의 내용으로 만든 번호다. 파일이 바뀌면 달라진다.
"""
struct SolverFolder
    name::String
    slot::String
    text::String
    license::String
    paper::Dict{String, Any}
    cases::Vector{String}
    checks::Vector{PaperCheck}
    path::String
    fingerprint::String
end

const BUNDLED_SOLVERS = normpath(joinpath(@__DIR__, "..", "..", "..", "solvers"))

"""
    solver_places(project_folder) -> Vector{String}

방법 폴더를 찾는 자리: 프로젝트의 `solvers`와, Nuri에 든 `solvers`.
"""
function solver_places(project_folder::AbstractString)
    own = normpath(joinpath(abspath(project_folder), "solvers"))
    return own == BUNDLED_SOLVERS ? [own] : [own, BUNDLED_SOLVERS]
end

"""
    folder_fingerprint(path) -> String

폴더에 든 모든 파일의 이름과 내용으로 만든 SHA-256의 앞 16글자.
"""
function folder_fingerprint(path::AbstractString)
    names = String[]
    for (folder, _, files) in walkdir(path), file in files
        push!(names, replace(relpath(joinpath(folder, file), path), '\\' => '/'))
    end
    lines = ["$(name) $(bytes2hex(sha256(read(joinpath(path, name)))))" for name in sort!(names)]
    return first(bytes2hex(sha256(join(lines, "\n"))), 16)
end

function required_text(table, name, path)
    value = get(table, name, nothing)
    if !isa(value, AbstractString) || isempty(value)
        throw(ArgumentError("$(path) needs a non-empty string $(name)"))
    end
    return String(value)
end

"""
    read_solver_folder(path) -> SolverFolder

`solver.toml`을 읽고 검사한다. 폴더의 코드는 돌리지 않는다.
"""
function read_solver_folder(path::AbstractString)
    file = joinpath(path, "solver.toml")
    table = TOML.parsefile(file)
    name = required_text(table, "name", file)
    if name != basename(rstrip(path, ['/', '\\'])) || !occursin(r"^[a-z][a-z0-9_]*$", name)
        throw(ArgumentError("$(file): name must equal the folder name (lowercase letters, digits, _), got $(repr(name))"))
    end
    slot = method_slot(required_text(table, "slot", file))
    if haskey(slot.builtin, name) || name == "auto"
        throw(ArgumentError("$(file): $(repr(name)) is the name of a built-in method"))
    elseif !isfile(joinpath(path, "solver.jl"))
        throw(ArgumentError("$(path) needs solver.jl"))
    end
    paper = get(table, "paper", nothing)
    if !isa(paper, AbstractDict)
        throw(ArgumentError("$(file) needs a [paper] table with title and doi (or url)"))
    end
    required_text(paper, "title", file)
    if !haskey(paper, "doi") && !haskey(paper, "url")
        throw(ArgumentError("$(file): [paper] needs doi or url"))
    end
    cases = get(get(table, "range", Dict{String, Any}()), "cases", nothing)
    if !isa(cases, AbstractVector) || isempty(cases) || !all(item -> item isa AbstractString, cases)
        throw(ArgumentError("$(file) needs [range] cases, for example [\"flow3d.external\"]"))
    end
    checks = [PaperCheck(required_text(entry, "problem", file), required_text(entry, "quantity", file), Float64(entry["value"]),
                         Float64(entry["tolerance"]), required_text(entry, "source", file)) for entry in get(table, "check", [])]
    return SolverFolder(name, slot.name, required_text(table, "description", file), required_text(table, "license", file), Dict{String, Any}(paper),
                        String.(cases), checks, abspath(path), folder_fingerprint(path))
end

"""
    find_solver_folder(name; project_folder=pwd()) -> SolverFolder

이름으로 방법 폴더를 찾는다. 없거나, 같은 이름이 두 자리에 있으면 오류를 던진다.
"""
function find_solver_folder(name::AbstractString; project_folder::AbstractString=pwd())
    if !occursin(r"^[a-z][a-z0-9_]*$", name)
        throw(ArgumentError("a method name has lowercase letters, digits and _, got $(repr(name))"))
    end
    found = [joinpath(place, name) for place in solver_places(project_folder) if isfile(joinpath(place, name, "solver.toml"))]
    if isempty(found)
        throw(ArgumentError("no method $(repr(name)): there is no solvers/$(name)/solver.toml in the project or in Nuri"))
    elseif length(found) > 1
        throw(ArgumentError("method $(repr(name)) exists twice: $(join(found, ", ")). Rename the project folder"))
    end
    return read_solver_folder(only(found))
end

"""
    load_method!(slot, name; project_folder=pwd()) -> value

방법의 코드를 돌려 자리에 끼울 값을 얻는다. `solver.jl`의 마지막 줄이 그 값이다. 처음부터 있는 방법이면 그 값을 돌려준다.
읽은 코드의 함수를 쓰려면 이 함수를 부른 다음 `Base.invokelatest`로 풀이를 부른다 (`run_case`가 그렇게 한다).
"""
function load_method!(slot_name::AbstractString, name::AbstractString; project_folder::AbstractString=pwd())
    slot = method_slot(slot_name)
    if haskey(slot.builtin, name)
        return slot.builtin[name]
    end
    folder = find_solver_folder(name; project_folder=project_folder)
    if folder.slot != slot.name
        throw(ArgumentError("method $(repr(name)) belongs to slot $(repr(folder.slot)), not $(repr(slot.name))"))
    end
    key = (slot.name, folder.name)
    if haskey(LOADED_METHODS, key) && LOADED_METHODS[key][2] == folder.fingerprint
        return LOADED_METHODS[key][1]
    end
    space = Module(Symbol("Solver_", folder.name))
    part = Base.include(space, joinpath(folder.path, "solver.jl"))
    if !isa(part, slot.part_type)
        throw(ArgumentError("the last line of $(joinpath(folder.path, "solver.jl")) must be a $(slot.part_type), got a $(typeof(part))"))
    end
    LOADED_METHODS[key] = (part, folder.fingerprint)
    return part
end

"""
    method_part(slot, name) -> value

이미 읽은 방법이나 처음부터 있는 방법의 값. 폴더의 방법은 먼저 `load_method!`로 읽어야 한다.
"""
function method_part(slot_name::AbstractString, name::AbstractString)
    slot = method_slot(slot_name)
    if haskey(slot.builtin, name)
        return slot.builtin[name]
    elseif haskey(LOADED_METHODS, (slot.name, name))
        return LOADED_METHODS[(slot.name, name)][1]
    end
    throw(ArgumentError("method $(repr(name)) is not loaded; built-in: $(join(sort!(collect(keys(slot.builtin))), ", ")). Call load_method!($(repr(slot_name)), $(repr(name))) first"))
end

# ---- 케이스에서 방법 고르기 ----

"""
    MethodUse(variant, slots, chosen)

케이스 하나가 쓰는 자리. `variant`: 케이스의 종류 (예: `"flow3d.internal"`). `slots`: 이 풀이가 쓰는 자리.
`chosen`: 케이스가 다른 키로 이미 고른 자리 (자리 → 그 키의 이름).
"""
struct MethodUse
    variant::String
    slots::Vector{String}
    chosen::Dict{String, String}
end

MethodUse(variant, slots) = MethodUse(variant, slots, Dict{String, String}())

"""
    default_methods(project_folder) -> Dict{String, Dict{String, Any}}

사용자가 정한 기본 방법 (`solvers/defaults.toml`). 자리 → `name`, `fingerprint`, `confirmation` 등.
"""
function default_methods(project_folder::AbstractString)
    path = joinpath(project_folder, "solvers", "defaults.toml")
    return isfile(path) ? Dict{String, Any}(TOML.parsefile(path)) : Dict{String, Any}()
end

"""
    check_range(folder, use)

방법이 이 종류의 케이스를 풀 수 없으면 `OutOfRangeError`를 던진다.
"""
function check_range(folder::SolverFolder, use::MethodUse)
    if use.variant ∉ folder.cases
        throw(OutOfRangeError("$(folder.name)은(는) $(use.variant) 케이스를 풀지 못합니다. 풀 수 있는 것: $(join(folder.cases, ", "))"))
    end
end

"""
    check_methods(params, use; project_folder=pwd()) -> Dict{String, String}

`[method]` 표를 검사하고 자리마다 쓸 방법의 이름을 돌려준다. 방법의 코드는 돌리지 않는다.
표에 없는 자리에는 사용자가 정한 기본 방법을 쓴다. 기본 방법도 없으면 그 자리는 솔버가 전처럼 스스로 고른다.
"""
function check_methods(params::AbstractDict, use::MethodUse; project_folder::AbstractString=pwd())
    table = get(params, "method", Dict{String, Any}())
    if !isa(table, AbstractDict)
        throw(ArgumentError("[method] must be a table, for example [method] convection = \"quick\""))
    end
    names = Dict{String, String}()
    for (slot_name, name) in table
        slot = method_slot(slot_name)
        if !isa(name, AbstractString)
            throw(ArgumentError("method.$(slot_name) must be a string"))
        elseif slot_name ∉ use.slots
            throw(OutOfRangeError("$(use.variant) 케이스에는 바꿔 끼울 $(slot_name) 자리가 없습니다"))
        elseif name != "auto" && haskey(use.chosen, slot_name)
            throw(ArgumentError("method.$(slot_name) and $(use.chosen[slot_name]) both choose the method; keep one"))
        elseif name != "auto" && !haskey(slot.builtin, name)
            check_range(find_slot_folder(slot, name, project_folder), use)
        end
        names[slot_name] = name
    end
    for (slot_name, entry) in default_methods(project_folder)
        if slot_name ∉ use.slots || haskey(names, slot_name) || haskey(use.chosen, slot_name)
            continue
        end
        slot = method_slot(slot_name)
        name = entry["name"]
        if haskey(slot.builtin, name)
            names[slot_name] = name
            continue
        end
        folder = find_slot_folder(slot, name, project_folder)
        if folder.fingerprint != entry["fingerprint"]
            throw(ArgumentError("the default method $(repr(name)) changed after the user confirmed it; compare it again and confirm it again, or choose the method in the case ([method] $(slot_name) = \"auto\")"))
        elseif use.variant in folder.cases
            names[slot_name] = name
        end
    end
    return names
end

function find_slot_folder(slot::MethodSlot, name, project_folder)
    folder = find_solver_folder(name; project_folder=project_folder)
    if folder.slot != slot.name
        throw(ArgumentError("method $(repr(name)) belongs to slot $(repr(folder.slot)), not $(repr(slot.name))"))
    end
    return folder
end

"""
    prepare_methods!(params, use; project_folder=pwd())

케이스가 쓸 방법을 정하고 (`check_methods`), 폴더의 방법이면 코드를 읽는다. 정한 이름을 `params["method"]`에 적는다.
"""
function prepare_methods!(params::AbstractDict, use::MethodUse; project_folder::AbstractString=pwd())
    names = check_methods(params, use; project_folder=project_folder)
    for (slot_name, name) in names
        if name != "auto"
            load_method!(slot_name, name; project_folder=project_folder)
        end
    end
    if !isempty(names)
        params["method"] = Dict{String, Any}(names)
    end
    return names
end
