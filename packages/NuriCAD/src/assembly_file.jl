# 조립품 파일 (TOML)을 읽고 검사한다. 부품의 파일은 열지 않는다.

"""
    MateType(name, text, faces, sizes)

맞춤 한 종류. `faces`는 고를 면의 종류 (`"flat"`, `"round"`), `sizes`는 쓸 수 있는 크기 키다.
"""
struct MateType
    name::String
    text::String
    faces::String
    sizes::Vector{String}
end

const MATE_TYPES = [
    MateType("contact", "두 평면이 마주 보고 닿는다. distance를 적으면 그만큼 띄운다", "flat", ["distance"]),
    MateType("flush", "두 평면이 같은 쪽을 보고 한 평면에 놓인다. distance를 적으면 둘째 면을 첫 면의 바깥쪽으로 그만큼 옮긴다", "flat", ["distance"]),
    MateType("coaxial", "두 둥근 면의 중심선이 겹친다", "round", String[]),
    MateType("angle", "두 평면의 바깥 방향 사이의 각을 angle (도)로 한다. 0이면 같은 쪽, 180이면 마주 본다", "flat", ["angle"]),
]

mate_types() = MATE_TYPES

"""
    AssemblyPart(id, file, is_fixed, at_mm, turn_deg)

조립품의 부품. `file`은 CAD 모델이나 다른 조립품 (`.toml`), 또는 STEP이다. 조립품이면 한 덩어리로 움직인다.
맞추기 전의 자리는 x, y, z축으로 `turn_deg`만큼 차례로 돌리고 `at_mm`만큼 옮긴 것이다: x ↦ Rz Ry Rx x + at.
"""
struct AssemblyPart
    id::String
    file::String
    is_fixed::Bool
    at_mm::NTuple{3, Float64}
    turn_deg::NTuple{3, Float64}
end

"""
    Mate(id, type, parts, faces, distance_mm, angle_deg, is_off)

두 부품의 면을 맞추는 조건. `faces`는 부품 안의 면 이름이다. 부품이 조립품이면 `"그 안의 부품/면 이름"`이다.
"""
struct Mate
    id::String
    type::String
    parts::NTuple{2, String}
    faces::NTuple{2, String}
    distance_mm::Float64
    angle_deg::Float64
    is_off::Bool
end

"""
    CadAssembly(name, parts, mates)

조립품 파일의 내용. 고정한 부품이 없으면 첫 부품을 고정한다.
"""
struct CadAssembly
    name::String
    parts::Vector{AssemblyPart}
    mates::Vector{Mate}
end

"""
    read_assembly(path) -> CadAssembly

조립품 파일을 읽는다. 모르는 키, 빠진 키, 겹친 `id`, 없는 부품은 `ModelError`다.
"""
function read_assembly(path::AbstractString)
    if !isfile(path)
        throw(ModelError("no_file", "no assembly file at $(repr(path))"))
    end
    return assembly_from_text(read(path, String))
end

"""
    assembly_from_text(text) -> CadAssembly

조립품 파일의 글을 읽는다. 오류는 `read_assembly`와 같다.
"""
function assembly_from_text(text::AbstractString)
    table = TOML.tryparse(text)
    if table isa TOML.ParserError
        throw(ModelError("bad_toml", sprint(showerror, table)))
    end
    check_keys(table, ("assembly", "parameters", "part", "mate"), "file")
    header = table_at(table, "assembly")
    check_keys(header, ("name", "description"), "assembly")
    name = check_id(get(header, "name", nothing), "assembly.name")
    # 길이 식을 읽는 함수는 치수를 모델에서 찾는다.
    sizes = CadModel(name, evaluate_parameters(table_at(table, "parameters")), Dict{String, Any}[], "")
    used = Set{String}()
    parts = [assembly_part(entry, "part.$(number)", sizes, used) for (number, entry) in enumerate(tables_at(table, "part"))]
    if !isempty(parts) && !any(part -> part.is_fixed, parts)
        first_part = parts[1]
        parts[1] = AssemblyPart(first_part.id, first_part.file, true, first_part.at_mm, first_part.turn_deg)
    end
    mates = [assembly_mate(entry, "mate.$(number)", sizes, used, parts) for (number, entry) in enumerate(tables_at(table, "mate"))]
    return CadAssembly(name, parts, mates)
end

function table_at(table, key)
    value = get(table, key, Dict{String, Any}())
    if !isa(value, AbstractDict)
        throw(ModelError("bad_value", "[$(key)] must be a table"; where=key))
    end
    return value
end

function tables_at(table, key)
    value = get(table, key, Any[])
    if !isa(value, AbstractVector) || !all(entry -> entry isa AbstractDict, value)
        throw(ModelError("bad_value", "`$(key)` must be a list of tables [[$(key)]]"; where=key))
    end
    return value
end

# 부품과 맞춤은 이름을 함께 쓴다. 그래야 id 하나로 지울 것을 고를 수 있다.
function new_id(entry, where, used)
    id = check_id(get(entry, "id", nothing), "$(where).id")
    if id in used
        throw(ModelError("duplicate_id", "two parts or mates are named $(repr(id))"; where="$(where).id"))
    end
    push!(used, id)
    return id
end

function switch_value(entry, key, where)
    value = get(entry, key, false)
    if !isa(value, Bool)
        throw(ModelError("bad_value", "`$(key)` must be true or false"; where="$(where).$(key)"))
    end
    return value
end

function three_values(entry, key, where, read_value)
    values = get(entry, key, [0, 0, 0])
    if !isa(values, AbstractVector) || length(values) != 3
        throw(ModelError("bad_value", "`$(key)` must be [x, y, z]"; where="$(where).$(key)"))
    end
    return Tuple(read_value(value, "$(where).$(key)") for value in values)
end

function assembly_part(entry, place, sizes, used)
    id = new_id(entry, place, used)
    where = "part.$(id)"
    check_keys(entry, ("id", "file", "fixed", "at", "turn"), where)
    file = get(entry, "file", nothing)
    if !isa(file, AbstractString) || lowercase(splitext(file)[2]) ∉ (".toml", ".step", ".stp")
        throw(ModelError("bad_value", "`file` must be a CAD model or an assembly (.toml), or a STEP file"; where="$(where).file"))
    end
    at_mm = three_values(entry, "at", where, (value, at) -> length_mm(value, sizes, at))
    turn_deg = three_values(entry, "turn", where, (value, at) -> plain_number(value, sizes, at))
    return AssemblyPart(id, file, switch_value(entry, "fixed", where), at_mm, turn_deg)
end

function assembly_mate(entry, place, sizes, used, parts)
    id = new_id(entry, place, used)
    where = "mate.$(id)"
    number = findfirst(type -> type.name == get(entry, "type", nothing), MATE_TYPES)
    if number === nothing
        throw(ModelError("bad_value", "unknown mate type $(repr(get(entry, "type", nothing)))"; where="$(where).type",
                         hint="Available: $(join([type.name for type in MATE_TYPES], ", "))"))
    end
    type = MATE_TYPES[number]
    check_keys(entry, ["id"; "type"; "faces"; "off"; type.sizes], where)
    names = get(entry, "faces", nothing)
    if !isa(names, AbstractVector) || length(names) != 2
        throw(ModelError("bad_value", "`faces` must list two faces"; where="$(where).faces", hint="Example: faces = [\"plate/body.end\", \"cover/body.start\"]"))
    end
    chosen = [part_face(name, "$(where).faces.$(index)", parts) for (index, name) in enumerate(names)]
    if chosen[1][1] == chosen[2][1]
        throw(ModelError("same_part", "both faces belong to $(repr(chosen[1][1]))"; where="$(where).faces", hint="Choose faces of two different parts."))
    end
    distance_mm = length_mm(get(entry, "distance", 0), sizes, "$(where).distance")
    if type.name == "angle" && !haskey(entry, "angle")
        throw(ModelError("missing_key", "an angle mate needs `angle` in degrees"; where="$(where).angle"))
    end
    angle_deg = plain_number(get(entry, "angle", 0), sizes, "$(where).angle")
    if angle_deg < 0 || angle_deg > 180
        throw(ModelError("bad_value", "`angle` must be from 0 to 180"; where="$(where).angle"))
    end
    return Mate(id, type.name, (chosen[1][1], chosen[2][1]), (chosen[1][2], chosen[2][2]), distance_mm, angle_deg, switch_value(entry, "off", where))
end

# "부품/면 이름"을 나눈다.
function part_face(name, where, parts)
    pieces = name isa AbstractString ? split(name, "/"; limit=2) : String[]
    if length(pieces) != 2 || isempty(pieces[2])
        throw(ModelError("bad_value", "$(repr(name)) is not \"part/face\""; where=where))
    end
    if !any(part -> part.id == pieces[1], parts)
        throw(ModelError("no_part", "no part is named $(repr(String(pieces[1])))"; where=where,
                         hint="Available: $(join([part.id for part in parts], ", "))"))
    end
    return String(pieces[1]), String(pieces[2])
end
