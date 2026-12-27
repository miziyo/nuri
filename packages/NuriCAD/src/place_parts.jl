# 부품의 STEP을 읽어 맞출 면을 찾고, 맞춤을 풀어 자리를 정한다.

"""
    PartPiece

부품을 이루는 입체 하나. 부품이 조립품이면 그 안의 부품마다 하나씩 있고, 아니면 하나뿐이다.

- `id`: 부품 안의 이름. 부품이 입체 하나이면 비어 있고, 조립품이면 `"pin"`이나 `"hinge/pin"`이다.
- `step_path`: STEP 파일. `faces`: Nuri가 읽은 면마다 넓이와 중심 (엔진이 같은 면인지 확인한다).
- `face_names`: 면 번호 순서의 이름. 모델이면 모델의 면 이름, STEP이면 `"part.<면 번호>"`다.
- `pose`: STEP의 좌표 (mm)에서 부품 좌표로 가는 자리.
"""
struct PartPiece
    id::String
    step_path::String
    faces::Vector{Dict{String, Any}}
    face_names::Vector{String}
    pose::PartPose
end

"""
    PlacedPart

자리를 정한 부품.

- `pieces`: 부품을 이루는 입체 (`PartPiece`).
- `pose`: 부품 좌표 (mm)에서 조립품 좌표로 가는 자리.
- `freedom`: 아직 움직일 수 있는 방향의 수 (0~6).
"""
struct PlacedPart
    id::String
    file::String
    pieces::Vector{PartPiece}
    pose::PartPose
    freedom::Int
end

"""
    AssemblyPlan(name, parts)

형상 엔진에 넘기는 조립품. 부품의 자리가 모두 정해져 있다.
"""
struct AssemblyPlan
    name::String
    parts::Vector{PlacedPart}
end

# 부품의 면을 다시 잰 조립품
function measured_again(plan::AssemblyPlan, tolerance_ratio)
    faces = Dict{String, Vector{Dict{String, Any}}}()
    measure(piece) = get!(() -> numbered_faces(read_part_step(piece.step_path, ""; tolerance_ratio=tolerance_ratio)), faces, piece.step_path)
    return AssemblyPlan(plan.name, map(plan.parts) do part
        pieces = [PartPiece(piece.id, piece.step_path, measure(piece), piece.face_names, piece.pose) for piece in part.pieces]
        return PlacedPart(part.id, part.file, pieces, part.pose, part.freedom)
    end)
end

joined_id(part, piece) = isempty(piece) ? part : "$(part)/$(piece)"

"""
    placed_pieces(plan) -> Vector{PartPiece}

조립품의 모든 입체. `id`는 `"부품"`이나 `"조립품인 부품/그 안의 부품"`이고, `pose`는 조립품에서의 자리다.
"""
placed_pieces(plan::AssemblyPlan) =
    [PartPiece(joined_id(part.id, piece.id), piece.step_path, piece.faces, piece.face_names, joined_pose(part.pose, piece.pose))
     for part in plan.parts for piece in part.pieces]

# 맞출 수 있는 면. 자리와 방향은 부품 좌표 (mm)다. axis_mm은 둥근 면의 축 위의 점이다.
struct PartFace
    name::String
    kind::String
    center_mm::Vector{Float64}
    direction::Union{Nothing, Vector{Float64}}
    axis_mm::Union{Nothing, Vector{Float64}}
end

# 부품 파일 하나를 읽은 것. 같은 파일을 여러 번 쓰는 조립품에서는 한 번만 읽는다. lower_mm과 upper_mm은 부품을 감싼 상자다.
struct PartShape
    pieces::Vector{PartPiece}
    faces::Vector{PartFace}
    lower_mm::Vector{Float64}
    upper_mm::Vector{Float64}
end

middle_mm(shape::PartShape) = (shape.lower_mm + shape.upper_mm) / 2

"""
    place_parts(assembly; engine=nothing, find_file=find_part_file) -> AssemblyPlan

부품을 읽고 맞춤을 풀어 자리를 정한다. 모델 파일인 부품의 STEP이 없거나 오래되었으면 먼저 만든다.
조립품 파일인 부품은 그 안의 맞춤을 먼저 풀고, 한 덩어리로 움직인다.
부품의 경로는 `find_file(path, where)`가 찾는다.
"""
place_parts(assembly::CadAssembly; engine::Union{Nothing, AbstractShapeEngine}=nothing, find_file=find_part_file) =
    first(solved_assembly(assembly, engine, find_file, String[]))

# 자리를 정한 조립품과, 파일마다 읽은 부품. inside는 지금 이것을 담고 있는 조립품 파일의 경로다.
function solved_assembly(assembly::CadAssembly, engine, find_file, inside)
    if isempty(assembly.parts)
        throw(ModelError("no_part", "the assembly has no parts yet"; hint="Add a part with a model file or a STEP file."))
    end
    shapes = Dict{String, PartShape}()
    for part in assembly.parts
        get!(() -> part_shape(part, engine, find_file, inside), shapes, part.file)
    end
    parts = map(assembly.parts) do part
        shape = shapes[part.file]
        return MatePart(part.id, part.is_fixed, middle_mm(shape), norm(shape.upper_mm - shape.lower_mm) / 2, start_pose(part.at_mm, part.turn_deg))
    end
    numbers = Dict(part.id => number for (number, part) in enumerate(assembly.parts))
    equations = map(filter(mate -> !mate.is_off, assembly.mates)) do mate
        faces = Tuple(mate_face(mate, side, shapes[assembly.parts[numbers[mate.parts[side]]].file]) for side in 1:2)
        return MateEquation(mate.id, mate.type, map(id -> numbers[id], mate.parts), faces, mate.distance_mm, mate.angle_deg)
    end
    poses, freedoms = solve_mates(parts, equations)
    placed_parts = [PlacedPart(part.id, part.file, shapes[part.file].pieces, pose, freedom) for (part, pose, freedom) in zip(assembly.parts, poses, freedoms)]
    return AssemblyPlan(assembly.name, placed_parts), shapes
end

function find_part_file(path::AbstractString, where::AbstractString)
    if !isfile(path)
        throw(ModelError("no_file", "no file at $(repr(path))"; where=where, hint="The path starts at the project folder ($(pwd()))."))
    end
    return abspath(path)
end

function part_shape(part::AssemblyPart, engine, find_file, inside)
    where = "part.$(part.id).file"
    path = find_file(part.file, where)
    is_model = lowercase(splitext(path)[2]) == ".toml"
    if is_model && is_assembly_file(path)
        if path in inside
            throw(ModelError("assembly_loop", "the assembly $(repr(part.file)) contains itself"; where=where))
        end
        return with_part_place(() -> group_shape(read_assembly(path), engine, find_file, [inside; path]), part)
    end
    step_path = is_model ? built_step(path, part, engine, find_file) : path
    model = read_part_step(step_path, where)
    if length(model.solids) != 1
        throw(ModelError("not_one_solid", "$(repr(part.file)) has $(length(model.solids)) solids, a part must have one"; where=where,
                         hint="Export each part to its own file, or use the assembly file."))
    end
    faces = boundary_faces(step_shape(model)).faces
    box = bounding_box(step_shape(model))
    names = is_model ? [face.name for face in faces] : ["part.$(face.number)" for face in faces]
    in_mm(point) = 1e3 .* collect(Float64, point)
    catalog = map(zip(faces, names)) do (face, name)
        direction = face.direction === nothing ? nothing : collect(Float64, face.direction)
        return PartFace(name, face.kind, in_mm(face.center), direction, face.axis_point === nothing ? nothing : in_mm(face.axis_point))
    end
    return PartShape([PartPiece("", step_path, numbered_faces(faces), names, STILL)], catalog, in_mm(box.lo), in_mm(box.hi))
end

is_assembly_file(path) = (table = TOML.tryparsefile(path); table isa AbstractDict && haskey(table, "assembly"))

# 맞춤을 푼 조립품을 부품 하나로 본 것. 입체와 면의 이름 앞에 그 안의 부품 이름을 붙인다.
function group_shape(assembly::CadAssembly, engine, find_file, inside)
    plan, shapes = solved_assembly(assembly, engine, find_file, inside)
    faces, corners = PartFace[], Vector{Float64}[]
    for part in plan.parts
        shape, pose = shapes[part.file], part.pose
        for face in shape.faces
            push!(faces, PartFace("$(part.id)/$(face.name)", face.kind, placed_point(pose, face.center_mm),
                                  face.direction === nothing ? nothing : pose.turn * face.direction,
                                  face.axis_mm === nothing ? nothing : placed_point(pose, face.axis_mm)))
        end
        ends = (shape.lower_mm, shape.upper_mm)
        append!(corners, [placed_point(pose, [ends[a][1], ends[b][2], ends[c][3]]) for a in 1:2 for b in 1:2 for c in 1:2])
    end
    return PartShape(placed_pieces(plan), faces, reduce((a, b) -> min.(a, b), corners), reduce((a, b) -> max.(a, b), corners))
end

# 부품을 만들거나 풀다가 난 오류에 부품의 자리를 붙인다.
function with_part_place(work, part::AssemblyPart)
    try
        return work()
    catch exception
        if !isa(exception, ModelError) || exception.code == "no_engine"
            rethrow()
        end
        message = isempty(exception.where) ? exception.message : "$(exception.where): $(exception.message)"
        throw(ModelError(exception.code, message; where="part.$(part.id).file", hint=exception.hint))
    end
end

# 모델 옆의 STEP. 모델이나 모델이 가져오는 파일이 더 새것이면 다시 만든다.
function built_step(path, part::AssemblyPart, engine, find_file)
    step_path = splitext(path)[1] * ".step"
    return with_part_place(part) do
        # 오래된 파일이나 끊어진 링크도 다시 만들기 전에 프로젝트 경계를 확인한다.
        if islink(step_path)
            find_file(step_path, "")
        end
        model = read_model(path)
        imported = [find_file(feature["step"], "feature.$(feature["id"]).step") for feature in active_features(model) if feature["type"] == "import"]
        if !isfile(step_path) || mtime(step_path) < maximum(mtime, [path; imported])
            build_model(path; step_path=step_path, engine=engine, find_file=find_file)
        end
        # 옆의 STEP이 링크일 수 있으므로 부품 파일처럼 확인한다.
        return find_file(step_path, "")
    end
end

function read_part_step(path, where; tolerance_ratio=READING_TOLERANCES[1])
    try
        return read_step_model(path; tolerance_ratio=tolerance_ratio)
    catch exception
        if !isa(exception, Union{ArgumentError, ErrorException})
            rethrow()
        end
        throw(ModelError("step_read", sprint(showerror, exception); where=where))
    end
end

# Nuri의 면 번호 순서대로 적은 넓이와 중심. 엔진은 이 값으로 같은 면에 같은 번호를 붙였는지 확인한다.
numbered_faces(model::StepModel) = numbered_faces(boundary_faces(step_shape(model)).faces)
numbered_faces(faces::Vector{BoundaryFace}) =
    [Dict{String, Any}("area_mm2" => 1e6 * face.area_m2, "center_mm" => collect(1e3 .* Tuple(face.center))) for face in faces]

# 이름이 같은 조각은 한 평면이나 한 축 위에 있어야 한다. 이보다 크게 어긋나면 (mm, 단위 벡터) 다른 면으로 본다.
const SAME_FACE_TOLERANCE = 1e-6

# 맞춤에 쓰는 면을 찾아 평면이나 축으로 바꾼다.
function mate_face(mate::Mate, side::Integer, shape::PartShape)
    where = "mate.$(mate.id).faces.$(side)"
    name = mate.faces[side]
    pieces = filter(face -> face.name == name, shape.faces)
    if isempty(pieces)
        throw(ModelError("no_face", "the part $(repr(mate.parts[side])) has no face named $(repr(name))"; where=where,
                         hint="Available: $(join(unique(face.name for face in shape.faces), ", "))"))
    end
    wants_flat = only(type for type in MATE_TYPES if type.name == mate.type).faces == "flat"
    if wants_flat && any(face -> face.kind != "plane", pieces)
        throw(ModelError("not_flat", "$(repr(name)) is not flat, a $(mate.type) mate needs flat faces"; where=where))
    elseif !wants_flat && any(face -> face.axis_mm === nothing || face.direction === nothing, pieces)
        throw(ModelError("not_round", "$(repr(name)) has no axis, a coaxial mate needs round faces"; where=where))
    end
    found = [wants_flat ? MateFace(face.center_mm, face.direction) : axis_face(face, middle_mm(shape)) for face in pieces]
    chosen = found[1]
    for other in found[2:end]
        between = other.point_mm - chosen.point_mm
        gap = wants_flat ? abs(dot(between, chosen.direction)) : norm(cross(between, chosen.direction))
        turned = wants_flat ? norm(other.direction - chosen.direction) : norm(cross(other.direction, chosen.direction))
        if max(gap, turned) > SAME_FACE_TOLERANCE
            throw(ModelError("not_one_face", "the pieces named $(repr(name)) do not lie on one $(wants_flat ? "plane" : "axis")"; where=where))
        end
    end
    return chosen
end

# 축 위의 점은 부품의 가운데에서 가장 가까운 것을 쓴다. 파일에 적힌 점은 부품에서 멀 수 있다.
axis_face(face::PartFace, center_mm) = MateFace(face.axis_mm + dot(center_mm - face.axis_mm, face.direction) * face.direction, face.direction)
