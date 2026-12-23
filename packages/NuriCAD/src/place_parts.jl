# 부품의 STEP을 읽어 맞출 면을 찾고, 맞춤을 풀어 자리를 정한다.

"""
    PlacedPart

자리를 정한 부품.

- `step_path`: 부품의 STEP 파일. `faces`: Nuri가 읽은 면마다 넓이와 중심 (엔진이 같은 면인지 확인한다).
- `face_names`: 면 번호 순서의 이름. 모델이면 모델의 면 이름, STEP이면 `"part.<면 번호>"`다.
- `pose`: 부품 좌표 (mm)에서 조립품 좌표로 가는 자리.
- `freedom`: 아직 움직일 수 있는 방향의 수 (0~6).
"""
struct PlacedPart
    id::String
    file::String
    step_path::String
    faces::Vector{Dict{String, Any}}
    face_names::Vector{String}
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

# 부품 파일 하나를 읽은 것. 같은 파일을 여러 번 쓰는 조립품에서는 한 번만 읽는다.
struct PartShape
    step_path::String
    faces::Vector{BoundaryFace}
    names::Vector{String}
    center_mm::Vector{Float64}
    size_mm::Float64
end

"""
    place_parts(assembly; engine=nothing, find_file=find_part_file) -> AssemblyPlan

부품을 읽고 맞춤을 풀어 자리를 정한다. 모델 파일인 부품의 STEP이 없거나 오래되었으면 먼저 만든다.
부품의 경로는 `find_file(path, where)`가 찾는다.
"""
function place_parts(assembly::CadAssembly; engine::Union{Nothing, AbstractShapeEngine}=nothing, find_file=find_part_file)
    if isempty(assembly.parts)
        throw(ModelError("no_part", "the assembly has no parts yet"; hint="Add a part with a model file or a STEP file."))
    end
    shapes = Dict{String, PartShape}()
    for part in assembly.parts
        get!(() -> part_shape(part, engine, find_file), shapes, part.file)
    end
    parts = [MatePart(part.id, part.is_fixed, shapes[part.file].center_mm, shapes[part.file].size_mm, start_pose(part.at_mm, part.turn_deg))
             for part in assembly.parts]
    numbers = Dict(part.id => number for (number, part) in enumerate(assembly.parts))
    equations = map(filter(mate -> !mate.is_off, assembly.mates)) do mate
        faces = Tuple(mate_face(mate, side, shapes[assembly.parts[numbers[mate.parts[side]]].file]) for side in 1:2)
        return MateEquation(mate.id, mate.type, map(id -> numbers[id], mate.parts), faces, mate.distance_mm, mate.angle_deg)
    end
    poses, freedoms = solve_mates(parts, equations)
    return AssemblyPlan(assembly.name, map(eachindex(poses)) do index
        part = assembly.parts[index]
        shape = shapes[part.file]
        return PlacedPart(part.id, part.file, shape.step_path, numbered_faces(shape.faces), shape.names, poses[index], freedoms[index])
    end)
end

function find_part_file(path::AbstractString, where::AbstractString)
    if !isfile(path)
        throw(ModelError("no_file", "no file at $(repr(path))"; where=where, hint="The path starts at the project folder ($(pwd()))."))
    end
    return abspath(path)
end

function part_shape(part::AssemblyPart, engine, find_file)
    where = "part.$(part.id).file"
    path = find_file(part.file, where)
    is_model = lowercase(splitext(path)[2]) == ".toml"
    step_path = is_model ? built_step(path, part, engine, find_file) : path
    model = read_part_step(step_path, where)
    if length(model.solids) != 1
        throw(ModelError("not_one_solid", "$(repr(part.file)) has $(length(model.solids)) solids, a part must have one"; where=where,
                         hint="Export each part to its own file."))
    end
    faces = boundary_faces(step_shape(model)).faces
    box = bounding_box(step_shape(model))
    lower, upper = 1e3 .* collect(box.lo), 1e3 .* collect(box.hi)
    names = is_model ? [face.name for face in faces] : ["part.$(face.number)" for face in faces]
    return PartShape(step_path, faces, names, (lower + upper) / 2, norm(upper - lower) / 2)
end

# 모델 옆의 STEP. 모델이나 모델이 가져오는 파일이 더 새것이면 다시 만든다.
function built_step(path, part::AssemblyPart, engine, find_file)
    step_path = splitext(path)[1] * ".step"
    try
        model = read_model(path)
        imported = [find_file(feature["step"], "feature.$(feature["id"]).step") for feature in active_features(model) if feature["type"] == "import"]
        if !isfile(step_path) || mtime(step_path) < maximum(mtime, [path; imported])
            build_model(path; step_path=step_path, engine=engine, find_file=find_file)
        end
        # 옆의 STEP이 링크일 수 있으므로 부품 파일처럼 확인한다.
        step_path = find_file(step_path, "")
    catch exception
        if !isa(exception, ModelError) || exception.code == "no_engine"
            rethrow()
        end
        message = isempty(exception.where) ? exception.message : "$(exception.where): $(exception.message)"
        throw(ModelError(exception.code, message; where="part.$(part.id).file", hint=exception.hint))
    end
    return step_path
end

function read_part_step(path, where)
    try
        return read_step_model(path)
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
    numbers = findall(==(name), shape.names)
    if isempty(numbers)
        throw(ModelError("no_face", "the part $(repr(mate.parts[side])) has no face named $(repr(name))"; where=where,
                         hint="Available: $(join(unique(shape.names), ", "))"))
    end
    wants_flat = only(type for type in MATE_TYPES if type.name == mate.type).faces == "flat"
    pieces = [shape.faces[number] for number in numbers]
    if wants_flat && any(face -> face.kind != "plane", pieces)
        throw(ModelError("not_flat", "$(repr(name)) is not flat, a $(mate.type) mate needs flat faces"; where=where))
    elseif !wants_flat && any(face -> face.axis_point === nothing || face.direction === nothing, pieces)
        throw(ModelError("not_round", "$(repr(name)) has no axis, a coaxial mate needs round faces"; where=where))
    end
    found = [wants_flat ? MateFace(1e3 .* collect(face.center), collect(face.direction)) : axis_face(face, shape.center_mm) for face in pieces]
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
function axis_face(face::BoundaryFace, center_mm)
    direction = collect(face.direction)
    point = 1e3 .* collect(face.axis_point)
    return MateFace(point + dot(center_mm - point, direction) * direction, direction)
end
