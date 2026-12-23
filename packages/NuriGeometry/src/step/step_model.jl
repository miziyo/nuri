# STEP 파일 전체를 읽는다: 입체 찾기, 조립품의 자리 옮김, 도형 하나로 합치기.

"""
    RigidMotion(columns, offset)

강체 옮김 p ↦ [c₁ c₂ c₃] p + o. `CARTESIAN_TRANSFORMATION_OPERATOR_3D`이면 균일 배율이나 거울 뒤집기도 들어간다.
"""
struct RigidMotion
    columns::NTuple{3, Point3}
    offset::Point3
end

const IDENTITY_MOTION = RigidMotion(((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)), (0.0, 0.0, 0.0))

rotate_vector(motion::RigidMotion, p::Point3) =
    add3(scale3(motion.columns[1], p[1]), add3(scale3(motion.columns[2], p[2]), scale3(motion.columns[3], p[3])))
move_point(motion::RigidMotion, p::Point3) = add3(rotate_vector(motion, p), motion.offset)

# 먼저 inner, 다음 outer를 적용한 옮김
function compose_motions(outer::RigidMotion, inner::RigidMotion)
    columns = map(column -> rotate_vector(outer, column), inner.columns)
    return RigidMotion(columns, move_point(outer, inner.offset))
end

frame_motion(frame::AxisFrame) = RigidMotion((frame.x, frame.y, frame.z), frame.origin)

# 거울 뒤집기가 들어 있으면 참. 이때 삼각형의 도는 방향도 뒤집힌다.
is_mirrored(motion::RigidMotion) = dot3(cross3(motion.columns[1], motion.columns[2]), motion.columns[3]) < 0

# 역변환. 열은 서로 수직이고 길이가 같은 배율 s다: A⁻¹ = Aᵀ / s².
function inverse_motion(motion::RigidMotion)
    first, second, third = motion.columns
    scale_squared = dot3(first, first)
    columns = ntuple(axis -> scale3((first[axis], second[axis], third[axis]), 1 / scale_squared), 3)
    inverse = RigidMotion(columns, (0.0, 0.0, 0.0))
    return RigidMotion(columns, scale3(rotate_vector(inverse, motion.offset), -1.0))
end

"""
    StepPart(file, name, references, units, motion)

`file` 안의 입체 하나가 놓인 자리. 같은 입체가 조립품에 여러 번 나올 수 있다.
`references`는 입체의 기록이다. 열린 곡면 여러 개가 입체 하나를 이루면 여러 개다.
"""
struct StepPart
    file::StepFile
    name::String
    references::Vector{StepReference}
    units::StepUnits
    motion::RigidMotion
end

const SOLID_TYPES = ("MANIFOLD_SOLID_BREP", "BREP_WITH_VOIDS", "FACETED_BREP")
const SURFACE_MODEL_TYPES = ("SHELL_BASED_SURFACE_MODEL", "FACE_BASED_SURFACE_MODEL")

# 형상 표현 기록 (이름, 항목 목록, 문맥). 표현이 아니면 nothing이다.
function representation_data(records::Vector{StepRecord})
    for record in records
        is_representation = record.name == "REPRESENTATION" || endswith(record.name, "SHAPE_REPRESENTATION") ||
                            record.name == "SHAPE_REPRESENTATION_WITH_PARAMETERS"
        if is_representation && length(record.arguments) >= 3 && record.arguments[2] isa Vector
            return record.arguments
        end
    end
    return nothing
end

# 조립품 연결: child 표현을 parent 표현 안에 motion으로 놓는다.
struct Placement
    child::Int
    motion::RigidMotion
end

"""
    placed_parts(file, opened=[file.path]) -> Vector{StepPart}

모든 입체와 그 자리. 표현들을 그래프로 보고 부모가 없는 표현부터 내려간다.

- 옮김이 없는 SHAPE_REPRESENTATION_RELATIONSHIP: 두 표현이 같은 좌표계를 쓴다 (한 묶음).
- 옮김이 있는 관계: item_1은 rep_1 안의, item_2는 rep_2 안의 같은 자리다. rep_1 → rep_2 옮김 T = M₂ M₁⁻¹.
- MAPPED_ITEM: 원본 표현을 T = M_target M_origin⁻¹로 놓는다.
- 다른 파일을 가리키는 표현: 그 파일의 부품을 같은 좌표계에 놓는다. `opened`는 지금까지 연 파일의 차례다.
"""
function placed_parts(file::StepFile, opened::Vector{String}=[file.path])
    representations = Dict{Int, Vector{Any}}()
    for (id, records) in file.instances
        data = representation_data(records)
        if data !== nothing
            representations[id] = data
        end
    end
    units = Dict(id => context_units(file, data[3]) for (id, data) in representations)
    group = Dict(id => id for id in keys(representations))
    group_of(id) = group[id] == id ? id : (group[id] = group_of(group[id]))

    component_representations = assembly_components(file)
    moved_relations = Tuple{Int, Int, RigidMotion}[]
    for id in sort!(collect(keys(file.instances)))
        records = file.instances[id]
        relation = find_record(records, "REPRESENTATION_RELATIONSHIP")
        if relation === nothing
            relation = find_record(records, "SHAPE_REPRESENTATION_RELATIONSHIP")
        end
        if relation === nothing || length(relation.arguments) < 4
            continue
        end
        first_id = relation.arguments[3] isa StepReference ? relation.arguments[3].id : 0
        second_id = relation.arguments[4] isa StepReference ? relation.arguments[4].id : 0
        if !haskey(representations, first_id) || !haskey(representations, second_id)
            continue
        end
        with_motion = find_record(records, "REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION")
        if with_motion === nothing
            group[group_of(first_id)] = group_of(second_id)
            continue
        end
        transformation = main_record(file, with_motion.arguments[end])
        if startswith(transformation.name, "CARTESIAN_TRANSFORMATION_OPERATOR")
            motion = operator_motion(file, units[second_id], transformation)
        elseif transformation.name == "ITEM_DEFINED_TRANSFORMATION"
            first_frame = read_frame(file, units[first_id], transformation.arguments[3])
            second_frame = read_frame(file, units[second_id], transformation.arguments[4])
            motion = compose_motions(frame_motion(second_frame), inverse_motion(frame_motion(first_frame)))
        else
            unsupported_entity("transformation", with_motion.arguments[end], [transformation])
        end
        # 보통 rep_1이 부품, rep_2가 조립품이다. 부품 정보가 반대라고 하면 뒤집는다.
        component = get(component_representations, id, 0)
        if component == second_id && component != first_id
            push!(moved_relations, (second_id, first_id, inverse_motion(motion)))
        else
            push!(moved_relations, (first_id, second_id, motion))
        end
    end

    children = Dict{Int, Vector{Placement}}()
    has_parent = Set{Int}()
    for (child, parent, motion) in moved_relations
        push!(get!(children, group_of(parent), Placement[]), Placement(group_of(child), motion))
        push!(has_parent, group_of(child))
    end
    solids = Dict{Int, Vector{StepPart}}()
    open_surfaces = Dict{Int, Vector{StepPart}}()
    placed_solids = Set{Int}()
    for id in sort!(collect(keys(representations)))
        for item in representations[id][2]
            is_known = item isa StepReference && haskey(file.instances, item.id)
            if !is_known
                continue
            end
            records = step_records(file, item)
            if is_solid_record(records)
                if item.id ∉ placed_solids
                    kind = is_open_surface(file, item) ? open_surfaces : solids
                    part = StepPart(file, solid_name(file, item), [item], units[id], IDENTITY_MOTION)
                    push!(get!(kind, group_of(id), StepPart[]), part)
                    push!(placed_solids, item.id)
                end
            elseif has_record(records, "MAPPED_ITEM")
                source, motion = mapped_item_motion(file, units, id, find_record(records, "MAPPED_ITEM"))
                push!(get!(children, group_of(id), Placement[]), Placement(group_of(source), motion))
                push!(has_parent, group_of(source))
            end
        end
    end

    for (id, surfaces) in open_surfaces
        push!(get!(solids, id, StepPart[]), joined_surfaces(surfaces))
    end
    for (id, name) in external_files(file, representations)
        # 형상이 이 파일에도 있으면 다른 파일은 읽지 않는다.
        if !haskey(solids, group_of(id))
            solids[group_of(id)] = external_parts(file, name, opened)
        end
    end

    parts = StepPart[]
    roots = [id for id in sort!(unique(group_of.(collect(keys(representations))))) if id ∉ has_parent]
    for root in roots
        collect_parts!(parts, solids, children, root, IDENTITY_MOTION, 0)
    end
    # 어느 표현에도 들어 있지 않은 입체는 제자리에 둔다.
    if isempty(parts)
        for id in sort!(collect(keys(file.instances)))
            if is_solid_record(file.instances[id])
                reference = StepReference(id)
                push!(parts, StepPart(file, solid_name(file, reference), [reference], context_units(file, nothing), IDENTITY_MOTION))
            end
        end
    end
    return parts
end

is_solid_record(records::Vector{StepRecord}) = any(record -> record.name in SOLID_TYPES || record.name in SURFACE_MODEL_TYPES, records)

# 닫힌 껍질 (CLOSED_SHELL)이 아닌 조각이 있는 곡면 모형이면 참
function is_open_surface(file::StepFile, reference::StepReference)
    record = main_record(file, reference)
    return record.name in SURFACE_MODEL_TYPES && any(shell -> !is_closed_shell(file, shell), record.arguments[2])
end

function is_closed_shell(file::StepFile, reference::StepReference)
    record = main_record(file, reference)
    return record.name in ("CLOSED_SHELL", "ORIENTED_CLOSED_SHELL")
end

# 같은 좌표계의 열린 곡면들은 함께 입체 하나를 이룬다고 본다 (면마다 곡면 모형을 따로 쓰는 CAD가 있다).
function joined_surfaces(surfaces::Vector{StepPart})
    first_part = surfaces[1]
    return StepPart(first_part.file, first_part.name, reduce(vcat, part.references for part in surfaces), first_part.units, first_part.motion)
end

"""
    external_files(file, representations) -> Vector{Pair{Int, Vector{String}}}

형상을 다른 파일에 둔 표현 번호 → 파일 이름 후보. 표현과 문서는 PROPERTY_DEFINITION_REPRESENTATION (CAx-IF 권장 방법) 또는
APPLIED_DOCUMENT_REFERENCE와 부품 정의로 이어진다. 이름은 APPLIED_EXTERNAL_IDENTIFICATION_ASSIGNMENT, DOCUMENT_FILE 차례로 본다.
"""
function external_files(file::StepFile, representations)
    names = Dict{Int, Vector{String}}()
    for (id, records) in file.instances
        document = find_record(records, "DOCUMENT_FILE")
        if document !== nothing
            append!(get!(names, id, String[]), filter(value -> value isa AbstractString, document.arguments[1:min(2, end)]))
        end
    end
    if isempty(names)
        return Pair{Int, Vector{String}}[]
    end
    for records in values(file.instances)
        assignment = find_record(records, "APPLIED_EXTERNAL_IDENTIFICATION_ASSIGNMENT")
        if assignment !== nothing && assignment.arguments[1] isa AbstractString
            for item in assignment.arguments[end]
                if item isa StepReference && haskey(names, item.id)
                    pushfirst!(names[item.id], assignment.arguments[1])
                end
            end
        end
    end
    representation_of = definition_representations(file)
    found = Dict{Int, Vector{String}}()
    for records in values(file.instances)
        link = find_record(records, "PROPERTY_DEFINITION_REPRESENTATION")
        if link !== nothing && all(argument -> argument isa StepReference, link.arguments)
            property = find_record(get(file.instances, link.arguments[1].id, StepRecord[]), "PROPERTY_DEFINITION")
            document = property === nothing ? nothing : property.arguments[end]
            if document isa StepReference && haskey(names, document.id) && is_shape_representation(file, link.arguments[2])
                found[link.arguments[2].id] = names[document.id]
            end
        end
        reference = find_record(records, "APPLIED_DOCUMENT_REFERENCE")
        if reference !== nothing && reference.arguments[1] isa StepReference && haskey(names, reference.arguments[1].id)
            for item in reference.arguments[end]
                representation = item isa StepReference ? get(representation_of, item.id, 0) : 0
                if haskey(representations, representation)
                    get!(found, representation, names[reference.arguments[1].id])
                end
            end
        end
    end
    return sort!(collect(found); by=first)
end

# 문서의 다른 성질 (형식, 크기)을 적은 REPRESENTATION과 구별한다.
is_shape_representation(file::StepFile, reference::StepReference) =
    any(record -> endswith(record.name, "SHAPE_REPRESENTATION"), get(file.instances, reference.id, StepRecord[]))

# 조립품 파일이 있는 폴더에서 부품 파일을 찾아 읽는다.
function external_parts(file::StepFile, names::Vector{String}, opened::Vector{String})
    path = external_path(dirname(file.path), names)
    if path in opened
        throw(ArgumentError("STEP assembly file $(repr(path)) refers to itself"))
    end
    return placed_parts(open_step_file(path), vcat(opened, path))
end

function external_path(directory::AbstractString, names::Vector{String})
    # 파일에 적힌 폴더는 만든 컴퓨터의 것이므로, 파일 이름만 쓴다. 큰 글자와 작은 글자는 구별하지 않는다.
    wanted = [String(split(name, ('/', '\\'))[end]) for name in names]
    entries = readdir(isempty(directory) ? "." : directory)
    for name in wanted
        for entry in entries
            if !isempty(name) && lowercase(entry) == lowercase(name)
                return joinpath(directory, entry)
            end
        end
    end
    listed = join(repr.(unique(filter(!isempty, wanted))), " or ")
    throw(ArgumentError("STEP assembly needs the part file $(listed); put it in the folder $(repr(directory))"))
end

open_step_file(path::AbstractString) = StepFile(String(path), parse_step_text(read(path)))

# 부품 정의 (PRODUCT_DEFINITION) 번호 → 형상 표현 번호
function definition_representations(file::StepFile)
    representation_of_definition = Dict{Int, Int}()
    for records in values(file.instances)
        link = find_record(records, "SHAPE_DEFINITION_REPRESENTATION")
        if link !== nothing && link.arguments[1] isa StepReference && link.arguments[2] isa StepReference
            shape = get(file.instances, link.arguments[1].id, StepRecord[])
            definition = find_record(shape, "PRODUCT_DEFINITION_SHAPE")
            if definition !== nothing && definition.arguments[end] isa StepReference
                representation_of_definition[definition.arguments[end].id] = link.arguments[2].id
            end
        end
    end
    return representation_of_definition
end

# CONTEXT_DEPENDENT_SHAPE_REPRESENTATION → 관계 번호와 부품 쪽 표현 번호
function assembly_components(file::StepFile)
    representation_of_definition = definition_representations(file)
    components = Dict{Int, Int}()
    for records in values(file.instances)
        dependent = find_record(records, "CONTEXT_DEPENDENT_SHAPE_REPRESENTATION")
        if dependent === nothing
            continue
        end
        shape = find_record(step_records(file, dependent.arguments[2]), "PRODUCT_DEFINITION_SHAPE")
        if shape === nothing || !(shape.arguments[end] isa StepReference)
            continue
        end
        usage = find_record(step_records(file, shape.arguments[end]), "NEXT_ASSEMBLY_USAGE_OCCURRENCE")
        if usage !== nothing && usage.arguments[5] isa StepReference
            components[dependent.arguments[1].id] = get(representation_of_definition, usage.arguments[5].id, 0)
        end
    end
    return components
end

function mapped_item_motion(file::StepFile, units, owner_id::Int, mapped::StepRecord)
    map_record = main_record(file, mapped.arguments[end - 1])
    source_id = map_record.arguments[2].id
    origin = frame_motion(read_frame(file, units[source_id], map_record.arguments[1]))
    target_reference = mapped.arguments[end]
    target_record = main_record(file, target_reference)
    if startswith(target_record.name, "CARTESIAN_TRANSFORMATION_OPERATOR")
        target = operator_motion(file, units[owner_id], target_record)
    else
        target = frame_motion(read_frame(file, units[owner_id], target_reference))
    end
    return source_id, compose_motions(target, inverse_motion(origin))
end

# CARTESIAN_TRANSFORMATION_OPERATOR_3D(이름, [설명,] 축1, 축2, 원점, 배율, 축3).
# z는 축3, x는 축1에서 z 성분을 뺀 방향, y는 축2 쪽이다. 축2가 z × x와 반대쪽이면 거울 뒤집기다.
function operator_motion(file::StepFile, units::StepUnits, record::StepRecord)
    if record.name != "CARTESIAN_TRANSFORMATION_OPERATOR_3D"
        throw(ArgumentError("STEP placement of type $(record.name) is not supported (only one scale for all directions)"))
    end
    axis1, axis2, origin, factor, axis3 = record.arguments[(end - 4):end]
    x = read_optional_direction(file, axis1)
    y = read_optional_direction(file, axis2)
    z = read_optional_direction(file, axis3)
    if z === nothing
        z = x !== nothing && y !== nothing ? cross3(x, y) : (0.0, 0.0, 1.0)
    end
    frame = AxisFrame(read_point(file, units, origin), z, x)
    side = y !== nothing && dot3(frame.y, y) < 0 ? -1.0 : 1.0
    scale = factor isa StepOmitted ? 1.0 : step_number(factor)
    return RigidMotion((scale3(frame.x, scale), scale3(frame.y, side * scale), scale3(frame.z, scale)), frame.origin)
end

const MAX_ASSEMBLY_DEPTH = 100

function collect_parts!(parts, solids, children, group::Int, motion::RigidMotion, depth::Int)
    if depth > MAX_ASSEMBLY_DEPTH
        throw(ArgumentError("STEP assembly refers to itself"))
    end
    for part in get(solids, group, StepPart[])
        push!(parts, StepPart(part.file, part.name, part.references, part.units, compose_motions(motion, part.motion)))
    end
    for placement in get(children, group, Placement[])
        collect_parts!(parts, solids, children, placement.child, compose_motions(motion, placement.motion), depth + 1)
    end
    return nothing
end

function solid_name(file::StepFile, reference::StepReference)
    for record in step_records(file, reference)
        if !isempty(record.arguments) && record.arguments[1] isa AbstractString && !isempty(record.arguments[1])
            return record.arguments[1]
        end
    end
    return "solid #$(reference.id)"
end

"""
    PlacedSolid(solid, motion)

조립품 안에 놓인 입체. φ(x) = s φ₀(M⁻¹ x), s는 옮김의 배율 (강체와 거울 뒤집기면 1)이다.
"""
struct PlacedSolid <: Shape
    solid::StepSolid
    motion::RigidMotion
    inverse::RigidMotion
    scale::Float64
    box::BoundingBox
end

function PlacedSolid(solid::StepSolid, motion::RigidMotion)
    moved = [move_point(motion, vertex) for vertex in solid.mesh.vertices]
    lo = reduce((a, b) -> min.(a, b), moved)
    hi = reduce((a, b) -> max.(a, b), moved)
    return PlacedSolid(solid, motion, inverse_motion(motion), norm3(motion.columns[1]), BoundingBox(lo, hi))
end

# 놓인 자리의 꼭짓점과 삼각형 (바깥에서 볼 때 반시계 방향)
function placed_mesh(shape::PlacedSolid)
    mesh = shape.solid.mesh
    triangles = is_mirrored(shape.motion) ? [(a, c, b) for (a, b, c) in mesh.triangles] : mesh.triangles
    return TriangleMesh(Point3[move_point(shape.motion, vertex) for vertex in mesh.vertices], triangles)
end

signed_distance(shape::PlacedSolid, x) = shape.scale * signed_distance(shape.solid, move_point(shape.inverse, point3(x)))
bounding_box(shape::PlacedSolid) = shape.box
surface_patch_count(shape::PlacedSolid, x, tolerance_m::Real) =
    surface_patch_count(shape.solid, move_point(shape.inverse, point3(x)), tolerance_m / shape.scale)
patch_curvature(shape::PlacedSolid, x, tolerance_m::Real) =
    patch_curvature(shape.solid, move_point(shape.inverse, point3(x)), tolerance_m / shape.scale) / shape.scale
enclosed_volume(shape::PlacedSolid) = shape.scale^3 * enclosed_volume(shape.solid)
surface_area(shape::PlacedSolid) = shape.scale^2 * surface_area(shape.solid)

"""
    StepModel

STEP 파일을 읽은 결과.

- `solids`: 놓인 입체 목록 (`PlacedSolid`). 이름은 `solids[i].solid.name`.
- `length_unit_m`: 파일의 길이 단위 하나가 몇 m인지 (여러 단위가 섞이면 첫 입체의 것).
- `skipped_surfaces`: 닫히지 않아 뺀 곡면 모형의 이름. 입체가 따로 있는 파일에서만 뺀다.
"""
struct StepModel
    solids::Vector{PlacedSolid}
    length_unit_m::Float64
    skipped_surfaces::Vector{String}
end

"""
    read_step_model(path; tolerance_m=nothing, tolerance_ratio=1e-4) -> StepModel

STEP 파일 (ISO 10303-21, AP203·AP214·AP242의 B-rep)을 읽어 입체마다 닫힌 표면을 만든다.
길이 단위는 파일에서 읽어 m로 바꾼다. 부품을 다른 파일에 둔 조립품이면 같은 폴더에서 그 파일도 읽는다.
곡면만 있는 모형은 곡면들이 빈틈없이 닫혀 있으면 입체로 읽는다.

`tolerance_m`은 곡면과 삼각형 표면의 최대 거리 (m)다. `nothing`이면 입체마다 상자 대각선의
`tolerance_ratio`배를 쓴다.
"""
function read_step_model(path::AbstractString; tolerance_m::Union{Nothing, Real}=nothing, tolerance_ratio::Real=AUTO_TOLERANCE_RATIO)
    if tolerance_m !== nothing && (isnan(tolerance_m) || tolerance_m <= 0)
        throw(ArgumentError("STEP tolerance must be positive, got $(tolerance_m)"))
    end
    file = open_step_file(path)
    parts = placed_parts(file)
    if isempty(parts)
        throw(ArgumentError("STEP file $(repr(path)) has no solid (MANIFOLD_SOLID_BREP, BREP_WITH_VOIDS, FACETED_BREP) and no surface model; " *
                            "export the part as a solid"))
    end
    has_solids = any(part -> !is_surface_part(part), parts)
    built = Dict{Tuple{String, Int}, Union{StepSolid, OpenSurfaceError}}()
    solids = PlacedSolid[]
    skipped = String[]
    tolerance = tolerance_m === nothing ? nothing : Float64(tolerance_m)
    for part in parts
        solid = get!(built, (part.file.path, part.references[1].id)) do
            build_part(part, tolerance, Float64(tolerance_ratio))
        end
        if solid isa StepSolid
            push!(solids, PlacedSolid(solid, part.motion))
        elseif has_solids
            push!(skipped, part.name)
        else
            throw(ArgumentError(solid.message))
        end
    end
    return StepModel(solids, parts[1].units.length_m, unique(skipped))
end

is_surface_part(part::StepPart) = main_record(part.file, part.references[1]).name in SURFACE_MODEL_TYPES

# 입체 하나를 만든다. 곡면 모형이 닫혀 있지 않으면 던지지 않고 그 오류를 돌려준다.
function build_part(part::StepPart, tolerance_m::Union{Nothing, Float64}, tolerance_ratio::Float64)
    try
        return build_step_solid(part.file, part.units, part.references, part.name, tolerance_m, tolerance_ratio)
    catch error
        if error isa OpenSurfaceError
            return error
        end
        rethrow()
    end
end

"""
    step_shape(model) -> Shape

입체를 모두 합친 도형. 입체가 하나이고 제자리이면 `StepSolid`, 아니면 `PlacedSolid` 또는 `ShapeUnion`이다.
"""
function step_shape(model::StepModel)
    shapes = Shape[placed.motion == IDENTITY_MOTION ? placed.solid : placed for placed in model.solids]
    return length(shapes) == 1 ? shapes[1] : ShapeUnion(shapes)
end

"""
    read_step(path; tolerance_m=nothing) -> Shape

STEP 파일을 부호 거리 도형으로 읽는다 (안 음수, 단위 m). 조립품은 모든 입체의 합집합이다.
자세한 것은 `read_step_model`을 본다.
"""
read_step(path::AbstractString; tolerance_m::Union{Nothing, Real}=nothing) =
    step_shape(read_step_model(path; tolerance_m=tolerance_m))
