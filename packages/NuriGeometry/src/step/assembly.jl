# STEP 조립품을 입체마다 나누고 입체의 이름과 번호를 다룬다. 접촉, 열전도, 충돌 해석이 함께 쓴다.

"""
    assembly_solids(shape) -> Vector{Shape}

STEP 파일에서 읽은 도형 S = ∪ Sᵢ의 입체 목록 (파일 순서)이다. 기본 도형이나 STL이 섞여 있으면 `ArgumentError`.
"""
assembly_solids(shape::Union{StepSolid, PlacedSolid}) = Shape[shape]

function assembly_solids(shape::Shape)
    is_step_assembly = shape isa ShapeUnion && all(solid -> solid isa Union{StepSolid, PlacedSolid}, shape.shapes)
    if !is_step_assembly
        throw(ArgumentError("[geometry] must be a STEP file alone to use its solids as parts"))
    end
    return copy(shape.shapes)
end

step_solid(solid::StepSolid) = solid
step_solid(placed::PlacedSolid) = placed.solid

# 입체 이름 (`nuri.jl faces`가 보이는 이름). 같은 이름이 여럿이면 "bolt 1", "bolt 2"처럼 번호를 붙인다.
function unique_solid_names(solids)
    raw = [step_solid(solid).name for solid in solids]
    names = String[]
    for (number, name) in enumerate(raw)
        if count(==(name), raw) == 1
            push!(names, name)
        else
            push!(names, "$(name) $(count(==(name), raw[1:number]))")
        end
    end
    return names
end

function solid_number(solid, names)
    number = solid isa Integer ? Int(solid) : findfirst(==(solid), names)
    if number === nothing || number ∉ eachindex(names)
        throw(ArgumentError("no solid $(repr(solid)) in the STEP file; solids: $(join(["$(k) = $(repr(name))" for (k, name) in enumerate(names)], ", "))"))
    end
    return number
end

"""
    assembly_parts(params; log=nothing, step_tolerance_ratio=1e-4) -> (; names, shapes, tables, solids)

부품이 여럿인 케이스의 부품. `[geometry]`의 STEP에 든 입체가 먼저이고, 자기 형상이 있는 `[[part]]`가 뒤에 온다.
`[[part]]`의 `solid` (입체의 번호나 이름)는 그 입체의 이름 (`name`)과 표를 정한다. `tables`는 부품마다의 `[[part]]` 표 (없으면 빈 표)이고, `solids`는 STEP의 입체다.
"""
function assembly_parts(params::AbstractDict; log::Union{Nothing, NuriCore.DecisionLog}=nothing, step_tolerance_ratio::Real=AUTO_TOLERANCE_RATIO)
    solids = haskey(params, "geometry") ? assembly_solids(shape_from_table(params["geometry"]; log=log, step_tolerance_ratio=step_tolerance_ratio)) : Shape[]
    solid_names = unique_solid_names(solids)
    names, shapes = copy(solid_names), copy(solids)
    tables = [Dict{String, Any}() for _ in solids]
    is_named = falses(length(solids))
    for (index, entry) in enumerate(get(params, "part", Any[]))
        if haskey(entry, "geometry") == haskey(entry, "solid")
            throw(ArgumentError("part $(index) needs either `solid` (a solid of the STEP assembly) or [part.geometry]"))
        elseif haskey(entry, "geometry")
            if !haskey(entry, "name")
                throw(ArgumentError("part $(index) needs `name`"))
            end
            push!(names, string(entry["name"]))
            push!(shapes, shape_from_table(entry["geometry"]; log=log, step_tolerance_ratio=step_tolerance_ratio))
            push!(tables, entry)
        else
            number = solid_number(entry["solid"], solid_names)
            if is_named[number]
                throw(ArgumentError("solid $(repr(entry["solid"])) is listed in two [[part]] entries"))
            end
            is_named[number] = true
            tables[number] = entry
            names[number] = string(get(entry, "name", names[number]))
        end
    end
    if length(shapes) < 2
        throw(ArgumentError("an assembly needs at least two parts, got $(length(shapes))"))
    elseif !allunique(names)
        throw(ArgumentError("part names must differ, got $(names)"))
    end
    return (; names, shapes, tables, solids)
end

"""
    part_number(name, names) -> Int

이름이 `name`인 부품의 번호. 없으면 `ArgumentError`.
"""
function part_number(name, names)
    number = findfirst(==(name), names)
    if number === nothing
        throw(ArgumentError("no part is named $(repr(name)); parts: $(join(repr.(names), ", "))"))
    end
    return number
end

"""
    entries_by_part(entries, label, names, solids) -> Vector{Vector{Any}}

조건 (고정, 하중, 열 조건)의 목록을 부품마다 나눈다. `solids`는 STEP 조립품의 입체이고 `names`의 앞쪽이 그 이름이다.
조립품 전체의 면 번호 (`faces`)는 부품 안의 번호로 바꾸고, 원래 번호를 `assembly_faces`에 남긴다. 여러 부품의 면을 고른 조건은 부품마다 하나씩이 된다.
"""
function entries_by_part(entries, label, names, solids)
    by_part = [Any[] for _ in names]
    if isempty(entries)
        return by_part
    end
    # 앞 입체들의 면 수의 합 (조립품의 면 번호는 입체 순서대로 이어진다).
    has_numbers = !isempty(solids) && any(entry -> haskey(entry, "faces"), entries)
    catalog = has_numbers ? boundary_faces(length(solids) == 1 ? solids[1] : ShapeUnion(solids)) : nothing
    last_face = has_numbers ? cumsum([length(boundary_faces(solid).faces) for solid in solids]) : Int[]
    for (index, entry) in enumerate(entries)
        place = "$(label) $(index)"
        named = haskey(entry, "part") ? part_number(entry["part"], names) : nothing
        if !haskey(entry, "faces") || (named !== nothing && named > length(solids))
            if named === nothing
                throw(ArgumentError("$(place) needs `part` (one of $(join(repr.(names), ", ")))"))
            end
            push!(by_part[named], entry)
            continue
        elseif isempty(solids)
            throw(ArgumentError("$(place) needs `part` (one of $(join(repr.(names), ", ")))"))
        end
        numbers = face_numbers(catalog, entry["faces"])
        # 이름으로 고른 면은 `part`가 있으면 그 부품의 면만 쓴다.
        owners = [searchsortedfirst(last_face, number) for number in numbers]
        if named !== nothing
            if any(!=(named), owners[[number in entry["faces"] for number in numbers]])
                throw(ArgumentError("$(place): some faces are not on part $(repr(entry["part"]))"))
            end
            numbers, owners = numbers[owners .== named], owners[owners .== named]
            if isempty(numbers)
                throw(ArgumentError("$(place): no such face on part $(repr(entry["part"]))"))
            end
        end
        if haskey(entry, "force") && !allequal(owners)
            throw(ArgumentError("$(place): `force` must act on one part; use one entry for each part"))
        end
        for owner in unique(owners)
            local_entry = Dict{String, Any}(entry)
            local_entry["faces"] = numbers[owners .== owner] .- (owner == 1 ? 0 : last_face[owner - 1])
            # 판단 기록에는 사용자가 아는 조립품 전체의 번호를 적는다.
            local_entry["assembly_faces"] = numbers[owners .== owner]
            push!(by_part[owner], local_entry)
        end
    end
    return by_part
end
