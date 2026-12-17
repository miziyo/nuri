# 케이스 파일(TOML)의 형상 표를 도형으로 바꾼다.

"""
    primitive_from_table(table) -> Shape

기본 도형 하나. `type`에 따라 다음 키를 읽는다 (단위 m).

- `"sphere"`: `center`, `radius`
- `"box"`: `center`, `size`
- `"cylinder"`: `center`, `axis`, `radius`, `length`
"""
function primitive_from_table(table::AbstractDict)
    shape_type = get(table, "type", nothing)
    if shape_type == "sphere"
        return Sphere(required_key(table, "center"), required_key(table, "radius"))
    elseif shape_type == "box"
        return Box(required_key(table, "center"), required_key(table, "size"))
    elseif shape_type == "cylinder"
        return Cylinder(required_key(table, "center"), required_key(table, "axis"),
                        required_key(table, "radius"), required_key(table, "length"))
    end
    throw(ArgumentError("unknown shape type $(repr(shape_type)); available: sphere, box, cylinder"))
end

function required_key(table::AbstractDict, key::AbstractString)
    if !haskey(table, key)
        throw(ArgumentError("shape table needs key $(repr(key))"))
    end
    return table[key]
end

"""
    shape_from_table(geometry; base_directory=".") -> Shape

`[geometry]` 표를 도형으로 바꾼다.

- `stl` (선택): STL 파일 경로 (케이스 파일 기준 상대 경로 가능), `stl_scale` (기본 1.0).
- `[[geometry.shapes]]`: 기본 도형 목록. 각 도형의 `operation`은 `"union"` (기본),
  `"difference"`, `"intersection"`이다. 앞에서부터 차례로 합친다:
  S₀ = 첫 도형 (또는 STL), S_{i} = S_{i−1} ∪ / \\ / ∩ A_i.
"""
function shape_from_table(geometry::AbstractDict; base_directory::AbstractString=".")
    current = nothing
    if haskey(geometry, "stl")
        path = joinpath(base_directory, geometry["stl"])
        current = read_stl(path; scale=get(geometry, "stl_scale", 1.0))
    end
    for entry in get(geometry, "shapes", Any[])
        primitive = primitive_from_table(entry)
        operation = get(entry, "operation", "union")
        if current === nothing
            if operation != "union"
                throw(ArgumentError("the first shape must use operation \"union\", got $(repr(operation))"))
            end
            current = primitive
        elseif operation == "union"
            current = ShapeUnion(current, primitive)
        elseif operation == "difference"
            current = ShapeDifference(current, primitive)
        elseif operation == "intersection"
            current = ShapeIntersection(current, primitive)
        else
            throw(ArgumentError("unknown shape operation $(repr(operation)); available: union, difference, intersection"))
        end
    end
    if current === nothing
        throw(ArgumentError("geometry needs `stl` or at least one [[geometry.shapes]] entry"))
    end
    return current
end
