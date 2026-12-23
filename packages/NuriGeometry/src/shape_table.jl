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
    shape_from_table(geometry; base_directory=".", log=nothing, step_tolerance_ratio=1e-4) -> Shape

`[geometry]` 표를 도형으로 바꾼다.

- `stl` (선택): STL 파일 경로 (케이스 파일 기준 상대 경로 가능), `stl_scale` (기본 1.0).
- `step` (선택): STEP CAD 파일 경로. 길이 단위는 파일에서 읽는다. `step_tolerance` (m 또는 `"auto"`, 기본 `"auto"`)는
  곡면과 삼각형 표면의 최대 거리다. 자동: 입체마다 상자 대각선의 `step_tolerance_ratio`배. `stl`과 함께 쓸 수 없다.
- `[[geometry.shapes]]`: 기본 도형 목록. 각 도형의 `operation`은 `"union"` (기본),
  `"difference"`, `"intersection"`이다. 앞에서부터 차례로 합친다:
  S₀ = 첫 도형 (또는 STL, STEP), S_{i} = S_{i−1} ∪ / \\ / ∩ A_i.

`log` (`NuriCore.DecisionLog`)를 주면 STEP에서 읽은 단위·입체 수·부피와 자동 허용 오차를 기록한다.
"""
function shape_from_table(geometry::AbstractDict; base_directory::AbstractString=".",
                          log::Union{Nothing, NuriCore.DecisionLog}=nothing, step_tolerance_ratio::Real=AUTO_TOLERANCE_RATIO)
    current = nothing
    if haskey(geometry, "stl") && haskey(geometry, "step")
        throw(ArgumentError("geometry can use `stl` or `step`, not both"))
    end
    if haskey(geometry, "stl")
        path = joinpath(base_directory, geometry["stl"])
        current = read_stl(path; scale=get(geometry, "stl_scale", 1.0))
    end
    if haskey(geometry, "step")
        current = step_shape_from_table(geometry, base_directory, log === nothing ? NuriCore.DecisionLog() : log, step_tolerance_ratio)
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
        throw(ArgumentError("geometry needs `stl`, `step` or at least one [[geometry.shapes]] entry"))
    end
    return current
end

# STEP 파일을 읽고, 사용자가 확인할 값 (단위, 입체 수, 부피, 허용 오차)을 기록한다.
function step_shape_from_table(geometry::AbstractDict, base_directory::AbstractString, log::NuriCore.DecisionLog, tolerance_ratio::Real)
    path = joinpath(base_directory, geometry["step"])
    setting = get(geometry, "step_tolerance", "auto")
    model = read_step_model(path; tolerance_m=NuriCore.is_auto_value(setting) ? nothing : setting, tolerance_ratio=tolerance_ratio)
    volume_m3 = round(sum(enclosed_volume, model.solids); sigdigits=5)
    push!(log, NuriCore.SettingDecision("geometry.step", geometry["step"], :user,
        "길이 단위 하나 = $(round(model.length_unit_m; sigdigits=6)) m, 입체 $(length(model.solids))개, 부피 합 $(volume_m3) m³"))
    if !isempty(model.skipped_surfaces)
        push!(log, NuriCore.SettingDecision("geometry.skipped_surfaces", length(model.skipped_surfaces), :auto,
            "주의: 닫히지 않은 곡면은 입체가 아니라서 뺌: $(join(model.skipped_surfaces, ", "))"))
    end
    NuriCore.decide_setting!(log, geometry, "step_tolerance"; name="geometry.step_tolerance") do
        used_m = maximum(placed.solid.tolerance_m for placed in model.solids)
        (used_m, "입체 상자 대각선의 $(tolerance_ratio)배 (가장 큰 입체 기준, 단위 m)")
    end
    return step_shape(model)
end
