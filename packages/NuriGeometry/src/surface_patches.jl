# 점 근처에 있는 매끄러운 표면 조각의 수를 센다. 2개 이상이면 그 점은 뾰족한 모서리 근처다.
# 세분화의 곡률 판단에서 모서리 (곡률이 정의되지 않음)를 매끄러운 곡면과 구별하는 데 쓴다.

"""
    surface_patch_count(shape, x, tolerance_m) -> Int

점 `x`에서 `tolerance_m` 안에 있는, 형상 경계를 이루는 매끄러운 표면 조각의 수.

- 구: 경계가 가까우면 1.
- 상자: 면 6개 가운데 가까운 면의 수 (모서리 근처 2, 꼭짓점 근처 3).
- 원기둥: 옆면과 두 끝면 가운데 가까운 것의 수.
- CSG: 자식의 조각 가운데 결과 경계에 남는 것만 센다 (다른 자식에 묻힌 조각은 빼고).
- STL, 표본 도형: 경계가 가까우면 1 (모서리 정보가 없다).
"""
function surface_patch_count end

surface_patch_count(shape::Sphere, x, tolerance_m::Real) = abs(signed_distance(shape, x)) <= tolerance_m ? 1 : 0
surface_patch_count(shape::TriangleMesh, x, tolerance_m::Real) = abs(signed_distance(shape, x)) <= tolerance_m ? 1 : 0
surface_patch_count(shape::SampledShape, x, tolerance_m::Real) = abs(signed_distance(shape, x)) <= tolerance_m ? 1 : 0
surface_patch_count(shape::Translated, x, tolerance_m::Real) = surface_patch_count(shape.shape, sub3(point3(x), shape.offset), tolerance_m)

function surface_patch_count(shape::Box, x, tolerance_m::Real)
    offset = sub3(point3(x), shape.center)
    q = (abs(offset[1]) - shape.half_size[1], abs(offset[2]) - shape.half_size[2], abs(offset[3]) - shape.half_size[3])
    count = 0
    for axis in 1:3
        # 면 axis가 가깝고, 다른 축으로는 면의 범위 안 (또는 여유 안)이어야 한다.
        if abs(q[axis]) <= tolerance_m && all(other -> q[other] <= tolerance_m, 1:3)
            count += 1
        end
    end
    return count
end

function surface_patch_count(shape::Cylinder, x, tolerance_m::Real)
    offset = sub3(point3(x), shape.center)
    axial_m = dot3(offset, shape.axis)
    radial_m = norm3(sub3(offset, scale3(shape.axis, axial_m)))
    q_radial = radial_m - shape.radius_m
    q_axial = abs(axial_m) - shape.half_length_m
    count = 0
    if abs(q_radial) <= tolerance_m && q_axial <= tolerance_m
        count += 1
    end
    if abs(q_axial) <= tolerance_m && q_radial <= tolerance_m
        count += 1
    end
    return count
end

function surface_patch_count(shape::ShapeUnion, x, tolerance_m::Real)
    count = 0
    for (part_index, part) in enumerate(shape.shapes)
        # 다른 자식 안에 묻힌 조각은 합집합 경계가 아니다.
        buried = any(other -> other != part_index && signed_distance(shape.shapes[other], x) < -tolerance_m, eachindex(shape.shapes))
        if !buried
            count += surface_patch_count(part, x, tolerance_m)
        end
    end
    return count
end

function surface_patch_count(shape::ShapeIntersection, x, tolerance_m::Real)
    count = 0
    for (part_index, part) in enumerate(shape.shapes)
        # 다른 자식 밖에 있는 조각은 교집합 경계가 아니다.
        outside = any(other -> other != part_index && signed_distance(shape.shapes[other], x) > tolerance_m, eachindex(shape.shapes))
        if !outside
            count += surface_patch_count(part, x, tolerance_m)
        end
    end
    return count
end

function surface_patch_count(shape::ShapeDifference, x, tolerance_m::Real)
    count = 0
    # base의 조각은 removed 안이 아니어야 남는다.
    if signed_distance(shape.removed, x) >= -tolerance_m
        count += surface_patch_count(shape.base, x, tolerance_m)
    end
    # removed의 조각은 base 안이어야 구멍의 벽이 된다.
    if signed_distance(shape.base, x) <= tolerance_m
        count += surface_patch_count(shape.removed, x, tolerance_m)
    end
    return count
end

"""
    patch_curvature(shape, x, tolerance_m) -> Union{Float64, Nothing}

점 `x`에서 `tolerance_m` 안의 경계 조각들의 곡률 (주곡률의 합 |κ₁ + κ₂|, 1/m) 가운데 가장 큰 값.
기본 도형은 정확한 값이다: 구 2/R, 원기둥 옆면 1/R, 평면 0. 가까운 조각이 없으면 0.
곡률 식이 없는 도형 (STL, 표본 도형)이 섞이면 `nothing`을 반환한다 (차분으로 재야 함).
"""
function patch_curvature end

patch_curvature(shape::Sphere, x, tolerance_m::Real) = abs(signed_distance(shape, x)) <= tolerance_m ? 2 / shape.radius_m : 0.0
patch_curvature(shape::Box, x, tolerance_m::Real) = 0.0
patch_curvature(shape::TriangleMesh, x, tolerance_m::Real) = nothing
patch_curvature(shape::SampledShape, x, tolerance_m::Real) = nothing
patch_curvature(shape::Translated, x, tolerance_m::Real) = patch_curvature(shape.shape, sub3(point3(x), shape.offset), tolerance_m)

function patch_curvature(shape::Cylinder, x, tolerance_m::Real)
    offset = sub3(point3(x), shape.center)
    axial_m = dot3(offset, shape.axis)
    radial_m = norm3(sub3(offset, scale3(shape.axis, axial_m)))
    q_radial = radial_m - shape.radius_m
    q_axial = abs(axial_m) - shape.half_length_m
    # 옆면만 곡률 1/R를 가진다. 끝면은 평면이다.
    if abs(q_radial) <= tolerance_m && q_axial <= tolerance_m
        return 1 / shape.radius_m
    end
    return 0.0
end

function combine_curvatures(values)
    largest = 0.0
    for value in values
        if value === nothing
            return nothing
        end
        largest = max(largest, value)
    end
    return largest
end

function patch_curvature(shape::ShapeUnion, x, tolerance_m::Real)
    values = Union{Float64, Nothing}[]
    for (part_index, part) in enumerate(shape.shapes)
        buried = any(other -> other != part_index && signed_distance(shape.shapes[other], x) < -tolerance_m, eachindex(shape.shapes))
        if !buried
            push!(values, patch_curvature(part, x, tolerance_m))
        end
    end
    return combine_curvatures(values)
end

function patch_curvature(shape::ShapeIntersection, x, tolerance_m::Real)
    values = Union{Float64, Nothing}[]
    for (part_index, part) in enumerate(shape.shapes)
        outside = any(other -> other != part_index && signed_distance(shape.shapes[other], x) > tolerance_m, eachindex(shape.shapes))
        if !outside
            push!(values, patch_curvature(part, x, tolerance_m))
        end
    end
    return combine_curvatures(values)
end

function patch_curvature(shape::ShapeDifference, x, tolerance_m::Real)
    values = Union{Float64, Nothing}[]
    if signed_distance(shape.removed, x) >= -tolerance_m
        push!(values, patch_curvature(shape.base, x, tolerance_m))
    end
    if signed_distance(shape.base, x) <= tolerance_m
        push!(values, patch_curvature(shape.removed, x, tolerance_m))
    end
    return combine_curvatures(values)
end
