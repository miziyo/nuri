# 3차원 점과 벡터의 기본 연산이다.
# 점은 `NTuple{3, Float64}` (단위 m)로 표현하여 할당 없이 계산한다.

"""
    Point3

3차원 점 또는 벡터 (x, y, z). 위치의 단위는 m다.
"""
const Point3 = NTuple{3, Float64}

"""
    point3(values) -> Point3

길이 3의 수 벡터나 튜플을 `Point3`로 바꾼다. 길이가 3이 아니거나 유한하지 않으면 `ArgumentError`.
"""
function point3(values)
    if length(values) != 3
        throw(ArgumentError("a 3D point needs 3 coordinates, got $(length(values))"))
    end
    point = (Float64(values[1]), Float64(values[2]), Float64(values[3]))
    if !all(isfinite, point)
        throw(ArgumentError("point coordinates must be finite, got $(point)"))
    end
    return point
end

add3(a::Point3, b::Point3) = (a[1] + b[1], a[2] + b[2], a[3] + b[3])
sub3(a::Point3, b::Point3) = (a[1] - b[1], a[2] - b[2], a[3] - b[3])
scale3(a::Point3, factor::Real) = (factor * a[1], factor * a[2], factor * a[3])
dot3(a::Point3, b::Point3) = a[1] * b[1] + a[2] * b[2] + a[3] * b[3]
norm3(a::Point3) = sqrt(dot3(a, a))

function cross3(a::Point3, b::Point3)
    cx = a[2] * b[3] - a[3] * b[2]
    cy = a[3] * b[1] - a[1] * b[3]
    cz = a[1] * b[2] - a[2] * b[1]
    return (cx, cy, cz)
end

"""
    BoundingBox(lo, hi)

축 정렬 상자. `lo`와 `hi`는 아래·위 모서리 (m)다.
"""
struct BoundingBox
    lo::Point3
    hi::Point3
    function BoundingBox(lo, hi)
        lo_point = point3(lo)
        hi_point = point3(hi)
        if !all(lo_point .<= hi_point)
            throw(ArgumentError("bounding box needs lo <= hi, got lo=$(lo_point), hi=$(hi_point)"))
        end
        return new(lo_point, hi_point)
    end
end

box_extent(box::BoundingBox) = sub3(box.hi, box.lo)

"""
    expand_box(box, margin_m) -> BoundingBox

모든 방향으로 `margin_m`만큼 넓힌 상자.
"""
function expand_box(box::BoundingBox, margin_m::Real)
    margin = (Float64(margin_m), Float64(margin_m), Float64(margin_m))
    return BoundingBox(sub3(box.lo, margin), add3(box.hi, margin))
end

function merge_boxes(first::BoundingBox, second::BoundingBox)
    lo = min.(first.lo, second.lo)
    hi = max.(first.hi, second.hi)
    return BoundingBox(lo, hi)
end
