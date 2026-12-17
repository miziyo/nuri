# 도형의 합집합, 교집합, 차집합 (CSG)이다.
# min·max 조합은 부호가 정확하고, 거리 크기는 일부 영역에서 근사(하한 또는 상한)다.

"""
    ShapeUnion(shapes...)

합집합. φ(x) = min_i φ_i(x).

부호는 정확하다. 밖에서는 거리도 정확하고, 안에서는 |φ|가 실제 거리보다 작을 수 있다.
"""
struct ShapeUnion <: Shape
    shapes::Vector{Shape}
    function ShapeUnion(shapes::Vector{<:Shape})
        if isempty(shapes)
            throw(ArgumentError("union needs at least one shape"))
        end
        return new(Vector{Shape}(shapes))
    end
end

ShapeUnion(shapes::Shape...) = ShapeUnion(collect(Shape, shapes))

function signed_distance(shape::ShapeUnion, x)
    distance = Inf
    for part in shape.shapes
        distance = min(distance, signed_distance(part, x))
    end
    return distance
end

function bounding_box(shape::ShapeUnion)
    box = bounding_box(shape.shapes[1])
    for part in shape.shapes[2:end]
        box = merge_boxes(box, bounding_box(part))
    end
    return box
end

"""
    ShapeIntersection(shapes...)

교집합. φ(x) = max_i φ_i(x). 부호는 정확하다.
"""
struct ShapeIntersection <: Shape
    shapes::Vector{Shape}
    function ShapeIntersection(shapes::Vector{<:Shape})
        if isempty(shapes)
            throw(ArgumentError("intersection needs at least one shape"))
        end
        return new(Vector{Shape}(shapes))
    end
end

ShapeIntersection(shapes::Shape...) = ShapeIntersection(collect(Shape, shapes))

function signed_distance(shape::ShapeIntersection, x)
    distance = -Inf
    for part in shape.shapes
        distance = max(distance, signed_distance(part, x))
    end
    return distance
end

function bounding_box(shape::ShapeIntersection)
    box = bounding_box(shape.shapes[1])
    for part in shape.shapes[2:end]
        other = bounding_box(part)
        lo = max.(box.lo, other.lo)
        hi = max.(lo, min.(box.hi, other.hi))
        box = BoundingBox(lo, hi)
    end
    return box
end

"""
    ShapeDifference(base, removed)

차집합 base \\ removed. φ(x) = max(φ_base(x), −φ_removed(x)). 부호는 정확하다.
"""
struct ShapeDifference{A <: Shape, B <: Shape} <: Shape
    base::A
    removed::B
end

signed_distance(shape::ShapeDifference, x) = max(signed_distance(shape.base, x), -signed_distance(shape.removed, x))

bounding_box(shape::ShapeDifference) = bounding_box(shape.base)
