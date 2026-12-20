# 부호 거리 함수(SDF)로 정의한 기본 도형이다.
# 부호 규칙: 도형 안은 음수, 경계는 0, 밖은 양수다. 단위는 m다.

"""
    Shape

부호 거리 함수 φ(x)를 가진 3차원 도형의 상위 타입이다.

- φ(x) < 0: 도형 안, φ(x) = 0: 경계, φ(x) > 0: 도형 밖.
- 모든 하위 타입은 `signed_distance(shape, x)`와 `bounding_box(shape)`를 정의한다.
"""
abstract type Shape end

"""
    signed_distance(shape, x) -> Float64

점 `x` (m)에서 도형 경계까지의 부호 거리 (m).
"""
function signed_distance end

"""
    bounding_box(shape) -> BoundingBox

도형을 모두 담는 축 정렬 상자.
"""
function bounding_box end

"""
    is_inside(shape, x) -> Bool

φ(x) ≤ 0이면 참이다.
"""
is_inside(shape::Shape, x) = signed_distance(shape, x) <= 0.0

"""
    Sphere(center, radius_m)

구. φ(x) = |x − c| − R. 정확한 거리다.
"""
struct Sphere <: Shape
    center::Point3
    radius_m::Float64
    function Sphere(center, radius_m::Real)
        if !isfinite(radius_m) || radius_m <= 0
            throw(ArgumentError("sphere radius must be positive, got $(radius_m)"))
        end
        return new(point3(center), Float64(radius_m))
    end
end

signed_distance(shape::Sphere, x) = norm3(sub3(point3(x), shape.center)) - shape.radius_m

function bounding_box(shape::Sphere)
    radius = (shape.radius_m, shape.radius_m, shape.radius_m)
    return BoundingBox(sub3(shape.center, radius), add3(shape.center, radius))
end

"""
    Box(center, size)

축 정렬 직육면체. `size`는 변 길이 (m) 세 개다.

q = |x − c| − s/2 (성분별)일 때 φ(x) = |max(q, 0)| + min(max(q₁, q₂, q₃), 0). 정확한 거리다.
"""
struct Box <: Shape
    center::Point3
    half_size::Point3
    function Box(center, size)
        size_point = point3(size)
        if !all(size_point .> 0)
            throw(ArgumentError("box size must be positive, got $(size_point)"))
        end
        return new(point3(center), scale3(size_point, 0.5))
    end
end

function signed_distance(shape::Box, x)
    offset = sub3(point3(x), shape.center)
    # q: 각 축에서 면까지의 부호 있는 거리
    q = (abs(offset[1]) - shape.half_size[1],
         abs(offset[2]) - shape.half_size[2],
         abs(offset[3]) - shape.half_size[3])
    outside_part = norm3((max(q[1], 0.0), max(q[2], 0.0), max(q[3], 0.0)))
    inside_part = min(max(q[1], q[2], q[3]), 0.0)
    return outside_part + inside_part
end

bounding_box(shape::Box) = BoundingBox(sub3(shape.center, shape.half_size), add3(shape.center, shape.half_size))

"""
    Cylinder(center, axis, radius_m, length_m)

양 끝이 막힌 원기둥. `axis`는 축 방향 (정규화한다), `length_m`은 전체 길이다.

축 방향 거리 a = (x − c)·n, 반지름 방향 거리 ρ = |x − c − a n|일 때
2차원 상자 (ρ − R, |a| − L/2)의 거리 공식을 쓴다. 정확한 거리다.
"""
struct Cylinder <: Shape
    center::Point3
    axis::Point3
    radius_m::Float64
    half_length_m::Float64
    function Cylinder(center, axis, radius_m::Real, length_m::Real)
        axis_point = point3(axis)
        axis_length = norm3(axis_point)
        if !isfinite(axis_length) || axis_length <= 0
            throw(ArgumentError("cylinder axis must be nonzero"))
        end
        if !isfinite(radius_m) || radius_m <= 0
            throw(ArgumentError("cylinder radius must be positive, got $(radius_m)"))
        end
        if !isfinite(length_m) || length_m <= 0
            throw(ArgumentError("cylinder length must be positive, got $(length_m)"))
        end
        return new(point3(center), scale3(axis_point, 1 / axis_length), Float64(radius_m), 0.5 * Float64(length_m))
    end
end

function signed_distance(shape::Cylinder, x)
    offset = sub3(point3(x), shape.center)
    axial_m = dot3(offset, shape.axis)
    radial_vector = sub3(offset, scale3(shape.axis, axial_m))
    radial_m = norm3(radial_vector)
    # 2차원 (반지름, 축) 상자의 부호 거리
    q_radial = radial_m - shape.radius_m
    q_axial = abs(axial_m) - shape.half_length_m
    outside_part = hypot(max(q_radial, 0.0), max(q_axial, 0.0))
    inside_part = min(max(q_radial, q_axial), 0.0)
    return outside_part + inside_part
end

function bounding_box(shape::Cylinder)
    # 축 끝 원판 두 개를 담는 상자: 축 성분 n_i에 대해 반지름 방향 폭은 R √(1 − n_i²)
    half = ntuple(3) do axis_index
        n_component = shape.axis[axis_index]
        abs(n_component) * shape.half_length_m + shape.radius_m * sqrt(max(1.0 - n_component^2, 0.0))
    end
    return BoundingBox(sub3(shape.center, half), add3(shape.center, half))
end

"""
    Translated(shape, offset)

도형을 `offset` (m)만큼 옮긴다. φ'(x) = φ(x − offset).
"""
struct Translated{S <: Shape} <: Shape
    shape::S
    offset::Point3
end

Translated(shape::Shape, offset) = Translated(shape, point3(offset))

signed_distance(shape::Translated, x) = signed_distance(shape.shape, sub3(point3(x), shape.offset))

function bounding_box(shape::Translated)
    inner = bounding_box(shape.shape)
    return BoundingBox(add3(inner.lo, shape.offset), add3(inner.hi, shape.offset))
end
