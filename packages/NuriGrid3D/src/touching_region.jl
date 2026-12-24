# 다른 물체와 맞닿은 표면을 가려내는 영역. 표면의 적분 조각을 맞닿은 부분의 테두리에서 자르는 데 쓴다.
#
# 맞닿은 면에서는 다른 물체의 φ가 0이라서 안과 밖을 가릴 수 없다. 그래서 틈 (φ_자기 + φ_다른)이 허용 틈보다 작은 곳을 영역으로 본다.

"""
    TouchingShape(own, other, gap_m)

`own`의 표면 가운데 `other`와의 틈이 `gap_m`보다 작은 곳: φ(x) = (φ_own(x) + φ_other(x) − gap) / 2 ≤ 0.
근사한 표면이 진짜 표면에서 벗어난 만큼은 두 거리의 합에서 지워진다. 둘로 나누므로 |∇φ| ≤ 1이다.
"""
struct TouchingShape{A <: Shape, B <: Shape} <: Shape
    own::A
    other::B
    gap_m::Float64
end

NuriGeometry.signed_distance(shape::TouchingShape, x) =
    (signed_distance(shape.own, x) + signed_distance(shape.other, x) - shape.gap_m) / 2
NuriGeometry.bounding_box(shape::TouchingShape) = NuriGeometry.expand_box(bounding_box(shape.other), shape.gap_m)

# 맞닿은 곳에서 φ는 거의 −gap/2로 고르고 테두리 밖에서 커진다. 꼭짓점 값의 1차 보간으로는 테두리를 찾지 못하므로 모서리마다 반씩 나눠 찾는다.
struct TouchingAtom{S <: TouchingShape} <: ImplicitAtom
    shape::S
end

atom_value(atom::TouchingAtom, x) = signed_distance(atom.shape, x)
translate_atom(atom::TouchingAtom, offset) =
    TouchingAtom(TouchingShape(Translated(atom.shape.own, offset), Translated(atom.shape.other, offset), atom.shape.gap_m))
build_formula!(atoms, shape::TouchingShape, offset) = add_atom!(atoms, translate_atom(TouchingAtom(shape), offset))

function clip_triangles_by_atom!(kept_triangles, atom::TouchingAtom, sense::Bool, triangles, to_physical, snap_m)
    for triangle in triangles
        values = map(point -> clip_value(atom, sense, point, to_physical, snap_m), triangle.points)
        clip_triangle!(kept_triangles, triangle.points, crossing_values(atom, triangle.points, values, to_physical), triangle)
    end
    return kept_triangles
end

# 홀로 다른 쪽에 있는 꼭짓점의 값을 ±1로 두고, 1차 보간이 진짜 테두리를 지나도록 나머지 두 꼭짓점의 값을 바꾼다.
function crossing_values(atom::TouchingAtom, points, values, to_physical)
    negative_count = count(<(0), values)
    if negative_count == 0 || negative_count == 3
        return values
    end
    alone = findfirst(value -> (value < 0) == (negative_count == 1), values)
    side = sign(values[alone])
    is_inside = atom_value(atom, to_physical(points[alone])) < 0
    return ntuple(3) do vertex
        if vertex == alone
            return side
        end
        low, high = 0.0, 1.0
        for _ in 1:30
            middle = (low + high) / 2
            x = add3(points[alone], scale3(sub3(points[vertex], points[alone]), middle))
            low, high = (atom_value(atom, to_physical(x)) < 0) == is_inside ? (middle, high) : (low, middle)
        end
        share = clamp((low + high) / 2, 1e-9, 1 - 1e-9)
        # t = v₁ / (v₁ − v₂) = share가 되는 v₂
        return -side * (1 - share) / share
    end
end

"""
    touching_region(own, other, gap_m) -> Shape

`own`의 표면에서 `other`와 맞닿은 부분을 자를 영역. `other`가 상자와 원통으로 된 형상이면 `gap_m`만큼 키운 형상이다. 그러면 칸보다 작은 물체도 정확히 자른다.
그 밖의 형상은 `TouchingShape`다.
"""
function touching_region(own::Shape, other::Shape, gap_m::Real)
    grown = grown_shape(other, Float64(gap_m))
    return grown === nothing ? TouchingShape(own, other, Float64(gap_m)) : grown
end

grown_shape(shape::Shape, gap_m) = nothing
grown_shape(shape::Box, gap_m) = Box(shape.center, scale3(add3(shape.half_size, (gap_m, gap_m, gap_m)), 2.0))
grown_shape(shape::Cylinder, gap_m) = Cylinder(shape.center, shape.axis, shape.radius_m + gap_m, 2 * (shape.half_length_m + gap_m))

function grown_shape(shape::Translated, gap_m)
    grown = grown_shape(shape.shape, gap_m)
    return grown === nothing ? nothing : Translated(grown, shape.offset)
end

function grown_shape(shape::ShapeUnion, gap_m)
    grown = [grown_shape(part, gap_m) for part in shape.shapes]
    return any(isnothing, grown) ? nothing : ShapeUnion(grown)
end
