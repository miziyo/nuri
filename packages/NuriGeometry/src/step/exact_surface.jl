# 삼각형 표면 위의 점에서 바탕 CAD 곡면의 정확한 자리와 법선을 구한다.

"""
    exact_surface_plane(shape, x, direction) -> Union{Nothing, Tuple{Point3, Point3}}

삼각형 표면 가까이의 점 `x` 옆에 있는 CAD 곡면의 접평면 (곡면 위의 점, 바깥 단위 법선)이다.
삼각형 오차 안에 면이 여럿이면 바깥 법선이 `direction`과 가장 가까운 면을 고른다 (모서리 근처).
STEP 곡면이 없으면 (기본 도형, STL) `nothing`이다.

삼각형 위의 (u, v)를 보간하고 가우스–뉴턴으로 한 번 고친다: (Δu, Δv) = argmin |S_u Δu + S_v Δv − (x − S)|.
"""
exact_surface_plane(shape::Shape, x, direction) = nothing

function exact_surface_plane(solid::StepSolid, x, direction)
    point = point3(x)
    planes = Tuple{Point3, Point3}[]
    for (face_index, (_, triangle, on_triangle)) in near_faces(solid, point, solid.tolerance_m)
        face = solid.faces[face_index]
        u, v = parameters_on_triangle(solid, triangle, on_triangle)
        position, slope_u, slope_v = surface_derivatives(face.surface, u, v)
        change_u, change_v = least_squares_step(slope_u, slope_v, sub3(point, position))
        u, v = u + change_u, v + change_v
        normal = surface_normal(face.surface, u, v)
        # 특이점 (원뿔 꼭짓점, 구의 극)에는 법선이 없다.
        if norm3(normal) > 0
            push!(planes, (surface_derivatives(face.surface, u, v)[1], face.same_normal ? normal : scale3(normal, -1.0)))
        end
    end
    return best_facing_plane(planes, direction)
end

function exact_surface_plane(shape::PlacedSolid, x, direction)
    # 크기와 거울 배치가 있어도 역변환 회전은 방향을 그대로 옮긴다 (길이만 바뀐다).
    plane = exact_surface_plane(shape.solid, move_point(shape.inverse, point3(x)), rotate_vector(shape.inverse, point3(direction)))
    if plane === nothing
        return nothing
    end
    normal = rotate_vector(shape.motion, plane[2])
    return move_point(shape.motion, plane[1]), scale3(normal, 1 / norm3(normal))
end

exact_surface_plane(shape::Union{ShapeUnion, ShapeIntersection}, x, direction) =
    best_facing_plane([exact_surface_plane(part, x, direction) for part in shape.shapes], direction)

function exact_surface_plane(shape::ShapeDifference, x, direction)
    # 빼낸 도형의 바깥은 남은 도형의 안이다.
    removed = exact_surface_plane(shape.removed, x, scale3(point3(direction), -1.0))
    flipped = removed === nothing ? nothing : (removed[1], scale3(removed[2], -1.0))
    return best_facing_plane([exact_surface_plane(shape.base, x, direction), flipped], direction)
end

function best_facing_plane(planes, direction)
    best = nothing
    for plane in planes
        if plane !== nothing && (best === nothing || dot3(plane[2], direction) > dot3(best[2], direction))
            best = plane
        end
    end
    return best
end
