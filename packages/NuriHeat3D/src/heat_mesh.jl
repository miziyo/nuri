# 열전도용 배경 옥트리: 형상 기준 세분화 (NuriGrid3D)에 몸 안 최소 단계를 더한다.
# 형상 기준 세분화만 쓰면 몸 안 칸이 뿌리 칸 그대로 남아 온도 기울기를 풀지 못한다.

"""
    heat_octree(shape; root_size_m, interior_level, surface_level=interior_level, max_level=surface_level,
                curvature_tolerance=0.5, margin_cells=1) -> Octree

1. 형상을 담는 상자를 표면 칸 `margin_cells`개만큼 넓히고 변 `root_size_m`의 뿌리 칸으로 덮는다.
2. 형상과 겹칠 수 있는 칸 (φ(c) ≤ (√3/2) h)은 `interior_level`까지 나눈다.
3. 경계 칸은 `NuriGrid3D.GeometricRefinement` 규칙으로 `surface_level`, 곡률이 크면 `max_level`까지 나눈다.
4. 면 2:1 균형을 맞춘다.
"""
function heat_octree(shape::Shape; root_size_m::Real, interior_level::Integer, surface_level::Integer=interior_level,
                     max_level::Integer=max(surface_level, interior_level), curvature_tolerance::Real=0.5,
                     margin_cells::Real=1)
    if root_size_m <= 0
        throw(ArgumentError("root cell size must be positive, got $(root_size_m)"))
    end
    if interior_level < 0
        throw(ArgumentError("interior_level must be nonnegative, got $(interior_level)"))
    end
    top_level = max(max_level, surface_level, interior_level)
    surface_h = root_size_m / 2^max(surface_level, interior_level)
    domain = expand_box(bounding_box(shape), margin_cells * surface_h)
    extent = box_extent(domain)
    root_dims = ntuple(axis -> max(1, ceil(Int, extent[axis] / root_size_m - 1e-9)), 3)
    tree = Octree(domain.lo, root_size_m, root_dims)
    geometric = GeometricRefinement(shape; surface_level=max(surface_level, interior_level),
                                    max_level=top_level, curvature_tolerance=curvature_tolerance)
    rule = function (tree, key)
        h = cell_size(tree, key)
        center = cell_center(tree, key)
        overlaps = signed_distance(shape, center) <= sqrt(3.0) / 2 * h
        if overlaps && key.level < interior_level
            return true
        end
        return geometric(tree, key)
    end
    refine!(tree, rule; max_level=top_level)
    balance!(tree)
    return tree
end

"""
    uniform_heat_octree(shape, level; root_size_m) -> Octree

형상과 겹치는 칸을 모두 `level`까지 나눈 옥트리 (수렴 시험용).
"""
function uniform_heat_octree(shape::Shape, level::Integer; root_size_m::Real)
    return heat_octree(shape; root_size_m=root_size_m, interior_level=level, surface_level=level, max_level=level)
end
