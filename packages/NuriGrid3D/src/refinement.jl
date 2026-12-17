# 형상 기준 세분화: 경계가 지나는 칸만, 곡률이 큰 곳만 잘게 나눈다.
# 평평한 면은 표면 단계에서 멈추므로 쓸데없이 많이 자르지 않는다.

"""
    GeometricRefinement(shape; surface_level, max_level, curvature_tolerance)

형상 기준 세분화 규칙.

1. 경계 후보 칸: |φ(c)| ≤ (√3/2) h (칸 중심 c에서 경계까지가 반 대각선 이하).
2. 경계 후보 칸은 `surface_level`까지 나눈다.
3. 그 뒤에는 h |κ| > `curvature_tolerance`인 칸만 `max_level`까지 나눈다 (뾰족한 모서리도 κ가 커서 나뉜다).
   κ = Δφ(p)는 칸 중심을 경계에 투영한 점 p = c − φ(c)∇φ(c)에서의 곡률 (주곡률의 합)이다.
   평평한 면은 κ = 0이라 더 나누지 않는다. 뾰족한 모서리는 κ가 커서 `max_level`까지 나뉜다.
"""
struct GeometricRefinement{S <: Shape}
    shape::S
    surface_level::Int
    max_level::Int
    curvature_tolerance::Float64
    function GeometricRefinement(shape::S; surface_level::Integer, max_level::Integer,
                                 curvature_tolerance::Real=0.5) where {S <: Shape}
        if surface_level < 0
            throw(ArgumentError("surface_level must be nonnegative, got $(surface_level)"))
        end
        if max_level < surface_level
            throw(ArgumentError("max_level $(max_level) must be >= surface_level $(surface_level)"))
        end
        if isnan(curvature_tolerance) || curvature_tolerance <= 0
            throw(ArgumentError("curvature_tolerance must be positive, got $(curvature_tolerance)"))
        end
        return new{S}(shape, Int(surface_level), Int(max_level), Float64(curvature_tolerance))
    end
end

"""
    may_be_cut(shape, center, h) -> Bool

|φ(c)| ≤ (√3/2) h이면 경계가 칸을 지날 수 있다.
φ의 크기가 실제 거리보다 작으면 (CSG의 일부 영역) 더 많이 참이 되므로 안전한 쪽이다.
"""
may_be_cut(shape::Shape, center, h::Real) = abs(signed_distance(shape, center)) <= sqrt(3.0) / 2 * h

"""
    surface_curvature(shape, center, h; delta=h/2) -> Float64

칸 중심을 경계에 투영한 점 p에서의 곡률 |κ₁ + κ₂| (1/m).

1. 형상이 곡률 식을 가지면 (`NuriGeometry.patch_curvature`: 기본 도형과 CSG) p에서 h/2 안 조각들의 정확한 값을 쓴다.
2. 아니면 (STL, 표본 도형) 7점 라플라시안 Δφ(p) ≈ Σ (φ(p + δe) − 2φ(p) + φ(p − δe)) / δ²를 쓴다.
   간격 δ를 칸 크기에 맞추면 칸보다 작은 표본 계단의 잡음이 걸러진다.
"""
function surface_curvature(shape::Shape, center, h::Real; delta::Real=h / 2)
    surface_point = project_to_surface(shape, center, h / 16)
    exact = patch_curvature(shape, surface_point, h / 2)
    if exact !== nothing
        return exact
    end
    phi_surface = signed_distance(shape, surface_point)
    laplacian = 0.0
    for axis in 1:3
        offset = ntuple(index -> index == axis ? delta : 0.0, 3)
        plus = signed_distance(shape, add3(surface_point, offset))
        minus = signed_distance(shape, sub3(surface_point, offset))
        laplacian += (plus - 2 * phi_surface + minus) / delta^2
    end
    return abs(laplacian)
end

# p = c − φ(c) ∇φ / |∇φ|² (한 번의 Newton 투영). ∇φ는 간격 δ의 중심 차분이다.
function project_to_surface(shape::Shape, center, delta::Real)
    phi = signed_distance(shape, center)
    gradient = ntuple(3) do axis
        offset = ntuple(index -> index == axis ? delta : 0.0, 3)
        (signed_distance(shape, add3(center, offset)) - signed_distance(shape, sub3(center, offset))) / (2 * delta)
    end
    gradient_length = norm3(gradient)
    if gradient_length > 0
        return sub3(center, scale3(gradient, phi / gradient_length^2))
    end
    return center
end

"""
    is_sharp_edge(shape, center, h) -> Bool

칸 중심을 경계에 투영한 점 p에서 h/2 안에 매끄러운 표면 조각이 2개 이상 있으면 뾰족한 모서리 근처다
(`NuriGeometry.surface_patch_count`). 모서리에서는 곡률이 정의되지 않아, 차분 곡률이 스텐실 위치에 따라 크게 흔들린다.
"""
function is_sharp_edge(shape::Shape, center, h::Real)
    surface_point = project_to_surface(shape, center, h / 16)
    return surface_patch_count(shape, surface_point, h / 2) >= 2
end

function (rule::GeometricRefinement)(tree::Octree, key::OctreeKey)
    h = cell_size(tree, key)
    center = cell_center(tree, key)
    if !may_be_cut(rule.shape, center, h)
        return false
    end
    if key.level < rule.surface_level
        return true
    end
    return h * surface_curvature(rule.shape, center, h) > rule.curvature_tolerance
end

"""
    build_octree(shape, domain, root_size_m; surface_level, max_level, curvature_tolerance=0.5) -> Octree

영역 `domain`을 변 `root_size_m`의 뿌리 칸으로 덮고, 형상 기준으로 나눈 뒤 2:1 균형을 맞춘다.
"""
function build_octree(shape::Shape, domain::BoundingBox, root_size_m::Real;
                      surface_level::Integer, max_level::Integer, curvature_tolerance::Real=0.5)
    extent = box_extent(domain)
    root_dims = ntuple(axis -> max(1, ceil(Int, extent[axis] / root_size_m - 1e-9)), 3)
    tree = Octree(domain.lo, root_size_m, root_dims)
    rule = GeometricRefinement(shape; surface_level=surface_level, max_level=max_level,
                               curvature_tolerance=curvature_tolerance)
    refine!(tree, rule; max_level=max_level)
    balance!(tree)
    return tree
end
