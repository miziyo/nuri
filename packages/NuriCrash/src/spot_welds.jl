# 점 용접: 두 셸 부품을 용접점마다 짧은 원기둥 (너깃) 하나로 잇는다. 솔버에서는 두 가운데 면에 붙은 스프링 보 하나다.

"""
    SpotWelds(first, second, first_points_m, second_points_m, diameter_m, tension_strength_N, shear_strength_N)

부품 `first`와 `second`를 잇는 용접점 묶음이다. 점의 행렬은 3 × 용접점 수이고, 각 부품의 가운데 면 위에 있다.
용접점은 (N / N_max)² + (S / S_max)² ≥ 1이면 떨어진다. N은 두 판을 떼는 힘 (누르는 힘은 0으로 본다), S는 미끄러뜨리는 힘이다.
강도가 `Inf`이면 떨어지지 않는다.
"""
struct SpotWelds
    first::Int
    second::Int
    first_points_m::Matrix{Float64}
    second_points_m::Matrix{Float64}
    diameter_m::Float64
    tension_strength_N::Float64
    shear_strength_N::Float64
end

weld_count(welds::SpotWelds) = size(welds.first_points_m, 2)

can_fail(welds::SpotWelds) = isfinite(welds.tension_strength_N) || isfinite(welds.shear_strength_N)

# 두 판이 맞닿은 것으로 보는 거리의 여유: 가운데 면 사이 거리 (t_a + t_b) / 2의 비율
const WELD_GAP_ALLOWANCE = 0.5

function closest_surface_point(surface::TriangleMesh, position)
    _, point, squared_m2 = closest_triangle(surface.tree, surface.vertices, surface.triangles, point3(position))
    return collect(Float64, point), sqrt(squared_m2)
end

"""
    place_spot_welds(parts, a, b, points_m, diameter_m, tension_strength_N, shear_strength_N) -> SpotWelds

용접점의 대략의 위치 `points_m` (3 × n)을 부품 a의 가운데 면으로 옮기고, 거기서 가장 가까운 부품 b의 가운데 면을 찾는다.
두 면의 거리는 1.5 (t_a + t_b) / 2 이하, 적은 위치와 부품 a의 거리는 (t_a + t_b) / 2와 지름의 합 이하여야 한다.
"""
function place_spot_welds(parts::Vector{CrashPart}, a::Integer, b::Integer, points_m::AbstractMatrix, diameter_m::Real,
                          tension_strength_N::Real, shear_strength_N::Real)
    check_positive(diameter=diameter_m)
    if isnan(tension_strength_N) || isnan(shear_strength_N) || min(tension_strength_N, shear_strength_N) <= 0
        throw(ArgumentError("spot weld strengths must be positive"))
    end
    if !is_shell(parts[a].mesh) || !is_shell(parts[b].mesh)
        throw(ArgumentError("spot welds join shell parts only: $(repr(parts[a].name)), $(repr(parts[b].name))"))
    end
    if size(points_m, 1) != 3 || size(points_m, 2) == 0
        throw(ArgumentError("spot welds need at least one point of 3 numbers"))
    end
    plate_distance_m = half_thickness(parts[a].mesh) + half_thickness(parts[b].mesh)
    first_surface, second_surface = surface_mesh(parts[a].mesh), surface_mesh(parts[b].mesh)
    first_points_m, second_points_m = similar(points_m, Float64), similar(points_m, Float64)
    for weld in axes(points_m, 2)
        first_points_m[:, weld], offset_m = closest_surface_point(first_surface, points_m[:, weld])
        if offset_m > plate_distance_m + diameter_m
            throw(ArgumentError("spot weld $(weld) is $(rounded(1e3 * offset_m)) mm away from part $(repr(parts[a].name))"))
        end
        second_points_m[:, weld], gap_m = closest_surface_point(second_surface, first_points_m[:, weld])
        if gap_m > (1 + WELD_GAP_ALLOWANCE) * plate_distance_m
            throw(ArgumentError("parts $(repr(parts[a].name)) and $(repr(parts[b].name)) do not touch at spot weld $(weld): " *
                                "the mid-surfaces are $(rounded(1e3 * gap_m)) mm apart"))
        end
    end
    return SpotWelds(a, b, first_points_m, second_points_m, diameter_m, tension_strength_N, shear_strength_N)
end

"""
    weld_line_points(start, stop, pitch_m) -> 3 × n 행렬

두 점 사이에 고르게 놓은 용접점이다. 간격 수는 round(L / pitch)이고 양 끝에도 용접점이 있다: x_k = x_0 + k (x_1 − x_0) / n.
"""
function weld_line_points(start, stop, pitch_m::Real)
    if length(start) != 3 || length(stop) != 3
        throw(ArgumentError("a spot weld line needs two points of 3 numbers"))
    end
    check_positive(pitch=pitch_m)
    line = collect(Float64, stop) .- collect(Float64, start)
    intervals = max(1, round(Int, sqrt(sum(abs2, line)) / pitch_m))
    return reduce(hcat, [start .+ (k / intervals) .* line for k in 0:intervals])
end

"""
    weld_stiffness(diameter_m, length_m, material) -> (axial, shear, torsion, bending)

너깃을 지름 d, 길이 L의 원기둥으로 본 강성이다: E A / L, G A / L (N/m), G J / L, E I / L (N·m/rad).
A = π d² / 4, I = π d⁴ / 64, J = 2 I, G = E / (2 (1 + ν)).
"""
function weld_stiffness(diameter_m::Real, length_m::Real, material::PowerLawPlastic)
    area_m2 = pi * diameter_m^2 / 4
    second_moment_m4 = pi * diameter_m^4 / 64
    E = material.youngs_modulus_Pa
    G = E / (2 * (1 + material.poisson_ratio))
    return (axial=E * area_m2 / length_m, shear=G * area_m2 / length_m,
            torsion=2 * G * second_moment_m4 / length_m, bending=E * second_moment_m4 / length_m)
end
