# 막대의 단면: 넓이, 단면 2차 모멘트, 비틀림 상수와 단면 안의 가장 큰 응력.

"""
    BeamSection

막대의 단면. 단면의 축은 y (가로)와 z (세로, `up`의 방향)다.

- `shape`: `:circle`, `:pipe`, `:rectangle`.
- `width_m`, `height_m`: 가로와 세로의 바깥 치수. 원과 관에서는 둘 다 바깥지름이다.
- `thickness_m`: 관의 벽 두께. 다른 단면에서는 0.
- `area_m2`: 넓이 A.
- `second_moment_y_m4`: I_y = ∫ z² dA (z 방향으로 휠 때), `second_moment_z_m4`: I_z = ∫ y² dA (y 방향으로 휠 때).
- `torsion_constant_m4`: 비틀림 상수 J. 비틀림각은 T L / (G J)다.
"""
struct BeamSection
    shape::Symbol
    width_m::Float64
    height_m::Float64
    thickness_m::Float64
    area_m2::Float64
    second_moment_y_m4::Float64
    second_moment_z_m4::Float64
    torsion_constant_m4::Float64
end

"""
    circle_section(diameter_m) -> BeamSection

지름 d의 둥근 단면: A = π d² / 4, I = π d⁴ / 64, J = 2 I.
"""
circle_section(diameter_m::Real) = pipe_like_section(:circle, diameter_m, 0.0)

"""
    pipe_section(diameter_m, thickness_m) -> BeamSection

바깥지름 d, 벽 두께 t의 관: 안지름을 a = d − 2t라 하면 A = π (d² − a²) / 4, I = π (d⁴ − a⁴) / 64, J = 2 I.
"""
function pipe_section(diameter_m::Real, thickness_m::Real)
    if thickness_m <= 0 || 2 * thickness_m >= diameter_m
        throw(ArgumentError("pipe thickness must be positive and less than half of the diameter $(diameter_m) m, got $(thickness_m) m"))
    end
    return pipe_like_section(:pipe, diameter_m, diameter_m - 2 * thickness_m)
end

function pipe_like_section(shape::Symbol, outer_m::Real, inner_m::Real)
    if outer_m <= 0
        throw(ArgumentError("section diameter must be positive, got $(outer_m) m"))
    end
    area_m2 = pi / 4 * (outer_m^2 - inner_m^2)
    second_moment_m4 = pi / 64 * (outer_m^4 - inner_m^4)
    thickness_m = shape == :pipe ? (outer_m - inner_m) / 2 : 0.0
    return BeamSection(shape, outer_m, outer_m, thickness_m, area_m2, second_moment_m4, second_moment_m4, 2 * second_moment_m4)
end

"""
    rectangle_section(width_m, height_m) -> BeamSection

가로 b, 세로 h의 네모 단면: A = b h, I_y = b h³ / 12, I_z = h b³ / 12.
긴 변을 a, 짧은 변을 c라 하면 비틀림 상수는 (Timoshenko–Goodier, 급수의 홀수 항)

    J = (a c³ / 3) [1 − (192 c / (π⁵ a)) Σ_{n=1,3,5…} tanh(n π a / (2c)) / n⁵].
"""
function rectangle_section(width_m::Real, height_m::Real)
    if width_m <= 0 || height_m <= 0
        throw(ArgumentError("section width and height must be positive, got $(width_m) and $(height_m) m"))
    end
    long_m, short_m = max(width_m, height_m), min(width_m, height_m)
    series = sum(n -> tanh(n * pi * long_m / (2 * short_m)) / n^5, TORSION_SERIES)
    torsion_m4 = long_m * short_m^3 / 3 * (1 - 192 * short_m / (pi^5 * long_m) * series)
    return BeamSection(:rectangle, width_m, height_m, 0.0, width_m * height_m, width_m * height_m^3 / 12, height_m * width_m^3 / 12, torsion_m4)
end

const TORSION_SERIES = 1:2:41

"""
    shear_factor(section, poisson_ratio) -> Float64

Timoshenko 보의 전단 계수 κ (Cowper 1966). 전단에 버티는 넓이는 κ A다.

    네모: κ = 10 (1 + ν) / (12 + 11 ν)
    원과 관 (m = 안지름 / 바깥지름): κ = 6 (1 + ν)(1 + m²)² / ((7 + 6ν)(1 + m²)² + (20 + 12ν) m²)
"""
function shear_factor(section::BeamSection, poisson_ratio::Real)
    nu = poisson_ratio
    if section.shape == :rectangle
        return 10 * (1 + nu) / (12 + 11 * nu)
    end
    squared = section.shape == :pipe ? (1 - 2 * section.thickness_m / section.height_m)^2 : 0.0
    return 6 * (1 + nu) * (1 + squared)^2 / ((7 + 6 * nu) * (1 + squared)^2 + (20 + 12 * nu) * squared)
end

"""
    MemberForces(normal_n, shear_y_n, shear_z_n, torsion_n_m, bending_y_n_m, bending_z_n_m)

막대를 자른 단면의 힘과 모멘트. 막대의 앞쪽 (둘째 점 쪽)이 뒤쪽을 당기는 힘이다. `normal_n`은 당길 때 양수다.
`bending_y_n_m`은 y축 둘레의 모멘트다 (z 방향으로 휜다). 축은 막대의 축이다.
"""
struct MemberForces
    normal_n::Float64
    shear_y_n::Float64
    shear_z_n::Float64
    torsion_n_m::Float64
    bending_y_n_m::Float64
    bending_z_n_m::Float64
end

"""
    section_stress(section, forces, y_m, z_m) -> (normal_pa, shear_pa)

단면의 점 (y, z)의 수직 응력과 전단 응력의 크기.

    σ = N / A + M_y z / I_y − M_z y / I_z

전단 응력은 비틀림과 전단력의 몫을 부호가 같다고 보고 더한다 (안전한 쪽).
- 원과 관: 비틀림은 T r / J다. 전단력은 원 (4/3) V / A, 관 2 V / A에 cos φ를 곱한다 (φ는 중립축에서 잰 각).
- 네모: 비틀림은 변의 가운데에서 가장 크고 꼭짓점에서 0이다. 전단력은 (3/2)(V / A)(1 − (2z/h)²)이다.
"""
function section_stress(section::BeamSection, forces::MemberForces, y_m::Real, z_m::Real)
    normal_pa = forces.normal_n / section.area_m2 + forces.bending_y_n_m * z_m / section.second_moment_y_m4 -
                forces.bending_z_n_m * y_m / section.second_moment_z_m4
    if section.shape == :rectangle
        y, z = 2 * y_m / section.width_m, 2 * z_m / section.height_m
        torsion_y, torsion_z = rectangle_torsion_stress(section, forces.torsion_n_m)
        shear_y_pa = 1.5 * abs(forces.shear_y_n) / section.area_m2 * (1 - y^2) + torsion_y * abs(z) * (1 - y^2)
        shear_z_pa = 1.5 * abs(forces.shear_z_n) / section.area_m2 * (1 - z^2) + torsion_z * abs(y) * (1 - z^2)
        return normal_pa, hypot(shear_y_pa, shear_z_pa)
    end
    radius_m = hypot(y_m, z_m)
    cosine, sine = radius_m > 0 ? (y_m / radius_m, z_m / radius_m) : (1.0, 0.0)
    peak = section.shape == :circle ? 4 / 3 : 2.0
    transverse_pa = peak * abs(forces.shear_z_n * cosine - forces.shear_y_n * sine) / section.area_m2
    return normal_pa, transverse_pa + abs(forces.torsion_n_m) * radius_m / section.torsion_constant_m4
end

# 네모 단면을 비틀 때 y에 나란한 변과 z에 나란한 변의 가운데에서 생기는 전단 응력.
# 긴 변의 가운데가 가장 크다: τ = (T c / J)[1 − (8/π²) Σ 1 / (n² cosh(nπa/2c))]. 짧은 변의 가운데는 급수로 같은 해에서 구한다.
function rectangle_torsion_stress(section::BeamSection, torsion_n_m::Real)
    long_m, short_m = max(section.width_m, section.height_m), min(section.width_m, section.height_m)
    scale_pa = abs(torsion_n_m) * short_m / section.torsion_constant_m4
    long_side_pa = scale_pa * (1 - 8 / pi^2 * sum(n -> 1 / (n^2 * cosh(n * pi * long_m / (2 * short_m))), TORSION_SERIES))
    # 짧은 변의 가운데: τ = (T c / J)(8/π²) Σ (−1)^((n−1)/2) tanh(nπa/2c) / n²
    short_side_pa = scale_pa * 8 / pi^2 * sum(n -> (-1)^((n - 1) ÷ 2) * tanh(n * pi * long_m / (2 * short_m)) / n^2, 1:2:401)
    return section.width_m >= section.height_m ? (long_side_pa, short_side_pa) : (short_side_pa, long_side_pa)
end

"""
    largest_section_stress(section, forces) -> Float64

단면에서 가장 큰 von Mises 응력 √(σ² + 3τ²) (Pa). 단면의 둘레와 가운데의 점에서 찾는다.
"""
largest_section_stress(section::BeamSection, forces::MemberForces) = maximum(stress_points(section)) do (y_m, z_m)
    normal_pa, shear_pa = section_stress(section, forces, y_m, z_m)
    return sqrt(normal_pa^2 + 3 * shear_pa^2)
end

# 원과 관은 둘레를 5도마다, 네모는 변마다 5점을 본다.
function stress_points(section::BeamSection)
    half_y, half_z = section.width_m / 2, section.height_m / 2
    if section.shape != :rectangle
        return [(half_y * cosd(angle), half_z * sind(angle)) for angle in 0:5:355]
    end
    places = (-1.0, -0.5, 0.0, 0.5, 1.0)
    return [(half_y * y, half_z * z) for y in places for z in places if max(abs(y), abs(z)) == 1 || y == z == 0]
end
