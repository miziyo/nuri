# Solid 블록의 모양과 질량 성질 (질량, 질량 중심, 관성)을 정의한다.
# 모양의 기준 프레임은 모양의 중심이다 (Simscape Solid와 같다).

"""
    SolidGeometry

Solid 모양의 추상 타입이다. 모양은 부피 [m³]와 단위 질량당 중심 관성 [m²]을 가진다.
"""
abstract type SolidGeometry end

"""
    Brick(dimensions_m)

가로·세로·높이 [a, b, c] [m]의 직육면체다. 중심이 원점, 변이 축과 나란하다.
"""
struct Brick <: SolidGeometry
    dimensions_m::Vector{Float64}

    function Brick(dimensions_m::AbstractVector)
        if length(dimensions_m) != 3
            throw(ArgumentError("brick dimensions must have 3 components"))
        end
        if !all(isfinite, dimensions_m) || any(dimensions_m .<= 0)
            throw(ArgumentError("brick dimensions must be positive"))
        end
        return new(Vector{Float64}(dimensions_m))
    end
end

"""
    Cylinder(radius_m, length_m)

반지름 r [m], 길이 L [m]의 원기둥이다. 축은 z이고 중심이 원점이다.
"""
struct Cylinder <: SolidGeometry
    radius_m::Float64
    length_m::Float64

    function Cylinder(radius_m::Real, length_m::Real)
        if !isfinite(radius_m) || radius_m <= 0
            throw(ArgumentError("cylinder radius must be positive"))
        end
        if !isfinite(length_m) || length_m <= 0
            throw(ArgumentError("cylinder length must be positive"))
        end
        return new(Float64(radius_m), Float64(length_m))
    end
end

"""
    Sphere(radius_m)

반지름 r [m]의 구다. 중심이 원점이다.
"""
struct Sphere <: SolidGeometry
    radius_m::Float64

    function Sphere(radius_m::Real)
        if !isfinite(radius_m) || radius_m <= 0
            throw(ArgumentError("sphere radius must be positive"))
        end
        return new(Float64(radius_m))
    end
end

"""
    volume_m3(geometry) -> Float64

모양의 부피 V [m³]를 반환한다.

    직육면체 abc,  원기둥 π r² L,  구 4π r³ / 3
"""
function volume_m3(geometry::Brick)
    return prod(geometry.dimensions_m)
end

function volume_m3(geometry::Cylinder)
    return π * geometry.radius_m^2 * geometry.length_m
end

function volume_m3(geometry::Sphere)
    return 4 * π * geometry.radius_m^3 / 3
end

"""
    unit_mass_inertia_m2(geometry) -> Matrix{Float64}

질량 1 kg일 때 중심에 대한 관성 [m²] (대각 행렬)을 반환한다.

    직육면체: diag(b² + c², a² + c², a² + b²) / 12
    원기둥 (z축): diag((3r² + L²)/12, (3r² + L²)/12, r²/2)
    구: (2/5) r² 1
"""
function unit_mass_inertia_m2(geometry::Brick)
    a = geometry.dimensions_m[1]
    b = geometry.dimensions_m[2]
    c = geometry.dimensions_m[3]
    return diagm([b^2 + c^2, a^2 + c^2, a^2 + b^2] / 12)
end

function unit_mass_inertia_m2(geometry::Cylinder)
    radius_m = geometry.radius_m
    length_m = geometry.length_m
    transverse_m2 = (3 * radius_m^2 + length_m^2) / 12
    axial_m2 = radius_m^2 / 2
    return diagm([transverse_m2, transverse_m2, axial_m2])
end

function unit_mass_inertia_m2(geometry::Sphere)
    return diagm(fill(2 * geometry.radius_m^2 / 5, 3))
end

"""
    Solid(geometry; density_kg_m3=1000.0, mass_kg=nothing, name="solid", color=[0.6, 0.6, 0.8])

모양과 질량으로 정한 강체다. `mass_kg`를 주면 밀도 대신 질량을 쓴다.
질량 중심은 모양의 중심 (기준 프레임 원점)이다. `color`는 viewer 내보내기용 RGB (0~1)다.

    m = ρ V,  I_c = m · unit_mass_inertia_m2(geometry)
"""
struct Solid
    name::String
    geometry::Union{Nothing, SolidGeometry}
    mass_kg::Float64
    center_of_mass_m::Vector{Float64}
    inertia_kg_m2::Matrix{Float64}
    color::Vector{Float64}
end

function Solid(geometry::SolidGeometry; density_kg_m3=1000.0, mass_kg=nothing, name="solid",
        color=[0.6, 0.6, 0.8])
    if mass_kg === nothing
        if !isfinite(density_kg_m3) || density_kg_m3 <= 0
            throw(ArgumentError("density must be positive"))
        end
        solid_mass_kg = density_kg_m3 * volume_m3(geometry)
    else
        if !isfinite(mass_kg) || mass_kg <= 0
            throw(ArgumentError("mass must be positive"))
        end
        solid_mass_kg = Float64(mass_kg)
    end
    inertia_kg_m2 = solid_mass_kg * unit_mass_inertia_m2(geometry)
    if !isfinite(solid_mass_kg) || !all(isfinite, inertia_kg_m2)
        throw(ArgumentError("mass and inertia must be finite"))
    end
    return Solid(String(name), geometry, solid_mass_kg, zeros(3), inertia_kg_m2, Vector{Float64}(color))
end

"""
    custom_solid(; mass_kg, center_of_mass_m=zeros(3), moments_kg_m2, products_kg_m2=zeros(3),
        name="solid", color=[0.6, 0.6, 0.8]) -> Solid

질량 성질을 직접 준 강체다 (Simscape "Custom" 관성).
관성 모멘트 [Ixx, Iyy, Izz]와 관성 곱 [Iyz, Izx, Ixy] [kg·m²]는 질량 중심, 기준 프레임 축에 대한 값이다.
관성 텐서의 비대각 성분에 관성 곱을 그대로 넣는다 (Simscape 정의 Ixy = −∫ x y dm).

    I_c = [Ixx Ixy Izx; Ixy Iyy Iyz; Izx Iyz Izz]
"""
function custom_solid(; mass_kg, center_of_mass_m=zeros(3), moments_kg_m2, products_kg_m2=zeros(3),
        name="solid", color=[0.6, 0.6, 0.8])
    if !isfinite(mass_kg) || mass_kg <= 0
        throw(ArgumentError("mass must be positive"))
    end
    if length(center_of_mass_m) != 3 || !all(isfinite, center_of_mass_m)
        throw(ArgumentError("center of mass needs three finite coordinates"))
    end
    if !all(isfinite, moments_kg_m2) || !all(isfinite, products_kg_m2)
        throw(ArgumentError("inertia components must be finite"))
    end
    if length(moments_kg_m2) != 3
        throw(ArgumentError("moments of inertia must have 3 components"))
    end
    if length(products_kg_m2) != 3
        throw(ArgumentError("products of inertia must have 3 components"))
    end
    ixx = moments_kg_m2[1]
    iyy = moments_kg_m2[2]
    izz = moments_kg_m2[3]
    iyz = products_kg_m2[1]
    izx = products_kg_m2[2]
    ixy = products_kg_m2[3]
    inertia_kg_m2 = [ixx ixy izx;
                     ixy iyy iyz;
                     izx iyz izz]
    # 관성 텐서는 양의 준정부호여야 한다 (질량 없는 축 방향은 허용).
    if minimum(eigvals(Symmetric(inertia_kg_m2))) < -1e-12 * max(1.0, maximum(abs.(inertia_kg_m2)))
        throw(ArgumentError("inertia tensor must be positive semidefinite"))
    end
    return Solid(String(name), nothing, Float64(mass_kg), Vector{Float64}(center_of_mass_m),
        inertia_kg_m2, Vector{Float64}(color))
end

"""
    solid_spatial_inertia(solid) -> Matrix{Float64}

Solid 기준 프레임 원점에 대한 6×6 공간 관성을 반환한다 (`spatial_inertia` 식).
"""
function solid_spatial_inertia(solid::Solid)
    return spatial_inertia(solid.mass_kg, solid.center_of_mass_m, solid.inertia_kg_m2)
end
