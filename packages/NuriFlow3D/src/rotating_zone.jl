# 도는 영역 (MRF, multiple reference frame): 날개가 멈춘 자리에서 회전 좌표로 푸는 정상 흐름.
# 영역 안에서 속도 u는 멈춘 좌표에서 본 값이다. 유체는 도는 좌표에서 본 속도 u − w (w = Ω × (x − c))로 날려 가고, 힘 −Ω × u를 받는다.
#   ((u − w)·∇) u = −∇p − Ω × u + ∇·((ν + ν_t) ∇u)
# 영역의 경계에서 u는 이어진다. 영역 안의 벽은 모두 w로 움직인다.

"""
    RotatingZone(; center, angular_velocity, radius, length=Inf)

`center` (m)를 지나는 축의 둘레로 도는 원기둥 영역. `angular_velocity`는 축 방향의 벡터 (rad/s)이고, `length`는 `center`를 가운데로 한 축 방향 길이 (m)다.
"""
struct RotatingZone
    center::NTuple{3, Float64}
    angular_velocity::NTuple{3, Float64}
    radius::Float64
    length::Float64
end

function RotatingZone(; center, angular_velocity, radius::Real, length::Real=Inf)
    for (name, vector) in (("center", center), ("angular_velocity", angular_velocity))
        if Base.length(vector) != 3
            throw(ArgumentError("rotating zone: $(name) needs three components, got $(repr(vector))"))
        end
    end
    if radius <= 0 || length <= 0
        throw(ArgumentError("rotating zone: radius and length must be positive, got $(radius) and $(length)"))
    end
    spin = Float64.(Tuple(angular_velocity))
    if norm3(spin) == 0
        throw(ArgumentError("rotating zone: angular_velocity must not be zero"))
    end
    return RotatingZone(Float64.(Tuple(center)), spin, Float64(radius), Float64(length))
end

zone_velocity(zone::RotatingZone, x) = cross3(zone.angular_velocity, sub3(x, zone.center))

# `margin_m`만큼 넓힌 영역 안에 점 x가 있는가
function is_in_zone(zone::RotatingZone, x, margin_m::Real=0.0)
    axis = scale3(zone.angular_velocity, 1 / norm3(zone.angular_velocity))
    place = sub3(x, zone.center)
    along = dot3(place, axis)
    return abs(along) <= zone.length / 2 + margin_m && norm3(sub3(place, scale3(axis, along))) <= zone.radius + margin_m
end

"""
    zone_wall(catalog, zone, excluded) -> Union{Nothing, SlidingWall}

영역 안에 있는 벽 면들을 영역과 함께 도는 벽으로 만든다. `excluded`는 벽이 아닌 면 (포트, 대칭면)의 번호다. 안에 벽이 없으면 `nothing`이다.
"""
function zone_wall(catalog::FaceCatalog, zone::RotatingZone, excluded)
    margin = 1e-6 * maximum(box_extent(bounding_box(catalog.shape)))
    inside, outside = Set{Int}(), Set{Int}()
    for (triangle, face) in zip(catalog.triangles, catalog.triangle_face)
        for vertex in triangle
            push!(is_in_zone(zone, catalog.vertices[vertex], margin) ? inside : outside, face)
        end
    end
    setdiff!(inside, excluded)
    crossing = sort!(collect(intersect(inside, outside)))
    if !isempty(crossing)
        throw(ArgumentError("wall faces $(crossing) cross the edge of the rotating zone: change its radius or length, or split the faces there"))
    end
    return isempty(inside) ? nothing : SlidingWall(FaceRegion(catalog, sort!(collect(inside))), (0.0, 0.0, 0.0), zone.angular_velocity, zone.center)
end

"""
    RotatingFrame

격자에 놓은 도는 영역.

- `frame_velocity[칸, d]`: 속도 면에서 w (m/s). 양쪽 칸이 모두 영역 밖이면 0이다. `frame_flux`는 그 면의 유량 A w̄ (m/s)다.
- `wall_outflow[칸]`: 영역 안의 칸에서 w의 나가는 유량 / h (m²/s). 도는 벽에 잘린 칸에서만 0이 아니고, 벽이 유체를 미는 양이다.
- `is_inside[칸, d]`: 속도 면이 영역 안에 있어 힘 −Ω × u를 받는가.
- `relative_velocity`: 유체를 나르는 속도 u − w의 작업 배열.
"""
struct RotatingFrame
    zone::RotatingZone
    frame_velocity::Array{Float64, 4}
    frame_flux::Array{Float64, 4}
    wall_outflow::Array{Float64, 3}
    is_inside::BitArray{4}
    relative_velocity::Array{Float64, 4}
end

function RotatingFrame(simulation, zone::RotatingZone)
    grid = simulation.grid
    velocity = vector_field(grid)
    is_inside = falses(size(velocity))
    is_moving = falses(size(velocity))
    cells = CartesianIndices(array_size(grid))
    for cell in cells, d in 1:3
        center = face_center(grid, cell, d)
        velocity[cell, d] = zone_velocity(zone, center)[d]
        is_inside[cell, d] = is_in_zone(zone, center)
    end
    flux = face_flux!(vector_field(grid), simulation, velocity)
    outflow = scalar_field(grid)
    for cell in interior_cells(grid)
        if is_in_zone(zone, cell_center(grid, cell))
            for d in 1:3
                is_moving[cell, d] = is_moving[cell + unit_offset(d), d] = true
            end
            if any(d -> simulation.cuts.aperture[cell, d] < 1 || simulation.cuts.aperture[cell + unit_offset(d), d] < 1, 1:3)
                outflow[cell] = grid.h * sum(flux[cell + unit_offset(d), d] - flux[cell, d] for d in 1:3)
            end
        end
    end
    return RotatingFrame(zone, velocity .* is_moving, flux .* is_moving, outflow, is_inside, vector_field(grid))
end

# 도는 영역이 없으면 아무 일도 하지 않는다.
subtract_frame_flux!(flux, ::Nothing) = flux
subtract_frame_flux!(flux, frame::RotatingFrame) = flux .-= frame.frame_flux

subtract_wall_outflow!(source, ::Nothing) = source
subtract_wall_outflow!(source, frame::RotatingFrame) = source .-= frame.wall_outflow

# 유체를 나르는 속도
carrying_velocity(u, ::Nothing) = u
carrying_velocity(u, frame::RotatingFrame) = frame.relative_velocity .= u .- frame.frame_velocity

# 속도 면 (칸, d)에서 힘 −(Ω × u)_d. 다른 성분은 둘레 네 면의 평균이다. 벽 속의 면에는 벽의 속도가 들어 있다.
@inline rotation_force(::Nothing, u, cell, d) = 0.0
@inline function rotation_force(frame::RotatingFrame, u, cell, d)
    @inbounds begin
        if !frame.is_inside[cell, d]
            return 0.0
        end
        second, third = mod1(d + 1, 3), mod1(d + 2, 3)
        spin = frame.zone.angular_velocity
        nearby(e) = (u[cell, e] + u[cell + unit_offset(e), e] + u[cell - unit_offset(d), e] + u[cell - unit_offset(d) + unit_offset(e), e]) / 4
        return spin[third] * nearby(second) - spin[second] * nearby(third)
    end
end
