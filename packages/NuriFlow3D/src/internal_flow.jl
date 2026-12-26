# 내부 유동: 형상 안쪽이 유체인 관, 밸브, 매니폴드. 형상의 면을 골라 유입과 압력 (유출)을 준다.
# 벽은 칸을 자르는 방법으로 넣는다. 질량은 면의 열린 넓이 비율로 세고 (Ng·Min·Gibou 2009),
# 벽 마찰은 면 중심에서 벽까지의 실제 거리로 계산한다. 그래서 벽이 격자와 맞지 않아도 압력 강하가 2차로 수렴한다.
#   ∂u/∂t + ∇·(u u) = −∇p + ν ∇²u,   ∇·u = 0   (p는 밀도로 나눈 압력, m²/s²)

"""
    FlowPort(name, catalog, faces; velocity=nothing, pressure=nothing, is_total_pressure=false, profile=:uniform, swirl_rad_s=0)

유체가 드나드는 면. 한 평면 위에 있어야 한다.

- `velocity`: 평균 유입 속도 (m/s, 안으로 들어오는 쪽이 양수). `profile`은 `:uniform` (고른 속도),
  `:developed` (긴 관을 지나 완전히 발달한 속도. 유량이 변하면 모양도 `ChangingProfile`로 변한다. 비스듬한 면과 난류에서는 변하지 않는다),
  `:steady_developed` (유량이 변해도 모양이 그대로인 발달한 속도) 또는 점 x (m)에서 속도의 모양을 주는 함수다. 함수의 값은 비율만 쓴다.
- `pressure`: 면의 압력 p/ρ (m²/s²). 유량은 풀이가 정한다. 둘 가운데 하나만 준다.
- `is_total_pressure`: `pressure`가 전압력 p + U²/2인지. 큰 통에서 유체가 들어오는 자리다. 유체가 나가면 정압이다.
- `swirl_rad_s`: 들어오는 유체가 면의 중심을 축으로 도는 각속도 (rad/s). 들어오는 쪽을 오른손 엄지로 가리킬 때 손가락이 감기는 쪽이 양수다.
- `time_factor`: 시간 t (s)의 함수. 속도나 압력에 곱한다 (`SineSignal`, `TableSignal`). 기본은 늘 1이다.
- `axis`, `side`: 면이 좌표축에 수직이면 바깥 법선의 축 번호와 방향 (+1 또는 −1). 비스듬하면 축 번호가 0이다 (`shorten_inner_port`도 본다).
- `frame`: 면의 접선 두 개와 바깥 법선. `center`: 면의 넓이 중심.
- `plane_m`, `lower`, `upper`: 축에 수직인 면의 좌표와 상자. 비스듬하면 상자는 `center`에서 잰 `frame` 좌표다.
"""
struct FlowPort
    name::String
    faces::Vector{Int}
    velocity::Union{Nothing, Float64}
    pressure::Union{Nothing, Float64}
    profile::Any
    time_factor::Any
    axis::Int
    side::Int
    plane_m::Float64
    lower::NTuple{3, Float64}
    upper::NTuple{3, Float64}
    area_m2::Float64
    perimeter_m::Float64
    center::NTuple{3, Float64}
    frame::NTuple{3, NTuple{3, Float64}}
    is_total_pressure::Bool
    swirl_rad_s::Float64
end

function FlowPort(name::AbstractString, catalog::FaceCatalog, selection; velocity=nothing, pressure=nothing, profile=:uniform,
                  time_factor=ConstantSignal(), symmetry_faces=Int[], is_total_pressure::Bool=false, swirl_rad_s::Real=0.0)
    if (velocity === nothing) == (pressure === nothing)
        throw(ArgumentError("port $(repr(name)) needs either a velocity or a pressure"))
    end
    if is_total_pressure && pressure === nothing
        throw(ArgumentError("port $(repr(name)): only a pressure port can have a total pressure"))
    end
    if swirl_rad_s != 0 && (velocity === nothing || !is_steady_signal(time_factor))
        throw(ArgumentError("port $(repr(name)): swirl needs an inflow that does not change with time"))
    end
    if profile isa Symbol && profile ∉ INFLOW_PROFILES
        throw(ArgumentError("port $(repr(name)): profile must be uniform, developed or steady_developed, got $(repr(profile))"))
    end
    numbers = NuriGeometry.face_numbers(catalog, selection)
    first_face = catalog.faces[numbers[1]]
    if first_face.kind != "plane"
        throw(ArgumentError("port $(repr(name)): face $(first_face.number) is not a plane"))
    end
    normal = first_face.direction
    vertices = [catalog.vertices[vertex] for (triangle, face) in zip(catalog.triangles, catalog.triangle_face) if face in numbers for vertex in triangle]
    lower = reduce((a, b) -> min.(a, b), vertices)
    upper = reduce((a, b) -> max.(a, b), vertices)
    size_m = maximum(upper .- lower)
    area = sum(catalog.faces[number].area_m2 for number in numbers)
    center = ntuple(d -> sum(catalog.faces[number].area_m2 * catalog.faces[number].center[d] for number in numbers) / area, 3)
    heights = [dot3(sub3(vertex, center), normal) for vertex in vertices]
    if any(number -> catalog.faces[number].kind != "plane" || dot3(catalog.faces[number].direction, normal) < 1 - 1e-6, numbers) ||
       maximum(heights) - minimum(heights) > 1e-6 * size_m
        throw(ArgumentError("port $(repr(name)): faces $(numbers) must lie in one plane"))
    end
    axis = argmax(abs.(normal))
    side = normal[axis] > 0 ? 1 : -1
    plane_m = (lower[axis] + upper[axis]) / 2
    frame = plane_frame(normal)
    if abs(normal[axis]) < 1 - 1e-6
        axis, side, plane_m = 0, 1, 0.0
        places = [ntuple(d -> dot3(sub3(vertex, center), frame[d]), 3) for vertex in vertices]
        lower = reduce((a, b) -> min.(a, b), places)
        upper = reduce((a, b) -> max.(a, b), places)
    end
    return FlowPort(name, numbers, velocity === nothing ? nothing : Float64(velocity), pressure === nothing ? nothing : Float64(pressure),
                    profile, time_factor, axis, side, plane_m, lower, upper, area, face_perimeter(catalog, numbers, symmetry_faces), center, frame, is_total_pressure,
                    Float64(swirl_rad_s))
end

# 법선 n에 수직인 두 방향과 n
function plane_frame(normal)
    reference = ntuple(d -> d == argmin(abs.(normal)) ? 1.0 : 0.0, 3)
    first_tangent = cross3(reference, normal)
    first_tangent = scale3(first_tangent, 1 / norm3(first_tangent))
    return (first_tangent, cross3(normal, first_tangent), (Float64(normal[1]), Float64(normal[2]), Float64(normal[3])))
end

is_inflow(port::FlowPort) = port.velocity !== nothing
is_slanted(port::FlowPort) = port.axis == 0

# 축에 수직이지만 형상의 상자 끝에 있지 않은 포트는 비스듬한 포트처럼 다룬다 (`axis` = 0). 그러면 단면을 몇 칸만 잇는다.
# 상자 끝까지 이으면 그 길이만큼 관이 길어져서, 들어오는 흐름이 벽 마찰로 바뀐다 (180° 꺾인 관의 압력 강하가 27 % 작았다).
function shorten_inner_port(port::FlowPort, box, nudge_m::Real)
    if is_slanted(port) || abs(port.plane_m - (port.side < 0 ? box.lo : box.hi)[port.axis]) <= nudge_m
        return port
    end
    corners = [sub3(ntuple(d -> pick[d] == 1 ? port.lower[d] : port.upper[d], 3), port.center) for pick in CartesianIndices((2, 2, 2))]
    places = [ntuple(d -> dot3(corner, port.frame[d]), 3) for corner in corners]
    return FlowPort(port.name, port.faces, port.velocity, port.pressure, port.profile, port.time_factor, 0, 1, 0.0,
                    reduce((a, b) -> min.(a, b), places), reduce((a, b) -> max.(a, b), places), port.area_m2, port.perimeter_m,
                    port.center, port.frame, port.is_total_pressure, port.swirl_rad_s)
end

"""
    hydraulic_diameter(port) -> Float64

수력 지름 4 A / P (m). 원이면 지름과 같다. 둘레에 벽이 없으면 (모두 대칭면) Inf이다.
"""
hydraulic_diameter(port::FlowPort) = 4 * port.area_m2 / port.perimeter_m

# 고른 면들의 둘레: 삼각형 하나에만 속한 변의 길이 합. 대칭면 (`symmetry_faces`)에 닿은 변은 벽이 아니므로 뺀다.
function face_perimeter(catalog::FaceCatalog, numbers, symmetry_faces=Int[])
    counts = Dict{NTuple{2, Int}, Int}()
    for (triangle, face) in zip(catalog.triangles, catalog.triangle_face)
        if face in numbers
            for corner in 1:3
                key = minmax(triangle[corner], triangle[mod1(corner + 1, 3)])
                counts[key] = get(counts, key, 0) + 1
            end
        end
    end
    for (triangle, face) in zip(catalog.triangles, catalog.triangle_face)
        if face in symmetry_faces
            for corner in 1:3
                delete!(counts, minmax(triangle[corner], triangle[mod1(corner + 1, 3)]))
            end
        end
    end
    return sum((sqrt(sum(abs2, catalog.vertices[a] .- catalog.vertices[b])) for ((a, b), count) in counts if count == 1); init=0.0)
end

"""
    SlidingWall(catalog, faces; velocity=(0, 0, 0), angular_velocity=(0, 0, 0), center=(0, 0, 0))

제자리에서 미끄러지는 벽 (컨베이어, 도는 축). 벽 위 점의 속도는 U + Ω × (x − c) (m/s)다.
벽의 모양은 바뀌지 않으므로 속도는 면에 나란해야 한다.
"""
struct SlidingWall
    region::FaceRegion
    velocity::NTuple{3, Float64}
    angular_velocity::NTuple{3, Float64}
    center::NTuple{3, Float64}
end

function SlidingWall(catalog::FaceCatalog, selection; velocity=(0.0, 0.0, 0.0), angular_velocity=(0.0, 0.0, 0.0), center=(0.0, 0.0, 0.0))
    as_tuple(v) = (Float64(v[1]), Float64(v[2]), Float64(v[3]))
    wall = SlidingWall(FaceRegion(catalog, selection), as_tuple(velocity), as_tuple(angular_velocity), as_tuple(center))
    largest = 0.0
    normal_speed = 0.0
    for (triangle, face) in zip(catalog.triangles, catalog.triangle_face)
        if face ∉ wall.region.numbers
            continue
        end
        a, b, c = map(vertex -> catalog.vertices[vertex], triangle)
        normal = cross3(sub3(b, a), sub3(c, a))
        speed = wall_velocity(wall, scale3(add3(add3(a, b), c), 1 / 3))
        largest = max(largest, norm3(speed))
        if norm3(normal) > 0
            normal_speed = max(normal_speed, abs(dot3(speed, normal)) / norm3(normal))
        end
    end
    if normal_speed > 0.02 * largest
        throw(ArgumentError("sliding wall faces $(wall.region.numbers) would move through the fluid: the velocity must be tangent to the faces"))
    end
    return wall
end

wall_velocity(wall::SlidingWall, x) = add3(wall.velocity, cross3(wall.angular_velocity, sub3(x, wall.center)))

"""
    SymmetryPlane(catalog, face, box)

흐름이 거울처럼 대칭인 평면. 법선 속도가 0이고 마찰이 없다. 두께 방향의 양쪽 면이 모두 대칭면이면 2D 흐름이다.
축에 수직이고 형상의 상자 끝에 있어야 한다. `side`는 유체 바깥쪽의 방향 (±1)이다.
"""
struct SymmetryPlane
    axis::Int
    side::Int
    plane_m::Float64
end

function SymmetryPlane(catalog::FaceCatalog, face::Integer, box)
    vertices = [catalog.vertices[vertex] for (triangle, number) in zip(catalog.triangles, catalog.triangle_face) if number == face for vertex in triangle]
    lower = reduce((a, b) -> min.(a, b), vertices)
    upper = reduce((a, b) -> max.(a, b), vertices)
    margin = 1e-6 * maximum(box_extent(box))
    for axis in 1:3, (side, limit) in ((-1, box.lo[axis]), (1, box.hi[axis]))
        if upper[axis] - lower[axis] <= margin && abs(lower[axis] - limit) <= margin
            return SymmetryPlane(axis, side, limit)
        end
    end
    throw(ArgumentError("symmetry face $(face) must be a flat face perpendicular to x, y or z at the outer limit of the shape"))
end

"""
    FluidRegion(catalog, ports, walls, symmetry_faces=Int[])

형상 안쪽의 유체 영역. `wall_distance`는 벽까지의 거리다 (유체 쪽 양수). 포트 면은 벽이 아니다.
포트 바깥으로는 포트의 단면이 그대로 이어진 것으로 본다. 그래서 격자가 포트 면에 맞지 않아도 되고,
포트 면이 영역 끝이 아니어도 된다. 비스듬한 포트와, 형상의 상자 끝에 있지 않은 포트는 몇 칸만 잇는다. `slanted_reach_m`은 포트마다 그 길이의 상한이다
(옥트리에서 칸 크기가 달라도 같은 곳까지 잇게 한다).
`symmetry_faces`는 대칭면 (`SymmetryPlane`)의 면 번호다. 대칭면도 벽이 아니고, 그 바깥으로 형상이 그대로 이어진 것으로 본다.
`wall_region`은 벽인 면이다. 상자 안의 물체 주위 흐름 (`cut_body_region`)에서 상자에 벽이 없으면 `nothing`이다.
"""
struct FluidRegion
    shape::Shape
    ports::Vector{FlowPort}
    walls::Vector{SlidingWall}
    wall_region::Union{Nothing, FaceRegion}
    other_shapes::Vector{Shape}
    nudge_m::Float64
    slanted_reach_m::Vector{Float64}
    symmetry::Vector{SymmetryPlane}
end

function FluidRegion(catalog::FaceCatalog, ports::Vector{FlowPort}, walls::Vector{SlidingWall}=SlidingWall[], symmetry_faces=Int[])
    port_faces = reduce(vcat, [port.faces for port in ports]; init=Int[])
    if !allunique(port_faces)
        throw(ArgumentError("a face can belong to only one port"))
    end
    if any(wall -> any(in(port_faces), wall.region.numbers), walls)
        throw(ArgumentError("a port face cannot also be a sliding wall"))
    end
    if any(in(port_faces), symmetry_faces) || any(wall -> any(in(symmetry_faces), wall.region.numbers), walls)
        throw(ArgumentError("a symmetry face cannot also be a port or a sliding wall"))
    end
    if !isempty(symmetry_faces) && any(is_slanted, ports)
        throw(ArgumentError("symmetry faces need every port to be perpendicular to x, y or z"))
    end
    wall_faces = setdiff(1:length(catalog.faces), port_faces, symmetry_faces)
    if isempty(wall_faces)
        throw(ArgumentError("internal flow needs at least one wall face"))
    end
    box = bounding_box(catalog.shape)
    nudge_m = 1e-6 * maximum(box_extent(box))
    ports = [shorten_inner_port(port, box, nudge_m) for port in ports]
    for port in ports
        if port.is_total_pressure && is_slanted(port)
            throw(ArgumentError("port $(repr(port.name)): a total pressure needs a port face that is perpendicular to x, y or z and lies at the end of the shape"))
        elseif port.swirl_rad_s != 0 && is_slanted(port)
            throw(ArgumentError("port $(repr(port.name)): swirl needs a port face that is perpendicular to x, y or z and lies at the end of the shape"))
        end
    end
    symmetry = unique(SymmetryPlane(catalog, face, box) for face in symmetry_faces)
    return FluidRegion(catalog.shape, ports, walls, FaceRegion(catalog, collect(wall_faces)), catalog.other_shapes, nudge_m, fill(Inf, length(ports)), symmetry)
end

# 대칭면 바깥의 점을 대칭면 바로 안쪽으로 옮긴다.
function inside_symmetry(region::FluidRegion, x)
    for plane in region.symmetry
        if plane.side * (x[plane.axis] - plane.plane_m) > -region.nudge_m
            x = ntuple(d -> d == plane.axis ? plane.plane_m - plane.side * region.nudge_m : x[d], 3)
        end
    end
    return x
end

# 포트 평면이나 대칭면 바깥의 점을 그 평면 바로 안쪽으로 옮긴다. `reach_m`은 포트의 단면 상자 둘레로 더 보는 폭이다.
function inside_port_plane(region::FluidRegion, x, reach_m::Real)
    x = inside_symmetry(region, x)
    for (number, port) in enumerate(region.ports)
        if is_slanted(port)
            place = port_coordinates(port, x)
            reach = min(reach_m, region.slanted_reach_m[number])
            if -region.nudge_m < place[3] <= SLANTED_ZONE * reach && beside_port(port, place, reach)
                return add3(x, scale3(port.frame[3], -place[3] - region.nudge_m))
            end
            continue
        end
        if port.side * (x[port.axis] - port.plane_m) <= -region.nudge_m
            continue
        end
        if all(d -> d == port.axis || port.lower[d] - reach_m <= x[d] <= port.upper[d] + reach_m, 1:3)
            return ntuple(d -> d == port.axis ? port.plane_m - port.side * region.nudge_m : x[d], 3)
        end
    end
    return x
end

"""
    wall_distance(region, x, reach_m) -> Float64

벽까지의 부호 거리 (m). 유체 안에서 양수다.
"""
function wall_distance(region::FluidRegion, x, reach_m::Real)
    point = inside_port_plane(region, x, reach_m)
    distance = region.wall_region === nothing ? Inf : NuriGeometry.surface_distance(region.wall_region.selected, point)
    for shape in region.other_shapes
        distance = min(distance, abs(signed_distance(shape, point)))
    end
    return signed_distance(region.shape, point) < 0 ? distance : -distance
end

# 벽 위 점의 속도. 가장 가까운 벽이 미끄러지는 벽이면 그 속도, 아니면 0.
function wall_velocity(region::FluidRegion, x, reach_m::Real)
    wall = nearest_sliding_wall(region, x, reach_m)
    return wall === nothing ? (0.0, 0.0, 0.0) : wall_velocity(wall, inside_port_plane(region, x, reach_m))
end

# 점 x에서 가장 가까운 벽이 미끄러지는 벽이면 그 벽, 아니면 `nothing`
function nearest_sliding_wall(region::FluidRegion, x, reach_m::Real)
    if isempty(region.walls)
        return nothing
    end
    point = inside_port_plane(region, x, reach_m)
    distance = NuriGeometry.surface_distance(region.wall_region.selected, point)
    for wall in region.walls
        if NuriGeometry.surface_distance(wall.region.selected, point) <= distance * (1 + 1e-9) + 1e-12
            return wall
        end
    end
    return nothing
end

"""
    WallCuts

벽에 잘린 격자.

- `aperture`: 속도 면마다 유체에 열린 넓이 비율 (0에서 1).
- `faces[d]`: 유체가 지나는 d 방향 면 (영역 경계 면은 뺀다).
- `open_neighbors[d]`: `faces[d]` 순서로, 이웃 6개 (−x, +x, −y, +y, −z, +z) 가운데 벽에 막히지 않은 것의 비트.
- `distance`: 속도 면의 중심에서 벽까지의 거리 (m). 벽에서 먼 면은 어림값이다.
- `friction[d]`: 막힌 이웃 쪽 벽 마찰 계수 Σ w/θ (θ h는 벽까지의 거리). `friction_source[d]`: Σ w u_벽/θ.
- `diffusion_scale[d]`: 축마다의 w = 2 / (θ₋ + θ₊). 벽이 가까우면 이웃까지의 평균 거리가 한 칸보다 짧다. 막히지 않은 쪽은 θ = 1이다.
"""
struct WallCuts
    aperture::Array{Float64, 4}
    faces::NTuple{3, Vector{CartesianIndex{3}}}
    open_neighbors::NTuple{3, Vector{UInt8}}
    friction::NTuple{3, Vector{Float64}}
    friction_source::NTuple{3, Vector{Float64}}
    diffusion_scale::NTuple{3, Vector{NTuple{3, Float64}}}
    distance::Array{Float64, 4}
end

# 이보다 좁게 열린 면은 막는다. 아주 작은 칸에서 속도가 튀지 않게 한다.
const SMALLEST_APERTURE = 0.05
# 벽까지의 거리 θ (칸 크기의 비율)의 하한
const SMALLEST_WALL_GAP = 0.01
# 포트를 바깥으로 이을 때 단면 상자 둘레로 더 보는 칸 수
const WALL_REACH_CELLS = 3

"""
    cut_walls(grid, region; turbulent=false) -> WallCuts

속도 면의 중심마다 벽까지의 거리를 재고, 면의 열린 넓이와 벽 마찰 계수를 만든다.
거리 계산이 오래 걸리므로 벽에서 먼 묶음 (한 변 8칸)은 가운데 값 하나로 정한다. `turbulent`이면 벽 마찰 계수를 `wall_balance`로 만든다.
"""
function cut_walls(grid::StaggeredGrid, region::FluidRegion; turbulent::Bool=false)
    distance, aperture = measure_walls(grid, region; turbulent=turbulent)
    return WallCuts(grid, region, distance, aperture; turbulent=turbulent)
end

# 속도 면마다 벽까지의 거리와 열린 넓이 비율
function measure_walls(grid::StaggeredGrid, region::FluidRegion; turbulent::Bool=false)
    h = grid.h
    reach_m = WALL_REACH_CELLS * h
    distance = fill(-Inf, (array_size(grid)..., 3))
    all_cells = CartesianIndices(array_size(grid))
    block = 8
    starts = [CartesianIndex(i, j, k) for i in 1:block:size(all_cells, 1), j in 1:block:size(all_cells, 2), k in 1:block:size(all_cells, 3)]
    Threads.@threads for start in vec(starts)
        cells = CartesianIndices(ntuple(a -> start[a]:min(start[a] + block - 1, size(all_cells, a)), 3))
        middle = ntuple(a -> grid.origin[a] + (start[a] + block / 2 - 2) * h, 3)
        # 포트 바깥으로 이은 단면에서는 거리가 점프할 수 있으므로, 그 근처 묶음은 모두 잰다.
        middle_distance = near_port_plane(region, middle, (block + 4) * h) ? 0.0 : wall_distance(region, middle, reach_m)
        if abs(middle_distance) > (sqrt(3) * (block / 2 + 0.5) + 2) * h
            distance[cells, :] .= middle_distance
            continue
        end
        for d in 1:3, cell in cells
            distance[cell, d] = wall_distance(region, face_center(grid, cell, d), reach_m)
        end
    end

    aperture = zeros((array_size(grid)..., 3))
    for d in 1:3, cell in all_cells
        aperture[cell, d] = open_fraction(distance, cell, d, h)
    end
    if turbulent
        measure_cut_faces!(aperture, distance, grid, region)
    end
    close_dead_ends!(aperture, grid)
    return distance, aperture
end

# `solves(칸, 방향)`이 참인 속도 면만 푼다.
function WallCuts(grid::StaggeredGrid, region::FluidRegion, distance, aperture; turbulent::Bool=false, solves=(cell, d) -> true)
    reach_m = WALL_REACH_CELLS * grid.h
    lists = map(d -> cut_faces(cell -> solves(cell, d), grid, region, distance, aperture, d, reach_m; turbulent=turbulent), (1, 2, 3))
    return WallCuts(aperture, ntuple(part -> map(list -> list[part], lists), 5)..., distance)
end

# 이웃한 거리의 꺾임 d₊ + d₋ − 2d가 이 범위를 벗어나면 (칸 크기의 배수) 날카로운 모서리 옆이다.
# 유체 쪽으로 튀어나온 모서리에서 양수이고, 둥근 관의 벽 (지름에 칸 10개)에서 −0.2이다.
const SMOOTH_WALL_BEND = (-0.25, 0.05)
# 꺾임이 이보다 작으면 평평한 벽이라 더 재지 않는다.
const FLAT_WALL_BEND = 0.001
const SHARP_FACE_SAMPLES = 16
const SMOOTH_FACE_PARTS = 4
# 이보다 좁게 열린 면은 막는다. 난류에서는 `SMALLEST_APERTURE`까지 막으면 매끈한 벽이 흐름을 방해해서 압력 강하가 커진다.
const SMALLEST_MEASURED_APERTURE = 0.005

wall_bends(distance, cell, d::Integer, h::Float64) =
    map(axis -> (distance[cell + unit_offset(axis), d] + distance[cell - unit_offset(axis), d] - 2 * distance[cell, d]) / h, tangent_axes(d))

"""
    measure_cut_faces!(aperture, distance, grid, region) -> aperture

벽에 잘린 면의 열린 넓이를 면 안에서 거리를 더 재서 구한다. `open_fraction`은 벽을 평면으로 보고 이웃한 거리만 쓴다.

- 굽은 벽: 면을 4×4로 나누고 조각마다 벽을 평면으로 본다. 나누지 않으면 지름에 칸 10개인 관에서 넓이가 1.4 % (작은 면은 2.4 %) 틀린다.
  그러면 칸을 둘러싼 넓이가 닫히지 않아서 매끈한 벽이 울퉁불퉁한 벽처럼 흐름을 막는다. 비스듬한 관의 압력 강하가 약 13 % 커졌다.
- 날카로운 모서리 옆: 점 16×16개로 센다. 관이 통으로 나오는 평면이 격자 면과 겹치면, `open_fraction`은 관 바깥의 막힌 면을 절반 열린 것으로 센다.
  지름에 칸 16개일 때 관 끝의 넓이가 9 % 커졌다.
"""
function measure_cut_faces!(aperture::Array{Float64, 4}, distance, grid::StaggeredGrid, region::FluidRegion)
    h = grid.h
    threaded_slabs(CartesianIndices(ntuple(a -> 2:(array_size(grid)[a] - 1), 3))) do cell
        for d in 1:3
            middle = face_center(grid, cell, d)
            if abs(distance[cell, d]) >= h || near_port_plane(region, middle, 2 * h)
                continue
            end
            bends = wall_bends(distance, cell, d, h)
            if all(bend -> abs(bend) < FLAT_WALL_BEND, bends)
                continue
            end
            is_smooth = all(bend -> SMOOTH_WALL_BEND[1] <= bend <= SMOOTH_WALL_BEND[2], bends)
            aperture[cell, d] = is_smooth ? smooth_face_fraction(region, middle, d, h) : sharp_face_fraction(region, middle, d, h)
        end
    end
    return aperture
end

# 면의 가운데에서 접선 축 방향으로 (first_shift, second_shift)칸 옮긴 점
function face_point(middle, d::Integer, h::Float64, first_shift::Float64, second_shift::Float64)
    first_axis, second_axis = tangent_axes(d)
    return ntuple(a -> middle[a] + h * (a == first_axis ? first_shift : (a == second_axis ? second_shift : 0.0)), 3)
end

function sharp_face_fraction(region::FluidRegion, middle, d::Integer, h::Float64)
    positions = ((1:SHARP_FACE_SAMPLES) .- 0.5) ./ SHARP_FACE_SAMPLES .- 0.5
    return count(shifts -> signed_distance(region.shape, face_point(middle, d, h, shifts...)) < 0, Iterators.product(positions, positions)) / SHARP_FACE_SAMPLES^2
end

function smooth_face_fraction(region::FluidRegion, middle, d::Integer, h::Float64)
    parts = SMOOTH_FACE_PARTS
    # 조각 가운데의 거리 (조각 크기의 배수). 기울기를 구하려고 바깥으로 한 줄 더 잰다.
    gaps = [wall_distance(region, face_point(middle, d, h, (i - 1.5) / parts - 0.5, (j - 1.5) / parts - 0.5), WALL_REACH_CELLS * h) * parts / h
            for i in 1:(parts + 2), j in 1:(parts + 2)]
    total = sum(CartesianIndices((2:(parts + 1), 2:(parts + 1)))) do part
        i, j = Tuple(part)
        return open_square(gaps[i, j], (gaps[i + 1, j] - gaps[i - 1, j]) / 2, (gaps[i, j + 1] - gaps[i, j - 1]) / 2).fraction
    end
    fraction = total / parts^2
    return fraction < SMALLEST_MEASURED_APERTURE ? 0.0 : fraction
end

# 한쪽 면만 열린 칸은 흐름이 지나갈 수 없다. 벽에 접하는 얇은 칸에서 생기며, 그대로 두면 압력이 단계마다 커져 발산한다. 그 면을 막는다.
# 면을 막으면 옆 칸도 한쪽만 열린 칸이 될 수 있으므로 더 없을 때까지 되풀이한다.
function close_dead_ends!(aperture::Array{Float64, 4}, grid::StaggeredGrid)
    waiting = vec(collect(interior_cells(grid)))
    while !isempty(waiting)
        cell = pop!(waiting)
        open_count, last_face, last_shift = 0, CartesianIndex(cell, 1), 0
        for d in 1:3, shift in 0:1
            face = CartesianIndex(cell + shift * unit_offset(d), d)
            if aperture[face] > 0
                open_count, last_face, last_shift = open_count + 1, face, shift
            end
        end
        if open_count != 1
            continue
        end
        aperture[last_face] = 0.0
        neighbor = cell + (2 * last_shift - 1) * unit_offset(last_face[4])
        if neighbor in interior_cells(grid)
            push!(waiting, neighbor)
        end
    end
    return aperture
end

function near_port_plane(region::FluidRegion, x, margin_m::Real)
    return any(region.ports) do port
        if is_slanted(port)
            place = port_coordinates(port, x)
            return -margin_m < place[3] < 2 * margin_m && beside_port(port, place, margin_m)
        end
        port.side * (x[port.axis] - port.plane_m) > -margin_m &&
            all(d -> d == port.axis || port.lower[d] - margin_m <= x[d] <= port.upper[d] + margin_m, 1:3)
    end
end

# 면의 열린 넓이 비율
open_fraction(distance, cell::CartesianIndex{3}, d::Integer, h::Float64) = open_part(distance, cell, d, h).fraction

# d 방향 면의 접선 축 두 개
tangent_axes(d::Integer) = d == 1 ? (2, 3) : (d == 2 ? (1, 3) : (1, 2))

# 면의 열린 부분: 넓이 비율 `fraction`과, 면 중심에서 열린 부분의 가운데까지 접선 축 방향 거리 `shift` (칸 크기의 비율).
# 거리를 면 안에서 1차식으로 보고, 가는 띠마다 열린 길이를 더한다.
function open_part(distance, cell::CartesianIndex{3}, d::Integer, h::Float64)
    center = distance[cell, d]
    if center >= h
        return (fraction=1.0, shift=(0.0, 0.0))
    elseif center <= -h
        return (fraction=0.0, shift=(0.0, 0.0))
    end
    first_axis, second_axis = tangent_axes(d)
    return open_square(center / h, distance_slope(distance, cell, d, first_axis, h), distance_slope(distance, cell, d, second_axis, h))
end

# 한 변이 1인 정사각형의 열린 부분. `center`는 가운데에서 벽까지의 거리, 기울기는 두 변 방향의 거리 변화다.
function open_square(center::Float64, slope_first::Float64, slope_second::Float64)
    swapped = abs(slope_first) < abs(slope_second)
    if swapped
        slope_first, slope_second = slope_second, slope_first
    end
    if abs(slope_first) < 1e-9
        return (fraction=center > 0 ? 1.0 : 0.0, shift=(0.0, 0.0))
    end
    strips = 8
    total = 0.0
    first_moment = 0.0
    second_moment = 0.0
    for strip in 1:strips
        offset = (strip - 0.5) / strips - 0.5
        width = clamp(0.5 + (center + slope_second * offset) / abs(slope_first), 0.0, 1.0)
        total += width
        # 띠의 열린 부분은 거리가 커지는 쪽 끝에 붙어 있다.
        first_moment += width * sign(slope_first) * (1 - width) / 2
        second_moment += width * offset
    end
    fraction = total / strips
    if fraction < SMALLEST_APERTURE
        return (fraction=0.0, shift=(0.0, 0.0))
    end
    shift = (first_moment / total, second_moment / total)
    return (fraction=fraction, shift=swapped ? (shift[2], shift[1]) : shift)
end

function distance_slope(distance, cell, d, axis, h)
    offset = unit_offset(axis)
    lower = cell[axis] > 1 ? cell - offset : cell
    upper = cell[axis] < size(distance, axis) ? cell + offset : cell
    return clamp((distance[upper, d] - distance[lower, d]) / ((upper[axis] - lower[axis]) * h), -1.0, 1.0)
end

function cut_faces(solves, grid::StaggeredGrid, region::FluidRegion, distance, aperture, d::Integer, reach_m::Real; turbulent::Bool=false)
    faces = CartesianIndex{3}[]
    open_neighbors = UInt8[]
    friction = Float64[]
    friction_source = Float64[]
    diffusion_scale = NTuple{3, Float64}[]
    for cell in interior_cells(grid)
        if cell[d] == 2 || aperture[cell, d] == 0 || !solves(cell)
            continue
        end
        bits, total, source, scale = turbulent ? wall_balance(grid, region, distance, aperture, cell, d, reach_m) :
                                                 wall_friction(grid, region, distance, aperture[cell, d], cell, d, reach_m)
        push!(faces, cell)
        push!(open_neighbors, bits)
        push!(friction, total)
        push!(friction_source, source)
        push!(diffusion_scale, scale)
    end
    return faces, open_neighbors, friction, friction_source, diffusion_scale
end

"""
    FluxShift

벽에 잘린 면 (`cell`, `axis`)의 유량을 열린 부분의 가운데 속도로 고치는 항.
면 중심 속도로 센 유량에 Σ `weights` · (u[`neighbors`] − u[`cell`])를 더한다. `weights`는 열린 넓이 비율 × 가운데까지의 거리다.
"""
struct FluxShift
    cell::CartesianIndex{3}
    axis::Int
    neighbors::NTuple{2, CartesianIndex{3}}
    weights::NTuple{2, Float64}
end

# 잘린 면마다 열린 부분의 가운데 쪽 이웃 면을 찾는다. 이웃을 풀지 않으면 그 방향은 고치지 않는다.
function flux_shifts(grid::StaggeredGrid, cuts::WallCuts)
    shifts = FluxShift[]
    for d in 1:3
        solved = Set(cuts.faces[d])
        for cell in cuts.faces[d]
            part = open_part(cuts.distance, cell, d, grid.h)
            # 날카로운 모서리 옆의 면 (`measure_cut_faces!`)은 거리로 구한 치우침을 쓸 수 없다.
            if part.fraction == 1 || abs(part.fraction - cuts.aperture[cell, d]) > 0.1
                continue
            end
            neighbors = map((axis, shift) -> cell + (shift > 0 ? 1 : -1) * unit_offset(axis), tangent_axes(d), part.shift)
            weights = map((neighbor, shift) -> neighbor in solved ? part.fraction * abs(shift) : 0.0, neighbors, part.shift)
            if any(>(0), weights)
                push!(shifts, FluxShift(cell, d, neighbors, weights))
            end
        end
    end
    return shifts
end

# 벽 속 면에 벽의 속도를 넣는다. 대류 계산은 벽 너머 면의 속도도 읽는다. 0을 두면 움직이는 벽 옆에서 가짜 힘이 생긴다.
function fill_wall_velocity!(u, grid::StaggeredGrid, region::FluidRegion, cuts::WallCuts)
    if isempty(region.walls)
        return u
    end
    reach_m = WALL_REACH_CELLS * grid.h
    for d in 1:3, cell in interior_cells(grid)
        if cuts.aperture[cell, d] == 0 && -reach_m < cuts.distance[cell, d] <= 0
            u[cell, d] = wall_velocity(region, face_center(grid, cell, d), 2 * reach_m)[d]
        end
    end
    return u
end

# 면 하나의 (막히지 않은 이웃의 비트, 마찰 계수 Σ w/θ, Σ w u_벽/θ, 축마다의 w). 뜻은 `WallCuts`에 있다.
# 간격이 다른 세 점의 2계 미분이다 (Shortley–Weller): 2 / (θ₋ + θ₊) × ((u₊ − u) / θ₊ + (u₋ − u) / θ₋) / h².
function wall_friction(grid::StaggeredGrid, region::FluidRegion, distance, open_fraction::Real, cell::CartesianIndex{3}, d::Integer, reach_m::Real)
    h = grid.h
    own_distance = distance[cell, d]
    # 중심이 벽 안에 있는 면은 열린 부분의 가운데를 벽까지의 거리로 쓴다.
    gap_m = own_distance > 0 ? own_distance : open_fraction * h / 4
    position = face_center(grid, cell, d)
    bits = 0x00
    total = 0.0
    source = 0.0
    scale = ntuple(3) do axis
        offset = unit_offset(axis)
        gaps = map((-1, 1)) do side
            neighbor_distance = distance[cell + side * offset, d]
            return neighbor_distance > 0 ? 1.0 : max(gap_m / (gap_m - neighbor_distance), SMALLEST_WALL_GAP)
        end
        return 2 / sum(gaps)
    end
    for axis in 1:3, side in (-1, 1)
        neighbor_distance = distance[cell + side * unit_offset(axis), d]
        if neighbor_distance > 0
            bits |= 0x01 << (2 * (axis - 1) + (side > 0 ? 1 : 0))
            continue
        end
        theta = max(gap_m / (gap_m - neighbor_distance), SMALLEST_WALL_GAP)
        total += scale[axis] / theta
        hit = ntuple(a -> position[a] + (a == axis ? side * theta * h : 0.0), 3)
        source += scale[axis] * wall_velocity(region, hit, reach_m)[d] / theta
    end
    return bits, total, source, scale
end

# 포트가 열린 칸 면. 축에 수직인 포트는 `PortOpening`, 비스듬한 포트는 `SlantedOpening` (`internal_slanted_port.jl`)이다.
abstract type FlowOpening end

"""
    PortOpening

영역 경계에 놓인 포트의 면들. `faces`는 면 번호, `inner_faces`는 유체 쪽 바로 옆 면의 `WallCuts.faces` 안 위치,
`velocities`는 유입 속도 (축의 양의 방향이 양수, m/s; 압력 포트는 빈 목록)다.
`boundary_pressure`는 영역 경계에 주는 압력 (m²/s²)이다. 포트 면의 평균 압력이 `port.pressure`가 되게 풀이가 고친다.
`changing_profile`은 유량이 변할 때 함께 변하는 유입 속도의 모양이다. 모양이 그대로이면 `nothing`이다.
"""
mutable struct PortOpening <: FlowOpening
    port::FlowPort
    faces::Vector{CartesianIndex{3}}
    inner_faces::Vector{Int}
    velocities::Vector{Float64}
    boundary_pressure::Float64
    changing_profile::Union{Nothing, ChangingProfile}
end

# 내부 유동 풀이: 균일 격자 (`InternalFlowSimulation`)와 옥트리 (`InternalOctreeSimulation`)
abstract type AbstractInternalFlow end

# 다공질 구역의 저항 (`InternalPorosity`)
abstract type PorousResistance end

# 흐름과 함께 전진하는 온도 (`BuoyantHeat`)
abstract type MarchingHeat end

"""
    InternalFlowSimulation

내부 유동의 상태. `u`는 면 속도 (m/s), `pressure`는 p/ρ (m²/s²), `aperture`는 면의 열린 넓이 비율이다.
`body.fluid_fraction`은 같은 비율이다 (결과 파일 쓰기가 읽는다). `turbulence`는 난류 모형이고, 층류이면 `nothing`이다.
`heat`는 부력으로 흐름을 바꾸는 온도이고, 부력이 없으면 `nothing`이다. `porosity`는 다공질 구역의 저항이다.
`refined`는 벽 옆을 가늘게 나누었을 때 이 단계가 푸는 자리와 더 가는 단계다 (`refined_flow.jl`).
"""
mutable struct InternalFlowSimulation{S <: ConvectionScheme} <: AbstractInternalFlow
    grid::StaggeredGrid
    region::FluidRegion
    cuts::WallCuts
    flux_shifts::Vector{FluxShift}
    openings::Vector{FlowOpening}
    body::@NamedTuple{fluid_fraction::Array{Float64, 4}}
    nu::Float64
    density::Float64
    scheme::S
    u::Array{Float64, 4}
    u_start::Array{Float64, 4}
    u_next::Array{Float64, 4}
    pressure::Array{Float64, 3}
    potential::Array{Float64, 3}
    divergence_source::Array{Float64, 3}
    face_flux::Array{Float64, 4}
    poisson::Union{MultigridPoisson, CompositePoisson, PatchPressure}
    time::Float64
    steps::Int
    cfl::Float64
    reference_velocity::Float64
    reference_length::Float64
    poisson_tolerance::Float64
    last_poisson_iterations::Int
    turbulence::Union{Nothing, TurbulenceModel}
    heat::Union{Nothing, MarchingHeat}
    porosity::Union{Nothing, PorousResistance}
    rotating_frame::Union{Nothing, RotatingFrame}
    refined::Union{Nothing, RefinedLevel}
end

"""
    internal_flow_grid(region, h) -> StaggeredGrid

유체 영역의 상자를 두 칸 넘게 넓혀 덮는 격자. 칸 수는 다중격자에 맞게 8의 배수다.
축에 수직인 포트는 상자 밖으로 이어지므로 영역 경계에 닿는다. 비스듬한 포트를 이은 몇 칸은 상자에 넣는다.
대칭면은 영역 경계와 정확히 겹친다. 양쪽이 대칭면인 축에서는 칸이 형상의 두께를 정수 개로 나누어야 한다 (`symmetric_cell_size`).
"""
function internal_flow_grid(region::FluidRegion, h::Real)
    lower, upper = port_box(region, fill(h, length(region.ports)))
    dims = ntuple(3) do a
        MULTIGRID_BLOCK * ceil(Int, ((upper[a] - lower[a]) / h + 4) / MULTIGRID_BLOCK)
    end
    origin = ntuple(a -> (lower[a] + upper[a] - dims[a] * h) / 2, 3)
    for axis in 1:3
        planes = filter(plane -> plane.axis == axis, region.symmetry)
        if length(planes) == 2
            count = (upper[axis] - lower[axis]) / h
            if round(Int, count) < 1 || abs(count - round(count)) > 1e-6
                throw(ArgumentError("the cell size $(h) m must divide the distance between the two symmetry planes ($(upper[axis] - lower[axis]) m) into a whole number of cells"))
            end
            dims = Base.setindex(dims, round(Int, count), axis)
            origin = Base.setindex(origin, lower[axis], axis)
        elseif length(planes) == 1
            origin = Base.setindex(origin, planes[1].side < 0 ? lower[axis] : upper[axis] - dims[axis] * h, axis)
        end
    end
    return StaggeredGrid(origin, h, dims)
end

"""
    symmetric_cell_size(region, h) -> Float64

`h`보다 크지 않으면서, 마주 보는 대칭면 사이를 정수 개로 나누는 가장 큰 칸 크기 (m). 마주 보는 대칭면이 없으면 `h`다.
"""
function symmetric_cell_size(region::FluidRegion, h::Real)
    widths = [abs(first_plane.plane_m - second_plane.plane_m) for first_plane in region.symmetry, second_plane in region.symmetry
              if first_plane.axis == second_plane.axis && first_plane.side < second_plane.side]
    return isempty(widths) ? Float64(h) : minimum(width -> width / ceil(Int, width / h - 1e-6), widths)
end

# 형상과, 비스듬한 포트를 이은 부분을 담는 상자. `sizes`는 포트마다 칸 크기다.
function port_box(region::FluidRegion, sizes)
    box = bounding_box(region.shape)
    lower, upper = box.lo, box.hi
    for (port, h) in zip(region.ports, sizes)
        if is_slanted(port)
            for first_place in (port.lower[1], port.upper[1]), second_place in (port.lower[2], port.upper[2])
                corner = port_point(port, (first_place, second_place, SLANTED_ZONE * WALL_REACH_CELLS * h))
                lower, upper = min.(lower, corner), max.(upper, corner)
            end
        end
    end
    return lower, upper
end

"""
    InternalFlowSimulation(region, h; nu, density=1.0, scheme=QuickScheme(), cfl=0.5, reference_velocity, reference_length,
                           turbulence=false, turbulence_intensity=nothing, turbulence_length=nothing, standard_turbulence=false,
                           shear_stress_turbulence=false, rotating_zone=nothing, refinement=nothing, grid=internal_flow_grid(region, h))

칸 크기 `h` (m)로 격자를 만들고 정지 상태에서 시작한다. `turbulence`이면 Realizable k-ε 난류 모형을 켠다 (`TurbulenceModel`). `standard_turbulence`이면 그 대신 표준 k-ε을, `shear_stress_turbulence`이면 k-ω SST를 쓴다.
`rotating_zone` (`RotatingZone`)은 난류에서만 쓸 수 있다. 그 안의 벽은 `region.walls`에 있어야 한다 (`zone_wall`).
`refinement` (`WallRefinement`)를 주면 벽 옆을 가늘게 나눈다. k-ε 난류의 정상 해만 구할 수 있다.
"""
function InternalFlowSimulation(region::FluidRegion, h::Real; nu::Real, density::Real=1.0, scheme::ConvectionScheme=QuickScheme(),
                                cfl::Real=0.5, reference_velocity::Real, reference_length::Real,
                                turbulence::Bool=false, turbulence_intensity=nothing, turbulence_length=nothing,
                                standard_turbulence::Bool=false, shear_stress_turbulence::Bool=false,
                                rotating_zone::Union{Nothing, RotatingZone}=nothing,
                                refinement::Union{Nothing, WallRefinement}=nothing, grid::Union{Nothing, StaggeredGrid}=nothing)
    if refinement !== nothing && (!turbulence || shear_stress_turbulence || rotating_zone !== nothing)
        throw(ArgumentError("wall refinement needs a k-epsilon turbulence model and no rotating zone"))
    end
    if rotating_zone !== nothing && !turbulence
        throw(ArgumentError("a rotating zone needs the turbulence model"))
    end
    for (name, value) in (("cell size", h), ("viscosity", nu), ("density", density), ("reference_velocity", reference_velocity),
                          ("reference_length", reference_length))
        if value <= 0
            throw(ArgumentError("$(name) must be positive, got $(value)"))
        end
    end
    0 < cfl <= 1 || throw(ArgumentError("cfl must be in (0, 1], got $(cfl)"))
    if grid === nothing
        grid = internal_flow_grid(region, Float64(h))
    end
    check_port_paths(grid, region)
    plans = refinement === nothing ? PatchPlan[] : plan_patches(region, grid, refinement)
    cuts = isempty(plans) ? cut_walls(grid, region; turbulent=turbulence) : plans[1].cuts
    shape_of(port) = turbulence && is_inflow(port) ? turbulent_profile(nu, port, abs(port.velocity * port.time_factor(0.0))) : nothing
    openings = FlowOpening[]
    for port in region.ports
        if is_slanted(port)
            opening, cuts = slanted_opening(grid, region, cuts, port; wall_profile=shape_of(port))
            push!(openings, opening)
        else
            push!(openings, port_opening(grid, region, cuts, port, nu; wall_profile=shape_of(port)))
        end
    end
    u = fill_wall_velocity!(vector_field(grid), grid, region, cuts)
    for opening in openings
        set_inflow!(u, opening, 0.0)
    end
    # 압력 포트가 닿은 경계만 압력을 정한다. 칸 중심에서 면까지 반 칸이므로 계수는 2배다.
    coefficient = copy(cuts.aperture)
    pressure_sides = Tuple{Int, Symbol}[]
    for axis in 1:3, side in (:lower, :upper)
        selectdim(selectdim(coefficient, 4, axis), axis, boundary_face_index(grid, axis, side)) .= 0.0
    end
    anchors = Dict{CartesianIndex{3}, Float64}()
    for opening in openings
        if is_slanted(opening.port)
            close_slanted_faces!(coefficient, anchors, opening, cuts)
            continue
        elseif is_inflow(opening.port)
            continue
        end
        push!(pressure_sides, (opening.port.axis, opening.port.side < 0 ? :lower : :upper))
        for face in opening.faces
            coefficient[face, opening.port.axis] = 2 * cuts.aperture[face, opening.port.axis]
        end
    end
    if isempty(plans)
        poisson = MultigridPoisson(grid, coefficient; fixed_pressure_sides=unique(pressure_sides), anchors=sort!(collect(anchors); by=first))
    else
        # 비스듬한 포트는 첫 단계의 칸을 떼어 낸다 (`slanted_opening`).
        plans[1] = PatchPlan(plans[1], cuts, open_cells(grid, coefficient))
        poisson = CompositePoisson(plans, coefficient, anchors)
    end
    simulation = InternalFlowSimulation(grid, region, cuts, flux_shifts(grid, cuts), openings, (fluid_fraction=cuts.aperture,), Float64(nu), Float64(density),
        scheme, u, copy(u), copy(u), scalar_field(grid), scalar_field(grid), scalar_field(grid), vector_field(grid), poisson, 0.0, 0,
        Float64(cfl), Float64(reference_velocity), Float64(reference_length), 1e-6 * reference_velocity, 0, nothing, nothing, nothing, nothing, nothing)
    if !isempty(plans)
        simulation.refined = refined_level(simulation, plans, 1, refinement)
    end
    if rotating_zone !== nothing
        simulation.rotating_frame = RotatingFrame(simulation, rotating_zone)
    end
    fill_port_ghosts!(simulation, u)
    project_internal!(simulation, u)
    # 처음 투영의 φ는 압력이 아니다.
    simulation.potential .= 0.0
    simulation.pressure .= starting_pressure(region)
    if turbulence
        start_turbulence!(simulation, turbulence_intensity, turbulence_length, standard_turbulence, shear_stress_turbulence)
    end
    return simulation
end

# 처음 압력 (m²/s²): 압력 포트의 압력 가운데 가장 작은 값. 0에서 시작하면, 나가는 곳의 압력이 0이 아닐 때 그 차이가 유체를 밀어 풀이가 발산한다.
function starting_pressure(region::FluidRegion)
    pressures = [port.pressure * port.time_factor(0.0) for port in region.ports if !is_inflow(port)]
    return isempty(pressures) ? 0.0 : minimum(pressures)
end

# 포트에서 영역 경계까지 이은 길에 형상의 다른 부분이 있으면 풀 수 없다.
function check_port_paths(grid::StaggeredGrid, region::FluidRegion)
    for port in region.ports
        if is_slanted(port)
            check_slanted_path(region, port, grid.h)
            continue
        end
        limit = port.side < 0 ? grid.origin[port.axis] : domain_upper(grid)[port.axis]
        samples = 9
        for first_index in 1:samples, second_index in 1:samples
            fractions = ((first_index - 0.5) / samples, (second_index - 0.5) / samples)
            tangents = [a for a in 1:3 if a != port.axis]
            at(coordinate) = ntuple(3) do a
                a == port.axis ? coordinate : port.lower[a] + fractions[a == tangents[1] ? 1 : 2] * (port.upper[a] - port.lower[a])
            end
            if signed_distance(region.shape, at(port.plane_m - port.side * region.nudge_m)) >= 0
                continue
            end
            for coordinate in range(port.plane_m + port.side * grid.h / 4, limit; step=port.side * grid.h / 2)
                if signed_distance(region.shape, at(coordinate)) < 0
                    throw(ArgumentError("port $(repr(port.name)) is blocked: another part of the fluid lies in front of it. " *
                                        "Ports must open to the outside of the model"))
                end
            end
        end
    end
    return nothing
end

function port_opening(grid::StaggeredGrid, region::FluidRegion, cuts::WallCuts, port::FlowPort, nu::Real; wall_profile=nothing)
    axis = port.axis
    face_index = port.side < 0 ? 2 : grid.dims[axis] + 2
    inner_shift = port.side < 0 ? unit_offset(axis) : -unit_offset(axis)
    position_of = Dict(face => position for (position, face) in enumerate(cuts.faces[axis]))
    faces = CartesianIndex{3}[]
    inner_faces = Int[]
    for face in boundary_face_cells(grid, axis, face_index)
        center = face_center(grid, face, axis)
        within = all(a -> a == axis || port.lower[a] - grid.h <= center[a] <= port.upper[a] + grid.h, 1:3)
        if within && cuts.aperture[face, axis] > 0 && haskey(position_of, face + inner_shift)
            push!(faces, face)
            push!(inner_faces, position_of[face + inner_shift])
        end
    end
    if length(faces) < 4
        throw(ArgumentError("port $(repr(port.name)) is covered by only $(length(faces)) cells; use a smaller cell size"))
    end
    velocities = Float64[]
    changing = nothing
    if is_inflow(port)
        open_area = [cuts.aperture[face, axis] * grid.h^2 for face in faces]
        weights = if port.profile == :uniform
            ones(length(faces))
        elseif !isa(port.profile, Symbol)
            [port.profile(face_center(grid, face, axis)) for face in faces]
        elseif wall_profile === nothing
            stiffness = section_stiffness(cuts, axis, inner_faces, faces) do face, other, side
                neighbor = face + side * unit_offset(other)
                any(plane -> plane.axis == other && plane.side == side && neighbor[other] == ghost_cell_index(grid, other, side < 0 ? :lower : :upper),
                    region.symmetry)
            end
            shape = stiffness \ ones(length(faces))
            changing = changing_profile(port, shape, stiffness ./ grid.h^2, open_area, nu)
            shape
        else
            # 중심이 벽 속에 있는 면은 열린 부분의 가운데를 거리로 쓴다.
            [wall_profile(max(cuts.distance[face, axis], cuts.aperture[face, axis] * grid.h / 4)) for face in faces]
        end
        # 격자에서 센 유량이 (평균 속도) × (면의 실제 넓이)와 정확히 같게 맞춘다.
        scale = port.velocity * port.area_m2 / sum(weights .* open_area)
        velocities = -port.side * scale .* weights
    end
    return PortOpening(port, faces, inner_faces, velocities, is_inflow(port) ? 0.0 : port.pressure * port.time_factor(0.0), changing)
end

"""
    section_stiffness(meets_symmetry, cuts, axis, inner_faces, faces) -> SparseMatrixCSC

단면 위의 −h²∇² (벽에서 w = 0, 대칭면에서 ∂w/∂n = 0). 답이 1인 풀이가 완전히 발달한 속도의 모양이다. 단면이 어떤 모양이어도 된다.
`meets_symmetry(face, other, side)`는 면의 `other`축 `side` 쪽이 대칭면인지다.
벽 마찰은 풀이와 같은 계수를 쓴다.
"""
function section_stiffness(meets_symmetry, cuts, axis::Integer, inner_faces, faces)
    number_of = Dict(face => number for (number, face) in enumerate(faces))
    rows, columns, entries = Int[], Int[], Float64[]
    for (number, face) in enumerate(faces)
        inner = inner_faces[number]
        diagonal = cuts.friction[axis][inner]
        for other in 1:3, side in (-1, 1)
            if other == axis
                continue
            end
            bit = 0x01 << (2 * (other - 1) + (side > 0 ? 1 : 0))
            if cuts.open_neighbors[axis][inner] & bit == 0 || meets_symmetry(face, other, side)
                continue
            end
            weight = cuts.diffusion_scale[axis][inner][other]
            diagonal += weight
            neighbor = get(number_of, face + side * unit_offset(other), 0)
            if neighbor != 0
                push!(rows, number); push!(columns, neighbor); push!(entries, -weight)
            end
        end
        push!(rows, number); push!(columns, number); push!(entries, diagonal)
    end
    return sparse(rows, columns, entries, length(faces), length(faces))
end

# 포트 바깥 유령 칸. 접선 속도는 유입면에서 0, 압력 포트에서 안쪽 값과 같다. 법선 속도는 바깥으로 그대로 잇는다.
function fill_port_ghosts!(simulation::InternalFlowSimulation, u)
    for opening in simulation.openings
        fill_ghosts!(simulation.grid, opening, u)
    end
    for plane in simulation.region.symmetry
        mirror_ghosts!(simulation.grid, plane, u)
    end
    return u
end

# 대칭면 바깥 유령 칸: 접선 속도는 안쪽과 같고, 법선 속도는 부호가 반대다 (대칭면에서는 0).
function mirror_ghosts!(grid::StaggeredGrid, plane::SymmetryPlane, u)
    side = plane.side < 0 ? :lower : :upper
    ghost, inner = ghost_cell_index(grid, plane.axis, side), adjacent_cell_index(grid, plane.axis, side)
    for d in 1:3
        field = selectdim(u, 4, d)
        if d != plane.axis
            selectdim(field, plane.axis, ghost) .= selectdim(field, plane.axis, inner)
        elseif side == :lower
            selectdim(field, d, 1) .= .-selectdim(field, d, 3)
        end
    end
    return u
end

function fill_ghosts!(grid::StaggeredGrid, opening::PortOpening, u)
    axis = opening.port.axis
    side = opening.port.side < 0 ? :lower : :upper
    # 바깥에서 곧게 들어오는 포트에서는 접선 속도가 0이고, 돌면서 들어오면 면의 접선 속도가 ω × (면의 중심에서 잰 자리)다.
    sign = is_inflow(opening.port) || opening.port.is_total_pressure ? -1.0 : 1.0
    ghost_index = ghost_cell_index(grid, axis, side)
    inner_index = adjacent_cell_index(grid, axis, side)
    spin = scale3(opening.port.frame[3], -opening.port.swirl_rad_s)
    for face in opening.faces
        if side == :lower
            u[replace_index(face, axis, 1), axis] = u[face, axis]
        end
        for d in 1:3
            if d == axis
                continue
            end
            # 칸의 두 접선 면을 모두 채운다.
            for shift in (CartesianIndex(0, 0, 0), unit_offset(d))
                place = sub3(face_center(grid, face + shift, d), opening.port.center)
                u[replace_index(face, axis, ghost_index) + shift, d] = 2 * cross3(spin, place)[d] + sign * u[replace_index(face, axis, inner_index) + shift, d]
            end
        end
    end
    return u
end

"""
    stable_time_step(simulation::InternalFlowSimulation) -> Float64

dt = CFL / (Σ_d max|u_d| / h + 6 ν / h²). 벽 마찰은 음해법으로 풀므로 벽에 가까운 면이 dt를 줄이지 않는다.
난류에서는 정상 해만 구하고 점성을 음해법으로 더하므로 (`side_damping`), dt = C h / max Σ_d |u_d|이다.
C는 CFL과 `TURBULENT_CFL` 가운데 작은 값이다. 정상 해를 음해 전진으로 찾을 때는 `ImplicitMarch`의 `cfl`이다.
"""
function stable_time_step(simulation::InternalFlowSimulation)
    h = simulation.grid.h
    if simulation.turbulence !== nothing
        march = simulation.turbulence.march
        cfl = march === nothing ? min(simulation.cfl, TURBULENT_CFL) : march.cfl
        return cfl * h / max(fastest_speed_sum(simulation), slowest_speed(simulation))
    end
    speed_sum = 0.0
    for d in 1:3
        speed_sum += max(maximum(abs, view(simulation.u, :, :, :, d)), slowest_speed(simulation) / sqrt(3.0))
    end
    return simulation.cfl / (speed_sum / h + 6 * simulation.nu / h^2)
end

# 시간 단계를 정할 때 유체의 속도로 보는 가장 작은 값 (m/s). 부력이 있으면 지금의 온도 차이가 칸 하나를 지나는 동안 만드는 속도다.
slowest_speed(simulation::InternalFlowSimulation) = simulation.heat === nothing ? simulation.reference_velocity : slowest_speed(simulation, simulation.heat)

# 난류의 시간 단계 한계. 0.9에서는 계단 뒤 흐름이 정상에 닿지 않고 흔들린다. 점성이 음해법이라 흔들림을 줄여 주지 못한다.
const TURBULENT_CFL = 0.5

# 칸마다 세 방향 속도의 크기를 더한 값 가운데 가장 큰 것 (m/s)
function fastest_speed_sum(simulation::InternalFlowSimulation)
    u = simulation.u
    return maximum(interior_cells(simulation.grid)) do cell
        @inbounds sum(d -> max(abs(u[cell, d]), abs(u[cell + unit_offset(d), d])), 1:3)
    end
end

# e 방향의 대류 −∂(u_e u_d)/∂x_e + u_d ∂u_e/∂x_e
@inline function side_convection(::Float64, scheme, u, cell, d, e, h, upper, neighbors::UInt8, scale::NTuple{3, Float64})
    @inbounds begin
        offset = unit_offset(e)
        lower_speed = 0.5 * (u[cell, e] + u[cell - unit_offset(d), e])
        upper_speed = 0.5 * (u[cell + offset, e] + u[cell + offset - unit_offset(d), e])
        lower_flux = lower_speed * face_value(scheme, u, cell, d, e, lower_speed, upper[e])
        upper_flux = upper_speed * face_value(scheme, u, cell + offset, d, e, upper_speed, upper[e])
        return (lower_flux - upper_flux + u[cell, d] * (upper_speed - lower_speed)) / h
    end
end

# 면 하나의 가속도 (압력과 벽 마찰은 뺀다): 대류와, 벽에 막히지 않은 이웃과의 확산.
# 벽에 잘린 칸에서는 열린 넓이를 넣은 발산만 0이다. 넓이를 넣지 않은 발산이 가짜 힘이 되지 않게
# 대류를 ∇·(u u) − u ∇·u 꼴로 쓴다. 벽에서 먼 칸에서는 보존 꼴과 같다.
# `viscosity`는 수 (층류) 또는 `TurbulenceModel`이다. 난류에서는 대류를 다른 식으로 센다 (`side_convection`).
@inline function open_acceleration(scheme, u, cell, d, h, viscosity, upper, neighbors::UInt8, scale::NTuple{3, Float64})
    total = 0.0
    @inbounds for e in 1:3
        offset = unit_offset(e)
        total += side_convection(viscosity, scheme, u, cell, d, e, h, upper, neighbors, scale)
        if neighbors & (0x01 << (2 * (e - 1))) != 0
            total += side_viscosity(viscosity, cell, d, e) * scale[e] * (u[cell - offset, d] - u[cell, d]) / h^2
        end
        if neighbors & (0x01 << (2 * (e - 1) + 1)) != 0
            total += side_viscosity(viscosity, cell + offset, d, e) * scale[e] * (u[cell + offset, d] - u[cell, d]) / h^2
        end
    end
    return total + transposed_stress(viscosity, u, cell, d, h, neighbors)
end

"""
    advance_stage!(simulation, result, dt)

`simulation.u`에서 한 단계 전진한 속도를 `result`에 쓴다 (투영 전).

    u* = (u + dt (r(u) − ∇p + ν S/h²)) / (1 + dt ν C/h²)

C와 S는 벽 마찰 계수와 벽 속도 항이다. 지금 압력을 미리 넣으므로 정상 해는 dt와 관계없다.
압력 포트의 면은 바로 안쪽 면과 같은 힘을 받고, 압력 기울기만 자기 것 (포트 압력까지 반 칸)을 쓴다.
"""
advance_stage!(simulation::InternalFlowSimulation, result, dt::Real) =
    advance_stage!(simulation, result, dt, something(simulation.turbulence, simulation.nu), buoyancy(simulation.heat))

function advance_stage!(simulation::InternalFlowSimulation, result, dt::Real, viscosity, force_field)
    grid = simulation.grid
    h = grid.h
    u = simulation.u
    measure_flux!(viscosity, simulation)
    pressure = simulation.pressure
    cuts = simulation.cuts
    upper = array_size(grid)
    frame = simulation.rotating_frame
    result .= u
    for d in 1:3
        faces = cuts.faces[d]
        offset = unit_offset(d)
        Threads.@threads for position in eachindex(faces)
            @inbounds begin
                cell = faces[position]
                nu = wall_viscosity(viscosity, cell, d)
                damping = dt * side_damping(viscosity, cell, d, cuts.diffusion_scale[d][position], h)
                force = open_acceleration(simulation.scheme, u, cell, d, h, viscosity, upper, cuts.open_neighbors[d][position], cuts.diffusion_scale[d][position]) -
                        (pressure[cell] - pressure[cell - offset]) / h + nu * cuts.friction_source[d][position] / h^2 + lift(force_field, cell, d) + rotation_force(frame, u, cell, d)
                result[cell, d] = ((1 + damping) * u[cell, d] + dt * force) / (1 + damping + dt * nu * cuts.friction[d][position] / h^2)
            end
        end
    end
    match_side_momentum!(simulation, result, dt, viscosity)
    march = current_march(simulation)
    if march === nothing
        sweep_velocity!(simulation, result, dt, viscosity)
        apply_porous_drag!(simulation, simulation.porosity, result, dt, viscosity)
    else
        march_velocity!(simulation, march, result, dt, viscosity)
    end
    for opening in simulation.openings
        if is_inflow(opening.port)
            set_inflow!(result, opening, simulation.time + dt)
        else
            advance_port!(simulation, opening, result, dt, viscosity)
        end
    end
    return result
end

# 유입 면의 속도를 시각 `time`의 값으로 정한다.
function set_inflow!(u, opening::PortOpening, time::Real)
    for (face, velocity) in zip(opening.faces, inflow_velocities(opening, time))
        u[face, opening.port.axis] = velocity
    end
    return u
end

function advance_port!(simulation::InternalFlowSimulation, opening::PortOpening, result, dt::Real, viscosity)
    cuts, u, h = simulation.cuts, simulation.u, simulation.grid.h
    d = opening.port.axis
    for (face, position) in zip(opening.faces, opening.inner_faces)
        inner = cuts.faces[d][position]
        nu = wall_viscosity(viscosity, inner, d)
        damping = dt * side_damping(viscosity, inner, d, cuts.diffusion_scale[d][position], h)
        force = open_acceleration(simulation.scheme, u, inner, d, h, viscosity, array_size(simulation.grid), cuts.open_neighbors[d][position], cuts.diffusion_scale[d][position]) +
                nu * cuts.friction_source[d][position] / h^2 -
                port_pressure_slope(opening, simulation.pressure, outside_pressure(opening, -opening.port.side * u[face, d]), face, h)
        result[face, d] = ((1 + damping) * u[face, d] + dt * force) / (1 + damping + dt * nu * cuts.friction[d][position] / h^2)
    end
    return result
end

# 한 단계에 고치는 포트 압력 차이의 비율
const PORT_PRESSURE_RELAXATION = 0.2

# 압력을 주는 면은 포트 면보다 몇 칸 바깥이다. 그 사이의 마찰만큼 그 압력을 옮겨 포트 면의 평균 압력을 맞춘다.
# 정한 압력이 이번 단계에 바뀐 만큼은 (`dt`) 바로 더한다.
function match_port_pressures!(simulation::AbstractInternalFlow, dt::Real)
    for opening in simulation.openings
        if is_inflow(opening.port)
            continue
        end
        port = opening.port
        middle = simulation.time + dt / 2
        wanted = port.pressure * port.time_factor(middle)
        if port.is_total_pressure
            wanted -= entering_energy(simulation, opening)
        end
        opening.boundary_pressure += PORT_PRESSURE_RELAXATION * (wanted - opening_pressure(simulation, opening)) +
                                     port.pressure * (port.time_factor(middle + dt) - port.time_factor(middle))
    end
    return nothing
end

# 포트 면 하나에 주는 압력 p/ρ. 전압력을 주는 포트에서는 면마다 들어오는 속도 `speed`의 U²/2를 뺀다.
# 모든 면에 같은 압력을 주면 들어오는 속도의 작은 얼룩이 점점 커져 풀이가 발산한다.
outside_pressure(opening::FlowOpening, speed::Real) =
    opening.port.is_total_pressure ? opening.boundary_pressure - max(speed, 0.0)^2 / 2 : opening.boundary_pressure

# 포트 면에서 넓이로 평균한, 들어오는 속도의 U²/2 (m²/s²)
function entering_energy(simulation::InternalFlowSimulation, opening::PortOpening)
    axis = opening.port.axis
    areas = [simulation.cuts.aperture[face, axis] for face in opening.faces]
    speeds = [max(-opening.port.side * simulation.u[face, axis], 0.0) for face in opening.faces]
    return sum(areas .* speeds .^ 2) / 2 / sum(areas)
end

# 포트로 들어오는 평균 속도 (m/s). 나가면 0이다.
entering_speed(simulation::AbstractInternalFlow, opening) = max(inward_flow_rate(simulation, opening) / opening.port.area_m2, 0.0)

# 압력 포트의 면에서 축 방향 압력 기울기. 칸 중심에서 면까지는 반 칸이다.
function port_pressure_slope(opening::PortOpening, field, port_value::Real, face, h::Float64)
    axis = opening.port.axis
    if opening.port.side < 0
        return 2 * (field[face] - port_value) / h
    end
    return 2 * (port_value - field[face - unit_offset(axis)]) / h
end

"""
    project_internal!(simulation, u)

∇·(A ∇φ) = ∇·(A ū)를 풀고 u ← u − ∇φ. A는 면의 열린 넓이 비율이다. φ는 `simulation.potential`에 남는다.
ū는 면의 열린 부분에서 평균한 속도다 (`face_flux!`). 정상 해에서는 φ = 0이므로 ∇·(A ū) = 0이 정확히 맞는다.
"""
function project_internal!(simulation::InternalFlowSimulation, u)
    if simulation.refined !== nothing
        return project_levels!(simulation, u)
    end
    grid = simulation.grid
    h = grid.h
    potential = simulation.potential
    source = net_outflow!(simulation.divergence_source, simulation, u)
    potential .= 0.0
    iterations, _ = solve_poisson!(simulation.poisson, potential, source; tolerance=simulation.poisson_tolerance * h)
    simulation.last_poisson_iterations += iterations
    for d in 1:3
        offset = unit_offset(d)
        for cell in simulation.cuts.faces[d]
            @inbounds u[cell, d] -= (potential[cell] - potential[cell - offset]) / h
        end
    end
    for opening in simulation.openings
        if is_inflow(opening.port)
            continue
        end
        correct_port!(simulation, opening, u)
    end
    fill_port_ghosts!(simulation, u)
    return u
end

function correct_port!(simulation::InternalFlowSimulation, opening::PortOpening, u)
    for face in opening.faces
        u[face, opening.port.axis] -= port_pressure_slope(opening, simulation.potential, 0.0, face, simulation.grid.h)
    end
    return u
end

"""
    step!(simulation::AbstractInternalFlow; dt=stable_time_step(simulation)) -> simulation

두 단계 전진 (Heun). 단계마다 투영하고 φ로 압력을 고친다.

1. u¹ = P[E(u⁰)],  p ← p + φ/dt
2. u = P[(u⁰ + E(u¹)) / 2],  p ← p + 2 φ/dt

난류의 정상 해를 찾는 동안에는 큰 dt로 한 번만 전진한다 (`march_step!`).
"""
function step!(simulation::AbstractInternalFlow; dt::Real=stable_time_step(simulation))
    if current_march(simulation) !== nothing
        return march_step!(simulation, dt)
    elseif is_refined(simulation)
        throw(ArgumentError("a grid with wall refinement solves only the steady flow; use run_until_steady! with cfl >= $(SMALLEST_MARCH_CFL)"))
    end
    simulation.last_poisson_iterations = 0
    simulation.u_start .= simulation.u
    advance_stage!(simulation, simulation.u_next, dt)
    project_internal!(simulation, simulation.u_next)
    simulation.pressure .+= simulation.potential ./ dt
    simulation.u .= simulation.u_next
    advance_stage!(simulation, simulation.u_next, dt)
    @. simulation.u = 0.5 * (simulation.u_start + simulation.u_next)
    for opening in simulation.openings
        if is_inflow(opening.port)
            set_inflow!(simulation.u, opening, simulation.time + dt)
        end
    end
    project_internal!(simulation, simulation.u)
    simulation.pressure .+= simulation.potential .* (2 / dt)
    match_port_pressures!(simulation, dt)
    finish_step!(simulation, dt)
    simulation.time += dt
    simulation.steps += 1
    return simulation
end

# 벽 옆을 가늘게 나눈 격자인가
is_refined(simulation::AbstractInternalFlow) = false
is_refined(simulation::InternalFlowSimulation) = simulation.refined !== nothing

# 속도를 한 단계 전진한 뒤에 할 일. 난류이면 k와 ε을 전진한다.
finish_step!(simulation::AbstractInternalFlow, dt::Real) = nothing
function finish_step!(simulation::InternalFlowSimulation, dt::Real)
    if simulation.turbulence !== nothing
        advance_turbulence!(simulation, simulation.turbulence, dt)
    end
    if simulation.heat !== nothing
        advance_heat!(simulation, simulation.heat, dt)
    end
    return nothing
end

const STEADY_CFL = 0.9
# 난류의 정상 해를 음해법으로 찾을 때 (`march_step!`). 이보다 크면 답이 흔들리고, `SMALLEST_MARCH_CFL`보다 작으면 음해법이 더 빠르지 않다.
const MARCH_CFL = 5.0
const SMALLEST_MARCH_CFL = 1.0
steady_cfl(simulation::AbstractInternalFlow) = max(simulation.cfl, can_march(simulation) ? MARCH_CFL : STEADY_CFL)

"""
    run_until_steady!(simulation::AbstractInternalFlow; end_time, steady_tolerance=1e-4, check_every=10, cfl, accelerate=true, confirm=true, monitor=nothing)

정상 상태 또는 `end_time`까지 전진한다. `check_every` 단계 사이의 속도 변화율을 max(U²/L, ν U/L²)로 나눈 값이
`steady_tolerance`보다 작으면 정상이다. 부력이 있으면 온도의 변화율 (온도 차이에 대한 비율)도 같은 식으로 본다. 결과: (steady, time, steps, residual).

`accelerate`이면 `check_every` 단계마다 앞의 상태들을 섞어 정상 해로 건너뛴다 (`mix_states!`). 그러면 중간 상태는 실제 시간의
흐름이 아니다. `confirm`이면, 정상이 된 뒤에 섞지 않고 min(L/U, L²/(100 ν)) 동안 더 전진한다. 그동안 변화율이 다시 커지면
시간에 따라 흔들리는 흐름으로 보고, 그 뒤로는 섞지 않는다.
정상 해는 시간 단계와 관계없으므로 `cfl`은 `simulation.cfl`과 $(STEADY_CFL) 가운데 큰 값이다. 풀이가 끝나면 `simulation.cfl`은 그대로다.
난류에서는 $(STEADY_CFL) 대신 $(MARCH_CFL)이고, $(SMALLEST_MARCH_CFL) 이상이면 음해법으로 전진한다. 그때 `end_time`은 음해법을 쓰지 않는
풀이가 같은 수의 단계로 가는 시간이다. 그래서 결과의 `time`은 `end_time`보다 클 수 있다.
"""
function run_until_steady!(simulation::AbstractInternalFlow; end_time::Real, steady_tolerance::Real=1e-4,
                           check_every::Integer=10, cfl::Real=steady_cfl(simulation), accelerate::Bool=true, confirm::Bool=true, monitor=nothing)
    transient_cfl = simulation.cfl
    simulation.cfl = cfl
    try
        return march_to_steady!(simulation, Float64(end_time), Float64(steady_tolerance), check_every, accelerate, confirm, monitor)
    finally
        simulation.cfl = transient_cfl
        stop_march!(simulation)
    end
end

# 함께 전진하는 속도들과, 저마다 한 걸음에 가는 시간의 비율
marched_velocities(simulation::AbstractInternalFlow) = [(simulation.u, 1.0)]

# 앞의 속도 `snapshots`에서 `elapsed` (s) 동안 변한 빠르기의 최댓값 (m/s²)
function velocity_change_rate(simulation::AbstractInternalFlow, snapshots, elapsed::Real)
    return maximum(zip(marched_velocities(simulation), snapshots)) do ((velocity, share), snapshot)
        maximum(index -> abs(velocity[index] - snapshot[index]), eachindex(snapshot)) / (share * elapsed)
    end
end

function march_to_steady!(simulation::AbstractInternalFlow, end_time::Float64, steady_tolerance::Float64, check_every::Integer,
                          accelerate::Bool, confirm::Bool, monitor)
    if !all(opening -> is_steady_signal(opening.port.time_factor), simulation.openings)
        throw(ArgumentError("a port changes with time, so the flow has no steady state; use run_internal_transient!"))
    end
    forget_time!(simulation)
    start_march!(simulation)
    U, L = simulation.reference_velocity, simulation.reference_length
    rate_scale = max(U^2 / L, simulation.nu * U / L^2)
    confirmation_time = min(L / U, L^2 / (100 * simulation.nu))
    mixer = accelerate ? SteadyMixer(simulation) : nothing
    confirmed_at = Inf
    residual = Inf
    start_time = counted_time = simulation.time
    while counted_time < end_time * (1 - 1e-12)
        snapshots = [copy(velocity) for (velocity, _) in marched_velocities(simulation)]
        snapshot_time = simulation.time
        if mixer !== nothing
            mixer.start = flow_state(simulation, mixer.speed)
        end
        for _ in 1:check_every
            if counted_time < end_time * (1 - 1e-12) && !has_diverged(simulation)
                share = counted_time_share(simulation)
                dt = min(stable_time_step(simulation), (end_time - counted_time) / share)
                step!(simulation; dt=dt)
                counted_time += share * dt
                if current_march(simulation) === nothing
                    check_divergence(simulation)
                end
            end
        end
        residual = velocity_change_rate(simulation, snapshots, simulation.time - snapshot_time) / rate_scale
        residual = max(residual, heat_change_rate(simulation) / (rate_scale / U))
        if monitor !== nothing
            monitor(simulation, residual)
        end
        if is_blowing_up(simulation, residual)
            restart_march!(simulation)
            simulation.time = counted_time = start_time
            confirmed_at = Inf
            mixer = accelerate ? SteadyMixer(simulation) : nothing
            continue
        end
        if simulation.time >= confirmed_at
            if residual < steady_tolerance
                return (steady=true, time=simulation.time, steps=simulation.steps, residual=residual)
            end
            mixer, confirmed_at = nothing, Inf
        elseif residual < steady_tolerance && confirmed_at == Inf
            # 이미 가속한 해에서 시작했을 수도 있으므로, 이번에 섞지 않았어도 확인한다.
            if !confirm || mixer === nothing
                return (steady=true, time=simulation.time, steps=simulation.steps, residual=residual)
            end
            confirmed_at = simulation.time + confirmation_time
        elseif mixer !== nothing && confirmed_at == Inf && residual < mixing_start(simulation) && keeps_mixing!(mixer, simulation, residual)
            mix_states!(simulation, mixer, residual)
        end
        if confirmed_at == Inf && slow_march!(simulation, residual) && mixer !== nothing
            forget!(mixer)
        end
    end
    return (steady=false, time=simulation.time, steps=simulation.steps, residual=residual)
end

# 변화율이 이보다 작을 때만 상태를 섞는다. 난류의 제트는 처음에 큰 소용돌이를 밀며 나아가는데, 그때 섞으면 소용돌이가 자리에 묶여
# 제트를 오래 막는다.
const TURBULENT_MIXING_START = 0.05
mixing_start(simulation::AbstractInternalFlow) = Inf
mixing_start(simulation::InternalFlowSimulation) = simulation.turbulence === nothing ? Inf : TURBULENT_MIXING_START

has_diverged(simulation::AbstractInternalFlow) = !(maximum(abs, simulation.u) <= 1e3 * simulation.reference_velocity)

function check_divergence(simulation::AbstractInternalFlow)
    if has_diverged(simulation)
        throw(ErrorException("internal flow diverged at t = $(simulation.time) s; use a smaller cell size or cfl"))
    end
    return nothing
end

"""
    port_flow_rate(simulation, number) -> Float64

포트로 들어오는 부피 유량 (m³/s). 나가면 음수다.
"""
function port_flow_rate(simulation::AbstractInternalFlow, number::Integer)
    return inward_flow_rate(simulation, simulation.openings[number])
end

function inward_flow_rate(simulation::InternalFlowSimulation, opening::PortOpening)
    axis = opening.port.axis
    total = sum(simulation.cuts.aperture[face, axis] * simulation.u[face, axis] for face in opening.faces)
    return -opening.port.side * total * simulation.grid.h^2
end

"""
    port_pressure(simulation, number) -> Float64

포트 면 위 정압의 넓이 평균 (Pa). 압력은 칸 중심 값을 축 방향 1차식으로 잇는다.
"""
function port_pressure(simulation::AbstractInternalFlow, number::Integer)
    return simulation.density * opening_pressure(simulation, simulation.openings[number])
end

opening_pressure(simulation::InternalFlowSimulation, opening::PortOpening) =
    section_pressure(simulation, opening.port.axis, opening.port.plane_m, opening.faces)

# 축에 수직인 단면의 평균 압력 p/ρ. `faces`는 단면의 접선 칸 번호를 정한다.
function section_pressure(simulation::InternalFlowSimulation, axis::Integer, coordinate::Real, faces)
    grid = simulation.grid
    # 격자의 끝에 있는 단면은 안쪽 두 칸의 압력을 반 칸 바깥으로 잇는다.
    place = clamp((coordinate - grid.origin[axis]) / grid.h + 1.5, 1.5, grid.dims[axis] + 1.5)
    layer = clamp(floor(Int, place), 2, grid.dims[axis])
    share = place - layer
    total = 0.0
    area = 0.0
    for face in faces
        weight = simulation.cuts.aperture[face, axis]
        lower = simulation.pressure[replace_index(face, axis, layer)]
        upper = simulation.pressure[replace_index(face, axis, layer + 1)]
        total += weight * ((1 - share) * lower + share * upper)
        area += weight
    end
    return total / area
end

# 면마다 유량 A ū (칸 면의 넓이로 나눈 값, m/s)를 `flux`에 쓴다. ū는 면의 열린 부분에서 평균한 속도다.
# 벽에 잘린 면은 열린 부분 가운데의 속도를 쓰고 (`FluxShift`), 온전한 면은 접선 방향의 휨을 더한다: ū = u + h²/24 ∇²u.
function face_flux!(flux, simulation::InternalFlowSimulation, u)
    cuts = simulation.cuts
    aperture = cuts.aperture
    flux .= aperture .* u
    for d in 1:3
        faces = cuts.faces[d]
        neighbors = cuts.open_neighbors[d]
        first_offset, second_offset = map(unit_offset, tangent_axes(d))
        tangent_bits = 0x3f & ~(0x03 << (2 * (d - 1)))
        Threads.@threads for position in eachindex(faces)
            @inbounds begin
                cell = faces[position]
                if aperture[cell, d] == 1 && neighbors[position] & tangent_bits == tangent_bits
                    flux[cell, d] += (u[cell - first_offset, d] + u[cell + first_offset, d] +
                                      u[cell - second_offset, d] + u[cell + second_offset, d] - 4 * u[cell, d]) / 24
                end
            end
        end
    end
    for shift in simulation.flux_shifts
        cell, d = shift.cell, shift.axis
        flux[cell, d] += sum(shift.weights[k] * (u[shift.neighbors[k], d] - u[cell, d]) for k in 1:2)
    end
    return flux
end

# 칸마다 나가는 유량에서 들어오는 유량을 뺀 값 / h (m²/s)를 `source`에 쓴다. 도는 벽이 미는 유량은 뺀다.
function net_outflow!(source, simulation::InternalFlowSimulation, u)
    grid = simulation.grid
    flux = face_flux!(simulation.face_flux, simulation, u)
    threaded_slabs(interior_cells(grid)) do cell
        @inbounds source[cell] = grid.h * sum(flux[cell + unit_offset(d), d] - flux[cell, d] for d in 1:3)
    end
    return subtract_wall_outflow!(source, simulation.rotating_frame)
end

# 열린 넓이를 넣은 발산의 최댓값 (1/s)
function max_divergence(simulation::InternalFlowSimulation)
    if is_refined(simulation)
        return max_divergence_of_levels(simulation)
    end
    outflow = net_outflow!(simulation.divergence_source, simulation, simulation.u)
    # 압력을 풀지 않는 칸 (벽 속, 비스듬한 포트의 바깥)은 세지 않는다.
    return maximum(cell -> has_pressure(simulation.poisson, cell) ? abs(outflow[cell]) : 0.0, interior_cells(simulation.grid)) / simulation.grid.h^2
end
