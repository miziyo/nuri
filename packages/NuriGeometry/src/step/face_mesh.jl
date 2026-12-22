# 다듬은 면 (바탕 곡면 + 경계 고리)을 허용 오차 안의 삼각형으로 바꾼다.
# 경계 점은 모서리에서 한 번만 만들어 이웃 면과 같이 쓰므로, 면을 모으면 닫힌 표면이 된다.

"""
    MeshVertices(points)

입체 하나의 꼭짓점 목록. 면들이 번호로 같이 쓴다.
"""
struct MeshVertices
    points::Vector{Point3}
end

function add_vertex!(vertices::MeshVertices, point::Point3)
    push!(vertices.points, point)
    return length(vertices.points)
end

# 매개변수 평면에 옮긴 경계 점. `vertex`는 MeshVertices 번호다.
struct BoundaryPoint
    vertex::Int
    parameters::Point2
end

shifted(point::BoundaryPoint, shift_u::Float64, shift_v::Float64) =
    BoundaryPoint(point.vertex, (point.parameters[1] + shift_u, point.parameters[2] + shift_v))

"""
    FaceTriangles

면 하나의 결과. `triangles`는 꼭짓점 번호, `parameters`는 삼각형 꼭짓점마다의 (u, v)다.
순서는 곡면의 자연 법선 S_u × S_v 쪽에서 볼 때 반시계 방향이다. `surface`는 (u, v)가 속한 곡면이다.
"""
struct FaceTriangles
    surface::StepSurface
    triangles::Vector{NTuple{3, Int}}
    parameters::Vector{NTuple{3, Point2}}
end

"""
    mesh_face(surface, loops, vertices, tolerance_m) -> FaceTriangles

`loops`는 꼭짓점 번호의 닫힌 고리 목록이고, 자연 법선 쪽에서 볼 때 면이 왼쪽에 있다.
이음선 (같은 면이 두 번 쓰는 모서리)은 미리 빼고 준다. 순서:

1. 경계 점을 (u, v)로 옮기고, 주기 방향으로 끊기지 않게 편다.
2. 주기 방향으로 감긴 고리는 이음선이나 특이점까지 이어 닫힌 다각형으로 만든다.
3. 제약 Delaunay 삼각분할을 만들고 안쪽을 고른다.
4. 변과 삼각형 가운데 점이 곡면에서 `tolerance_m`보다 멀면 그 점을 넣는다.
"""
function mesh_face(surface::StepSurface, loops::Vector{Vector{Int}}, vertices::MeshVertices, tolerance_m::Float64)
    working_surface = well_placed_surface(surface, loops, vertices)
    flat_loops = Vector{BoundaryPoint}[]
    windings = NTuple{2, Int}[]
    for loop in loops
        points, winding = flatten_loop(working_surface, loop, vertices)
        push!(flat_loops, points)
        push!(windings, winding)
    end
    wound_v = any(winding -> winding[2] != 0, windings)
    if wound_v
        if any(winding -> winding[1] != 0, windings)
            throw(FaceMeshError("a face boundary winds around both parameter directions"))
        end
        # 매개변수를 돌려 v 방향 감김을 u 방향 감김으로 바꾼다.
        return mesh_face(RotatedParameters(working_surface), loops, vertices, tolerance_m)
    end
    scale = parameter_scale(working_surface, flat_loops)
    boundary = closed_boundary(working_surface, flat_loops, windings, vertices, scale, tolerance_m)
    # 이음선까지 넣은 다각형으로 축척을 다시 잰다 (경계가 없던 닫힌 면은 여기서 처음 표본이 생긴다).
    return triangulate_face(working_surface, boundary, vertices, parameter_scale(working_surface, boundary), tolerance_m)
end

# 구는 축을 마음대로 고를 수 있다. 극이 모든 경계 점에서 가장 멀어지는 축을 고른다.
well_placed_surface(surface::StepSurface, loops, vertices) = surface

const SPHERE_AXIS_CANDIDATES = 64

function well_placed_surface(surface::SphereSurface, loops, vertices)
    directions = Point3[]
    for loop in loops
        for vertex in loop
            offset = sub3(vertices.points[vertex], surface.frame.origin)
            if norm3(offset) > 0
                push!(directions, unit3(offset))
            end
        end
    end
    if isempty(directions)
        return surface
    end
    best_axis = surface.frame.z
    best_cosine = maximum(abs(dot3(direction, best_axis)) for direction in directions)
    # 후보: 반구 위에 고르게 놓은 방향 (황금각 나선)
    for index in 1:SPHERE_AXIS_CANDIDATES
        height = (index - 0.5) / SPHERE_AXIS_CANDIDATES
        angle = index * pi * (3 - sqrt(5.0))
        radius = sqrt(1 - height^2)
        axis = global_point(AxisFrame((0.0, 0.0, 0.0), surface.frame.x, surface.frame.y, surface.frame.z),
                            radius * cos(angle), radius * sin(angle), height)
        cosine = maximum(abs(dot3(direction, axis)) for direction in directions)
        if cosine < best_cosine - 1e-6
            best_axis = axis
            best_cosine = cosine
        end
    end
    return SphereSurface(AxisFrame(surface.frame.origin, best_axis, surface.frame.x), surface.radius_m)
end

# 경계 점이 특이점인지 보는 거리 (고리 크기에 대한 비)
const POLE_DISTANCE_RATIO = 1e-6

function pole_at(poles::Vector{SurfacePole}, point::Point3, size_m::Float64)
    for pole in poles
        if norm3(sub3(point, pole.point)) <= POLE_DISTANCE_RATIO * size_m
            return pole
        end
    end
    return nothing
end

"""
    flatten_loop(surface, loop, vertices) -> (points, winding)

고리를 (u, v) 꺾은선으로 편다. 이웃한 점의 차이가 반 주기를 넘지 않게 주기를 더한다.
`winding`은 한 바퀴 돈 뒤의 (u, v) 변화를 주기로 나눈 정수다.

특이점에서는 자유 매개변수가 정해지지 않는다. 앞 점의 값과 뒤 점의 값으로 점을 두 번 넣는다.
주기 방향이면 면이 왼쪽에 있다는 규칙으로 도는 방향을 정한다 (위쪽 극에서는 u가 줄고 아래쪽 극에서는 u가 는다).
"""
function flatten_loop(surface::StepSurface, loop::Vector{Int}, vertices::MeshVertices)
    periods = surface_periods(surface)
    poles = surface_poles(surface)
    corners = [vertices.points[vertex] for vertex in loop]
    size_m = maximum(norm3(sub3(corner, corners[1])) for corner in corners)
    pole_of = [pole_at(poles, corner, size_m) for corner in corners]
    start = findfirst(isnothing, pole_of)
    if start === nothing
        throw(FaceMeshError("a face boundary lies entirely on a surface singularity"))
    end
    count = length(loop)
    points = BoundaryPoint[]
    previous = surface_parameters(surface, corners[start], nothing)
    push!(points, BoundaryPoint(loop[start], previous))
    pending_pole = nothing
    pending_vertex = 0
    # 처음 점으로 돌아올 때까지 본다. 마지막 점은 감김수를 재는 데만 쓴다.
    for offset in 1:count
        index = mod1(start + offset, count)
        if pole_of[index] !== nothing
            pending_pole = pole_of[index]
            pending_vertex = loop[index]
            continue
        end
        raw = surface_parameters(surface, corners[index], previous)
        current = unwrap_parameters(raw, previous, periods)
        if pending_pole !== nothing
            current = pass_pole!(points, pending_pole, pending_vertex, previous, current, periods)
            pending_pole = nothing
        end
        if offset < count
            push!(points, BoundaryPoint(loop[index], current))
        end
        previous = current
    end
    first_parameters = points[1].parameters
    winding = ntuple(2) do axis
        periods[axis] > 0 ? round(Int, (previous[axis] - first_parameters[axis]) / periods[axis]) : 0
    end
    return points, winding
end

function unwrap_parameters(raw::Point2, previous::Point2, periods)
    return ntuple(2) do axis
        period = periods[axis]
        period > 0 ? raw[axis] - period * round((raw[axis] - previous[axis]) / period) : raw[axis]
    end
end

# 특이점을 지난 뒤의 매개변수를 정하고, 특이점을 앞뒤 값으로 두 번 넣는다.
function pass_pole!(points, pole::SurfacePole, vertex::Int, previous::Point2, current::Point2, periods)
    free = pole.free_axis
    fixed = 3 - free
    period = periods[free]
    after = current
    if period > 0
        is_upper = pole.fixed_value > previous[fixed]
        # 면이 왼쪽에 있으려면 위쪽 v 선에서는 u가 줄고, 오른쪽 u 선에서는 v가 는다.
        decreasing = free == 1 ? is_upper : !is_upper
        change = mod(current[free] - previous[free], period)
        if decreasing
            change = change - period
            if change >= -1e-9 * period
                change = -period
            end
        elseif change <= 1e-9 * period
            change = period
        end
        after = Base.setindex(current, previous[free] + change, free)
    end
    for value in (previous[free], after[free])
        parameters = free == 1 ? (value, pole.fixed_value) : (pole.fixed_value, value)
        push!(points, BoundaryPoint(vertex, parameters))
    end
    return after
end

# 휘지 않은 방향을 굽은 방향보다 몇 배까지 길게 둘지의 한계
const MAX_STRETCH = 30.0

"""
    parameter_scale(surface, loops) -> (scale_u, scale_v)

삼각분할 평면의 축척. 같은 처짐을 주는 변 길이는 1/√|κ|에 비례하므로 |S_u|√|κ_u|, |S_v|√|κ_v|를 쓴다
(κ_u, κ_v는 두 매개변수 방향의 법선 곡률). 원기둥은 축 방향으로 긴 삼각형이 되어 수가 줄어든다.
"""
function parameter_scale(surface::StepSurface, loops::Vector{Vector{BoundaryPoint}})
    samples = Point2[]
    for loop in loops
        for position in 1:max(1, length(loop) ÷ 16):length(loop)
            push!(samples, loop[position].parameters)
        end
    end
    if isempty(samples)
        push!(samples, (0.0, 0.0))
    end
    lengths = [0.0, 0.0]
    bends = (Float64[], Float64[])
    for (u, v) in samples
        _, slope_u, slope_v = surface_derivatives(surface, u, v)
        curvature_u, curvature_v = directional_curvatures(surface, u, v)
        lengths .+= (norm3(slope_u), norm3(slope_v))
        push!(bends[1], curvature_u)
        push!(bends[2], curvature_v)
    end
    longest = maximum(lengths)
    if longest <= 0
        return (1.0, 1.0)
    end
    # 특이점 근처에서 한쪽이 0에 가까워도 축척 비를 1e-6에서 막는다.
    lengths .= max.(lengths, 1e-6 * longest) ./ length(samples)
    # 특이점 근처의 아주 큰 곡률이 전체를 정하지 않도록 가운데 값을 쓴다.
    curvatures = [sort(bend)[(length(bend) + 1) ÷ 2] for bend in bends]
    strongest = maximum(curvatures)
    if strongest <= 0
        return (lengths[1], lengths[2])
    end
    stretch = sqrt.(max.(curvatures ./ strongest, 1 / MAX_STRETCH^2))
    return (lengths[1] * stretch[1], lengths[2] * stretch[2])
end

# u 방향과 v 방향의 법선 곡률 크기 |S_uu·n|/|S_u|², |S_vv·n|/|S_v|²
function directional_curvatures(surface::StepSurface, u::Float64, v::Float64)
    normal = surface_normal(surface, u, v)
    step_u, step_v = 10 .* difference_steps(surface)
    lo, hi, periods = parameter_limits(surface)
    u_low, u_high = difference_range(u, step_u, lo[1], hi[1], periods[1])
    v_low, v_high = difference_range(v, step_v, lo[2], hi[2], periods[2])
    _, slope_u, slope_v = surface_derivatives(surface, u, v)
    _, slope_left, _ = surface_derivatives(surface, u_low, v)
    _, slope_right, _ = surface_derivatives(surface, u_high, v)
    _, _, slope_bottom = surface_derivatives(surface, u, v_low)
    _, _, slope_top = surface_derivatives(surface, u, v_high)
    bend_u = abs(dot3(sub3(slope_right, slope_left), normal)) / (u_high - u_low)
    bend_v = abs(dot3(sub3(slope_top, slope_bottom), normal)) / (v_high - v_low)
    return (bend_u / max(dot3(slope_u, slope_u), floatmin(Float64)), bend_v / max(dot3(slope_v, slope_v), floatmin(Float64)))
end

# (u, v) 다각형의 부호 있는 넓이. 반시계 방향이면 양수다.
function signed_area(loop::Vector{BoundaryPoint})
    total = 0.0
    origin = loop[1].parameters
    for index in eachindex(loop)
        a = loop[index].parameters .- origin
        b = loop[mod1(index + 1, length(loop))].parameters .- origin
        total += a[1] * b[2] - a[2] * b[1]
    end
    return total / 2
end

function point_in_polygon(p::Point2, polygon::Vector{BoundaryPoint})
    inside = false
    for index in eachindex(polygon)
        a = polygon[index].parameters
        b = polygon[mod1(index + 1, length(polygon))].parameters
        if (a[2] > p[2]) != (b[2] > p[2])
            crossing_u = a[1] + (p[2] - a[2]) / (b[2] - a[2]) * (b[1] - a[1])
            if p[1] < crossing_u
                inside = !inside
            end
        end
    end
    return inside
end

"""
    closed_boundary(surface, loops, windings, vertices, scale, tolerance_m) -> Vector{Vector{BoundaryPoint}}

감긴 고리를 이어 (u, v) 평면의 닫힌 다각형만 남긴다.

- 감긴 고리 두 개 (원기둥 띠 등): 이음선 두 개로 잇는다.
- 감긴 고리 하나 (구 뚜껑, 원뿔 끝): 특이점까지 이음선을 긋는다.
- 감긴 고리가 없고 바깥 고리도 없음 (온전한 구, 원환): 매개변수 영역 전체를 두른다.
"""
function closed_boundary(surface::StepSurface, loops, windings, vertices::MeshVertices, scale, tolerance_m)
    periods = surface_periods(surface)
    wound = findall(winding -> winding[1] != 0, windings)
    flat = [loops[index] for index in eachindex(loops) if windings[index][1] == 0]
    if any(index -> abs(windings[index][1]) != 1, wound)
        throw(FaceMeshError("a face boundary winds more than once around a periodic surface"))
    end
    if isempty(wound)
        has_outer = any(loop -> signed_area(loop) > 0, flat)
        is_periodic = periods[1] > 0 || periods[2] > 0
        if has_outer || (!is_periodic && !isempty(flat))
            outer = flat[argmax([abs(signed_area(loop)) for loop in flat])]
            if is_periodic
                outer = flat[argmax([signed_area(loop) for loop in flat])]
            end
        else
            outer = whole_domain_boundary(surface, flat, vertices, scale, tolerance_m)
            return vcat([outer], move_holes(outer, flat, periods))
        end
        holes = filter(loop -> loop !== outer, flat)
        return vcat([outer], move_holes(outer, holes, periods))
    end
    rising = [loops[index] for index in wound if windings[index][1] == 1]
    falling = [loops[index] for index in wound if windings[index][1] == -1]
    if length(rising) == 1 && length(falling) == 1
        outer = join_two_loops(surface, rising[1], falling[1], flat, vertices, scale, tolerance_m)
    elseif length(wound) == 1
        outer = join_loop_to_pole(surface, loops[wound[1]], windings[wound[1]][1], flat, vertices, scale, tolerance_m)
    else
        throw(FaceMeshError("a periodic face has $(length(wound)) winding boundaries"))
    end
    return vcat([outer], move_holes(outer, flat, periods))
end

# 구멍 고리를 주기의 배수만큼 옮겨 바깥 다각형 안에 둔다.
function move_holes(outer::Vector{BoundaryPoint}, holes, periods)
    moved = Vector{BoundaryPoint}[]
    for hole in holes
        choices_u = periods[1] > 0 ? (-3:3) : (0:0)
        choices_v = periods[2] > 0 ? (-3:3) : (0:0)
        placed = hole
        best_score = -1
        for shift_u in choices_u
            for shift_v in choices_v
                candidate = [shifted(point, shift_u * periods[1], shift_v * periods[2]) for point in hole]
                # 경계에 닿은 점이 있을 수 있어 안에 든 점이 가장 많은 자리를 고른다.
                score = count(point -> point_in_polygon(point.parameters, outer), candidate)
                if score > best_score
                    best_score = score
                    placed = candidate
                end
            end
        end
        push!(moved, placed)
    end
    return moved
end

# 두 (u, v) 점을 잇는 이음선의 안쪽 점들. 곡면 위의 처짐이 허용 오차 안이 되게 나눈다.
function seam_points(surface::StepSurface, a::Point2, b::Point2, vertices::MeshVertices, tolerance_m::Float64)
    fractions = [0.0, 1.0]
    point_at(fraction) = a .+ fraction .* (b .- a)
    position_at(fraction) = surface_point(surface, point_at(fraction)...)
    for _ in 1:12
        refined = Float64[fractions[1]]
        for index in 1:(length(fractions) - 1)
            middle = (fractions[index] + fractions[index + 1]) / 2
            first_position = position_at(fractions[index])
            last_position = position_at(fractions[index + 1])
            # S자로 굽은 이음선도 잡도록 세 자리에서 잰다.
            sag = maximum((0.25, 0.5, 0.75)) do part
                fraction = fractions[index] + part * (fractions[index + 1] - fractions[index])
                distance_to_segment(position_at(fraction), first_position, last_position)
            end
            if needs_split(sag, norm3(sub3(last_position, first_position)), tolerance_m)
                push!(refined, middle)
            end
            push!(refined, fractions[index + 1])
        end
        if length(refined) == length(fractions)
            break
        end
        fractions = refined
    end
    return [BoundaryPoint(add_vertex!(vertices, position_at(fraction)), point_at(fraction)) for fraction in fractions[2:(end - 1)]]
end

# 선분 ab가 고리들 (주기만큼 옮긴 것 포함)의 변과 만나는지 본다. 끝점을 같이 쓰는 변은 뺀다.
function segment_is_free(a::Point2, b::Point2, loops, period::Float64)
    for loop in loops
        for index in eachindex(loop)
            c = loop[index].parameters
            d = loop[mod1(index + 1, length(loop))].parameters
            # 감긴 고리의 마지막 변은 한 주기 뒤의 첫 점으로 간다.
            if period > 0
                d = (d[1] - period * round((d[1] - c[1]) / period), d[2])
            end
            for shift in (-2:2)
                offset = (shift * period, 0.0)
                if segments_touch(a, b, c .+ offset, d .+ offset)
                    return false
                end
                if period <= 0
                    break
                end
            end
        end
    end
    return true
end

function segments_touch(a::Point2, b::Point2, c::Point2, d::Point2)
    shares_end = nearly_same(a, c) || nearly_same(a, d) || nearly_same(b, c) || nearly_same(b, d)
    if shares_end
        return false
    end
    if max(a[1], b[1]) < min(c[1], d[1]) || max(c[1], d[1]) < min(a[1], b[1]) ||
       max(a[2], b[2]) < min(c[2], d[2]) || max(c[2], d[2]) < min(a[2], b[2])
        return false
    end
    return orientation(a, b, c) * orientation(a, b, d) <= 0 && orientation(c, d, a) * orientation(c, d, b) <= 0
end

nearly_same(a::Point2, b::Point2) = abs(a[1] - b[1]) + abs(a[2] - b[2]) <= 1e-9 * (1 + abs(a[1]) + abs(a[2]))

function rotate_loop(loop::Vector{BoundaryPoint}, start::Int, shift_after_wrap::Float64)
    # start에서 시작하고, 처음으로 되감긴 점에는 한 바퀴의 이동을 더한다.
    first_part = loop[start:end]
    second_part = [shifted(point, shift_after_wrap, 0.0) for point in loop[1:(start - 1)]]
    return vcat(first_part, second_part)
end

evenly_spaced(count::Int, limit::Int) = unique(round.(Int, range(1, count; length=min(count, limit))))

"""
    join_two_loops(...)

u가 느는 고리 A (면이 위쪽)와 u가 주는 고리 B (면이 아래쪽)를 이음선으로 잇는다:
A 한 바퀴 → 이음선 위로 → B 한 바퀴 → 이음선 아래로. 이음선 두 개는 u로 한 주기 떨어져 같은 꼭짓점을 쓴다.
"""
function join_two_loops(surface, rising, falling, holes, vertices::MeshVertices, scale, tolerance_m)
    period_u, period_v = surface_periods(surface)
    mean_v(loop) = sum(point.parameters[2] for point in loop) / length(loop)
    if period_v > 0
        # v도 주기이면 B를 A의 바로 위로 옮긴다.
        gap = mean_v(falling) - mean_v(rising)
        shift_v = mod(gap, period_v) - gap
        falling = [shifted(point, 0.0, shift_v) for point in falling]
        holes = move_between(holes, mean_v(rising), period_v)
    end
    candidates = Tuple{Float64, Int, Int, Float64}[]
    for i in evenly_spaced(length(rising), 48)
        for j in evenly_spaced(length(falling), 48)
            a = rising[i].parameters
            b = falling[j].parameters
            shift = -period_u * round((b[1] - a[1]) / period_u)
            distance = hypot((b[1] + shift - a[1]) * scale[1], (b[2] - a[2]) * scale[2])
            push!(candidates, (distance, i, j, shift))
        end
    end
    sort!(candidates)
    for (_, i, j, shift) in candidates
        a = rising[i].parameters
        b = falling[j].parameters .+ (shift, 0.0)
        if rising[i].vertex == falling[j].vertex || segment_is_free(a, b, vcat([rising, falling], holes), period_u)
            # 이음선은 왼쪽 자리 (a → b)에서 만들고 오른쪽 자리는 한 주기 옮겨 쓴다.
            seam = rising[i].vertex == falling[j].vertex ? BoundaryPoint[] : seam_points(surface, a, b, vertices, tolerance_m)
            bottom = rotate_loop(rising, i, period_u)
            push!(bottom, shifted(rising[i], period_u, 0.0))
            top = [shifted(point, shift + period_u, 0.0) for point in rotate_loop(falling, j, -period_u)]
            push!(top, shifted(falling[j], shift, 0.0))
            return vcat(bottom, [shifted(point, period_u, 0.0) for point in seam], top, reverse(seam))
        end
    end
    throw(FaceMeshError("no free seam between the two boundaries of a periodic face"))
end

# v 주기 곡면의 구멍을 [base, base + period) 안으로 옮긴다.
function move_between(holes, base_v::Float64, period_v::Float64)
    return [begin
        center = sum(point.parameters[2] for point in hole) / length(hole)
        shift = base_v + mod(center - base_v, period_v) - center
        [shifted(point, 0.0, shift) for point in hole]
    end for hole in holes]
end

# 특이점 선을 나누는 조각 수. 특이점에서 만나는 삼각형의 각을 고르게 한다.
const POLE_PIECES = 16

function pole_row(pole::SurfacePole, vertex::Int, from_u::Float64, to_u::Float64)
    return [BoundaryPoint(vertex, (from_u + (to_u - from_u) * piece / POLE_PIECES, pole.fixed_value)) for piece in 0:POLE_PIECES]
end

"""
    join_loop_to_pole(...)

감긴 고리 하나를 특이점까지 잇는다. u가 느는 고리는 위쪽, 주는 고리는 아래쪽 특이점으로 간다.
"""
function join_loop_to_pole(surface, loop, winding::Int, holes, vertices::MeshVertices, scale, tolerance_m)
    period_u = surface_periods(surface)[1]
    mean_v = sum(point.parameters[2] for point in loop) / length(loop)
    poles = filter(pole -> pole.free_axis == 1 && (pole.fixed_value - mean_v) * winding > 0, surface_poles(surface))
    if isempty(poles)
        throw(FaceMeshError("a face on a periodic surface has only one boundary and no apex"))
    end
    pole = poles[argmin([abs(candidate.fixed_value - mean_v) for candidate in poles])]
    for i in sort(evenly_spaced(length(loop), 48); by=index -> abs(loop[index].parameters[2] - pole.fixed_value))
        a = loop[i].parameters
        b = (a[1], pole.fixed_value)
        if segment_is_free(a, b, vcat([loop], holes), period_u)
            seam = seam_points(surface, a, b, vertices, tolerance_m)
            apex = add_vertex!(vertices, pole.point)
            wrap = winding * period_u
            around = rotate_loop(loop, i, wrap)
            push!(around, shifted(loop[i], wrap, 0.0))
            row = pole_row(pole, apex, a[1] + wrap, a[1])
            return vcat(around, [shifted(point, wrap, 0.0) for point in seam], row, reverse(seam))
        end
    end
    throw(FaceMeshError("no free seam from a face boundary to the surface apex"))
end

"""
    whole_domain_boundary(...)

바깥 고리가 없는 닫힌 곡면 (온전한 구, 원환)의 매개변수 영역 전체를 두른다. 구멍을 피하는 이음선을 고른다.
"""
function whole_domain_boundary(surface, holes, vertices::MeshVertices, scale, tolerance_m)
    period_u, period_v = surface_periods(surface)
    poles = sort(filter(pole -> pole.free_axis == 1, surface_poles(surface)); by=pole -> pole.fixed_value)
    if period_u > 0 && length(poles) == 2
        lower, upper = poles
        for step in 0:63
            u0 = period_u * step / 64 + 1e-3 * period_u
            a = (u0, lower.fixed_value)
            b = (u0, upper.fixed_value)
            if segment_is_free(a, b, holes, period_u)
                seam = seam_points(surface, a, b, vertices, tolerance_m)
                bottom = pole_row(lower, add_vertex!(vertices, lower.point), u0, u0 + period_u)
                top = pole_row(upper, add_vertex!(vertices, upper.point), u0 + period_u, u0)
                return vcat(bottom, [shifted(point, period_u, 0.0) for point in seam], top, reverse(seam))
            end
        end
        throw(FaceMeshError("no free seam on a closed face"))
    elseif period_u > 0 && period_v > 0
        for step_u in 0:31
            for step_v in 0:31
                u0 = period_u * (step_u / 32 + 1e-3)
                v0 = period_v * (step_v / 32 + 1e-3)
                corner = (u0, v0)
                # 구멍을 v 방향 주기로 옮긴 것도 본다.
                all_holes = [[shifted(point, 0.0, shift * period_v) for point in hole] for hole in holes for shift in -2:2]
                if segment_is_free(corner, (u0 + period_u, v0), all_holes, period_u) &&
                   segment_is_free(corner, (u0, v0 + period_v), all_holes, period_u)
                    corner_vertex = add_vertex!(vertices, surface_point(surface, u0, v0))
                    corner_point = BoundaryPoint(corner_vertex, corner)
                    along_u = seam_points(surface, corner, (u0 + period_u, v0), vertices, tolerance_m)
                    along_v = seam_points(surface, corner, (u0, v0 + period_v), vertices, tolerance_m)
                    return vcat([corner_point], along_u, [shifted(corner_point, period_u, 0.0)],
                                [shifted(point, period_u, 0.0) for point in along_v], [shifted(corner_point, period_u, period_v)],
                                [shifted(point, 0.0, period_v) for point in reverse(along_u)], [shifted(corner_point, 0.0, period_v)],
                                reverse(along_v))
                end
            end
        end
        throw(FaceMeshError("no free seams on a closed face"))
    end
    throw(FaceMeshError("a face has no outer boundary on an open surface"))
end

# 곧은 경계 구간을 안쪽으로 부풀리는 크기 (구간 길이에 대한 비)와 곧다고 보는 한계 (고리 크기에 대한 비)
const STRAIGHT_BULGE = 1e-6
const STRAIGHT_TOLERANCE = 1e-9

"""
    bulge_straight_runs(points) -> Vector{Point2}

한 직선 위에 늘어선 경계 점들을 면 안쪽 (왼쪽)으로 아주 조금 부풀린다: 변위 4 ε L s(1 − s).

원기둥 끝의 원처럼 (u, v)에서 곧고 3차원에서 굽은 경계는 반올림 오차만큼만 어긋난 납작한 삼각형 (i, i+1, i+2)을 만들 수 있다.
그 삼각형은 평면에서는 넓이가 없지만 3차원에서는 곡면에서 떨어진다. 안쪽으로 부풀리면 두 점을 건너뛰는 변이 면 밖에 놓여 생기지 않는다.
"""
function bulge_straight_runs(points::Vector{Point2})
    count = length(points)
    lo = reduce((a, b) -> min.(a, b), points)
    hi = reduce((a, b) -> max.(a, b), points)
    limit = STRAIGHT_TOLERANCE * max(hi[1] - lo[1], hi[2] - lo[2])
    result = copy(points)
    at(index) = points[mod1(index, count)]
    # 꺾인 점에서 시작해야 곧은 구간이 둘로 나뉘지 않는다.
    corner = findfirst(index -> distance_to_line(at(index), at(index - 1), at(index + 1)) > limit, 1:count)
    if corner === nothing
        return result
    end
    first_index = corner
    while first_index < corner + count
        last_index = first_index + 1
        while last_index < corner + count && run_is_straight(at, first_index, last_index + 1, limit)
            last_index += 1
        end
        a = at(first_index)
        b = at(last_index)
        direction = b .- a
        length_squared = direction[1]^2 + direction[2]^2
        if length_squared > 0
            for index in (first_index + 1):(last_index - 1)
                offset = at(index) .- a
                fraction = clamp((offset[1] * direction[1] + offset[2] * direction[2]) / length_squared, 0.0, 1.0)
                height = 4 * STRAIGHT_BULGE * fraction * (1 - fraction)
                result[mod1(index, count)] = a .+ fraction .* direction .+ height .* (-direction[2], direction[1])
            end
        end
        first_index = last_index
    end
    return result
end

# 구간의 점이 모두 처음 점과 끝 점을 잇는 직선 위에 있고 앞으로만 가는지 본다.
function run_is_straight(at, first_index::Int, last_index::Int, limit::Float64)
    a = at(first_index)
    b = at(last_index)
    # 새로 더한 점의 바로 앞 점과 가운데 점을 본다. 나머지는 앞선 검사에서 확인했다.
    middle = (first_index + last_index) ÷ 2
    direction = b .- a
    last_step = b .- at(last_index - 1)
    moves_forward = direction[1] * last_step[1] + direction[2] * last_step[2] > 0
    return moves_forward && distance_to_line(at(last_index - 1), a, b) <= limit && distance_to_line(at(middle), a, b) <= limit
end

function distance_to_line(p::Point2, a::Point2, b::Point2)
    direction = b .- a
    size = hypot(direction...)
    if size <= 0
        return hypot((p .- a)...)
    end
    return abs(direction[1] * (p[2] - a[2]) - direction[2] * (p[1] - a[1])) / size
end

const MAX_REFINEMENT_PASSES = 24
const MAX_FACE_POINTS = 400_000

"""
    triangulate_face(surface, boundary, vertices, scale, tolerance_m) -> FaceTriangles

닫힌 (u, v) 다각형 (짝홀 규칙)을 삼각형으로 나누고, 곡면과의 거리가 허용 오차 안이 될 때까지 안쪽 점을 넣는다.
"""
function triangulate_face(surface::StepSurface, boundary, vertices::MeshVertices, scale, tolerance_m::Float64)
    to_plane(parameters) = (parameters[1] * scale[1], parameters[2] * scale[2])
    lo = (Inf, Inf)
    hi = (-Inf, -Inf)
    for loop in boundary
        for point in loop
            lo = min.(lo, to_plane(point.parameters))
            hi = max.(hi, to_plane(point.parameters))
        end
    end
    mesh = PlanarTriangulation(lo, hi)
    vertex_of = zeros(Int, HELPER_POINTS)
    parameters_of = fill((0.0, 0.0), HELPER_POINTS)
    register!(point, vertex, parameters) = begin
        if point > length(vertex_of)
            push!(vertex_of, vertex)
            push!(parameters_of, parameters)
        end
    end
    loop_points = Vector{Int}[]
    for (loop_index, loop) in enumerate(boundary)
        indices = Int[]
        # 바깥 다각형은 반시계, 구멍은 시계 방향으로 돌면 면이 늘 왼쪽에 있다.
        oriented = (signed_area(loop) > 0) == (loop_index == 1) ? loop : reverse(loop)
        plane_points = bulge_straight_runs([to_plane(point.parameters) for point in oriented])
        for (boundary_point, plane_point) in zip(oriented, plane_points)
            point = insert_point!(mesh, plane_point)
            register!(point, boundary_point.vertex, boundary_point.parameters)
            push!(indices, point)
        end
        push!(loop_points, indices)
    end
    for indices in loop_points
        for position in eachindex(indices)
            insert_segment!(mesh, indices[position], indices[mod1(position + 1, length(indices))])
        end
    end
    mark_inside!(mesh)
    # 스플라인 곡면은 매듭 칸마다 점을 하나 넣어 칸 안의 굴곡을 놓치지 않는다.
    for parameters in interior_seeds(surface, lo ./ scale, hi ./ scale)
        point = insert_point!(mesh, to_plane(parameters); allow_boundary=false)
        if point != 0
            register!(point, add_vertex!(vertices, surface_point(surface, parameters...)), parameters)
        end
    end
    refine_face!(mesh, surface, vertices, vertex_of, parameters_of, scale, tolerance_m)

    triangles = NTuple{3, Int}[]
    parameters = NTuple{3, Point2}[]
    for triangle in eachindex(mesh.corners)
        if !mesh.inside[triangle]
            continue
        end
        corners = mesh.corners[triangle]
        ids = map(corner -> vertex_of[corner], corners)
        # 특이점 선의 삼각형은 3차원에서 넓이가 없다.
        if ids[1] != ids[2] && ids[2] != ids[3] && ids[3] != ids[1]
            push!(triangles, ids)
            push!(parameters, map(corner -> parameters_of[corner], corners))
        end
    end
    return FaceTriangles(surface, triangles, parameters)
end

interior_seeds(surface::StepSurface, lo, hi) = Point2[]
interior_seeds(surface::RotatedParameters, lo, hi) =
    [(v, -u) for (u, v) in interior_seeds(surface.base, (-hi[2], lo[1]), (-lo[2], hi[1]))]

const MAX_SEED_LINES = 40

function interior_seeds(surface::BSplineSurface, lo, hi)
    seeds = Point2[]
    breaks_u = distinct_domain_knots(surface.knots_u, surface.degrees[1], size(surface.poles, 1))
    breaks_v = distinct_domain_knots(surface.knots_v, surface.degrees[2], size(surface.poles, 2))
    middles(breaks) = [(breaks[index] + breaks[index + 1]) / 2 for index in 1:max(1, (length(breaks) - 1) ÷ MAX_SEED_LINES):(length(breaks) - 1)]
    for shift_u in (surface.periods[1] > 0 ? (-1:1) : (0:0))
        for shift_v in (surface.periods[2] > 0 ? (-1:1) : (0:0))
            for u in middles(breaks_u)
                for v in middles(breaks_v)
                    seed = (u + shift_u * surface.periods[1], v + shift_v * surface.periods[2])
                    if all(lo .< seed) && all(seed .< hi)
                        push!(seeds, seed)
                    end
                end
            end
        end
    end
    return seeds
end

# 변 가운데와 삼각형 가운데에서 곡면과 삼각형의 거리를 재고, 큰 곳에 점을 넣는다.
function refine_face!(mesh::PlanarTriangulation, surface, vertices, vertex_of, parameters_of, scale, tolerance_m)
    if surface isa PlaneSurface
        return nothing
    end
    checked_edges = Set{NTuple{2, Int}}()
    checked_triangles = Set{NTuple{3, Int}}()
    for _ in 1:MAX_REFINEMENT_PASSES
        new_parameters = Point2[]
        for triangle in eachindex(mesh.corners)
            if !mesh.inside[triangle]
                continue
            end
            corners = mesh.corners[triangle]
            split_any = false
            for edge in 1:3
                if mesh.marks[triangle][edge] != NOT_CONSTRAINED
                    continue
                end
                a = corners[next_corner(edge)]
                b = corners[previous_corner(edge)]
                key = minmax(a, b)
                if key in checked_edges
                    continue
                end
                push!(checked_edges, key)
                middle = (parameters_of[a] .+ parameters_of[b]) ./ 2
                pa = vertices.points[vertex_of[a]]
                pb = vertices.points[vertex_of[b]]
                sag = distance_to_segment(surface_point(surface, middle...), pa, pb)
                if needs_split(sag, norm3(sub3(pb, pa)), tolerance_m)
                    push!(new_parameters, middle)
                    split_any = true
                end
            end
            key = Tuple(sort(collect(corners)))
            if split_any || key in checked_triangles
                continue
            end
            push!(checked_triangles, key)
            center = (parameters_of[corners[1]] .+ parameters_of[corners[2]] .+ parameters_of[corners[3]]) ./ 3
            positions = map(corner -> vertices.points[vertex_of[corner]], corners)
            point = surface_point(surface, center...)
            sag = norm3(sub3(point, closest_point_on_triangle(point, positions...)))
            if sag > tolerance_m
                push!(new_parameters, center)
            end
        end
        if isempty(new_parameters)
            return nothing
        end
        for parameters in new_parameters
            point = insert_point!(mesh, (parameters[1] * scale[1], parameters[2] * scale[2]); allow_boundary=false)
            if point > length(vertex_of)
                push!(vertex_of, add_vertex!(vertices, surface_point(surface, parameters...)))
                push!(parameters_of, parameters)
            end
        end
        if length(mesh.points) > MAX_FACE_POINTS
            throw(ArgumentError("a STEP face needs more than $(MAX_FACE_POINTS) points; increase the tolerance"))
        end
    end
    return nothing
end
