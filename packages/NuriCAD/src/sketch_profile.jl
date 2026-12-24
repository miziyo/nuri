# 푼 스케치에서 닫힌 윤곽을 찾는다. 바깥 윤곽 하나와, 그 안의 구멍들이다.

# 원호가 도는 각 (라디안, 시계 반대 방향, 0보다 크고 2π 이하)
function arc_turn(from, to, center)
    turn = atan(to[2] - center[2], to[1] - center[1]) - atan(from[2] - center[2], from[1] - center[1])
    return turn <= 0 ? turn + 2pi : turn
end

# 원호를 part (0~1)만큼 간 점
function arc_point(from, to, center, part)
    sine, cosine = sincos(part * arc_turn(from, to, center))
    spoke = from .- center
    return center .+ (cosine * spoke[1] - sine * spoke[2], sine * spoke[1] + cosine * spoke[2])
end

# 윤곽의 한 변. 윤곽을 따라 from에서 to로 간다. center가 있으면 원호다.
struct LoopSide
    from::NTuple{2, Float64}
    to::NTuple{2, Float64}
    center::Union{Nothing, NTuple{2, Float64}}
    is_clockwise::Bool
end

# 닫힌 윤곽 하나. step은 형상 엔진에 넘길 표이고, 넓이와 안팎은 sides로 정확하게 셈한다.
struct SketchLoop
    step::Dict{String, Any}
    sides::Vector{LoopSide}
end

"""
    sketch_loops(sketch, solved) -> (outer, inner)

형상 엔진에 넘길 윤곽: 바깥은 시계 반대 방향, 안쪽은 시계 방향의 `edges`이거나 `circle`이다.
"""
function sketch_loops(sketch::Sketch, solved::SolvedSketch)
    loops = [chained_loops(sketch, solved); [circle_loop(circle, solved) for circle in sketch.circles if !circle.is_helper]]
    if isempty(loops)
        throw(ModelError("open_profile", "the sketch has no closed outline"; where=sketch.where))
    end
    outer = argmax(index -> abs(loop_area(loops[index])), eachindex(loops))
    inner = [loop for (index, loop) in enumerate(loops) if index != outer]
    if !all(loop -> is_inside(loop.sides[1].from, loops[outer]), inner)
        throw(ModelError("many_outlines", "the sketch has outlines beside each other"; where=sketch.where, hint="Draw one outline with holes, and use another feature for the next one."))
    elseif any(first(pair) !== last(pair) && is_inside(first(pair).sides[1].from, last(pair)) for pair in Iterators.product(inner, inner))
        throw(ModelError("many_outlines", "the sketch has an outline inside a hole"; where=sketch.where))
    end
    return turned_step(loops[outer], true), [turned_step(loop, false) for loop in inner]
end

function circle_loop(circle, solved)
    center, radius = solved.points[circle.center], solved.radii[circle.id]
    right, left = center .+ (radius, 0.0), center .- (radius, 0.0) # 반원 둘로 나눈다.
    return SketchLoop(Dict{String, Any}("circle" => Dict{String, Any}("id" => circle.id, "center_mm" => collect(center), "radius_mm" => radius)),
                      [LoopSide(right, left, center, false), LoopSide(left, right, center, false)])
end

other_end(edge, from) = edge.from == from ? edge.to : edge.from

# from에서 출발해 지나는 순서로 적은 매끈한 곡선의 점
function curve_corners(edge, from, solved)
    names = [edge.from; edge.via; edge.to]
    return [solved.points[name] for name in (edge.from == from ? names : reverse(names))]
end

# 형상 엔진에 넘길 변 하나. from에서 다른 끝으로 간다.
function edge_entry(edge, from, solved)
    entry = Dict{String, Any}("id" => edge.id, "to" => collect(solved.points[other_end(edge, from)]))
    if is_arc(edge)
        ends = (solved.points[edge.from], solved.points[edge.to], solved.points[edge.center])
        entry["through"] = collect(arc_point(ends..., 0.5))
    elseif is_curve(edge)
        entry["spline_mm"] = collect.(curve_corners(edge, from, solved)[2:(end - 1)])
    end
    return entry
end

const CURVE_PIECES = 24 # 매끈한 곡선을 그리거나 안팎을 볼 때, 이웃한 두 점 사이를 나누는 수

function edge_sides(edge, from, solved)
    if is_curve(edge)
        points = curve_points(SmoothCurve(curve_corners(edge, from, solved)), CURVE_PIECES)
        return [LoopSide(points[index], points[index + 1], nothing, false) for index in 1:(length(points) - 1)]
    end
    center = is_arc(edge) ? solved.points[edge.center] : nothing
    return [LoopSide(solved.points[from], solved.points[other_end(edge, from)], center, edge.from != from)]
end

"""
    sketch_path(sketch, solved) -> Dict

길로 쓸 이어진 선 하나: 시작점 `start_mm`과 차례대로 적은 `edges`. 첫 변의 열린 끝에서 시작한다.
갈라지거나, 끊어지거나, 닫혔으면 `ModelError`다.
"""
function sketch_path(sketch::Sketch, solved::SolvedSketch)
    edges = filter(edge -> !edge.is_helper, sketch.edges)
    failure(message) = ModelError("bad_path", message; where=sketch.where, hint="Draw one open line without branches.")
    if isempty(edges) || any(circle -> !circle.is_helper, sketch.circles)
        throw(failure("the path needs an open line of edges"))
    end
    meeting(name) = [edge for edge in edges if name in end_points(edge)]
    ends = unique(name for edge in edges for name in end_points(edge) if length(meeting(name)) == 1)
    if length(ends) != 2 || any(length(meeting(name)) > 2 for edge in edges for name in end_points(edge))
        throw(failure("the path is closed, broken or has branches"))
    end
    # 먼저 적은 변에 가까운 끝에서 시작한다.
    start = argmin(name -> findfirst(edge -> name in end_points(edge), edges), ends)
    entries, from, used = Dict{String, Any}[], start, Set{String}()
    while true
        next = [edge for edge in meeting(from) if edge.id ∉ used]
        if isempty(next)
            break
        end
        push!(used, next[1].id)
        push!(entries, edge_entry(next[1], from, solved))
        from = other_end(next[1], from)
    end
    if length(entries) != length(edges)
        throw(failure("the path is broken"))
    end
    return Dict{String, Any}("start_mm" => collect(solved.points[start]), "edges" => entries)
end

# 끝점이 이어진 변을 따라가 고리를 만든다. 점마다 변이 꼭 둘이어야 한다.
function chained_loops(sketch, solved)
    edges = filter(edge -> !edge.is_helper, sketch.edges)
    meeting = Dict{String, Vector{SketchEdge}}()
    for edge in edges, name in end_points(edge)
        push!(get!(() -> SketchEdge[], meeting, name), edge)
    end
    for name in sort!(collect(keys(meeting)))
        if length(meeting[name]) != 2
            reason = length(meeting[name]) == 1 ? "only one edge ends" : "$(length(meeting[name])) edges meet"
            throw(ModelError("open_profile", "$(reason) at the point $(repr(name))"; where="$(sketch.where).points.$(name)",
                             hint="Exactly two edges must meet at every point of an outline. Mark other edges with helper = true."))
        end
    end
    loops, used = SketchLoop[], Set{String}()
    for start in edges
        if start.id in used
            continue
        end
        entries, sides = Dict{String, Any}[], LoopSide[]
        edge, from = start, start.from
        while edge.id ∉ used
            push!(used, edge.id)
            to = edge.from == from ? edge.to : edge.from
            push!(entries, edge_entry(edge, from, solved))
            append!(sides, edge_sides(edge, from, solved))
            edge, from = only(other for other in meeting[to] if other.id != edge.id), to
        end
        push!(loops, SketchLoop(Dict{String, Any}("edges" => entries), sides))
    end
    return loops
end

# 원호의 두 끝을 시계 반대 방향의 순서로
counterclockwise_ends(side) = side.is_clockwise ? (side.to, side.from) : (side.from, side.to)

# 넓이 (시계 반대 방향이면 양수): 끝점을 이은 다각형에 원호마다 활꼴 r² (θ - sin θ) / 2를 더한다.
function loop_area(loop)
    return sum(loop.sides) do side
        area = cross2(side.from, side.to) / 2
        if side.center === nothing
            return area
        end
        turn = arc_turn(counterclockwise_ends(side)..., side.center)
        return area + (side.is_clockwise ? -1 : 1) * sum(abs2, side.from .- side.center) * (turn - sin(turn)) / 2
    end
end

# 점에서 오른쪽으로 그은 선이 변을 지나는 횟수
function crossings(point, side)
    is_between(y1, y2) = (y1 > point[2]) != (y2 > point[2])
    if side.center === nothing
        (x1, y1), (x2, y2) = side.from, side.to
        return Int(is_between(y1, y2) && point[1] < x1 + (point[2] - y1) * (x2 - x1) / (y2 - y1))
    end
    # 원호를 맨 위와 맨 아래에서 나누면, 조각마다 원의 오른쪽 반이나 왼쪽 반에 있고 한 번만 지난다.
    from, to = counterclockwise_ends(side)
    center, radius = side.center, distance2(from, side.center)
    start = atan(from[2] - center[2], from[1] - center[1])
    stop = start + arc_turn(from, to, center)
    tops = [angle for angle in (-pi / 2, pi / 2, 3pi / 2, 5pi / 2) if start < angle < stop]
    angles, heights = [start; tops; stop], [from[2]; [center[2] + radius * sin(angle) for angle in tops]; to[2]]
    return count(1:(length(angles) - 1)) do piece
        is_right = cos((angles[piece] + angles[piece + 1]) / 2) > 0
        half_width = sqrt(max(radius^2 - (point[2] - center[2])^2, 0.0))
        is_between(heights[piece], heights[piece + 1]) && point[1] < center[1] + (is_right ? half_width : -half_width)
    end
end

# 홀수 번 지나면 윤곽의 안이다.
is_inside(point, loop) = isodd(sum(side -> crossings(point, side), loop.sides))

# 도는 방향을 맞춘 표. 변의 목록은 끝점만 적으므로, 뒤집으면 변마다 앞 변의 끝점으로 간다.
function turned_step(loop::SketchLoop, is_counterclockwise)
    if haskey(loop.step, "circle") || (loop_area(loop) > 0) == is_counterclockwise
        return loop.step
    end
    entries = loop.step["edges"]
    backwards = map(reverse(eachindex(entries))) do index
        entry = merge(entries[index], Dict{String, Any}("to" => entries[mod1(index - 1, length(entries))]["to"]))
        if haskey(entry, "spline_mm")
            entry["spline_mm"] = reverse(entry["spline_mm"])
        end
        return entry
    end
    return Dict{String, Any}("edges" => backwards)
end

const ARC_PIECES = 48

"""
    sketch_curves(sketch, solved) -> Vector{Vector{NTuple{2, Float64}}}

푼 스케치를 그릴 때 쓰는 꺾은선 (mm). 보조선은 뺀다. 원호와 원은 짧은 선 $(ARC_PIECES)개로 나눈다.
"""
function sketch_curves(sketch::Sketch, solved::SolvedSketch)
    curves = Vector{NTuple{2, Float64}}[]
    for edge in sketch.edges
        if edge.is_helper
            continue
        end
        from, to = solved.points[edge.from], solved.points[edge.to]
        if is_arc(edge)
            center = solved.points[edge.center]
            push!(curves, [arc_point(from, to, center, part / ARC_PIECES) for part in 0:ARC_PIECES])
        elseif is_curve(edge)
            push!(curves, curve_points(SmoothCurve(curve_corners(edge, edge.from, solved)), CURVE_PIECES))
        else
            push!(curves, [from, to])
        end
    end
    for circle in sketch.circles
        if !circle.is_helper
            center, radius = solved.points[circle.center], solved.radii[circle.id]
            push!(curves, [center .+ radius .* (cospi(2part / ARC_PIECES), sinpi(2part / ARC_PIECES)) for part in 0:ARC_PIECES])
        end
    end
    return curves
end

"""
    outline_curves(step) -> Vector{Vector{NTuple{2, Float64}}}

`sketch` 표 없이 적은 윤곽 (`lines`, `rectangle`, `circle`, `ellipse`)을 그릴 꺾은선 (mm). `step`은 `add_profile!`이 채운 것이다.
"""
function outline_curves(step::AbstractDict)
    around(center, radii) = [Tuple(center .+ radii .* [cospi(2part / ARC_PIECES), sinpi(2part / ARC_PIECES)]) for part in 0:ARC_PIECES]
    if haskey(step, "circle")
        circle = step["circle"]
        return [around(circle["center_mm"], [circle["radius_mm"], circle["radius_mm"]])]
    elseif haskey(step, "ellipse")
        return [around(step["ellipse"]["center_mm"], step["ellipse"]["radii_mm"])]
    end
    edges = step["edges"]
    return [edge_curve(edges[mod1(number - 1, length(edges))]["to"], edge) for (number, edge) in enumerate(edges)]
end

function edge_curve(from, edge)
    start, stop = Tuple(Float64.(from)), Tuple(Float64.(edge["to"]))
    parts = range(0, 1; length=ARC_PIECES + 1)
    if haskey(edge, "through")
        middle = Tuple(Float64.(edge["through"]))
        center = circle_center(start, middle, stop)
        # 지나는 점이 현의 왼쪽에 있으면 시계 방향의 원호다.
        is_clockwise = turn_of(start, stop, middle) > 0
        curve = is_clockwise ? [arc_point(stop, start, center, part) for part in parts] : [arc_point(start, stop, center, part) for part in parts]
        return is_clockwise ? reverse(curve) : curve
    elseif haskey(edge, "center_mm")
        center, radii = edge["center_mm"], edge["radii_mm"]
        first_angle, last_angle = (atan((point[2] - center[2]) / radii[2], (point[1] - center[1]) / radii[1]) for point in (start, stop))
        turn = rem2pi(last_angle - first_angle, RoundNearest)
        return [(center[1] + radii[1] * cos(first_angle + part * turn), center[2] + radii[2] * sin(first_angle + part * turn)) for part in parts]
    elseif haskey(edge, "spline_mm")
        return curve_points(SmoothCurve([start; Tuple.(edge["spline_mm"]); stop]), CURVE_PIECES)
    elseif haskey(edge, "bezier_mm")
        return [bezier_point([start; Tuple.(edge["bezier_mm"]); stop], edge["weights"], part) for part in parts]
    end
    return [start, stop]
end

turn_of(a, b, c) = (b[1] - a[1]) * (c[2] - a[2]) - (b[2] - a[2]) * (c[1] - a[1])

function circle_center(a, b, c)
    p, q = b .- a, c .- a
    double_area = 2 * (p[1] * q[2] - p[2] * q[1])
    return a .+ ((q[2] * sum(abs2, p) - p[2] * sum(abs2, q)) / double_area, (p[1] * sum(abs2, q) - q[1] * sum(abs2, p)) / double_area)
end

# 무게가 있는 베지에 곡선의 점 (드카스텔조)
function bezier_point(points, weights, part)
    corners = [(point[1] * weight, point[2] * weight, weight) for (point, weight) in zip(points, weights)]
    while length(corners) > 1
        corners = [(1 - part) .* corners[index] .+ part .* corners[index + 1] for index in 1:(length(corners) - 1)]
    end
    return (corners[1][1] / corners[1][3], corners[1][2] / corners[1][3])
end
