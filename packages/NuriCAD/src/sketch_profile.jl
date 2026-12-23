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

# 닫힌 윤곽 하나. outline은 안팎을 가리는 데 쓰는 다각형이다.
struct SketchLoop
    step::Dict{String, Any}
    outline::Vector{NTuple{2, Float64}}
end

const ARC_PIECES = 48

"""
    sketch_loops(sketch, solved) -> (outer, inner)

형상 엔진에 넘길 윤곽: 바깥은 시계 반대 방향, 안쪽은 시계 방향의 `edges`이거나 `circle`이다.
"""
function sketch_loops(sketch::Sketch, solved::SolvedSketch)
    loops = [chained_loops(sketch, solved); [circle_loop(circle, solved) for circle in sketch.circles if !circle.is_helper]]
    if isempty(loops)
        throw(ModelError("open_profile", "the sketch has no closed outline"; where=sketch.where))
    end
    outer = argmax(index -> abs(outline_area(loops[index].outline)), eachindex(loops))
    inner = [loop for (index, loop) in enumerate(loops) if index != outer]
    if !all(loop -> is_inside(loop.outline[1], loops[outer].outline), inner)
        throw(ModelError("many_outlines", "the sketch has outlines beside each other"; where=sketch.where, hint="Draw one outline with holes, and use another feature for the next one."))
    elseif any(first(pair) !== last(pair) && is_inside(first(pair).outline[1], last(pair).outline) for pair in Iterators.product(inner, inner))
        throw(ModelError("many_outlines", "the sketch has an outline inside a hole"; where=sketch.where))
    end
    return turned(loops[outer], true).step, [turned(loop, false).step for loop in inner]
end

function circle_loop(circle, solved)
    center, radius = solved.points[circle.center], solved.radii[circle.id]
    outline = [center .+ radius .* reverse(sincos(2pi * piece / ARC_PIECES)) for piece in 0:(ARC_PIECES - 1)]
    return SketchLoop(Dict{String, Any}("circle" => Dict{String, Any}("id" => circle.id, "center_mm" => collect(center), "radius_mm" => radius)), outline)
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
        entries, outline = Dict{String, Any}[], NTuple{2, Float64}[]
        edge, from = start, start.from
        while edge.id ∉ used
            push!(used, edge.id)
            to = edge.from == from ? edge.to : edge.from
            entry = Dict{String, Any}("id" => edge.id, "to" => collect(solved.points[to]))
            push!(outline, solved.points[from])
            if is_arc(edge)
                ends = (solved.points[edge.from], solved.points[edge.to], solved.points[edge.center])
                entry["through"] = collect(arc_point(ends..., 0.5))
                pieces = [arc_point(ends..., piece / ARC_PIECES) for piece in 1:(ARC_PIECES - 1)]
                append!(outline, edge.from == from ? pieces : reverse!(pieces))
            end
            push!(entries, entry)
            edge, from = only(other for other in meeting[to] if other.id != edge.id), to
        end
        push!(loops, SketchLoop(Dict{String, Any}("edges" => entries), outline))
    end
    return loops
end

outline_area(outline) = sum(cross2(outline[index], outline[mod1(index + 1, length(outline))]) for index in eachindex(outline)) / 2

# 점에서 오른쪽으로 그은 선이 다각형을 홀수 번 지나면 안이다.
function is_inside(point, outline)
    crossings = count(eachindex(outline)) do index
        (x1, y1), (x2, y2) = outline[index], outline[mod1(index + 1, length(outline))]
        (y1 > point[2]) != (y2 > point[2]) && point[1] < x1 + (point[2] - y1) * (x2 - x1) / (y2 - y1)
    end
    return isodd(crossings)
end

# 도는 방향을 맞춘다. 변의 목록은 끝점만 적으므로, 뒤집으면 변마다 앞 변의 끝점으로 간다.
function turned(loop::SketchLoop, is_counterclockwise)
    if haskey(loop.step, "circle") || (outline_area(loop.outline) > 0) == is_counterclockwise
        return loop
    end
    entries = loop.step["edges"]
    backwards = [merge(entries[index], Dict{String, Any}("to" => entries[mod1(index - 1, length(entries))]["to"])) for index in reverse(eachindex(entries))]
    return SketchLoop(Dict{String, Any}("edges" => backwards), reverse(loop.outline))
end
