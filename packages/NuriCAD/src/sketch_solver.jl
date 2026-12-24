# 스케치의 조건을 모두 만족하는 자리를 찾는다.
#
# 미지수는 점의 좌표와 원·원호의 반지름이다. 조건마다 0이 되어야 하는 식 (residual)을 하나나 둘 쓴다.
# 식이 미지수보다 적으면 답이 많다. 이때는 그린 자리에서 가장 조금 움직인 답을 찾는다.
# 방법: Levenberg–Marquardt. 걸음은 min |J Δ + r|² + λ |Δ|²의 답이고, λ를 |r|에 맞춰 줄여서 답 가까이에서 빠르게 모인다.

"""
    SolvedSketch

- `points`: 점의 이름과 자리 (mm). `radii`: 원과 원호의 이름과 반지름 (mm).
- `freedom`: 남은 자유도의 수. 0이면 모양과 자리가 다 정해졌다.
- `loose_points`: 아직 움직일 수 있는 점. `extra_rules`: 앞 조건에서 이미 정해진 것을 다시 적은 조건의 번호.
"""
struct SolvedSketch
    points::Dict{String, NTuple{2, Float64}}
    radii::Dict{String, Float64}
    freedom::Int
    loose_points::Vector{String}
    extra_rules::Vector{Int}
end

# 길이를 스케치의 크기 size_mm로 나누어 계산한다. 그래서 허용 오차가 크기와 상관없다.
struct SketchSystem
    sketch::Sketch
    size_mm::Float64
    point_at::Dict{String, Int}
    radius_at::Dict{String, Int}
    lines::Dict{String, SketchEdge}
    arcs::Dict{String, SketchEdge}
    circle_centers::Dict{String, String}
    unknown_count::Int
end

const SKETCH_TOLERANCE = 1e-11 # 크기로 나눈 식의 값
const LONGEST_SKETCH_SEARCH = 200
const RANK_TOLERANCE = 1e-8

function SketchSystem(sketch::Sketch)
    places = [place for (_, place) in sketch.points]
    size_mm = maximum(maximum(place[axis] for place in places) - minimum(place[axis] for place in places) for axis in 1:2)
    size_mm = max(size_mm, maximum(circle -> circle.radius_mm, sketch.circles; init=0.0))
    lines = Dict(edge.id => edge for edge in sketch.edges if !is_arc(edge) && !is_curve(edge))
    arcs = Dict(edge.id => edge for edge in sketch.edges if is_arc(edge))
    point_at = Dict(name => 2 * index - 1 for (index, (name, _)) in enumerate(sketch.points))
    rounds = [[edge.id for edge in sketch.edges if is_arc(edge)]; [circle.id for circle in sketch.circles]]
    first_radius = 2 * length(places)
    return SketchSystem(sketch, size_mm > 0 ? size_mm : 1.0, point_at, Dict(id => first_radius + index for (index, id) in enumerate(rounds)), lines, arcs,
                        Dict(circle.id => circle.center for circle in sketch.circles), first_radius + length(rounds))
end

center_name(system, id) = haskey(system.arcs, id) ? system.arcs[id].center : system.circle_centers[id]

function drawn_unknowns(system::SketchSystem)
    x = zeros(system.unknown_count)
    for (name, place) in system.sketch.points
        index = system.point_at[name]
        x[index], x[index + 1] = place ./ system.size_mm
    end
    for (id, edge) in system.arcs
        x[system.radius_at[id]] = distance2(point_of(system, x, edge.from), point_of(system, x, edge.center))
    end
    for circle in system.sketch.circles
        x[system.radius_at[circle.id]] = circle.radius_mm / system.size_mm
    end
    return x
end

function point_of(system, x, name)
    index = system.point_at[name]
    return (x[index], x[index + 1])
end

# 선의 시작점과 방향 벡터
function line_of(system, x, id)
    from, to = point_of(system, x, system.lines[id].from), point_of(system, x, system.lines[id].to)
    return from, to .- from
end

dot2(a, b) = a[1] * b[1] + a[2] * b[2]
cross2(a, b) = a[1] * b[2] - a[2] * b[1]
# 복소수 미분에 쓰므로 abs2 (켤레를 곱함)를 쓰지 않는다.
norm2(a) = sqrt(dot2(a, a))
distance2(a, b) = norm2(a .- b)
sign_of(value) = real(value) < 0 ? -1.0 : 1.0

# 선에서 점까지의 거리. 선의 왼쪽이면 양수다.
function side_distance(system, x, point, line)
    from, along = line_of(system, x, line)
    return cross2(along, point .- from) / norm2(along)
end

"""
    measured_value(system, x, rule)

값이 있는 조건의 지금 값. 길이는 `size_mm`로 나눈 값, 각은 도다. 부호가 있으므로 어느 쪽에 그렸는지도 안다.
"""
function measured_value(system::SketchSystem, x, rule::SketchRule)
    names = rule.names
    if rule.kind in ("x", "y")
        return point_of(system, x, names[1])[rule.kind == "x" ? 1 : 2]
    elseif rule.kind == "length"
        return norm2(line_of(system, x, names[1])[2])
    elseif rule.kind == "distance" && haskey(system.lines, names[2])
        return side_distance(system, x, point_of(system, x, names[1]), names[2])
    elseif rule.kind == "distance"
        return distance2(point_of(system, x, names[1]), point_of(system, x, names[2]))
    elseif rule.kind in ("x_distance", "y_distance")
        axis = rule.kind == "x_distance" ? 1 : 2
        return point_of(system, x, names[2])[axis] - point_of(system, x, names[1])[axis]
    elseif rule.kind in ("radius", "diameter")
        return x[system.radius_at[names[1]]] * (rule.kind == "radius" ? 1 : 2)
    end
    first_way, second_way = line_of(system, x, names[1])[2], line_of(system, x, names[2])[2]
    return rad2deg(atan(real(cross2(first_way, second_way)), real(dot2(first_way, second_way))))
end

# 조건이 바라는 값: 크기는 적은 값이고 부호는 그린 쪽을 따른다.
function wanted_value(system, x, rule)
    if rule.value === nothing
        return 0.0
    elseif rule.kind in ("x", "y")
        return rule.value / system.size_mm
    elseif rule.kind == "angle"
        return sign_of(measured_value(system, x, rule)) * rule.value
    end
    return sign_of(measured_value(system, x, rule)) * rule.value / system.size_mm
end

# 접하는 두 원이 서로 바깥에 있는지 (반지름의 합), 하나가 안에 있는지 (차)를 그린 모양으로 정한다.
# 값은 두 원의 반지름에 곱할 부호다.
function touching_signs(system, x, rule)
    if rule.kind != "tangent" || any(name -> haskey(system.lines, name), rule.names)
        return (1.0, 1.0)
    end
    apart = distance2((point_of(system, x, center_name(system, name)) for name in rule.names)...)
    first_radius, second_radius = (x[system.radius_at[name]] for name in rule.names)
    if abs(apart - (first_radius + second_radius)) <= abs(apart - abs(first_radius - second_radius))
        return (1.0, 1.0)
    end
    return first_radius > second_radius ? (1.0, -1.0) : (-1.0, 1.0)
end

end_points(edge::SketchEdge) = (edge.from, edge.to)

# 두 변이 함께 쓰는 끝점. 없으면 nothing.
function shared_point(system, first_id, second_id)
    ends(id) = haskey(system.lines, id) ? end_points(system.lines[id]) : haskey(system.arcs, id) ? end_points(system.arcs[id]) : ()
    common = intersect(ends(first_id), ends(second_id))
    return isempty(common) ? nothing : first(common)
end

function add_tangent!(residuals, system, x, names, signs, line_side)
    shared = shared_point(system, names[1], names[2])
    line = findfirst(name -> haskey(system.lines, name), names)
    if line === nothing
        first_center, second_center = (point_of(system, x, center_name(system, name)) for name in names)
        if shared === nothing
            radii = (x[system.radius_at[name]] for name in names)
            push!(residuals, distance2(first_center, second_center) - sum(signs .* Tuple(radii)))
        else
            # 이어진 자리에서 접하면 두 중심과 그 점이 한 직선에 있다.
            at = point_of(system, x, shared)
            push!(residuals, cross2(at .- first_center, at .- second_center) / (distance2(at, first_center) * distance2(at, second_center)))
        end
        return
    end
    round_name = names[3 - line]
    center = point_of(system, x, center_name(system, round_name))
    if shared === nothing
        push!(residuals, line_side * side_distance(system, x, center, names[line]) - x[system.radius_at[round_name]])
    else
        # 이어진 자리에서 접하면 반지름과 선이 직각이다. 거리로 쓰면 같은 답에서 식의 기울기가 0이 된다.
        along = line_of(system, x, names[line])[2]
        spoke = point_of(system, x, shared) .- center
        push!(residuals, dot2(along, spoke) / (norm2(along) * norm2(spoke)))
    end
end

# 조건 하나의 식을 더한다. target은 바라는 값, signs와 line_side는 그린 모양에서 정한 부호다.
function add_rule!(residuals, system::SketchSystem, x, rule::SketchRule, target, signs, line_side, drawn)
    kind, names = rule.kind, rule.names
    if kind in ("horizontal", "vertical")
        from, to = haskey(system.lines, names[1]) ? point_of.(Ref(system), Ref(x), end_points(system.lines[names[1]])) : point_of.(Ref(system), Ref(x), Tuple(names))
        axis = kind == "horizontal" ? 2 : 1
        push!(residuals, to[axis] - from[axis])
    elseif kind in ("parallel", "perpendicular", "angle")
        first_way, second_way = line_of(system, x, names[1])[2], line_of(system, x, names[2])[2]
        across, along = (cross2(first_way, second_way), dot2(first_way, second_way)) ./ (norm2(first_way) * norm2(second_way))
        if kind == "angle"
            # 2 tan(차이 / 2)는 차이가 0일 때만 0이다. sin(차이)를 쓰면 180도 뒤집힌 방향도 답이 된다.
            push!(residuals, 2 * (across * cosd(target) - along * sind(target)) / (1 + along * cosd(target) + across * sind(target)))
        else
            push!(residuals, kind == "parallel" ? across : along)
        end
    elseif kind == "equal"
        sizes = haskey(system.lines, names[1]) ? [norm2(line_of(system, x, name)[2]) for name in names] : [x[system.radius_at[name]] for name in names]
        push!(residuals, sizes[1] - sizes[2])
    elseif kind == "tangent"
        add_tangent!(residuals, system, x, names, signs, line_side)
    elseif kind == "on" && haskey(system.lines, names[2])
        push!(residuals, side_distance(system, x, point_of(system, x, names[1]), names[2]))
    elseif kind == "on"
        push!(residuals, distance2(point_of(system, x, names[1]), point_of(system, x, center_name(system, names[2]))) - x[system.radius_at[names[2]]])
    elseif kind == "midpoint"
        from, along = line_of(system, x, names[2])
        append!(residuals, point_of(system, x, names[1]) .- from .- along ./ 2)
    elseif kind == "symmetric"
        first_point, second_point = point_of(system, x, names[1]), point_of(system, x, names[2])
        along = line_of(system, x, names[3])[2]
        push!(residuals, side_distance(system, x, (first_point .+ second_point) ./ 2, names[3]), dot2(second_point .- first_point, along) / norm2(along))
    elseif kind == "fixed"
        append!(residuals, point_of(system, x, names[1]) .- point_of(system, drawn, names[1]))
    else
        push!(residuals, measured_value(system, x, rule) - target)
    end
end

# 식을 만드는 데 쓰는, 그린 모양에서 한 번만 정하는 것
struct RuleChoice
    start::Float64  # 그린 모양의 값
    target::Float64 # 바라는 값
    signs::NTuple{2, Float64}
    line_side::Float64
end

function rule_choice(system, x, rule)
    line_side = 1.0
    if rule.kind == "tangent"
        line = findfirst(name -> haskey(system.lines, name), rule.names)
        if line !== nothing
            center = center_name(system, rule.names[3 - line])
            line_side = sign_of(side_distance(system, x, point_of(system, x, center), rule.names[line]))
        end
    end
    start = rule.value === nothing ? 0.0 : measured_value(system, x, rule)
    return RuleChoice(start, wanted_value(system, x, rule), touching_signs(system, x, rule), line_side)
end

# 모든 식의 값. progress (0~1)는 값을 그린 크기에서 바라는 크기로 얼마나 옮겼는지다. row_rule에는 식마다 조건 번호 (원호는 0)를 적는다.
function sketch_residuals(system, x, rules, choices, progress, drawn; row_rule=nothing)
    residuals = eltype(x)[]
    for edge in system.sketch.edges
        if is_arc(edge)
            center = point_of(system, x, edge.center)
            for name in end_points(edge)
                push!(residuals, distance2(point_of(system, x, name), center) - x[system.radius_at[edge.id]])
            end
        end
    end
    if row_rule !== nothing
        append!(row_rule, zeros(Int, length(residuals)))
    end
    for (number, (rule, choice)) in enumerate(zip(rules, choices))
        target = choice.start + progress * (choice.target - choice.start)
        add_rule!(residuals, system, x, rule, target, choice.signs, choice.line_side, drawn)
        if row_rule !== nothing
            append!(row_rule, fill(number, length(residuals) - length(row_rule)))
        end
    end
    return residuals
end

# 복소수 미분: f(x + ih)의 허수부 / h. 빼기가 없어서 반올림 오차가 없다.
function sketch_jacobian(evaluate, x)
    step = 1e-30
    columns = map(eachindex(x)) do index
        shifted = complex(x)
        shifted[index] += step * im
        imag.(evaluate(shifted)) ./ step
    end
    return reduce(hcat, columns)
end

# 식을 모두 0으로 만드는 x를 찾는다. weights가 작은 미지수는 덜 움직인다. (x, 다 만족했는지)를 돌려준다.
function find_zero(evaluate, start, weights)
    x = copy(start)
    residuals = evaluate(x)
    damping = 1e-3
    for _ in 1:LONGEST_SKETCH_SEARCH
        size = norm(residuals, Inf)
        if size <= SKETCH_TOLERANCE
            return x, true
        elseif !isfinite(size)
            return x, false
        end
        factors = svd(sketch_jacobian(evaluate, x) .* weights')
        has_improved = false
        while damping < 1e8
            shrink = factors.S ./ (factors.S .^ 2 .+ damping * norm(residuals))
            step = weights .* (factors.V * (shrink .* (factors.U' * residuals)))
            candidate = x .- step
            found = evaluate(candidate)
            if norm(found) < norm(residuals)
                x, residuals, has_improved = candidate, found, true
                damping = max(damping / 10, 1e-12)
                break
            end
            damping *= 10
        end
        if !has_improved
            break
        end
    end
    return x, norm(residuals, Inf) <= SKETCH_TOLERANCE
end

# 치수가 그린 크기와 많이 다르면 조금씩 옮긴다. 그래야 모양이 뒤집히지 않는다.
function solve_rules(system, rules, drawn, weights)
    choices = [rule_choice(system, drawn, rule) for rule in rules]
    change = maximum((abs(choice.target - choice.start) / max(abs(choice.start), 0.1) for (rule, choice) in zip(rules, choices) if rule.value !== nothing); init=0.0)
    stages = clamp(ceil(Int, 5 * change), 1, 20)
    x, is_solved = copy(drawn), false
    for stage in 1:stages
        x, is_solved = find_zero(at -> sketch_residuals(system, at, rules, choices, stage / stages, drawn), x, weights)
    end
    return x, is_solved, choices
end

"""
    solve_sketch(sketch; held="") -> SolvedSketch

조건을 모두 만족하면서 그린 자리에 가까운 자리를 찾는다. 미지수 `x`는 점의 좌표와 반지름이고, 조건마다 식 `r(x)`가 있다.
그린 자리 `x0`에서 시작해 `r(x) = 0`이 될 때까지 Levenberg–Marquardt 걸음을 되풀이한다:

    x ← x - W V (S / (S² + λ|r|)) Uᵀ r,   U S Vᵀ = J W,   J = ∂r/∂x

이 걸음은 `|r - J d|² + λ|r| |W⁻¹ d|²`이 가장 작은 `d`다. 그래서 조건이 정하지 않은 방향으로는 움직이지 않는다.
`W`는 대각 행렬이고 1이다. `held` (화면에서 끌고 있는 점)의 좌표만 1e-3이라서 그 점은 되도록 움직이지 않는다.
치수가 그린 크기와 많이 다르면 바라는 값을 나누어 옮긴다: `r(x; p) = m(x) - (m(x0) + p (m* - m(x0)))`, `p = 1/n, …, 1`.
조건이 서로 맞지 않으면, 앞의 조건들과 함께 풀 수 없는 첫 조건을 `rule_conflict` 오류로 알린다.
"""
function solve_sketch(sketch::Sketch; held::AbstractString="")
    system = SketchSystem(sketch)
    drawn = drawn_unknowns(system)
    weights = ones(system.unknown_count)
    if haskey(system.point_at, held)
        weights[system.point_at[held] .+ (0:1)] .= 1e-3
    end
    x, is_solved, choices = solve_rules(system, sketch.rules, drawn, weights)
    if !is_solved
        throw(conflict_error(system, drawn, weights))
    end
    check_collapse(system, x)
    row_rule = Int[]
    sketch_residuals(system, x, sketch.rules, choices, 1.0, drawn; row_rule)
    jacobian = sketch_jacobian(at -> sketch_residuals(system, at, sketch.rules, choices, 1.0, drawn), x)
    ways = free_ways(jacobian)
    loose = [name for (name, _) in sketch.points if norm(ways[system.point_at[name] .+ (0:1), :]) > 1e-6]
    points = Dict(name => point_of(system, x, name) .* system.size_mm for (name, _) in sketch.points)
    radii = Dict(id => x[index] * system.size_mm for (id, index) in system.radius_at)
    return SolvedSketch(points, radii, size(ways, 2), loose, extra_rules(jacobian, row_rule))
end

# 조건을 어기지 않고 움직일 수 있는 방향 (J의 영공간)
free_ways(jacobian) = isempty(jacobian) ? Matrix{Float64}(I, size(jacobian, 2), size(jacobian, 2)) : nullspace(jacobian; rtol=RANK_TOLERANCE)

# 앞의 식에서 이미 정해져서 새로 정하는 것이 없는 조건
function extra_rules(jacobian, row_rule)
    found, known = Int[], 0
    for number in 0:maximum(row_rule; init=0)
        rows = findall(<=(number), row_rule)
        now = isempty(rows) ? 0 : rank(jacobian[rows, :]; rtol=RANK_TOLERANCE)
        if number > 0 && now == known
            push!(found, number)
        end
        known = now
    end
    return found
end

function conflict_error(system, drawn, weights)
    rules, where = system.sketch.rules, system.sketch.where
    for number in eachindex(rules)
        if !solve_rules(system, rules[1:number], drawn, weights)[2]
            rule = rules[number]
            return ModelError("rule_conflict", "rule $(number) ($(rule.kind) of $(join(rule.names, ", "))) does not fit with the rules before it";
                              where="$(where).rules.$(number)", hint="Remove or change this rule, or one of the rules on the same points.")
        end
    end
    return ModelError("rule_conflict", "the rules of this sketch do not fit together"; where="$(where).rules")
end

# 조건을 지키려고 선이나 원이 점으로 줄어들면 그린 모양이 아니다.
function check_collapse(system, x)
    for (number, edge) in enumerate(system.sketch.edges)
        if distance2(point_of(system, x, edge.from), point_of(system, x, edge.to)) < 1e-7
            throw(ModelError("short_line", "the rules shrink $(repr(edge.id)) to a point"; where="$(system.sketch.where).edges.$(number)"))
        end
    end
    for (id, index) in system.radius_at
        if x[index] < 1e-7
            throw(ModelError("short_line", "the rules shrink $(repr(id)) to a point"; where=system.sketch.where))
        end
    end
end
