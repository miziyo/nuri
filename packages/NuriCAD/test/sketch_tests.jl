# 스케치: 조건 풀이, 자유도, 맞지 않는 조건, 닫힌 윤곽. 형상 엔진이 없어도 돈다.

using Random

# 그린 자리 (mm)와 조건으로 스케치를 만든다. 조건은 (종류, 이름들) 또는 (종류, 이름들, 값)이다.
function sketch_of(points; lines=[], arcs=[], circles=[], rules=[])
    edges = [[NuriCAD.SketchEdge(id, from, to, "", false) for (id, from, to) in lines]; [NuriCAD.SketchEdge(id, from, to, center, false) for (id, from, to, center) in arcs]]
    return Sketch([name => Float64.(place) for (name, place) in points], edges, [NuriCAD.SketchCircle(id, center, radius, false) for (id, center, radius) in circles],
                  [NuriCAD.SketchRule(rule[1], rule[2], length(rule) == 3 ? Float64(rule[3]) : nothing) for rule in rules], "sketch")
end

close_to(place, expected) = all(isapprox.(place, expected; atol=1e-8))

@testset "스케치: 사각형과 자유도" begin
    corners = ["a" => (1, 2), "b" => (48, -3), "c" => (53, 28), "d" => (-2, 33)]
    sides = [("low", "a", "b"), ("right", "b", "c"), ("up", "c", "d"), ("left", "d", "a")]
    square = [("horizontal", ["low"]), ("horizontal", ["up"]), ("vertical", ["left"]), ("vertical", ["right"])]
    solve(rules) = solve_sketch(sketch_of(corners; lines=sides, rules))
    @test solve([]).freedom == 8 && close_to(solve([]).points["c"], (53, 28))
    @test solve(square).freedom == 4
    sized = [square; [("length", ["low"], 50), ("length", ["left"], 30)]]
    @test solve(sized).freedom == 2 && Set(solve(sized).loose_points) == Set(["a", "b", "c", "d"])
    placed = solve([sized; [("x", ["a"], 0), ("y", ["a"], 0)]])
    @test placed.freedom == 0 && isempty(placed.loose_points) && isempty(placed.extra_rules)
    @test close_to(placed.points["c"], (50, 30)) && close_to(placed.points["d"], (0, 30))
    # 이미 정해진 것을 다시 적으면 알려 주고, 어긋나면 그 조건을 알린다.
    @test solve([sized; [("parallel", ["low", "up"]), ("equal", ["left", "right"])]]).extra_rules == [7, 8]
    @test caught_error(() -> solve([sized; [("length", ["up"], 49), ("fixed", ["a"])]])) == ("rule_conflict", "sketch.rules.7")
    # 치수가 그린 크기의 10배나 1/10이어도 뒤집히지 않는다.
    for size in (500, 5)
        @test close_to(solve([square; [("length", ["low"], size), ("length", ["left"], 30), ("fixed", ["a"])]]).points["c"], (1 + size, 32))
    end
    # 끌고 있는 점은 그 자리에 두고 다른 점을 움직인다.
    held = solve_sketch(sketch_of(corners; lines=sides, rules=square); held="c")
    @test all(abs.(held.points["c"] .- (53, 28)) .< 1e-3)
end

@testset "스케치: 조건의 종류마다 손으로 구한 답" begin
    line = [("l", "a", "b")]
    base = [("fixed", ["a"]), ("fixed", ["b"])]
    # 고정한 선 (0, 0)-(10, 0) 옆의 점 p가 있어야 할 자리
    point_after(rules; start=(6.0, 3.0)) = solve_sketch(sketch_of(["a" => (0, 0), "b" => (10, 0), "p" => start]; lines=line, rules=[base; rules])).points["p"]
    @test close_to(point_after([("on", ["p", "l"]), ("distance", ["a", "p"], 4)]), (4, 0))
    @test close_to(point_after([("midpoint", ["p", "l"])]), (5, 0))
    @test close_to(point_after([("distance", ["p", "l"], 2), ("x_distance", ["b", "p"], 3)]), (7, 2))
    @test close_to(point_after([("distance", ["p", "l"], 2), ("x", ["p"], -1)]; start=(6, -3)), (-1, -2))
    @test close_to(point_after([("y_distance", ["a", "p"], 8), ("distance", ["a", "p"], 10)]), (6, 8))
    @test close_to(point_after([("horizontal", ["a", "p"]), ("vertical", ["b", "p"])]), (10, 0))
    second = [("l", "a", "b"), ("m", "a", "p")]
    turned(rules, start) = solve_sketch(sketch_of(["a" => (0, 0), "b" => (10, 0), "p" => start]; lines=second, rules=[base; rules])).points["p"]
    @test close_to(turned([("angle", ["l", "m"], 30), ("length", ["m"], 2)], (3, 1)), (sqrt(3), 1))
    @test close_to(turned([("angle", ["l", "m"], 120), ("length", ["m"], 2)], (1, -3)), (-1, -sqrt(3)))
    @test close_to(turned([("perpendicular", ["l", "m"]), ("equal", ["l", "m"])], (1, -3)), (0, -10))
    @test close_to(turned([("parallel", ["l", "m"]), ("length", ["m"], 3)], (-1, 0.2)), (-3, 0))
    mirrored = solve_sketch(sketch_of(["a" => (0, 0), "b" => (10, 10), "p" => (4, 1), "q" => (2, 5)]; lines=line, rules=[base; [("symmetric", ["p", "q", "l"]), ("fixed", ["p"])]]))
    @test close_to(mirrored.points["q"], (1, 4))
    # 원: 선에 접하고, 다른 원과 바깥이나 안에서 접한다.
    round(rules, center, radius) = solve_sketch(sketch_of(["a" => (0, 0), "b" => (10, 0), "o" => (0, 5), "c" => center]; lines=line, circles=[("big", "o", 5), ("small", "c", radius)],
                                                          rules=[base; [("fixed", ["o"]), ("radius", ["big"], 5)]; rules]))
    outside = round([("tangent", ["small", "l"]), ("tangent", ["big", "small"]), ("diameter", ["small"], 4)], (7, 3), 1.5)
    @test close_to(outside.points["c"], (sqrt(7^2 - 3^2), 2)) && outside.freedom == 0
    inside = round([("tangent", ["big", "small"]), ("radius", ["small"], 2), ("vertical", ["o", "c"])], (1, 7), 1.5)
    @test close_to(inside.points["c"], (0, 8))
    @test round([("equal", ["big", "small"]), ("on", ["c", "big"])], (7, 3), 1).radii["small"] ≈ 5
end

@testset "스케치: 마음대로 만든 모양을 되찾기" begin
    # 답을 아는 모양에서 치수를 재어 조건으로 쓰고, 점을 흩뜨린 뒤 풀어 처음 모양이 되는지 본다.
    # 치수의 조합에 따라 가까이에 다른 답이 있을 수 있다 (300개 가운데 1개). 그때도 모든 조건은 맞아야 한다.
    recovered = 0
    for seed in 1:40
        random = Xoshiro(seed)
        count = rand(random, 4:9)
        names = ["p$(index)" for index in 1:count]
        # 원 둘레에 놓아 점들이 겹치지 않게 한다.
        truth = [(60 + 25 * rand(random)) .* reverse(sincos(2pi * (index + 0.3 * rand(random)) / count)) for index in 1:count]
        lines = [("l$(index)", names[index], names[mod1(index + 1, count)]) for index in 1:count]
        exact = sketch_of(names .=> truth; lines)
        system = NuriCAD.SketchSystem(exact)
        x = NuriCAD.drawn_unknowns(system)
        measured(kind, of) = (kind, of, abs(NuriCAD.measured_value(system, x, NuriCAD.SketchRule(kind, of, 1.0))) * (kind == "angle" ? 1 : system.size_mm))
        rules = Any[("x", ["p1"], truth[1][1]), ("y", ["p1"], truth[1][2])]
        freedom = solve_sketch(sketch_of(names .=> truth; lines, rules)).freedom
        while freedom > 0
            first_index, second_index = shuffle(random, 1:count)[1:2]
            chosen = rand(random, [("length", [lines[first_index][1]]), ("distance", [names[first_index], names[second_index]]), ("distance", [names[first_index], lines[mod1(first_index + 1, count)][1]]),
                                   ("angle", [lines[first_index][1], lines[second_index][1]]), ("x_distance", [names[first_index], names[second_index]])])
            trial = [rules; [measured(chosen...)]]
            solved = solve_sketch(sketch_of(names .=> truth; lines, rules=trial))
            if solved.freedom < freedom && isempty(solved.extra_rules)
                rules, freedom = trial, solved.freedom
            end
        end
        scattered = [place .+ 0.6 .* (randn(random), randn(random)) for place in truth]
        solved = solve_sketch(sketch_of(names .=> scattered; lines, rules))
        recovered += all(all(isapprox.(solved.points[name], place; atol=1e-6)) for (name, place) in zip(names, truth))
        found = sketch_of([name => solved.points[name] for name in names]; lines, rules)
        found_system = NuriCAD.SketchSystem(found)
        values = [abs(NuriCAD.measured_value(found_system, NuriCAD.drawn_unknowns(found_system), rule)) * (rule.kind == "angle" ? 1 : found_system.size_mm) for rule in found.rules]
        @test solved.freedom == 0 && all(isapprox.(values, [abs(rule[3]) for rule in rules]; atol=1e-7))
    end
    @test recovered >= 39
end

const BELT = """
[[feature]]
id = "belt"
type = "extrude"
plane = "xy"
distance = "5 mm"
[feature.sketch]
points = { a = [0, "-10 mm"], b = ["52 mm", "-9 mm"], c = ["50 mm", "14 mm"], d = ["-2 mm", "12 mm"], right = ["49 mm", "1 mm"], left = [0, 0] }
edges = [{ id = "low", from = "a", to = "b" }, { id = "nose", from = "b", to = "c", center = "right" }, { id = "up", from = "c", to = "d" },
         { id = "tail", from = "d", to = "a", center = "left" }, { id = "middle", from = "left", to = "right", helper = true }]
circles = [{ id = "bore", center = "left", radius = "3 mm" }, { id = "pin", center = "right", radius = "2 mm" }]
rules = [{ rule = "tangent", of = ["low", "nose"] }, { rule = "tangent", of = ["nose", "up"] }, { rule = "tangent", of = ["up", "tail"] }, { rule = "tangent", of = ["tail", "low"] },
         { rule = "x", of = ["left"], value = 0 }, { rule = "y", of = ["left"], value = 0 }, { rule = "horizontal", of = ["middle"] }, { rule = "length", of = ["middle"], value = "span" },
         { rule = "radius", of = ["tail"], value = "big" }, { rule = "radius", of = ["nose"], value = "small" }, { rule = "diameter", of = ["bore"], value = "big" }, { rule = "equal", of = ["bore", "pin"] }]
"""
const BELT_SIZES = "span = \"50 mm\"\nbig = \"12 mm\"\nsmall = \"8 mm\""

# 두 원을 감싼 벨트 모양의 넓이: 원호 두 부채꼴과 사다리꼴 둘
function belt_area(span, big, small)
    lean = asin((big - small) / span)
    return big^2 * (pi / 2 + lean) + small^2 * (pi / 2 - lean) + (big + small) * span * cos(lean)
end

@testset "스케치: 모델 파일에서 윤곽까지" begin
    model = NuriCAD.model_from_text(model_text(BELT; parameters=BELT_SIZES))
    sketch = read_sketch(model.features[1]["sketch"], model, "feature.belt.sketch")
    @test solve_sketch(sketch).freedom == 0
    step = plan_model(model).steps[1]
    @test Set(edge["id"] for edge in step["edges"]) == Set(["low", "nose", "up", "tail"])
    @test Set(loop["circle"]["id"] for loop in step["inner"]) == Set(["bore", "pin"])
    outer, _ = only(NuriCAD.sketch_loops(sketch, solve_sketch(sketch)))
    outline = [Tuple(edge["to"]) for edge in outer["edges"]]
    @test sum(NuriCAD.cross2(outline[index], outline[mod1(index + 1, end)]) for index in eachindex(outline)) > 0 # 시계 반대 방향
    changed(from, to) = caught_error(() -> plan_text(model_text(replace(BELT, from => to); parameters=BELT_SIZES)))
    at = "feature.belt.sketch"
    @test changed("{ id = \"up\", from = \"c\", to = \"d\" },", "") == ("no_point", "$(at).rules.2.of")
    @test changed("\"up\", from = \"c\", to = \"d\" }", "\"up\", from = \"c\", to = \"d\", helper = true }") == ("open_profile", "$(at).points.c")
    @test changed("helper = true", "helper = 1") == ("bad_value", "$(at).edges.5.helper")
    @test changed("helper = true", "helper = false") == ("open_profile", "$(at).points.left")
    @test changed("\"nose\", from = \"b\"", "\"nose\", from = \"z\"") == ("no_point", "$(at).edges.2.from")
    @test changed("id = \"pin\"", "id = \"bore\"") == ("duplicate_id", "$(at).circles.2.id")
    @test changed("rule = \"equal\"", "rule = \"same\"") == ("bad_value", "$(at).rules.12.rule")
    @test changed("[\"bore\", \"pin\"]", "[\"bore\", \"low\"]") == ("bad_value", "$(at).rules.12.of")
    @test changed(", value = \"span\"", "") == ("missing_key", "$(at).rules.8.value")
    @test changed("{ id = \"pin\", center = \"right\", radius = \"2 mm\" }", "{ id = \"pin\", center = \"far\", radius = \"2 mm\" }") == ("no_point", "$(at).circles.2.center")
    # 옆에 떨어진 윤곽과, 구멍 안의 윤곽: 바깥 윤곽마다 [id, 구멍의 id...]
    beside = ["o" => (0, 0), "p" => (30, 0), "q" => (33, 0)]
    function loops(circles)
        drawn = sketch_of(beside; circles)
        return [[outer["circle"]["id"]; [hole["circle"]["id"] for hole in holes]] for (outer, holes) in NuriCAD.sketch_loops(drawn, solve_sketch(drawn))]
    end
    @test loops([("one", "o", 10), ("two", "o", 5)]) == [["one", "two"]]
    @test loops([("two", "p", 5), ("one", "o", 10)]) == [["one"], ["two"]]
    @test loops([("one", "o", 10), ("two", "o", 5), ("three", "o", 2)]) == [["one", "two"], ["three"]]
    @test loops([("one", "o", 12), ("two", "p", 9), ("three", "q", 1), ("four", "o", 3)]) == [["one", "four"], ["two", "three"]]
    @test caught_error(() -> loops([]))[1] == "open_profile"
end

@testset "스케치: 각도는 반대 방향을 답으로 삼지 않는다" begin
    turned(x, y) = sketch_of(["a" => (0, 0), "b" => (10, 0), "c" => (8, 5)]; lines=[("base", "a", "b"), ("arm", "a", "c")],
                             rules=[("fixed", ["a"]), ("fixed", ["b"]), ("x", ["c"], x), ("y", ["c"], y), ("angle", ["base", "arm"], 30)])
    @test close_to(solve_sketch(turned(10cosd(30), 5)).points["c"], (10cosd(30), 5))
    # 끝점을 -150도로 보내면 sin(차이)는 0이지만 각도는 30도가 아니다.
    @test caught_error(() -> solve_sketch(turned(-10cosd(30), -5))) == ("rule_conflict", "sketch.rules.5")
end

@testset "스케치: 굽은 윤곽의 안팎과 넓이" begin
    circle(id, center, radius) = NuriCAD.circle_loop(NuriCAD.SketchCircle(id, center, radius, false), (points=Dict("o" => (0.0, 0.0), "p" => (9.86882475082979, 0.6468369480861149)), radii=Dict(id => radius)))
    outer = circle("outer", "o", 10.0)
    @test NuriCAD.loop_area(outer) ≈ 100pi
    # 바깥 원과 0.01 mm 떨어진 작은 구멍과, 중심이 같은 구멍 (현 위의 점)
    @test NuriCAD.is_inside(circle("hole", "p", 0.1).sides[1].from, outer)
    @test NuriCAD.is_inside(circle("hole", "o", 3.0).sides[1].from, outer)
    # 원호가 270도인 부채꼴을 앞으로 가나 거꾸로 가나 안팎이 같고 넓이의 부호만 다르다. 식으로 구한 안팎과 비교한다.
    side(from, to, center=nothing, is_clockwise=false) = NuriCAD.LoopSide(from, to, center, is_clockwise)
    o, a, b = (1.0, 2.0), (4.0, 2.0), (1.0, -1.0)
    forward = NuriCAD.SketchLoop(Dict{String, Any}(), [side(o, a), side(a, b, o), side(b, o)])
    backward = NuriCAD.SketchLoop(Dict{String, Any}(), [side(o, b), side(b, a, o, true), side(a, o)])
    @test NuriCAD.loop_area(forward) ≈ 27pi / 4 && NuriCAD.loop_area(backward) ≈ -27pi / 4
    random = MersenneTwister(7)
    for _ in 1:2000
        point = (o[1] + 8rand(random) - 4, o[2] + 8rand(random) - 4)
        expected = hypot((point .- o)...) < 3 && !(point[1] > o[1] && point[2] < o[2])
        if NuriCAD.is_inside(point, forward) != expected || NuriCAD.is_inside(point, backward) != expected
            @test point == "안팎이 틀렸다"
        end
    end
end
