# 튜토리얼 부품에 필요했던 기능의 시험 (작업 158): 식의 함수, 타원, 두 스케치 잇기, 볼트 머리와 접시머리의 자리.

@testset "치수 식의 함수" begin
    no_names(name) = throw(KeyError(name))
    value(text) = evaluate_expression(text, no_names)
    @test value("10 mm * sin(30)") == Quantity(5, 1)
    @test value("cos(60) + tan(45)") == Quantity(1.5, 0)
    @test value("asin(0.5) + acos(0.5) + atan(1)").value ≈ 135
    @test value("sqrt((3 mm) * (3 mm) + (4 mm) * (4 mm))") == Quantity(5, 1)
    @test value("sqrt(9)") == Quantity(3, 0)
    for text in ("sin(30 mm)", "sqrt(4 mm)", "sqrt(-1)", "asin(2)", "sine(3)", "sin(30")
        @test caught_error(() -> value(text))[1] == "bad_expression"
    end
end

const FRUSTUM_BASE = sketch_feature("low", "plane = \"xy\"")
const FRUSTUM = FRUSTUM_BASE * sketch_feature("high", "plane = \"xy\"\noffset = \"12 mm\"";
                                               table=replace(SQUARE, "40 mm" => "20 mm", "30 mm" => "15 mm")) *
                other_feature("cone", "loft", "profiles = [\"low\", \"high\"]")
block_hole(keys; id="h") = other_feature(id, "hole", "face = \"body.end\"\nat = [[\"20 mm\", \"15 mm\"]]\ndiameter = \"6 mm\"\n$(keys)")
const QUARTER_ELLIPSE = """
[[feature]]
id = "body"
type = "extrude"
plane = "xy"
distance = "5 mm"
lines = [{id = "low", to = ["20 mm", 0]}, {id = "bow", to = [0, "10 mm"], ellipse = [0, 0]}, {id = "left", to = [0, 0]}]"""

const WHOLE_ELLIPSE = """
[[feature]]
id = "body"
type = "extrude"
plane = "xy"
distance = "5 mm"
ellipse = {center = ["3 mm", "4 mm"], size = ["40 mm", "20 mm"]}"""

@testset "잇기, 타원, 머리 자리의 계획과 오류" begin
    code_and_place(features) = caught_error(() -> plan_text(model_text(features)))
    @test [section["sketch"] for section in plan_text(model_text(FRUSTUM)).steps[end]["sections"]] == ["low", "high"]
    loft(profiles) = FRUSTUM_BASE * other_feature("cone", "loft", "profiles = $(profiles)")
    @test code_and_place(loft("[\"low\"]")) == ("bad_value", "feature.cone.profiles")
    @test code_and_place(loft("[\"low\", \"low\"]")) == ("bad_value", "feature.cone.profiles")
    @test code_and_place(BLOCK * loft("[\"low\", \"body\"]")) == ("bad_source", "feature.cone.profiles")
    round_table = "points = {m = [0, 0]}\ncircles = [{id = \"ring\", center = \"m\", radius = \"5 mm\"}]"
    round_top = FRUSTUM_BASE * sketch_feature("high", "plane = \"xy\"\noffset = \"12 mm\""; table=round_table) *
                other_feature("cone", "loft", "profiles = [\"low\", \"high\"]")
    @test code_and_place(round_top) == ("loft_profile", "feature.cone.profiles")

    @test plan_text(model_text(WHOLE_ELLIPSE)).steps[1]["ellipse"]["radii_mm"] == [20, 10]
    @test plan_text(model_text(QUARTER_ELLIPSE)).steps[1]["edges"][2]["radii_mm"] ≈ [20, 10]
    # 두 끝점이 중심의 양쪽에 있으면 타원이 하나로 정해지지 않는다.
    half = replace(QUARTER_ELLIPSE, "ellipse = [0, 0]" => "ellipse = [\"10 mm\", \"5 mm\"]")
    @test code_and_place(half) == ("bad_arc", "feature.body.lines.2.ellipse")
    @test code_and_place(replace(WHOLE_ELLIPSE, "\"20 mm\"]" => "0]")) == ("not_positive", "feature.body.ellipse.size")

    @test code_and_place(BLOCK * block_hole("counterbore = \"10 mm\"")) == ("missing_key", "feature.h.counterbore_depth")
    @test code_and_place(BLOCK * block_hole("counterbore_depth = \"3 mm\"")) == ("missing_key", "feature.h.counterbore")
    @test code_and_place(BLOCK * block_hole("countersink_angle = 82")) == ("missing_key", "feature.h.countersink")
    @test code_and_place(BLOCK * block_hole("countersink = \"6 mm\"")) == ("bad_value", "feature.h.countersink")
    @test code_and_place(BLOCK * block_hole("countersink = \"9 mm\"\ncountersink_angle = 180")) == ("bad_value", "feature.h.countersink_angle")
    both = "counterbore = \"10 mm\"\ncounterbore_depth = \"3 mm\"\ncountersink = \"9 mm\""
    @test code_and_place(BLOCK * block_hole(both)) == ("bad_value", "feature.h.countersink")
end

if !isempty(get(ENV, "NURI_CAD_PYTHON", ""))
    @testset "형상 엔진: 잇기, 타원, 머리 자리" begin
        mktempdir() do directory
            build(features) = build_model(write_model(directory, features); engine=OpenCascade())
            names(built) = sort(unique(face.name for face in built.faces))

            # 각기둥꼴 공식: V = h (A1 + 4 Am + A2) / 6
            frustum(h, a, b, c, d) = h * (a * b + (a + c) * (b + d) + c * d) / 6
            solid = build(FRUSTUM)
            @test solid.volume_mm3 ≈ frustum(12, 40, 30, 20, 15) rtol = 1e-9
            @test names(solid) == ["cone.end", "cone.side.left", "cone.side.low", "cone.side.right", "cone.side.up", "cone.start"]
            cut = build(BLOCK * replace(FRUSTUM, "type = \"loft\"" => "type = \"loft\"\noperation = \"cut\""))
            @test cut.volume_mm3 ≈ 40 * 30 * 20 - frustum(12, 40, 30, 20, 15) rtol = 1e-9

            @test build(WHOLE_ELLIPSE).volume_mm3 ≈ pi * 20 * 10 * 5 rtol = 1e-6
            quarter = build(QUARTER_ELLIPSE)
            @test quarter.volume_mm3 ≈ pi * 20 * 10 * 5 / 4 rtol = 1e-6
            @test "body.side.bow" in names(quarter)

            through = pi * 3^2 * 20
            seat = build(BLOCK * block_hole("counterbore = \"10 mm\"\ncounterbore_depth = \"4 mm\""))
            @test seat.volume_mm3 ≈ 24000 - through - pi * (5^2 - 3^2) * 4 rtol = 1e-9
            @test ["h.1.seat", "h.1.seat_floor", "h.1.wall"] ⊆ names(seat)
            # 원뿔대의 깊이는 (R - r) / tan(각 / 2)이다.
            for angle in (90, 82)
                deep = 3 / tand(angle / 2)
                sink = build(BLOCK * block_hole("countersink = \"12 mm\"\ncountersink_angle = $(angle)"))
                @test sink.volume_mm3 ≈ 24000 - through - (pi * deep / 3 * (6^2 + 6 * 3 + 3^2) - pi * 3^2 * deep) rtol = 1e-9
                @test ["h.1.sink", "h.1.wall"] ⊆ names(sink)
            end
        end
    end

    @testset "형상 엔진: 접힌 껍질은 쓰지 않는다" begin
        # 이은 입체의 껍질에서 엔진이 넓이가 음수인 면을 만든다. 조용히 틀린 부피를 주지 않아야 한다.
        example = read(joinpath(@__DIR__, "../../../examples/cad/tutorials/paste_sleeve.toml"), String)
        outside = first(split(example, "[[feature]]\nid = \"bottom_in\""))
        @test outside != example
        shell = other_feature("hollow", "shell", "open = [\"cone.end\", \"collar.end\"]\nthickness = \"wall\"")
        mktempdir() do directory
            path = joinpath(directory, "sleeve.toml")
            write(path, outside * shell)
            @test caught_error(() -> build_model(path; engine=OpenCascade())) == ("invalid_shape", "feature.hollow")
            @test !isfile(joinpath(directory, "sleeve.step"))
        end
    end
end
