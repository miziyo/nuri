# NuriCAD의 시험. 식, 모델 파일, 만드는 순서는 형상 엔진 없이 검사한다.
# 엔진 시험은 환경 변수 NURI_CAD_PYTHON이 있을 때만 돈다 (docs/cad.md).
using NuriCAD
using Test

# 오류의 종류와 자리를 돌려준다.
function caught_error(action)
    try
        action()
    catch error
        if error isa ModelError
            return (error.code, error.where)
        end
        rethrow()
    end
    return ("no error", "")
end

model_text(features; parameters="") = "[model]\nname = \"part\"\n[parameters]\n$(parameters)\n$(features)"
const BLOCK = """
[[feature]]
id = "body"
type = "extrude"
plane = "xy"
rectangle = { corner = [0, 0], size = ["40 mm", "30 mm"] }
distance = "20 mm"
"""

plan_text(text) = plan_model(NuriCAD.model_from_text(text))

function write_model(directory, features; parameters="")
    path = joinpath(directory, "part.toml")
    write(path, model_text(features; parameters=parameters))
    return path
end

@testset "치수 식" begin
    no_names(name) = throw(KeyError(name))
    value(text) = evaluate_expression(text, no_names)
    @test value("80 mm") == Quantity(80, 1)
    @test value("2 in") == Quantity(50.8, 1)
    @test value("1.5cm + 5 mm") == Quantity(20, 1)
    @test value("2 * (10 mm - 4 mm) / 3") == Quantity(4, 1)
    @test value("-3 mm - -5 mm") == Quantity(2, 1)
    @test value("10 mm - 2 mm - 3 mm") == Quantity(5, 1)
    @test value("12 mm / 2 / 3") == Quantity(2, 1)
    @test value("20 mm / 5 mm") == Quantity(4, 0)
    @test value("1e1 mm") == Quantity(10, 1)
    for text in ("3 mm + 2", "3 mm +", "(3 mm", "3 mm)", "3 3", "1 / 0", "", "3 mm; exit()", "\$x")
        @test caught_error(() -> value(text))[1] == "bad_expression"
    end
    parameters = evaluate_parameters(Dict("a" => "2 * b", "b" => "c + 1 mm", "c" => "4 mm", "count" => 3))
    @test parameters["a"] == Quantity(10, 1)
    @test parameters["count"] == Quantity(3, 0)
    @test caught_error(() -> evaluate_parameters(Dict("a" => "b", "b" => "a")))[1] == "parameter_loop"
    @test caught_error(() -> evaluate_parameters(Dict("a" => "c * 2"))) == ("unknown_parameter", "parameters.a")
    @test caught_error(() -> evaluate_parameters(Dict("mm" => "3 mm"))) == ("bad_name", "parameters.mm")
end

@testset "만드는 순서" begin
    plan = plan_text(model_text(BLOCK))
    step = plan.steps[1]
    @test step["operation"] == "new"
    @test step["distance_mm"] == 20
    @test [edge["id"] for edge in step["edges"]] == ["bottom", "right", "top", "left"]
    @test step["edges"][2]["to"] == [40, 30]
    hole = "[[feature]]\nid = \"pin\"\ntype = \"hole\"\nface = \"body.end\"\nat = [[\"w / 2\", 0]]\ndiameter = \"w\"\n"
    plan = plan_text(model_text(BLOCK * hole; parameters="w = \"6 mm\""))
    @test plan.steps[2]["centers_mm"] == [[3, 0]]
    @test plan.steps[2]["radius_mm"] == 3
    @test plan.steps[2]["through"]
end

@testset "모델 파일의 오류" begin
    changed(from, to) = replace(BLOCK, from => to)
    code_and_place(features) = caught_error(() -> plan_text(model_text(features)))
    @test code_and_place(changed("distance =", "distanse =")) == ("unknown_key", "feature.body.distanse")
    @test code_and_place(changed("distance = \"20 mm\"", "")) == ("missing_key", "feature.body.distance")
    @test code_and_place(changed("\"20 mm\"", "20")) == ("missing_unit", "feature.body.distance")
    @test code_and_place(changed("\"20 mm\"", "\"-20 mm\"")) == ("not_positive", "feature.body.distance")
    @test code_and_place(changed("\"20 mm\"", "\"through\"")) == ("bad_value", "feature.body.distance")
    @test code_and_place(changed("\"20 mm\"", "\"depth\"")) == ("unknown_parameter", "feature.body.distance")
    @test code_and_place(changed("extrude", "extrued")) == ("unknown_feature_type", "feature.body.type")
    @test code_and_place(changed("\"xy\"", "\"zx\"")) == ("bad_value", "feature.body.plane")
    @test code_and_place(changed("plane = \"xy\"", "face = \"a\"")) == ("first_feature", "feature.body.face")
    @test code_and_place(changed("\"body\"", "\"body one\""))[1] == "bad_name"
    @test code_and_place(BLOCK * BLOCK) == ("duplicate_id", "feature.2.id")
    @test code_and_place(BLOCK * "[[feature]]\nid = \"r\"\ntype = \"fillet\"\nradius = \"1 mm\"\n") == ("missing_key", "feature.r.between")
    @test !has_shape(NuriCAD.model_from_text(model_text("")))
    @test caught_error(() -> plan_text("[model\n"))[1] == "bad_toml"
    @test caught_error(() -> read_model("no_such_file.toml"))[1] == "no_file"
end

@testset "회전, 껍질, 되풀이, 거울의 오류" begin
    code_and_place(features) = caught_error(() -> plan_text(model_text(BLOCK * features)))
    feature(id, type, keys) = "[[feature]]\nid = \"$(id)\"\ntype = \"$(type)\"\n$(keys)\n"
    ring(keys) = feature("ring", "revolve", "plane = \"xz\"\ncircle = {center = [\"9 mm\", 0], diameter = \"2 mm\"}\n" * keys)
    @test code_and_place(ring("axis = \"y\"")) == ("bad_value", "feature.ring.axis")
    @test code_and_place(ring("axis = \"z\"\nangle = 400")) == ("bad_value", "feature.ring.angle")
    @test code_and_place(ring("axis = \"z\"\nangle = \"90 mm\"")) == ("bad_value", "feature.ring.angle")
    copies(keys) = feature("copies", "pattern", keys)
    @test code_and_place(copies("features = [\"body\"]\ncount = 1\naxis = \"z\"")) == ("bad_value", "feature.copies.count")
    @test code_and_place(copies("features = [\"body\"]\ncount = 2.5\naxis = \"z\"")) == ("bad_value", "feature.copies.count")
    @test code_and_place(copies("features = [\"body\"]\ncount = 2")) == ("pattern_kind", "feature.copies.move")
    @test code_and_place(copies("features = [\"body\"]\ncount = 2\nmove = [0, 0, 0]")) == ("bad_value", "feature.copies.move")
    @test code_and_place(copies("features = [\"body\"]\ncount = 5\naxis = \"z\"\nangle = 90")) == ("bad_value", "feature.copies.angle")
    @test code_and_place(copies("features = [\"pin\"]\ncount = 2\naxis = \"z\"")) == ("no_feature", "feature.copies.features")
    @test code_and_place(copies("features = [\"copies\"]\ncount = 2\naxis = \"z\"")) == ("no_feature", "feature.copies.features")
    rounding = feature("soft", "fillet", "around = [\"body.end\"]\nradius = \"1 mm\"")
    @test code_and_place(rounding * feature("image", "mirror", "plane = \"yz\"\nfeatures = [\"soft\"]")) == ("bad_source", "feature.image.features")
    @test code_and_place(feature("image", "mirror", "plane = \"zy\"")) == ("bad_value", "feature.image.plane")
    @test code_and_place(feature("hollow", "shell", "open = []\nthickness = \"1 mm\"")) == ("bad_value", "feature.hollow.open")
    plan = plan_text(model_text(BLOCK * copies("features = [\"body\"]\ncount = \"n\"\naxis = \"z\""); parameters="n = 4"))
    @test plan.steps[2]["angle_deg"] == 90
end

@testset "STEP 가져오기의 오류" begin
    code_and_place(features) = caught_error(() -> plan_text(model_text(features)))
    feature(id, type, keys) = "[[feature]]\nid = \"$(id)\"\ntype = \"$(type)\"\n$(keys)\n"
    @test code_and_place(feature("part", "import", "step = \"no_such_file.step\"")) == ("no_file", "feature.part.step")
    @test code_and_place(feature("part", "import", "step = \"part.stl\"")) == ("bad_value", "feature.part.step")
    @test code_and_place(BLOCK * feature("part", "import", "step = \"part.step\"")) == ("import_first", "feature.part")
    @test code_and_place(BLOCK * feature("close", "remove", "faces = []")) == ("bad_value", "feature.close.faces")
    @test code_and_place(feature("close", "remove", "faces = [\"part.1\"]")) == ("first_feature", "feature.close")
end

const SQUARE = """
points = {a = [0, 0], b = ["40 mm", 0], c = ["40 mm", "30 mm"], d = [0, "30 mm"]}
edges = [{id = "low", from = "a", to = "b"}, {id = "right", from = "b", to = "c"}, {id = "up", from = "c", to = "d"}, {id = "left", from = "d", to = "a"}]"""
sketch_feature(id, place; table=SQUARE) = "[[feature]]\nid = \"$(id)\"\ntype = \"sketch\"\n$(place)\n[feature.sketch]\n$(table)\n"
other_feature(id, type, keys) = "[[feature]]\nid = \"$(id)\"\ntype = \"$(type)\"\n$(keys)\n"

@testset "스케치 작업, 끄기, 돌아가기" begin
    model(features; header="") = NuriCAD.model_from_text("[model]\nname = \"part\"\n$(header)\n$(features)")
    code_and_place(features; header="") = caught_error(() -> plan_model(model(features; header=header)))
    drawn = sketch_feature("base", "plane = \"xy\"\noffset = \"2 mm\"")
    body = other_feature("body", "extrude", "profile = \"base\"\ndistance = \"20 mm\"")
    pin = other_feature("pin", "hole", "face = \"body.end\"\nat = [[0, 0]]\ndiameter = \"4 mm\"")
    # 빈 모델과 스케치만 있는 모델은 입체가 없다. 오류는 아니다.
    @test isempty(plan_model(model("")).steps)
    @test !has_shape(model(drawn))
    steps = plan_model(model(drawn * body * pin)).steps
    @test steps[2]["operation"] == "new"
    @test steps[2]["sketch"] == "base"
    @test length(steps[2]["edges"]) == 4
    # 끈 작업과, 돌아간 자리보다 뒤의 작업은 만들지 않는다.
    off = replace(pin, "type" => "off = true\ntype")
    @test [step["id"] for step in plan_model(model(drawn * body * off)).steps] == ["base", "body"]
    @test [step["id"] for step in plan_model(model(drawn * body * pin; header="until = \"body\"")).steps] == ["base", "body"]
    @test !has_shape(model(drawn * body; header="until = \"base\""))
    @test code_and_place(drawn * body; header="until = \"gone\"") == ("no_feature", "model.until")
    @test code_and_place(replace(drawn, "type =" => "off = true\ntype =") * body) == ("no_feature", "feature.body.profile")
    @test code_and_place(body * drawn) == ("no_feature", "feature.body.profile")
    @test code_and_place(drawn * replace(body, "distance" => "plane = \"xy\"\ndistance")) == ("profile", "feature.body.plane")
    @test code_and_place(drawn * body * other_feature("more", "extrude", "profile = \"body\"\ndistance = \"1 mm\"")) == ("bad_source", "feature.more.profile")
    # 닫히지 않은 스케치도 저장할 수 있다. 쓰는 작업에서 오류가 난다.
    open_sketch = sketch_feature("base", "plane = \"xy\""; table="points = {a = [0, 0], b = [\"9 mm\", 0]}\nedges = [{id = \"low\", from = \"a\", to = \"b\"}]\n")
    @test code_and_place(open_sketch) == ("no error", "")
    @test code_and_place(open_sketch * body)[1] == "open_profile"
    # 기대는 작업: 스케치 → 돌출 → 구멍 → 되풀이
    row = other_feature("row", "pattern", "features = [\"pin\"]\ncount = 2\nmove = [\"5 mm\", 0, 0]")
    features = model(drawn * body * pin * row).features
    @test feature_users(features, "base") == ["body", "pin", "row"]
    @test feature_users(features, "pin") == ["row"]
    @test isempty(feature_users(features, "row"))
end

@testset "면 위의 가로와 세로" begin
    @test face_axes((0, 0, -1)) == ((1, 0, 0), (0, 1, 0))
    @test face_axes((0, 1, 0)) == ((1, 0, 0), (0, 0, 1))
    @test face_axes((1, 0, 0)) == ((0, 1, 0), (0, 0, 1))
    # 법선이 x와 z의 가운데인 면: 가로는 y, 세로는 위로 올라가며 뒤로 물러난다.
    across, up = face_axes((1 / sqrt(2), 0, 1 / sqrt(2)))
    @test all(across .≈ (0, 1, 0))
    @test all(up .≈ (-1 / sqrt(2), 0, 1 / sqrt(2)))
end

@testset "작업 안내" begin
    for feature_type in feature_types()
        text = feature_description(feature_type.name)
        @test all(key -> occursin(key.name, text), feature_type.keys)
        @test all(key -> (key.kind in ("choice", "depth")) == !isempty(key.choices), feature_type.keys)
    end
    @test caught_error(() -> feature_description("swirl"))[1] == "unknown_feature_type"
    @test caught_error(() -> find_cad_python("no_such_python"))[1] == "no_engine"
end

include("sketch_tests.jl")

if isempty(get(ENV, "NURI_CAD_PYTHON", ""))
    println("NuriCAD engine tests not run: NURI_CAD_PYTHON is not set (docs/cad.md)")
else
    @testset "형상 엔진: 스케치" begin
        mktempdir() do directory
            belt(change=identity; sizes=BELT_SIZES) = build_model(write_model(directory, change(BELT); parameters=sizes))
            for (span, big, small) in ((50, 12, 8), (90, 10, 25), (40, 9, 9))
                build = belt(; sizes="span = \"$(span) mm\"\nbig = \"$(big) mm\"\nsmall = \"$(small) mm\"")
                @test build.volume_mm3 ≈ 5 * (belt_area(span, big, small) - 2pi * (big / 2)^2) rtol = 1e-9
                @test Set(face.name for face in build.faces) == Set(["belt.start", "belt.end", ("belt.side.$(id)" for id in ("low", "nose", "up", "tail", "bore", "pin"))...])
            end
            # 다른 평면에 그리고, 반대로 밀고, 돌린다. 안쪽 윤곽은 여전히 구멍이다.
            area = belt_area(50, 12, 8) - 2pi * 6^2
            for plane in ("xz", "yz")
                @test belt(text -> replace(text, "\"xy\"" => "\"$(plane)\"\ndirection = \"negative\"")).volume_mm3 ≈ 5 * area rtol = 1e-9
            end
            ring = belt(text -> replace(text, "\"extrude\"" => "\"revolve\"", "distance = \"5 mm\"" => "axis = \"x\"\naxis_at = \"-30 mm\""))
            @test ring.volume_mm3 ≈ 2pi * 30 * area rtol = 1e-9
            # 변으로 된 네모 구멍
            square = """
                [[feature]]
                id = "frame"
                type = "extrude"
                plane = "xy"
                distance = "2 mm"
                [feature.sketch]
                points = { o = [0, 0], a = ["-5 mm", "-5 mm"], b = ["5 mm", "-5 mm"], c = ["5 mm", "5 mm"], d = ["-5 mm", "5 mm"] }
                edges = [{ id = "s1", from = "a", to = "b" }, { id = "s2", from = "c", to = "b" }, { id = "s3", from = "c", to = "d" }, { id = "s4", from = "d", to = "a" }]
                circles = [{ id = "rim", center = "o", radius = "10 mm" }]
                """
            frame = build_model(write_model(directory, square))
            @test frame.volume_mm3 ≈ 2 * (100pi - 100) rtol = 1e-9
            center = only(face.center_mm for face in frame.faces if face.name == "frame.side.s2")
            @test all(isapprox.(center, (5, 0, 1); atol=1e-9))
            crossing = replace(square, "\"-5 mm\", \"-5 mm\"" => "\"-15 mm\", \"-5 mm\"")
            @test caught_error(() -> build_model(write_model(directory, crossing)))[1] in ("bad_profile", "many_outlines")
        end
    end

    @testset "형상 엔진" begin
        mktempdir() do directory
            engine = OpenCascade()
            build(features) = build_model(write_model(directory, features); engine=engine)
            code_and_place(features) = caught_error(() -> build(features))
            step_path = joinpath(directory, "part.step")
            block = build(BLOCK)
            @test block.volume_mm3 ≈ 40 * 30 * 20
            @test all(isapprox.(block.upper_mm .- block.lower_mm, (40, 30, 20); atol=1e-5))
            first_file = read(step_path)

            # 실패하면 앞의 STEP이 그대로 남고, 실패한 작업의 자리를 알려 준다.
            fillet(radius) = "[[feature]]\nid = \"r\"\ntype = \"fillet\"\nbetween = [[\"body.side.right\", \"body.end\"]]\nradius = \"$(radius) mm\"\n"
            @test code_and_place(BLOCK * fillet(50)) == ("fillet_failed", "feature.r")
            hole(face, center) = "[[feature]]\nid = \"h\"\ntype = \"hole\"\nface = \"$(face)\"\nat = [$(center)]\ndiameter = \"4 mm\"\n"
            @test code_and_place(BLOCK * hole("body.top", "[0, 0]")) == ("no_face", "feature.h.face")
            @test code_and_place(BLOCK * hole("body.end", "[\"90 mm\", 0]")) == ("no_effect", "feature.h.at.1")
            opposite = replace(fillet(2), "body.side.right" => "body.start")
            @test code_and_place(BLOCK * opposite) == ("no_edge", "feature.r.between.1")
            crossing = """
            [[feature]]
            id = "body"
            type = "extrude"
            plane = "xy"
            distance = "5 mm"
            lines = [{id = "a", to = ["10 mm", "10 mm"]}, {id = "b", to = ["10 mm", 0]}, {id = "c", to = [0, "10 mm"]}, {id = "d", to = [0, 0]}]
            """
            @test code_and_place(crossing) == ("bad_profile", "feature.body")
            @test read(step_path) == first_file
            @test sort(readdir(directory)) == ["part.step", "part.toml"]

            # 홈이 부품을 둘로 자르면 경고한다. 나뉜 면은 같은 이름을 쓴다.
            cut = "[[feature]]\nid = \"cut\"\ntype = \"extrude\"\noperation = \"cut\"\nplane = \"xy\"\ndirection = \"both\"\ndistance = \"through\"\n" *
                  "rectangle = {corner = [\"18 mm\", \"-1 mm\"], size = [\"4 mm\", \"40 mm\"]}\n"
            halves = build(BLOCK * cut)
            @test halves.volume_mm3 ≈ 36 * 30 * 20
            @test length(halves.warnings) == 1
            @test count(face -> face.name == "body.end", halves.faces) == 2

            # 여섯 방향의 면에서 구멍은 모두 안쪽으로 파인다: V = 40·30·20 − π·2²·5
            for (face, center) in (("body.start", "[\"9 mm\", \"8 mm\"]"), ("body.end", "[\"9 mm\", \"8 mm\"]"),
                                   ("body.side.bottom", "[\"9 mm\", \"8 mm\"]"), ("body.side.top", "[\"9 mm\", \"8 mm\"]"),
                                   ("body.side.left", "[\"9 mm\", \"8 mm\"]"), ("body.side.right", "[\"9 mm\", \"8 mm\"]"))
                drilled = build(BLOCK * hole(face, center) * "depth = \"5 mm\"\n")
                @test drilled.volume_mm3 ≈ 24000 - pi * 4 * 5
                @test count(entry -> startswith(entry.name, "h.1."), drilled.faces) == 2
            end
        end
    end
end

if !isempty(get(ENV, "NURI_CAD_PYTHON", ""))
    @testset "회전, 껍질, 되풀이, 거울" begin
        mktempdir() do directory
            engine = OpenCascade()
            build(features; first=BLOCK) = build_model(write_model(directory, first * features); engine=engine)
            code_and_place(features; first=BLOCK) = caught_error(() -> build(features; first=first))
            feature(id, type, keys) = "[[feature]]\nid = \"$(id)\"\ntype = \"$(type)\"\n$(keys)\n"
            center(built, name) = only(filter(face -> face.name == name, built.faces)).center_mm
            names(built) = sort([face.name for face in built.faces])

            # 반지름 10 ~ 20, 높이 5인 고리: V = π (20² − 10²) 5 · 각도 / 360
            section = "plane = \"xz\"\naxis = \"z\"\nrectangle = {corner = [\"10 mm\", 0], size = [\"10 mm\", \"5 mm\"]}\n"
            whole = build(""; first=feature("ring", "revolve", section))
            @test whole.volume_mm3 ≈ pi * 300 * 5
            @test names(whole) == ["ring.side.bottom", "ring.side.left", "ring.side.right", "ring.side.top"]
            @test center(whole, "ring.side.top")[3] ≈ 5
            @test abs(center(whole, "ring.side.bottom")[3]) < 1e-9
            # 오른손 방향으로 90도: 끝 면의 중심은 (0, 15, 2.5)
            quarter = build(""; first=feature("ring", "revolve", section * "angle = 90"))
            @test quarter.volume_mm3 ≈ pi * 300 * 5 / 4
            @test all(isapprox.(center(quarter, "ring.start"), (15, 0, 2.5); atol=1e-9))
            @test all(isapprox.(center(quarter, "ring.end"), (0, 15, 2.5); atol=1e-9))
            negative = build(""; first=feature("ring", "revolve", section * "angle = 90\ndirection = \"negative\""))
            @test all(isapprox.(center(negative, "ring.end"), (0, -15, 2.5); atol=1e-9))
            both = build(""; first=feature("ring", "revolve", section * "angle = 90\ndirection = \"both\""))
            @test all(isapprox.(center(both, "ring.end"), (15 / sqrt(2), 15 / sqrt(2), 2.5); atol=1e-9))
            # 회전축에 닿는 반원은 구가 된다. 축 위의 선은 면을 만들지 않는다.
            half_disk = "plane = \"xy\"\naxis = \"y\"\nlines = [{id = \"arc\", to = [0, \"6 mm\"], through = [\"6 mm\", 0]}, {id = \"line\", to = [0, \"-6 mm\"]}]\n"
            ball = build(""; first=feature("ball", "revolve", half_disk))
            @test ball.volume_mm3 ≈ 4 / 3 * pi * 6^3
            @test names(ball) == ["ball.side.arc"]
            # 윤곽이 회전축에 닿는 1/4 원기둥: 축 위의 선 (left)의 이름이 끝 면에 붙지 않는다.
            touching = replace(section, "\"10 mm\", 0" => "0, 0")
            wedge = build(""; first=feature("ring", "revolve", touching * "angle = 90"))
            @test wedge.volume_mm3 ≈ pi * 100 * 5 / 4
            @test names(wedge) == ["ring.end", "ring.side.bottom", "ring.side.right", "ring.side.top", "ring.start"]
            disk = build(""; first=feature("ring", "revolve", touching))
            @test names(disk) == ["ring.side.bottom", "ring.side.right", "ring.side.top"]
            crossing = replace(section, "\"10 mm\", 0" => "\"-2 mm\", 0")
            @test code_and_place(""; first=feature("ring", "revolve", crossing)) == ("crosses_axis", "feature.ring.axis_at")
            # 블록의 위쪽에 회전으로 홈을 판다: 반지름 5, 깊이 4
            groove = feature("pocket", "revolve", "operation = \"cut\"\nplane = \"xz\"\noffset = \"15 mm\"\naxis = \"z\"\naxis_at = \"20 mm\"\n" *
                             "rectangle = {corner = [\"20 mm\", \"16 mm\"], size = [\"5 mm\", \"4 mm\"]}")
            @test build(groove).volume_mm3 ≈ 24000 - pi * 25 * 4

            # 껍질: 바깥 40 × 30 × 20, 벽 2, 위와 오른쪽을 연다. 안쪽 바닥은 x = 2 ~ 40
            hollow(open, wall) = feature("hollow", "shell", "open = [$(open)]\nthickness = \"$(wall) mm\"")
            box = build(hollow("\"body.end\", \"body.side.right\"", 2))
            @test box.volume_mm3 ≈ 24000 - 38 * 26 * 18
            @test all(isapprox.(center(box, "hollow.inner.body.start"), (21, 15, 2); atol=1e-9))
            @test count(face -> face.name == "hollow.rim", box.faces) >= 1
            @test code_and_place(hollow("\"body.end\"", 16)) == ("shell_failed", "feature.hollow.thickness")
            @test code_and_place(hollow("\"body.top\"", 2)) == ("no_face", "feature.hollow.open")

            # 되풀이: 구멍 셋. 부품을 벗어난 복사는 오류다.
            pin = feature("pin", "hole", "face = \"body.end\"\nat = [[\"8 mm\", \"15 mm\"]]\ndiameter = \"4 mm\"")
            row(count) = feature("row", "pattern", "features = [\"pin\"]\nmove = [\"12 mm\", 0, 0]\ncount = $(count)")
            holes = build(pin * row(3))
            @test holes.volume_mm3 ≈ 24000 - 3 * pi * 4 * 20
            @test all(isapprox.(center(holes, "row.3.pin.1.wall"), (32, 15, 10); atol=1e-9))
            @test code_and_place(pin * row(5)) == ("no_effect", "feature.row.features")
            # 되풀이한 것을 다시 비춘다.
            image = feature("image", "mirror", "plane = \"xz\"\noffset = \"10 mm\"\nfeatures = [\"pin\", \"row\"]")
            @test all(isapprox.(center(build(pin * row(2) * image), "image.row.2.pin.1.wall"), (20, 5, 10); atol=1e-9))

            # 전체 거울: 맞닿은 면은 사라지고, 비춘 면은 새 이름을 쓴다. 비춘 면에도 구멍을 바깥에서 안으로 판다.
            whole_image = feature("image", "mirror", "plane = \"yz\"")
            doubled = build(pin * whole_image)
            @test doubled.volume_mm3 ≈ 2 * (24000 - pi * 4 * 20)
            @test "body.side.left" ∉ names(doubled)
            @test all(isapprox.(center(doubled, "image.body.side.right"), (-40, 15, 10); atol=1e-9))
            drill = feature("drill", "hole", "face = \"image.body.side.right\"\nat = [[\"15 mm\", \"10 mm\"]]\ndiameter = \"4 mm\"\ndepth = \"5 mm\"")
            @test build(pin * whole_image * drill).volume_mm3 ≈ 2 * (24000 - pi * 4 * 20) - pi * 4 * 5
            @test code_and_place(feature("image", "mirror", "plane = \"yz\"\noffset = \"20 mm\"")) == ("no_effect", "feature.image.plane")
        end
    end
end

if !isempty(get(ENV, "NURI_CAD_PYTHON", ""))
    @testset "STEP 가져와 고치기" begin
        mktempdir() do directory
            engine = OpenCascade()
            examples = joinpath(dirname(dirname(dirname(@__DIR__))), "examples", "step")
            feature(id, type, keys) = "[[feature]]\nid = \"$(id)\"\ntype = \"$(type)\"\n$(keys)\n"
            function build(source, features="")
                imported = feature("part", "import", "step = $(repr(source))")
                return build_model(write_model(directory, imported * features); engine=engine, find_file=(path, where) -> path)
            end
            # 판 100 × 60 × 10, 지름 8인 구멍이 (−20, 5)에 있다.
            plate = joinpath(examples, "plate_hole.step")
            whole = 100 * 60 * 10
            old_hole = pi * 8^2 * 10
            untouched = build(plate)
            @test untouched.volume_mm3 ≈ whole - old_hole
            # 면 번호는 Nuri가 STEP에서 읽는 번호와 같다.
            @test [face.name for face in untouched.faces] == ["part.$(number)" for number in 1:7]
            drill = feature("h", "hole", "face = \"part.3\"\nat = [[\"20 mm\", \"5 mm\"]]\ndiameter = \"10 mm\"")
            @test build(plate, drill).volume_mm3 ≈ whole - old_hole - pi * 5^2 * 10
            pad = feature("pad", "extrude", "face = \"part.3\"\ncircle = {center = [\"20 mm\", \"5 mm\"], diameter = \"10 mm\"}\ndistance = \"4 mm\"")
            @test build(plate, pad).volume_mm3 ≈ whole - old_hole + pi * 5^2 * 4

            # 면 지우기: 가져온 구멍과 새로 뚫은 구멍을 메운다.
            closing(faces) = feature("close", "remove", "faces = $(faces)")
            closed = build(plate, drill * closing(["part.7", "h.1.wall"]))
            @test closed.volume_mm3 ≈ whole
            @test length(closed.faces) == 6
            @test caught_error(() -> build(plate, closing(["part.1"]))) == ("remove_failed", "feature.close.faces")
            @test caught_error(() -> build(plate, closing(["part.8"]))) == ("no_face", "feature.close.faces")

            # 같은 부품이 여러 번 놓인 조립품에서도 면마다 이름이 다르다.
            geometry_data = joinpath(dirname(dirname(@__DIR__)), "NuriGeometry", "test", "data")
            assembly = build(joinpath(geometry_data, "assembly.step"))
            @test allunique([face.name for face in assembly.faces])

            # 입체가 아니라 면의 묶음으로 적힌 STEP도 닫혀 있으면 입체로 만든다.
            surfaces = replace(read(plate, String), r"MANIFOLD_SOLID_BREP\('([^']*)',(#\d+)\)" => s"SHELL_BASED_SURFACE_MODEL('\1',(\2))",
                               "ADVANCED_BREP_SHAPE_REPRESENTATION" => "MANIFOLD_SURFACE_SHAPE_REPRESENTATION")
            surface_path = joinpath(directory, "surfaces.step")
            write(surface_path, surfaces)
            @test build(surface_path).volume_mm3 ≈ whole - old_hole

            # 엔진과 Nuri가 다르게 읽는 파일은 고치지 않는다 (엔진은 거울에 비춘 둘째 입체를 읽지 못한다).
            mirrored = joinpath(geometry_data, "mirrored_pair.step")
            @test caught_error(() -> build(mirrored)) == ("import_differs", "feature.part.step")

            # 결과가 원본을 덮어쓰지 않는다.
            own = joinpath(directory, "part.step")
            cp(plate, own; force=true)
            before = read(own)
            @test caught_error(() -> build(own)) == ("overwrites_input", "feature.part.step")
            @test read(own) == before
            write(own, "이것은 STEP이 아니다")
            @test caught_error(() -> build_model(joinpath(directory, "part.toml"); step_path=joinpath(directory, "out.step"),
                                                 engine=engine, find_file=(path, where) -> path)) == ("step_read", "feature.part.step")
        end
    end
end

if !isempty(get(ENV, "NURI_CAD_PYTHON", ""))
    @testset "비스듬한 면" begin
        mktempdir() do directory
            engine = OpenCascade()
            build(features) = build_model(write_model(directory, features); engine=engine)
            feature(id, type, keys) = "[[feature]]\nid = \"$(id)\"\ntype = \"$(type)\"\n$(keys)\n"
            chamfer(side) = feature("c", "chamfer", "between = [[\"$(side)\", \"body.end\"]]\ndistance = \"5 mm\"")
            dot(a, b) = sum(a .* b)
            face_named(built, name) = only(filter(face -> face.name == name, built.faces))
            # 비스듬한 면의 가운데에 구멍과 기둥을 놓고, 부피와 끝 면의 자리를 본다.
            function check_slope(body, side, normal)
                plain = build(body * chamfer(side))
                center = face_named(plain, "c.1.face").center_mm
                across, up = face_axes(normal)
                a, b = dot(center, across), dot(center, up)
                drill = feature("h", "hole", "face = \"c.1.face\"\nat = [[\"$(a) mm\", \"$(b) mm\"]]\ndiameter = \"2 mm\"\ndepth = \"3 mm\"")
                drilled = build(body * chamfer(side) * drill)
                @test drilled.volume_mm3 ≈ plain.volume_mm3 - pi * 3
                @test all(isapprox.(face_named(drilled, "h.1.floor").center_mm, center .- 3 .* normal; atol=1e-9))
                # 가로 6, 세로 2인 기둥. 오른쪽 변의 면은 가로 방향으로 3만큼 떨어져 있다.
                rectangle = "rectangle = {corner = [\"$(a - 3) mm\", \"$(b - 1) mm\"], size = [\"6 mm\", \"2 mm\"]}"
                post = build(body * chamfer(side) * feature("post", "extrude", "face = \"c.1.face\"\ndistance = \"4 mm\"\n$(rectangle)"))
                @test post.volume_mm3 ≈ plain.volume_mm3 + 6 * 2 * 4
                @test all(isapprox.(face_named(post, "post.side.right").center_mm, center .+ 3 .* across .+ 2 .* normal; atol=1e-9))
                @test all(isapprox.(face_named(post, "post.side.top").center_mm, center .+ up .+ 2 .* normal; atol=1e-9))
            end
            check_slope(BLOCK, "body.side.right", (1, 0, 1) ./ sqrt(2))
            check_slope(BLOCK, "body.side.left", (-1, 0, 1) ./ sqrt(2))
            check_slope(BLOCK, "body.side.bottom", (0, -1, 1) ./ sqrt(2))
            # 세 축 어느 것에도 나란하지 않은 면: 빗변의 바깥 방향은 (4, 3) / 5
            wedge = feature("body", "extrude", "plane = \"xy\"\ndistance = \"20 mm\"\n" *
                            "lines = [{id = \"low\", to = [\"30 mm\", 0]}, {id = \"slope\", to = [0, \"40 mm\"]}, {id = \"left\", to = [0, 0]}]")
            check_slope(wedge, "body.side.slope", (0.8, 0.6, 1) ./ sqrt(2))
            # 끝까지 뚫은 구멍은 빗면에서 반대쪽 면까지 간다. 되풀이하면 옮긴 자리에도 뚫린다.
            through = feature("h", "hole", "face = \"body.side.slope\"\nat = [[0, \"10 mm\"]]\ndiameter = \"2 mm\"")
            again = feature("row", "pattern", "features = [\"h\"]\ncount = 2\nmove = [0, 0, \"5 mm\"]")
            once = 30 * 40 / 2 * 20 - build(wedge * through).volume_mm3
            twice = 30 * 40 / 2 * 20 - build(wedge * through * again).volume_mm3
            @test once > pi * 24 * 0.9
            @test twice ≈ 2 * once
        end
    end
end

if !isempty(get(ENV, "NURI_CAD_PYTHON", ""))
    @testset "스케치 작업으로 만들기" begin
        mktempdir() do directory
            engine = OpenCascade()
            build(features) = build_model(write_model(directory, features); engine=engine)
            drawn = sketch_feature("base", "plane = \"xy\"\noffset = \"2 mm\"")
            body = other_feature("body", "extrude", "profile = \"base\"\ndistance = \"20 mm\"")
            @test caught_error(() -> build(drawn))[1] == "no_shape"
            block = build(drawn * body)
            @test block.volume_mm3 ≈ 40 * 30 * 20
            @test block.lower_mm[3] ≈ 2 atol = 1e-6
            # 면 위의 스케치로 파낸다. 그 사이에 면을 없애는 작업이 있어도 그린 자리에서 파낸다.
            hole_sketch = "points = {m = [\"20 mm\", \"15 mm\"]}\ncircles = [{id = \"bore\", center = \"m\", radius = \"3 mm\"}]\n"
            top = sketch_feature("top", "face = \"body.end\""; table=hole_sketch)
            pocket = other_feature("pocket", "extrude", "profile = \"top\"\noperation = \"cut\"\ndistance = \"5 mm\"")
            @test build(drawn * body * top * pocket).volume_mm3 ≈ 24000 - pi * 9 * 5
            slab = other_feature("slab", "extrude", "plane = \"xy\"\noffset = \"22 mm\"\nrectangle = {corner = [0, 0], size = [\"40 mm\", \"30 mm\"]}\ndistance = \"10 mm\"")
            @test build(drawn * body * top * slab * pocket).volume_mm3 ≈ 24000 + 12000 - pi * 9 * 5
            # 면 위의 스케치를 돌린다: x = 40인 면의 스케치를 그 면 안의 z축 둘레로
            side = sketch_feature("side", "face = \"body.side.right\"";
                                  table="points = {a = [\"15 mm\", \"5 mm\"], b = [\"18 mm\", \"5 mm\"], c = [\"18 mm\", \"9 mm\"], d = [\"15 mm\", \"9 mm\"]}\n" *
                                        split(SQUARE, "\n")[2] * "\n")
            turned(axis) = other_feature("knob", "revolve", "profile = \"side\"\naxis = \"$(axis)\"\naxis_at = \"15 mm\"")
            @test build(drawn * body * side * turned("z")).volume_mm3 ≈ 24000 + pi * 9 * 4 / 2 # 반은 부품 안이다.
            # 오른손 방향으로 반 바퀴는 부품 안이고, 반대 방향은 밖이다.
            half(direction) = turned("z") * "angle = 180\ndirection = \"$(direction)\"\n"
            @test caught_error(() -> build(drawn * body * side * half("positive")))[1] == "no_effect"
            @test build(drawn * body * side * half("negative")).volume_mm3 ≈ 24000 + pi * 9 * 4 / 2
            @test caught_error(() -> build(drawn * body * side * half("outward"))) == ("bad_value", "feature.knob.direction")
            @test caught_error(() -> build(drawn * body * side * turned("x"))) == ("bad_value", "feature.knob.axis")
        end
    end
end
if !isempty(get(ENV, "NURI_CAD_PYTHON", ""))
    include("inner_space_tests.jl")
end
include("tutorial_feature_tests.jl")
include("swept_feature_tests.jl")
include("formula_and_copy_tests.jl")
include("assembly_tests.jl")
