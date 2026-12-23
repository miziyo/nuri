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
    @test code_and_place("")[1] == "no_feature"
    @test caught_error(() -> plan_text("[model\n"))[1] == "bad_toml"
    @test caught_error(() -> read_model("no_such_file.toml"))[1] == "no_file"
end

@testset "치수 바꾸기" begin
    mktempdir() do directory
        features = replace(BLOCK, "\"20 mm\"" => "\"tall\"")
        path = write_model(directory, features; parameters="# 높이\ntall = \"20 mm\"  # 바꿔도 되는 값\nother = \"1 mm\"")
        before = read(path, String)
        model = set_parameter!(path, "tall", "25 mm")
        @test model.parameters["tall"] == Quantity(25, 1)
        @test read(path, String) == replace(before, "tall = \"20 mm\"  #" => "tall = \"25 mm\"  #")
        after = read(path, String)
        # 틀린 값이면 파일을 바꾸지 않는다.
        @test caught_error(() -> set_parameter!(path, "tall", "25"))[1] == "missing_unit"
        @test caught_error(() -> set_parameter!(path, "tall", "-1 mm"))[1] == "not_positive"
        @test caught_error(() -> set_parameter!(path, "wide", "25 mm"))[1] == "unknown_parameter"
        @test read(path, String) == after
        @test readdir(directory) == ["part.toml"]
    end
end

@testset "작업 안내" begin
    for feature_type in feature_types()
        text = feature_description(feature_type.name)
        @test all(key -> occursin(key.name, text), feature_type.keys)
    end
    @test caught_error(() -> feature_description("loft"))[1] == "unknown_feature_type"
    @test caught_error(() -> find_cad_python("no_such_python"))[1] == "no_engine"
end

if isempty(get(ENV, "NURI_CAD_PYTHON", ""))
    println("NuriCAD engine tests not run: NURI_CAD_PYTHON is not set (docs/cad.md)")
else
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

            # 비스듬한 면에는 아직 스케치를 놓지 않는다.
            chamfer = "[[feature]]\nid = \"c\"\ntype = \"chamfer\"\nbetween = [[\"body.side.right\", \"body.end\"]]\ndistance = \"5 mm\"\n"
            @test code_and_place(BLOCK * chamfer * hole("c.1.face", "[0, 0]")) == ("slanted_face", "feature.h.face")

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
