# 식으로 정한 곡선, 면의 모퉁이마다 뚫는 구멍, 둥글기까지 되풀이하기, 조립품 안의 조립품을 손 계산과 비교한다.
using NuriGeometry: read_step_model

formula_line(id, across, up, keys) = "{id = \"$(id)\", formula = [\"$(across)\", \"$(up)\"], $(keys)}"
curved(lines...; height="5 mm") = other_feature("body", "extrude", "plane = \"xy\"\ndistance = \"$(height)\"\nlines = [$(join(lines, ", "))]")
const ELLIPSE_LINE = formula_line("rim", "20 mm * cos(t)", "10 mm * sin(t)", "range = [0, 360]")
const TENT_LINE = formula_line("top", "20 mm * t", "10 mm * (1 - abs(t))", "range = [1, -1]")
const TENT_BASE = "{id = \"base\", to = [\"20 mm\", 0]}"

@testset "식으로 정한 곡선의 계획" begin
    plan(text) = plan_text(model_text(text)).steps[1]["edges"]
    code_and_place(text) = caught_error(() -> plan(text))
    rim = only(plan(curved(ELLIPSE_LINE)))
    @test rim["id"] == "rim"
    @test rim["to"] ≈ [20, 0] atol = 1e-12
    @test all(((x, y),) -> (x / 20)^2 + (y / 10)^2 ≈ 1, rim["spline_mm"])
    # 고른 점 사이에서도 매끈한 곡선이 식과 크기의 1e-5배 안에서 같다.
    curve = NuriCAD.SmoothCurve([[20.0, 0.0], rim["spline_mm"]..., rim["to"]])
    @test maximum(((x, y),) -> abs(hypot(x / 20, y / 10) - 1), NuriCAD.curve_points(curve, 7)) < 3e-5
    # 꺾이는 자리: 목록과 간격이 같은 뜻이고, 변의 이름에 번호가 붙는다.
    cornered(corners) = plan(curved(replace(TENT_LINE, "range" => "corners = $(corners), range"), TENT_BASE))
    @test cornered("[0]") == cornered("1")
    @test [edge["id"] for edge in cornered("[0]")] == ["top1", "top2", "base"]
    @test cornered("[0]")[1]["to"] ≈ [0, 10]
    @test length(plan(curved(replace(ELLIPSE_LINE, "range" => "corners = 60, range")))) == 6
    @test code_and_place(curved(TENT_LINE, TENT_BASE)) == ("bad_curve", "feature.body.lines.1.formula")
    @test code_and_place(curved(replace(TENT_LINE, "range" => "corners = [2], range"), TENT_BASE)) == ("bad_value", "feature.body.lines.1.corners")
    @test code_and_place(curved(replace(TENT_LINE, "range" => "corners = 0, range"), TENT_BASE)) == ("bad_value", "feature.body.lines.1.corners")
    # 앞 선의 끝과 떨어져 있으면 이어지지 않는다.
    @test code_and_place(curved(formula_line("top", "20 mm * t", "10 mm * (1 - t * t)", "range = [1, -1]"), "{id = \"base\", to = [\"21 mm\", 0]}")) ==
          ("open_profile", "feature.body.lines.1.formula")
    @test code_and_place(curved(replace(ELLIPSE_LINE, "10 mm * sin(t)" => "sin(t)"))) == ("missing_unit", "feature.body.lines.1.formula")
    @test code_and_place(curved(replace(ELLIPSE_LINE, "[0, 360]" => "[30, 30]"))) == ("bad_value", "feature.body.lines.1.range")
    @test code_and_place(curved("{id = \"rim\", formula = [\"1 mm * t\", 0]}")) == ("missing_key", "feature.body.lines.1.range")
    @test code_and_place(curved(replace(ELLIPSE_LINE, "range" => "to = [0, 0], range"))) == ("unknown_key", "feature.body.lines.1.to")
    @test code_and_place(curved("{id = \"rim\", formula = [\"5 mm\", 0], range = [0, 1]}")) == ("bad_curve", "feature.body.lines.1.formula")
    # 처음 고르는 점마다 값이 같은 물결도 놓치지 않는다.
    wave = plan(curved(formula_line("top", "20 mm * t", "10 mm * (1 - t * t) + 1 mm * sin(1440 * t)", "range = [1, -1]"), TENT_BASE))
    @test length(wave[1]["spline_mm"]) > 60
    known = evaluate_expression("abs(-3) + floor(-0.5) + exp(0)", name -> error(name))
    @test known.value == 3 && known.power == 0
end

const PLATE = other_feature("plate", "extrude", "plane = \"xy\"\ndistance = \"5 mm\"\nrectangle = {corner = [0, 0], size = [\"100 mm\", \"40 mm\"]}")
const BOSS = other_feature("boss", "extrude", "face = \"plate.end\"\ndistance = \"8 mm\"\ncircle = {center = [\"15 mm\", \"15 mm\"], diameter = \"10 mm\"}")
const FOOT = other_feature("foot", "fillet", "between = [[\"boss.side.round\", \"plate.end\"]]\nradius = \"2 mm\"")
const RIM = other_feature("rim", "chamfer", "around = [\"boss.end\"]\ndistance = \"1 mm\"")
copies(names; keys="count = 3\nmove = [\"25 mm\", 0, 0]", id="row") = other_feature(id, "pattern", "features = $(repr(names))\n$(keys)")
inset(distance, keys="face = \"plate.end\"") = other_feature("bolt", "hole", "$(keys)\ninset = \"$(distance)\"\ndiameter = \"2 mm\"")

@testset "둥글기 되풀이와 모퉁이 구멍의 계획" begin
    plan(text) = plan_text(model_text(text))
    code_and_place(text) = caught_error(() -> plan(text))
    # 적은 차례와 상관없이 만든 차례로 되풀이한다.
    @test plan(PLATE * BOSS * FOOT * RIM * copies(["rim", "foot", "boss"])).steps[end]["features"] == ["boss", "foot", "rim"]
    @test code_and_place(PLATE * BOSS * FOOT * copies(["foot"])) == ("bad_source", "feature.row.features")
    @test plan(PLATE * inset("5 mm")).steps[2]["inset_mm"] == 5
    @test code_and_place(PLATE * inset("5 mm", "face = \"plate.end\"\nat = [[0, 0]]")) == ("missing_key", "feature.bolt.at")
    @test code_and_place(PLATE * inset("0 mm")) == ("not_positive", "feature.bolt.inset")
end

if isempty(get(ENV, "NURI_CAD_PYTHON", ""))
    println("formula and copy engine tests not run: NURI_CAD_PYTHON is not set (docs/cad.md)")
else
    @testset "형상 엔진: 식으로 정한 곡선" begin
        mktempdir() do directory
            build(text) = build_model(write_model(directory, text))
            # 매끈한 곡선 하나가 한 바퀴 도는 옆면. 엔진의 빠른 부피는 여기서 0.5% 틀린다.
            whole = build(curved(ELLIPSE_LINE))
            @test whole.volume_mm3 ≈ pi * 20 * 10 * 5 rtol = 1e-6
            @test sort([face.name for face in whole.faces]) == ["body.end", "body.side.rim", "body.start"]
            # 포물선 아래의 넓이는 2/3 × 밑변 × 높이다.
            hill = formula_line("top", "20 mm * t", "10 mm * (1 - t * t)", "range = [1, -1]")
            @test build(curved(hill, TENT_BASE)).volume_mm3 ≈ 2 / 3 * 40 * 10 * 5 rtol = 2e-5
            tent = build(curved(replace(TENT_LINE, "range" => "corners = [0], range"), TENT_BASE))
            @test tent.volume_mm3 ≈ 40 * 10 / 2 * 5 rtol = 1e-9
            @test "body.side.top2" in [face.name for face in tent.faces]
        end
    end

    @testset "형상 엔진: 둥글기 되풀이" begin
        mktempdir() do directory
            build(text) = build_model(write_model(directory, text))
            code_and_place(text) = caught_error(() -> build(text))
            plate_mm3 = 100 * 40 * 5
            # 파푸스: 오목한 모서리의 단면 (r² − πr²/4)과 모따기의 삼각형 (c²/2)이 축 둘레로 돈다. r = 2, c = 1, 돌기의 반지름 5
            foot_mm3 = 2pi * ((5 + 1) * 4 - (7 - 8 / (3pi)) * pi)
            rim_mm3 = 2pi * (5 - 1 / 3) / 2
            boss_mm3 = pi * 25 * 8 + foot_mm3 - rim_mm3
            one = PLATE * BOSS * FOOT * RIM
            all_three = ["boss", "foot", "rim"]
            @test build(one).volume_mm3 ≈ plate_mm3 + boss_mm3 rtol = 1e-6
            row = build(one * copies(all_three))
            @test row.volume_mm3 ≈ plate_mm3 + 3 * boss_mm3 rtol = 1e-6
            @test ["row.2.foot.1.face", "row.3.rim.1.face"] ⊆ [face.name for face in row.faces]
            # 되풀이한 것을 다시 되풀이하고, 거울에 비춘다.
            grid = copies(["row"; all_three]; keys="count = 2\nmove = [0, \"15 mm\", 0]", id="grid")
            grid_build = build(one * copies(all_three) * grid)
            @test grid_build.volume_mm3 ≈ plate_mm3 + 6 * boss_mm3 rtol = 1e-6
            @test "grid.2.row.3.foot.1.face" in [face.name for face in grid_build.faces]
            image = other_feature("image", "mirror", "features = [\"boss\", \"foot\", \"rim\"]\nplane = \"yz\"\noffset = \"50 mm\"")
            @test build(one * image).volume_mm3 ≈ plate_mm3 + 2 * boss_mm3 rtol = 1e-6
            # 모서리가 되풀이하는 작업의 것이 아니면 어느 모서리인지 정할 수 없다.
            side = other_feature("foot", "fillet", "between = [[\"plate.side.left\", \"plate.end\"]]\nradius = \"2 mm\"")
            @test code_and_place(PLATE * BOSS * side * copies(["boss", "foot"])) == ("bad_source", "feature.row.features")
            # 옮긴 돌기가 판의 밖으로 나가면 둥글게 할 모서리가 없다. 되풀이의 자리를 알린다.
            @test code_and_place(one * copies(all_three; keys="count = 2\nmove = [\"200 mm\", 0, 0]")) == ("no_edge", "feature.row.features")
        end
    end

    @testset "형상 엔진: 모퉁이마다 뚫는 구멍" begin
        mktempdir() do directory
            build(text) = build_model(write_model(directory, text))
            code_and_place(text) = caught_error(() -> build(text))
            centers(build) = [first(face.center_mm for face in build.faces if face.name == "bolt.$(number).wall")[1:2] for number in 1:4]
            for face in ("plate.end", "plate.start")
                made = build(PLATE * inset("5 mm", "face = \"$(face)\""))
                @test maximum(maximum(abs, center .- wanted) for (center, wanted) in zip(centers(made), [(5, 5), (95, 5), (95, 35), (5, 35)])) < 1e-9
            end
            # 둥근 모퉁이: 띄운 거리가 반지름보다 작으면 매끄럽게 이어져서 구멍을 뚫지 않는다. 크면 다시 모퉁이가 된다.
            soft = PLATE * other_feature("soft", "fillet", "between = [[\"plate.side.left\", \"plate.side.bottom\"]]\nradius = \"4 mm\"")
            walls(text) = count(face -> endswith(face.name, ".wall"), build(text).faces)
            @test walls(soft * inset("3 mm")) == 3
            @test walls(soft * inset("6 mm")) == 4
            @test code_and_place(PLATE * inset("25 mm")) == ("bad_profile", "feature.bolt.inset")
            @test code_and_place(PLATE * BOSS * inset("1 mm", "face = \"boss.end\"")) == ("no_corner", "feature.bolt.inset")
            tilted = other_feature("tilted", "plane", "face = \"plate.end\"\noffset = \"1 mm\"")
            @test code_and_place(PLATE * tilted * inset("1 mm", "face = \"tilted\"")) == ("no_outline", "feature.bolt.inset")
        end
    end

    @testset "조립품 안의 조립품" begin
        mktempdir() do directory
            path(name) = joinpath(directory, name)
            find_file(name, where) = NuriCAD.find_part_file(path(name), where)
            build(name) = build_assembly(path(name); find_file=find_file)
            part(id, file, keys="") = "[[part]]\nid = \"$(id)\"\nfile = \"$(file)\"\n$(keys)\n"
            mate(id, type, first, second) = "[[mate]]\nid = \"$(id)\"\ntype = \"$(type)\"\nfaces = [\"$(first)\", \"$(second)\"]\n"
            assembly(name, text) = write(path("$(name).toml"), "[assembly]\nname = \"$(name)\"\n" * text)
            write(path("plate.toml"), model_text(PLATE * inset("5 mm")))
            pin = other_feature("body", "extrude", "plane = \"xy\"\ncircle = {center = [0, 0], diameter = \"2 mm\"}\ndistance = \"30 mm\"")
            write(path("pin.toml"), model_text(pin))
            # 판의 첫 구멍에 핀을 끼운 묶음을, 돌려서 두 번 쓴다. 둘째 묶음은 첫 묶음의 핀 위에 놓인다.
            assembly("pinned", part("plate", "plate.toml") * part("pin", "pin.toml") *
                               mate("line", "coaxial", "plate/bolt.1.wall", "pin/body.side.round") * mate("low", "flush", "plate/plate.start", "pin/body.start"))
            assembly("tower", part("lower", "pinned.toml", "turn = [0, 0, 90]\nat = [\"7 mm\", 0, 0]") * part("upper", "pinned.toml") *
                              mate("line", "coaxial", "lower/pin/body.side.round", "upper/pin/body.side.round") *
                              mate("on", "contact", "lower/pin/body.end", "upper/pin/body.start") *
                              mate("way", "flush", "lower/plate/plate.side.left", "upper/plate/plate.side.left"))
            made = build("tower.toml")
            center(name) = collect(first(face.center_mm for face in made.faces if face.name == name))
            # z축으로 90도 돌리고 x로 7 mm: (x, y) ↦ (7 − y, x)
            @test maximum(abs, center("lower/pin/body.start") - [2, 5, 0]) < 1e-6
            @test maximum(abs, center("upper/pin/body.end") - [2, 5, 60]) < 1e-6
            @test maximum(abs, center("upper/plate/plate.side.right") - [7 - 20, 100, 32.5]) < 1e-6
            @test [part.freedom for part in made.plan.parts] == [0, 0]
            @test [solid.solid.name for solid in read_step_model(made.step_path).solids] == ["lower/plate", "lower/pin", "upper/plate", "upper/pin"]
            @test made.volume_mm3 ≈ 2 * (100 * 40 * 5 - 4 * pi * 5 + pi * 30) rtol = 1e-6
            @test isempty(made.overlaps)
            # 안의 조립품이 바뀌면 자리도 바뀐다. 안에서 난 오류는 그 부품의 자리로 알린다.
            assembly("pinned", part("plate", "plate.toml") * part("pin", "pin.toml") * mate("line", "coaxial", "plate/bolt.9.wall", "pin/body.side.round"))
            @test caught_error(() -> build("tower.toml")) == ("no_face", "part.lower.file")
            # 자기를 담은 조립품은 끝나지 않는다.
            assembly("pinned", part("plate", "plate.toml") * part("more", "tower.toml"))
            @test caught_error(() -> build("tower.toml")) == ("assembly_loop", "part.lower.file")
            @test caught_error(() -> build("pinned.toml")) == ("assembly_loop", "part.more.file")
        end
    end
end
