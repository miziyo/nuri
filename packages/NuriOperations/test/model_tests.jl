# CAD 모델 조작: 만들기, 치수와 작업 고치기, 되돌리기, 오류의 자리. 형상 만들기는 NURI_CAD_PYTHON이 있을 때만 돈다.

@testset "CAD 모델 조작" begin
    mktempdir() do folder
        project = Project(folder)
        call(name, input...) = call_operation(project, name, Dict{String, Any}(input...))
        example = call("feature_describe")["example"]
        @test length(call("feature_describe", "type" => "hole")["features"]) == 1

        created = call("model_create", "path" => "plate.toml", "text" => example)
        @test created["check"]["ok"]
        @test failure_code(project, "model_create", Dict("path" => "a.toml", "text" => "[case]\nname = \"a\"\n")) == "invalid_toml"
        read_model = call("model_read", "path" => "plate.toml")
        @test read_model["revision"] == created["revision"]
        @test [entry["id"] for entry in read_model["features"]] == ["body", "bolt", "edge"]
        @test read_model["parameters"][1]["value"] == 80

        # 치수를 바꾸면 그 줄만 바뀐다. 다른 revision이면 거절한다.
        changed = call("parameter_set", "path" => "plate.toml", "name" => "length", "value" => "100 mm", "author" => "codex")
        @test read(joinpath(folder, "plate.toml"), String) == replace(example, "\"80 mm\"" => "\"100 mm\"")
        stale = Dict("path" => "plate.toml", "name" => "length", "value" => "1 mm", "revision" => created["revision"])
        @test failure_code(project, "parameter_set", stale) == "conflict"
        @test failure_code(project, "parameter_set", Dict("path" => "plate.toml", "name" => "a.b", "value" => "1 mm")) == "bad_name"

        # 단위를 빠뜨리면 검사가 자리를 알려 주고, case_undo로 되돌린다.
        wrong = call("parameter_set", "path" => "plate.toml", "name" => "thickness", "value" => "8")
        @test !wrong["check"]["ok"]
        @test wrong["check"]["errors"][1]["where"] == "feature.body.distance"
        undone = call("case_undo", "path" => "plate.toml", "revision" => wrong["revision"])
        @test undone["revision"] == changed["revision"]
        @test undone["check"]["ok"]

        # 작업 더하기, 바꾸기, 지우기
        feature = Dict{String, Any}("id" => "pin", "type" => "hole", "face" => "body.end", "at" => [["10 mm", "10 mm"]], "diameter" => "4 mm")
        added = call("feature_set", "path" => "plate.toml", "revision" => undone["revision"], "feature" => feature)
        @test added["check"]["ok"]
        feature["diameter"] = "5 mm"
        replaced = call("feature_set", "path" => "plate.toml", "revision" => added["revision"], "feature" => feature)
        model = TOML.parsefile(joinpath(folder, "plate.toml"))
        @test [entry["id"] for entry in model["feature"]] == ["body", "bolt", "edge", "pin"]
        @test model["feature"][4]["diameter"] == "5 mm"
        removed = call("feature_remove", "path" => "plate.toml", "revision" => replaced["revision"], "id" => "bolt")
        @test [entry["id"] for entry in call("model_read", "path" => "plate.toml")["features"]] == ["body", "edge", "pin"]
        @test failure_code(project, "feature_remove", Dict("path" => "plate.toml", "revision" => removed["revision"], "id" => "bolt")) == "not_found"

        @test failure_code(project, "model_build", Dict("path" => "plate.toml", "output" => "../plate.step")) == "outside_project"
        @test failure_code(project, "model_build", Dict("path" => "plate.toml", "output" => "plate.toml")) == "invalid_path"
        if isempty(get(ENV, "NURI_CAD_PYTHON", ""))
            println("model_build tests not run: NURI_CAD_PYTHON is not set (docs/cad.md)")
        else
            # V = (100·50 − 2(1 − π/4)·5²)·8 − π·2.5²·8
            build = call("model_build", "path" => "plate.toml")
            @test build["path"] == "plate.step"
            @test build["volume_mm3"] ≈ (5000 - 2 * (1 - pi / 4) * 25) * 8 - pi * 2.5^2 * 8
            names = [face["name"] for face in call("shape_inspect", "path" => "plate.step")["faces"]]
            @test names == [face["name"] for face in build["faces"]]
            @test "pin.1.wall" in names
            feature["face"] = "body.top"
            broken = call("feature_set", "path" => "plate.toml", "revision" => removed["revision"], "feature" => feature)
            @test broken["check"]["ok"]
            @test failure_code(project, "model_build", Dict("path" => "plate.toml")) == "no_face"
            @test isfile(joinpath(folder, "plate.step"))
        end
    end
end

@testset "작업의 이력" begin
    mktempdir() do folder
        project = Project(folder)
        path = "plate.toml"
        call(name, input...) = call_operation(project, name, Dict{String, Any}("path" => path, input...))
        read() = call("model_read", "data" => true)
        edit(name, input...) = call(name, "revision" => read()["revision"], input...)
        ids() = [entry["id"] for entry in read()["features"]]
        states() = [entry["state"] for entry in read()["features"]]
        call("model_create", "text" => "[model]\nname = \"plate\"\n")
        empty_model = read()
        @test empty_model["check"]["ok"]
        @test !empty_model["has_shape"]
        square = TOML.parse("""
            points = {a = [0, 0], b = ["40 mm", 0], c = [0, "30 mm"]}
            edges = [{id = "low", from = "a", to = "b"}, {id = "slope", from = "b", to = "c"}, {id = "left", from = "c", to = "a"}]""")
        # `sketch` 표 없이 간단한 윤곽만 적은 스케치도 그린다.
        edit("feature_set", "feature" => Dict("id" => "base", "type" => "sketch", "plane" => "xy", "rectangle" => Dict("corner" => [0, 0], "size" => ["4 mm", "3 mm"])))
        @test read()["sketches"][1]["curves_mm"] == [[[0, 0], [4, 0]], [[4, 0], [4, 3]], [[4, 3], [0, 3]], [[0, 3], [0, 0]]]
        edit("feature_set", "feature" => Dict("id" => "base", "type" => "sketch", "plane" => "xy", "sketch" => square))
        @test read()["sketches"][1]["curves_mm"] == [[[0, 0], [40, 0]], [[40, 0], [0, 30]], [[0, 30], [0, 0]]]
        @test !read()["has_shape"]
        # 화면은 기준 평면의 자리를 이 값으로 셈한다.
        edit("feature_set", "feature" => Dict("id" => "lean", "type" => "plane", "plane" => "xy", "offset" => "2 cm", "axis" => "y", "through" => [0, 0, "5 mm"], "angle" => "15 * 2"))
        plane = only(read()["planes"])
        @test [plane[name] for name in ("id", "plane", "face", "lift_mm", "axis", "through_mm", "angle_deg")] == ["lean", "xy", "", 20, "y", [0, 0, 5], 30]
        @test isempty(plane["points_mm"])
        edit("feature_set", "feature" => Dict("id" => "lean", "type" => "plane", "points" => [[0, 0, 0], ["1 cm", 0, 0], [0, "2 mm", "2 mm"]]))
        plane = only(read()["planes"])
        @test [plane[name] for name in ("plane", "face", "points_mm", "lift_mm")] == ["", "", [[0, 0, 0], [10, 0, 0], [0, 2, 2]], 0]
        edit("feature_remove", "id" => "lean")
        @test isempty(read()["planes"])
        edit("feature_set", "feature" => Dict("id" => "body", "type" => "extrude", "profile" => "base", "distance" => "10 mm"))
        edit("feature_set", "feature" => Dict("id" => "pin", "type" => "hole", "face" => "body.end", "at" => [["5 mm", "5 mm"]], "diameter" => "2 mm"))
        edit("feature_set", "feature" => Dict("id" => "soft", "type" => "fillet", "around" => ["pin.1.wall"], "radius" => "0.5 mm"))
        @test read()["features"][1]["used_by"] == ["body", "pin", "soft"]

        # 되돌리기와 다시 하기. 새로 고치면 다시 할 것이 사라진다.
        full_text = read()["text"]
        edit("case_undo")
        edit("case_undo")
        @test ids() == ["base", "body"]
        @test read()["can_redo"]
        edit("case_redo")
        edit("case_redo")
        @test read()["text"] == full_text
        @test !read()["can_redo"]
        @test failure_code(project, "case_redo", Dict("path" => path, "revision" => read()["revision"])) == "nothing_to_redo"
        edit("case_undo")
        edit("parameter_set", "name" => "width", "value" => "3 mm")
        @test !read()["can_redo"]
        edit("case_undo")
        edit("feature_set", "feature" => Dict("id" => "soft", "type" => "fillet", "around" => ["pin.1.wall"], "radius" => "0.5 mm"))

        # 끄기와 켜기
        edit("feature_switch", "id" => "pin", "off" => true, "with_users" => true)
        @test states() == ["on", "on", "off", "off"]
        edit("feature_switch", "id" => "pin", "off" => false, "with_users" => true)
        @test states() == ["on", "on", "on", "on"]
        # 기대는 작업을 두고 하나만 끄면 만들 수 없다. 그래도 이력은 읽히고 다시 켤 수 있다.
        edit("feature_switch", "id" => "base", "off" => true)
        @test !read()["check"]["ok"]
        @test states() == ["off", "on", "on", "on"]
        @test read()["features"][1]["used_by"] == ["body", "pin", "soft"]
        edit("feature_switch", "id" => "base", "off" => false)
        @test read()["check"]["ok"]
        @test !occursin("off", read()["text"])

        # 돌아간 자리에서 더하면 가운데에 들어간다.
        edit("model_rewind", "id" => "body")
        @test states() == ["on", "on", "later", "later"]
        edit("feature_set", "feature" => Dict("id" => "extra", "type" => "hole", "face" => "body.end", "at" => [["9 mm", "5 mm"]], "diameter" => "2 mm"))
        @test ids() == ["base", "body", "extra", "pin", "soft"]
        @test states() == ["on", "on", "on", "later", "later"]
        edit("feature_remove", "id" => "extra")
        @test read()["until"] == "body"
        edit("model_rewind", "id" => "")
        @test states() == ["on", "on", "on", "on"]

        # 차례 바꾸기. 기대는 작업보다 앞으로 가면 검사가 알린다.
        edit("feature_set", "feature" => Dict("id" => "extra", "type" => "hole", "face" => "body.end", "at" => [["9 mm", "5 mm"]], "diameter" => "2 mm"))
        edit("feature_move", "id" => "extra", "after" => "body")
        @test ids() == ["base", "body", "extra", "pin", "soft"]
        edit("feature_move", "id" => "extra", "after" => "soft")
        @test ids() == ["base", "body", "pin", "soft", "extra"]
        moved = edit("feature_move", "id" => "body", "after" => "")
        @test moved["check"]["errors"][1]["where"] == "feature.body.profile"
        edit("case_undo")

        # 기대는 작업까지 함께 지운다. 한 번에 되돌린다.
        before = read()["text"]
        edit("feature_remove", "id" => "pin", "with_users" => true)
        @test ids() == ["base", "body", "extra"]
        edit("case_undo")
        @test read()["text"] == before
    end
    # 손으로 적은 주석과 딸린 표는 작업과 함께 옮긴다.
    text = "[model]\nname = \"a\"\n\n# 첫째\n[[feature]]\nid = \"one\"\n[feature.sketch]\nx = 1\n\n# 둘째\n[[feature]]\nid = \"two\" # 끝\n\n[parameters]\nw = 1\n"
    moved = NuriOperations.move_section(text, "feature", 2, 1)
    @test moved == "[model]\nname = \"a\"\n\n# 둘째\n[[feature]]\nid = \"two\" # 끝\n\n# 첫째\n[[feature]]\nid = \"one\"\n[feature.sketch]\nx = 1\n\n[parameters]\nw = 1\n"
    @test TOML.parse(NuriOperations.move_section("feature = [{id = \"one\"}, {id = \"two\"}]\n", "feature", 1, 2))["feature"][1]["id"] == "two"
end

@testset "STEP을 가져오는 모델" begin
    mktempdir() do folder
        root = dirname(dirname(dirname(@__DIR__)))
        inside = mkpath(joinpath(folder, "project"))
        source = joinpath(root, "examples", "step", "plate_hole.step")
        cp(source, joinpath(inside, "plate.step"))
        cp(source, joinpath(folder, "secret.step"))
        project = Project(inside)
        call(name, input...) = call_operation(project, name, Dict{String, Any}(input...))
        text(step) = "[model]\nname = \"plate\"\n[[feature]]\nid = \"part\"\ntype = \"import\"\nstep = \"$(step)\"\n"
        mkpath(joinpath(inside, "parts"))
        made = call("model_create", "path" => "parts/plate-edit.toml", "text" => text("plate.step"))
        @test made["check"]["ok"]
        # 프로젝트 폴더 밖의 파일은 읽지 않는다.
        problem(step) = only(call("model_create", "path" => "bad.toml", "text" => text(step), "overwrite" => true)["check"]["errors"])
        @test problem("../secret.step")["code"] == "outside_project"
        @test problem("missing.step")["code"] == "no_file"
        @test problem("missing.step")["where"] == "feature.part.step"
        if !isempty(get(ENV, "NURI_CAD_PYTHON", ""))
            state() = call("model_read", "path" => "parts/plate-edit.toml")["step"]["state"]
            @test state() == "missing"
            @test call("model_build", "path" => "parts/plate-edit.toml")["face_count"] == 7
            @test state() == "current"
            # 가져온 파일이 바뀌면 결과는 오래된 것이 된다.
            sleep(0.05)
            touch(joinpath(inside, "plate.step"))
            @test state() == "old"
        end
    end
end

@testset "스케치 조작" begin
    mktempdir() do folder
        project = Project(folder)
        call(name, input...) = call_operation(project, name, Dict{String, Any}(input...))
        example = call("feature_describe")["sketch_example"]
        made = call("model_create", "path" => "arm.toml", "text" => "[model]\nname = \"arm\"\n[parameters]\nspan = \"60 mm\"\n" * example)
        @test made["check"]["ok"]
        sketch() = deepcopy(call("model_read", "path" => "arm.toml", "data" => true)["data"]["feature"][1]["sketch"])
        solved = call("sketch_solve", "path" => "arm.toml", "sketch" => sketch())
        @test solved["freedom"] == 0 && isempty(solved["loose_points"]) && solved["outline"]["ok"] && solved["outline"]["hole_count"] == 1 && solved["outline"]["outline_count"] == 1
        @test solved["points_mm"]["right"] ≈ [60, 0] && solved["radii_mm"]["bore"] ≈ 5

        # 조건을 치수 이름으로 바꾸고 하나를 뺀 스케치를 넣어도 표가 그대로 남는다.
        changed = sketch()
        changed["rules"][8]["value"] = "span"
        pop!(changed["rules"])
        loose = call("sketch_solve", "path" => "arm.toml", "sketch" => changed)
        @test loose["freedom"] == 1 && loose["outline"]["ok"]
        feature = call("model_read", "path" => "arm.toml", "data" => true)["data"]["feature"][1]
        feature["sketch"] = changed
        saved = call("feature_set", "path" => "arm.toml", "revision" => made["revision"], "feature" => feature)
        @test saved["check"]["ok"] && sketch() == changed

        # 닫히지 않은 윤곽은 답에 적고, 맞지 않는 조건은 오류로 알린다.
        pop!(changed["edges"])
        filter!(rule -> "tail" ∉ rule["of"], changed["rules"])
        open_outline = call("sketch_solve", "path" => "arm.toml", "sketch" => changed)["outline"]
        @test !open_outline["ok"] && open_outline["error"]["code"] == "open_profile"
        push!(changed["rules"], Dict("rule" => "distance", "of" => ["left", "right"], "value" => "70 mm"))
        try
            call("sketch_solve", "path" => "arm.toml", "sketch" => changed)
            @test false
        catch exception
            @test exception isa OperationError && exception.code == "rule_conflict" && exception.where == "sketch.rules.$(length(changed["rules"]))"
        end
    end
end
