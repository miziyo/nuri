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
        @test solved["freedom"] == 0 && isempty(solved["loose_points"]) && solved["outline"]["ok"] && solved["outline"]["hole_count"] == 1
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
