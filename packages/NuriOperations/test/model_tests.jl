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
