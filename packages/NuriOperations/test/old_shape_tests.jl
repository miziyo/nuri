# 케이스의 STEP이 그것을 만든 CAD 모델보다 오래되면 알린다. 형상 엔진 없이, 파일을 고친 차례만 바꾸어 본다.

@testset "CAD 모델보다 오래된 형상" begin
    mktempdir() do folder
        project = Project(folder)
        check() = call_operation(project, "case_check", Dict{String, Any}("path" => "a.toml"))
        old() = [(build["path"], build["operation"]) for build in check()["old_shapes"]]
        # 고친 시각이 서로 다르게 나오도록 조금 기다린다.
        function save(name, text)
            sleep(0.02)
            write(joinpath(folder, name), text)
        end
        step = read(joinpath(REPOSITORY, "examples", "step", "stepped_plate.step"))
        importing(file) = "[model]\nname = \"space\"\n[[feature]]\nid = \"part\"\ntype = \"import\"\nstep = \"$(file)\"\n"
        pipe = example_text("cad/bracket.toml")
        save("space.step", step)
        save("a.toml", replace(PULLED_PLATE, "plate.step" => "space.step"))
        @test isempty(old()) && isempty(check()["shape_sources"]) # 다른 프로그램이 만든 STEP
        save("pipe.toml", pipe)
        save("pipe.step", step)
        save("space.toml", importing("pipe.step"))
        @test old() == [("space.toml", "model_build")]
        save("space.step", step)
        @test isempty(old())
        @test sort(check()["shape_sources"]) == ["pipe.step", "pipe.toml", "space.toml"]
        save("pipe.toml", pipe * "\n")
        @test old() == [("pipe.toml", "model_build"), ("space.toml", "model_build")] # 만들 차례
        found = check()
        @test found["ok"] # 풀 수는 있다. 고친 시각만으로는 형상이 다른지 모른다.
        warning = only(found["warnings"])
        @test warning["code"] == "old_shape" && warning["where"] == "geometry" && occursin("model_build pipe.toml, model_build space.toml", warning["hint"])
        save("pipe.step", step)
        @test old() == [("space.toml", "model_build")] # 가져온 STEP이 더 새것이다.
        save("space.toml", importing("space.step")) # 스스로를 가져오는 틀린 모델에서도 끝난다.
        @test old() == [("space.toml", "model_build")]
        save("space.toml", "[model\n")
        @test isempty(old())
    end
end
