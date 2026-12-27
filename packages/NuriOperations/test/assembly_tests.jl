# 조립품 조작: 만들고, 부품과 맞춤을 넣고 빼고, 되돌리고, STEP을 만든다.

@testset "조립품 조작" begin
    mktempdir() do folder
        root = dirname(dirname(dirname(@__DIR__)))
        inside = mkpath(joinpath(folder, "project"))
        source = joinpath(root, "examples", "step", "plate_hole.step")
        cp(source, joinpath(inside, "plate.step"))
        cp(source, joinpath(folder, "secret.step"))
        project = Project(inside)
        call(name, input...) = call_operation(project, name, Dict{String, Any}(input...))
        @test length(call("assembly_describe")["mate_types"]) == 4
        @test failure_code(project, "assembly_create", Dict("path" => "a.toml", "text" => "[model]\nname = \"a\"\n")) == "invalid_toml"
        made = call("assembly_create", "path" => "pair.toml", "text" => "# 두 판\n[assembly]\nname = \"pair\"\n")
        @test made["check"]["ok"]
        read() = call("assembly_read", "path" => "pair.toml", "data" => true)
        edit(name, input...) = call(name, "path" => "pair.toml", "revision" => read()["revision"], input...)
        @test read()["placement"]["state"] == "empty"
        @test read()["step"]["state"] == "missing"
        edit("part_set", "part" => Dict("id" => "lower", "file" => "plate.step"))
        edit("part_set", "part" => Dict("id" => "upper", "file" => "plate.step", "at" => [0, 0, "50 mm"]))
        @test [part["freedom"] for part in read()["placement"]["parts"]] == [0, 6]
        # 프로젝트 폴더 밖의 파일은 읽지 않는다.
        outside = edit("part_set", "part" => Dict("id" => "bad", "file" => "../secret.step"))
        @test only(outside["check"]["errors"])["code"] == "outside_project"
        edit("case_undo")

        faces = call("shape_inspect", "path" => "plate.step")["faces"]
        flat = [face for face in faces if face["kind"] == "plane" && abs(face["normal"][3]) > 0.99]
        top, bottom = [only(face["number"] for face in flat if sign(face["normal"][3]) == side) for side in (1, -1)]
        hole = only(face["number"] for face in faces if startswith(face["kind"], "cylinder"))
        height_mm = 1e3 * abs(flat[1]["center_m"][3] - flat[2]["center_m"][3])
        mate(id, type, first, second; keys...) =
            Dict{String, Any}("id" => id, "type" => type, "faces" => ["lower/part.$(first)", "upper/part.$(second)"], (String(key) => value for (key, value) in keys)...)
        edit("mate_set", "mate" => mate("seat", "contact", top, bottom))
        placed = edit("mate_set", "mate" => mate("center", "coaxial", hole, hole))["parts"]
        @test placed[2]["shift_mm"] ≈ [0, 0, height_mm] atol = 1e-9
        @test placed[2]["freedom"] == 1
        @test read()["parts"][2]["used_by"] == ["seat", "center"]

        # 어긋나는 맞춤은 파일에 넣지 않는다.
        before = read()["text"]
        wrong = Dict("path" => "pair.toml", "revision" => read()["revision"], "mate" => mate("gap", "contact", top, bottom; distance="2 mm"))
        @test failure_code(project, "mate_set", wrong) == "mate_conflict"
        @test read()["text"] == before && startswith(before, "# 두 판\n")
        @test failure_code(project, "assembly_remove", Dict("path" => "pair.toml", "revision" => read()["revision"], "id" => "none")) == "not_found"
        # 부품을 지우면 그 맞춤도 지우고, 되돌리면 함께 돌아온다.
        removed = edit("assembly_remove", "id" => "upper")
        @test removed["check"]["ok"] && isempty(read()["mates"]) && length(read()["parts"]) == 1
        edit("case_undo")
        @test read()["text"] == before

        if isempty(get(ENV, "NURI_CAD_PYTHON", ""))
            println("assembly_build tests not run: NURI_CAD_PYTHON is not set (docs/cad.md)")
        else
            build = call("assembly_build", "path" => "pair.toml")
            @test isempty(build["overlaps"]) && read()["step"]["state"] == "current"
            @test "upper/part.$(hole)" in [face["name"] for face in build["faces"]]
            # 부품 파일이 바뀌면 조립품의 STEP은 오래된 것이 된다.
            sleep(0.05)
            touch(joinpath(inside, "plate.step"))
            @test read()["step"]["state"] == "old"
            # 모델인 부품은 만들기 전에는 자리를 풀지 않는다. mate_set이 만든다.
            block = "[model]\nname = \"b\"\n[[feature]]\nid = \"body\"\ntype = \"extrude\"\nplane = \"xy\"\nrectangle = { corner = [0, 0], size = [\"9 mm\", \"9 mm\"] }\ndistance = \"9 mm\"\n"
            call("model_create", "path" => "block.toml", "text" => block)
            edit("part_set", "part" => Dict("id" => "block", "file" => "block.toml"))
            @test read()["placement"]["waiting"] == ["block"]
            seat = Dict("id" => "block_seat", "type" => "contact", "faces" => ["upper/part.$(top)", "block/body.start"])
            @test edit("mate_set", "mate" => seat)["parts"][3]["shift_mm"][3] ≈ 2 * height_mm + 1e3 * call("shape_inspect", "path" => "plate.step")["lower_m"][3]
            @test read()["placement"]["state"] == "placed"
            # 조립품을 다른 조립품에 넣는다. 안의 모델이 바뀌면 바깥 조립품의 STEP도 오래된 것이 된다.
            call("assembly_create", "path" => "outer.toml", "text" => "[assembly]\nname = \"outer\"\n[[part]]\nid = \"pair\"\nfile = \"pair.toml\"\n")
            outer_state() = call("assembly_read", "path" => "outer.toml")["step"]["state"]
            nested = call("assembly_build", "path" => "outer.toml")
            @test "pair/block/body.start" in [face["name"] for face in nested["faces"]]
            @test outer_state() == "current"
            sleep(0.05)
            write(joinpath(inside, "block.toml"), replace(block, "distance = \"9 mm\"" => "distance = \"8 mm\""))
            @test outer_state() == "old"
            waiting = call("assembly_read", "path" => "outer.toml")["placement"]
            @test waiting["state"] == "not_built" && waiting["waiting"] == ["pair"]
            write(joinpath(inside, "case.toml"), "[case]\nname = \"c\"\nsolver = \"solid3d\"\n[geometry]\nstep = \"outer.step\"\n")
            old = call("case_check", "path" => "case.toml")["old_shapes"]
            # 안의 조립품 자체는 다시 만들 필요가 없다. 바깥 조립품은 그 안의 부품만 쓴다.
            @test [(build["path"], build["operation"]) for build in old] == [("block.toml", "model_build"), ("outer.toml", "assembly_build")]
            call("model_build", "path" => "block.toml")
            call("assembly_build", "path" => "outer.toml")
            @test outer_state() == "current"
            # 서로를 담은 조립품은 끝없이 돌지 않고 이유를 알린다.
            edit("part_set", "part" => Dict("id" => "again", "file" => "outer.toml"))
            @test failure_code(project, "assembly_build", Dict("path" => "outer.toml")) == "assembly_loop"
            @test outer_state() == "old"
            edit("case_undo")
            # 모델 옆의 STEP이 프로젝트 밖을 가리키는 링크면 읽지 않는다.
            step = joinpath(inside, "block.step")
            outside = joinpath(mktempdir(), "block.step")
            mv(step, outside)
            before_step = Base.read(outside)
            target = outside
            try
                symlink(target, step)
            catch exception
                # Windows에서 파일 링크 권한이 없을 때만 같은 STEP 자리에 외부 폴더의 접합점을 만든다.
                if !Sys.iswindows() || !(exception isa Base.IOError) || exception.code != Base.UV_EPERM
                    rethrow()
                end
                target = dirname(outside)
                symlink(target, step; dir_target=true)
            end
            @test islink(step)
            @test realpath(step) == realpath(target)
            @test isfile(outside)
            @test failure_code(project, "assembly_build", Dict("path" => "pair.toml")) == "outside_project"
            @test islink(step)
            @test Base.read(outside) == before_step
            # 모델을 고쳐 STEP이 오래된 경우에도 먼저 링크를 검사한다.
            sleep(0.05)
            touch(joinpath(inside, "block.toml"))
            @test mtime(outside) < mtime(joinpath(inside, "block.toml"))
            @test failure_code(project, "assembly_build", Dict("path" => "pair.toml")) == "outside_project"
            @test islink(step)
            @test realpath(step) == realpath(target)
            @test Base.read(outside) == before_step
        end
    end
end
