# 케이스 파일을 만들고 고치고 되돌리기, 서로 덮어쓰지 않기, 프로젝트 폴더 밖을 건드리지 않기.

const HEAT_CASE = """
[case]
name = "작은 판"
solver = "heat3d_steady"
[[geometry.shapes]]
type = "box"
center = [0.0, 0.0, 0.0]
size = [0.02, 0.02, 0.01]
[material]
conductivity = 50.0   # W/(m K)
[[boundary]]
kind = "temperature"
temperature = 300.0
region = { type = "box", center = [0.0, 0.0, -0.005], size = [0.03, 0.03, 1e-9] }
[[boundary]]
kind = "heat_flux"
flux = 1e4
region = { type = "box", center = [0.0, 0.0, 0.005], size = [0.03, 0.03, 1e-9] }
[[probe]]
name = "top"
point = [0.0, 0.0, 0.0049]
"""

@testset "케이스 파일" begin
    mktempdir() do folder
        project = Project(folder)
        call(name; input...) = call_operation(project, name, Dict{String, Any}(String(key) => value for (key, value) in input))
        code(name; input...) = failure_code(project, name, Dict{String, Any}(String(key) => value for (key, value) in input))
        created = call("case_create"; path="cases/plate.toml", text=HEAT_CASE, author="claude")
        @test created["check"]["ok"]
        @test read(joinpath(folder, "cases", "plate.toml"), String) == HEAT_CASE
        @test code("case_create"; path="cases/plate.toml", text=HEAT_CASE) == "already_exists"
        @test code("case_create"; path="b.toml", text="a = ") == "invalid_toml"
        @test code("case_create"; path="b.txt", text=HEAT_CASE) == "invalid_path"
        @test code("case_create"; path="b.toml") == "invalid_input"
        @test call("case_create"; path="data.toml", data=TOML.parse(HEAT_CASE))["check"]["ok"]

        first_read = call("case_read"; path="cases/plate.toml")
        @test first_read["revision"] == created["revision"]
        edit(value, revision; author="") = call("case_edit"; path="cases/plate.toml", revision=revision, author=author,
                                                 edits=[Dict{String, Any}("set" => "material.conductivity", "value" => value)])
        second = edit(60.0, first_read["revision"]; author="codex")
        @test occursin("conductivity = 60.0   # W/(m K)", call("case_read"; path="cases/plate.toml")["text"])
        @testset "읽은 뒤에 바뀐 파일은 덮어쓰지 않는다" begin
            before = read(joinpath(folder, "cases", "plate.toml"))
            @test_throws OperationError edit(70.0, first_read["revision"])
            @test code("case_undo"; path="cases/plate.toml", revision=first_read["revision"]) == "conflict"
            @test read(joinpath(folder, "cases", "plate.toml")) == before
        end
        @testset "틀린 고치기는 아무것도 바꾸지 않는다" begin
            before = read(joinpath(folder, "cases", "plate.toml"))
            edits = [Dict{String, Any}("set" => "material.conductivity", "value" => 1.0), Dict{String, Any}("remove" => "없음")]
            @test code("case_edit"; path="cases/plate.toml", revision=second["revision"], edits=edits) == "not_found"
            @test read(joinpath(folder, "cases", "plate.toml")) == before
        end
        @testset "되돌리기" begin
            third = edit(70.0, second["revision"])
            undone = call("case_undo"; path="cases/plate.toml", revision=third["revision"])
            @test undone["revision"] == second["revision"]
            undone = call("case_undo"; path="cases/plate.toml", revision=second["revision"])
            @test undone["revision"] == first_read["revision"] && undone["undone"]["author"] == "codex"
            @test code("case_undo"; path="cases/plate.toml", revision=first_read["revision"]) == "nothing_to_undo"
            # 사람이 편집기로 바꾼 뒤에는 되돌리지 않는다.
            edit(80.0, first_read["revision"])
            write(joinpath(folder, "cases", "plate.toml"), HEAT_CASE * "# 손으로 고침\n")
            @test code("case_undo"; path="cases/plate.toml", revision=call("case_read"; path="cases/plate.toml")["revision"]) == "conflict"
            @test isfile(joinpath(folder, ".nuri", ".gitignore"))
        end
        @testset "바뀜 기다리기" begin
            token = call("case_watch"; path="cases/plate.toml")["token"]
            @test !call("case_watch"; path="cases/plate.toml", token=token, wait_s=0.3)["changed"]
            Timer(timer -> write(joinpath(folder, "cases", "plate.toml"), HEAT_CASE), 0.5)
            change = call("case_watch"; path="cases/plate.toml", token=token, wait_s=20)
            @test change["changed"] && change["revision"] == first_read["revision"]
        end
        @testset "프로젝트 폴더 밖" begin
            mktempdir() do outside
                write(joinpath(outside, "secret.toml"), HEAT_CASE)
                for path in (joinpath(outside, "secret.toml"), joinpath("..", basename(outside), "secret.toml"))
                    @test code("case_read"; path=path) == "outside_project"
                    @test code("case_create"; path=path, text=HEAT_CASE, overwrite=true) == "outside_project"
                    @test code("shape_inspect"; path=path) == "outside_project"
                end
                if !Sys.iswindows()
                    symlink(outside, joinpath(folder, "link"))
                    @test code("case_read"; path="link/secret.toml") == "outside_project"
                    @test code("case_create"; path="link/new.toml", text=HEAT_CASE) == "outside_project"
                end
            end
            @test code("case_read"; path="없음.toml") == "not_found"
            @test code("result_read"; run_id="../../x") == "not_found"
        end
        @testset "입력 칸" begin
            @test code("case_read") == "invalid_input"
            @test code("case_read"; path=3) == "invalid_input"
            @test code("case_read"; path="a.toml", pth="b") == "invalid_input"
            @test code("case_reed") == "unknown_operation"
        end
    end
end

# 여러 에이전트가 같은 내용을 읽고 함께 고치면 하나만 성공하고 나머지는 conflict다.
@testset "함께 고치기" begin
    mktempdir() do folder
        project = Project(folder)
        text = "[case]\nname = \"a\"\nsolver = \"echo\"\n"
        revision = call_operation(project, "case_create", Dict("path" => "a.toml", "text" => text))["revision"]
        edit(number) = failure_code(project, "case_edit", Dict("path" => "a.toml", "revision" => revision,
                                    "edits" => [Dict("set" => "case.name", "value" => "name $(number)")]))
        codes = fetch.([Threads.@spawn edit(number) for number in 1:8])
        @test sort(codes) == [fill("conflict", 7); "no error"]
        restored = call_operation(project, "case_undo", Dict("path" => "a.toml", "revision" => call_operation(project, "case_read", Dict("path" => "a.toml"))["revision"]))
        @test restored["revision"] == revision
        @test !ispath(joinpath(folder, ".nuri", "change.lock"))
    end
end

@testset "Nuri의 폴더가 밖을 가리키는 링크이면 쓰지 않는다" begin
    if !Sys.iswindows()
        mktempdir() do outside
            mktempdir() do folder
                project = Project(folder)
                symlink(outside, joinpath(folder, "runs"))
                write(joinpath(folder, "a.toml"), "[case]\nname = \"a\"\nsolver = \"echo\"\n")
                @test failure_code(project, "run_start", Dict("path" => "a.toml")) == "outside_project"
                @test failure_code(project, "run_list", Dict{String, Any}()) == "outside_project"
                symlink(outside, joinpath(folder, ".nuri"))
                @test failure_code(project, "case_create", Dict("path" => "b.toml", "text" => "a = 1\n")) == "outside_project"
                @test isempty(readdir(outside)) && !ispath(joinpath(folder, "b.toml"))
            end
        end
    end
end
