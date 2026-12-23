# 파일 목록과 감시.

@testset "파일 목록과 감시" begin
    with_project() do project, folder
        write(joinpath(folder, "Project.toml"), "name = \"x\"\n")
        write(joinpath(folder, "flat.toml"), "[case]\nname = \"1D\"\nsolver = \"system\"\n")
        write(joinpath(folder, "solid.toml"), "[case]\nname = \"3D\"\nsolver = \"solid3d_static\"\n[geometry]\nstep = \"parts/lap_joint.step\"\n")
        mkpath(joinpath(folder, "runs", "1"))
        write(joinpath(folder, "runs", "1", "case.toml"), "[case]\n")
        found = call(project, "file_list")
        @test Dict(file["path"] => file["has_shape"] for file in found["files"]) ==
              Dict("flat.toml" => false, "solid.toml" => true, "parts/lap_joint.step" => true, "parts/stepped_plate.step" => true)
        @test [file["path"] for file in call(project, "file_list"; search="LAP")["files"]] == ["parts/lap_joint.step"]
        @test call(project, "file_list"; kind="case", limit=1)["total"] == 2
        @test length(call(project, "file_list"; kind="case", limit=1)["files"]) == 1

        seen = call(project, "file_watch"; paths=["ui/theme.css", "flat.toml"])
        @test !seen["changed"] && seen["files"][1]["mark"] == "missing"
        @test !call(project, "file_watch"; paths=["ui/theme.css", "flat.toml"], token=seen["token"], wait_s=0)["changed"]
        waiting = @async call(project, "file_watch"; paths=["ui/theme.css", "flat.toml"], token=seen["token"], wait_s=20)
        sleep(0.3)
        call(project, "ui_edit"; theme=Dict{String, Any}("accent" => "#111111"))
        took = @elapsed answer = fetch(waiting)
        @test answer["changed"] && answer["files"][1]["mark"] != "missing" && took < 5
        @test failure(project, "file_watch"; paths=["../x"])[1] == "outside_project"
    end
end
