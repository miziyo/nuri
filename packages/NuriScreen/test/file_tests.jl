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
        @test Dict(file["path"] => file["shape_file"] for file in call(project, "file_list"; kind="case")["files"]) ==
              Dict("flat.toml" => "", "solid.toml" => "parts/lap_joint.step")
        @test Dict(file["path"] => file["solver"] for file in found["files"] if file["kind"] == "case") == Dict("flat.toml" => "system", "solid.toml" => "solid3d_static")
        @test [file["path"] for file in call(project, "file_list"; search="LAP")["files"]] == ["parts/lap_joint.step"]
        @test call(project, "file_list"; kind="case", limit=1)["total"] == 2
        @test length(call(project, "file_list"; kind="case", limit=1)["files"]) == 1

        # CAD 모델 파일도 목록에 나오고, 옆에 만든 STEP으로 보인다.
        write(joinpath(folder, "plate.toml"), call(project, "feature_describe")["example"])
        listed = call(project, "file_list"; kind="model")["files"]
        @test [(file["path"], file["kind"], file["has_shape"]) for file in listed] == [("plate.toml", "model", true)]
        @test call(project, "file_list"; kind="case")["total"] == 2
        unbuilt = call(project, "shape_mesh"; path="plate.toml")
        @test unbuilt["is_model"] && unbuilt["step"] == "plate.step" && isempty(unbuilt["shapes"])
        @test call(project, "model_read"; path="plate.toml")["step"]["state"] == "missing"
        cp(joinpath(folder, "parts", "lap_joint.step"), joinpath(folder, "plate.step"))
        @test call(project, "shape_mesh"; path="plate.toml")["shapes"][1]["files"] == ["plate.step"]
        @test call(project, "model_read"; path="plate.toml")["step"]["state"] == "current"
        read_data = call(project, "model_read"; path="plate.toml", data=true)["data"]
        @test read_data["parameters"]["length"] == "80 mm" && read_data["feature"][2]["face"] == "body.end"

        # 조립품 파일도 옆에 만든 STEP으로 보이고, 부품의 파일이 바뀌는지 지켜본다.
        write(joinpath(folder, "pair.toml"), "[assembly]\nname = \"pair\"\n[[part]]\nid = \"one\"\nfile = \"plate.toml\"\n")
        @test [(file["path"], file["has_shape"]) for file in call(project, "file_list"; kind="assembly")["files"]] == [("pair.toml", true)]
        unbuilt = call(project, "shape_mesh"; path="pair.toml")
        @test unbuilt["is_assembly"] && !haskey(unbuilt, "is_model") && isempty(unbuilt["shapes"]) && unbuilt["imports"] == ["plate.toml"]
        cp(joinpath(folder, "plate.step"), joinpath(folder, "pair.step"))
        @test call(project, "shape_mesh"; path="pair.toml")["shapes"][1]["files"] == ["pair.step"]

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
