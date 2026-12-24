# 재질 표, 자동 설정의 목록, 고친 기록.

const PLATE_CASE = """
[case]
name = "판"
solver = "solid3d_static"
[geometry]
step = "stepped_plate.step"
[mesh]
element_size = "auto"
"""

@testset "재질, 자동 설정, 기록" begin
    mktempdir() do folder
        project = Project(folder)
        cp(joinpath(REPOSITORY, "examples", "step", "stepped_plate.step"), joinpath(folder, "stepped_plate.step"))
        call(name; input...) = call_operation(project, name, Dict{String, Any}(String(key) => value for (key, value) in input))
        change(path, value) = Dict{String, Any}("set" => path, "value" => value)
        edit(edits...; author="gui") = call("case_edit"; path="a.toml", revision=call("case_read"; path="a.toml")["revision"], author=author, edits=collect(Any, edits))
        call("case_create"; path="a.toml", text=PLATE_CASE)
        settings() = Dict(entry["path"] => entry for entry in call("case_settings"; path="a.toml")["settings"])

        @testset "재질 표의 값을 그대로 케이스에 적을 수 있다" begin
            materials = call("material_list")["materials"]
            @test length(materials) >= 6 && allunique(entry["name"] for entry in materials)
            @test all(entry -> !isempty(entry["source"]) && !isempty(entry["limits"]), materials)
            steel = only(call("material_list"; search="s235")["materials"])
            for material in materials
                keys = Dict{String, Any}(parse_json(json_text(material["case"])))
                @test keys["youngs_modulus"] > 50e9 && 0 < keys["poisson_ratio"] < 0.5 && 1e8 < keys["yield_strength"] < 1e9 && 5e-6 < keys["thermal_expansion"] < 3e-5
                errors = edit((change("material.$(name)", value) for (name, value) in keys)...)["check"]["errors"]
                @test !any(problem -> startswith(problem["where"], "material"), errors)
            end
            @test steel["case"]["yield_strength"] == 235e6
        end

        @testset "풀기 전에 아는 값과 이유" begin
            found = settings()
            @test Set(keys(found)) == Set(["geometry.step_tolerance", "mesh.element_size", "mesh.stress_refinement", "mesh.singular_distance",
                                           "analysis.geometric_nonlinearity", "analysis.buckling_check"])
            @test found["mesh.element_size"]["automatic"]
            @test found["mesh.element_size"]["value"] ≈ 0.006 rtol = 1e-6
            @test occursin("20개 이상", found["mesh.element_size"]["reason"])
            @test found["mesh.stress_refinement"]["value"]
            @test found["analysis.buckling_check"]["value"] === nothing && found["analysis.buckling_check"]["choices"] == ["off", "on"]
            edit(change("mesh.element_size", 0.004))
            found = settings()
            @test !found["mesh.element_size"]["automatic"] && found["mesh.element_size"]["value"] == 0.004
            @test found["mesh.element_size"]["automatic_value"] ≈ 0.006 rtol = 1e-6
            @test !found["mesh.stress_refinement"]["value"] # 사용자가 크기를 정하면 나누지 않는다.
        end

        @testset "풀이가 쓴 값과 이유" begin
            run = joinpath(folder, "runs", "20260101-000000-a-abcd")
            mkpath(run)
            write(joinpath(run, "status.json"), json_text(record("state" => "done", "case" => "a.toml", "solved_content" => NuriOperations.solved_content(project, call("case_read"; path="a.toml")["data"]))))
            decision(name, value, mode, reason) = record("name" => name, "value" => value, "mode" => mode, "reason" => reason)
            write(joinpath(run, "result.json"), json_text(record("decisions" => [decision("analysis.buckling_check", "on", "auto", "얇은 판"),
                decision("analysis.geometric_nonlinearity", "off", "user", "사용자가 직접 정한 값"), decision("analysis.geometric_nonlinearity", "on", "suggest", "켜는 것이 좋다")])))
            found = settings()
            @test (found["analysis.buckling_check"]["value"], found["analysis.buckling_check"]["reason"]) == ("on", "얇은 판")
            @test found["analysis.geometric_nonlinearity"]["advice"] == "켜는 것이 좋다"
            edit(change("mesh.element_size", 0.005)) # 내용이 바뀌면 앞의 풀이의 값을 보이지 않는다.
            @test settings()["analysis.buckling_check"]["value"] === nothing
        end

        @testset "고치는 중인 케이스와 다른 솔버" begin
            edit(change("geometry.step", "none.step"))
            answer = call("case_settings"; path="a.toml")
            @test occursin("미리 구하지 못했습니다", answer["note"]) && length(answer["settings"]) == 6
            for (example, path) in ["examples/solid3d/bolted_plates.toml" => "contact[1].search_distance", "examples/flow3d/dam_break_obstacle.toml" => "free_surface.gravity"]
                @test path in [entry["path"] for entry in call_operation(EXAMPLES, "case_settings", Dict{String, Any}("path" => example))["settings"]]
            end
            call("case_create"; path="echo.toml", text="[case]\nname = \"a\"\nsolver = \"echo\"\n")
            @test isempty(call("case_settings"; path="echo.toml")["settings"])
            # 흔들리는 조립품은 접촉이 모두 붙임일 때만 저절로 요소를 나눈다.
            cp(joinpath(REPOSITORY, "examples", "step", "lap_joint.step"), joinpath(folder, "joint.step"))
            shaken = "[case]\nname = \"s\"\nsolver = \"solid3d_harmonic\"\n[geometry]\nstep = \"joint.step\"\n[material]\nyoungs_modulus = 2e11\npoisson_ratio = 0.3\ndensity = 7800.0\n[analysis]\nfrequency_range = [1.0, 2.0]\n"
            contact = "[[part]]\nsolid = 1\nname = \"a\"\n[[part]]\nsolid = 2\nname = \"b\"\n[[contact]]\nparts = [\"a\", \"b\"]\ntype = \"frictionless\"\n"
            for (text, refines) in ((shaken, true), (shaken * contact, false))
                write(joinpath(folder, "shaken.toml"), text)
                entry = only(filter(entry -> entry["path"] == "mesh.stress_refinement", call("case_settings"; path="shaken.toml")["settings"]))
                @test entry["value"] == refines && (refines || occursin("접촉", entry["reason"]))
            end
            # 일정한 하중의 응력을 강성에 넣는지도 풀기 전에 보인다. 마찰 없는 접촉이 있으면 넣지 못한다.
            pull = "[[load]]\nfaces = [1]\nforce = [1.0, 0.0, 0.0]\nsteady = true\n"
            for (text, value, reason) in ((shaken, "off", "하중이 없음"), (shaken * pull, "on", "당기면"), (shaken * contact * pull, "off", "마찰 없는 접촉"))
                write(joinpath(folder, "shaken.toml"), text)
                entry = only(filter(entry -> entry["path"] == "analysis.load_stress", call("case_settings"; path="shaken.toml")["settings"]))
                @test entry["value"] == value && occursin(reason, entry["reason"])
            end
            # 조립품의 고유 진동에서 쓰지 않는 설정은 풀기 전에 이유를 보인다.
            write(joinpath(folder, "shaken.toml"), replace(shaken, "solid3d_harmonic" => "solid3d_modal", "frequency_range = [1.0, 2.0]" => ""))
            settings = Dict(entry["path"] => entry for entry in call("case_settings"; path="shaken.toml")["settings"])
            @test all(!isempty(settings[path]["reason"]) for path in ("mesh.stress_refinement", "analysis.geometric_nonlinearity", "analysis.load_stress"))
            # 열전도의 칸은 부품마다 정한다. 재질을 정하기 전에도 부품마다의 값을 보인다.
            write(joinpath(folder, "heat.toml"), "[case]\nname = \"h\"\nsolver = \"heat3d_steady\"\n[geometry]\nstep = \"joint.step\"\n")
            settings = Dict(entry["path"] => entry for entry in call("case_settings"; path="heat.toml")["settings"])
            @test settings["mesh.surface_level"]["value"] isa Integer && occursin("solid #37", settings["mesh.surface_level"]["reason"])
            @test !settings["mesh.goal_refinement"]["value"]
        end

        @testset "고친 기록" begin
            call("case_create"; path="b.toml", text="# 처음\n[case]\nname = \"b\"\nsolver = \"echo\"\n")
            @test isempty(call("case_history"; path="b.toml")["changes"]) && !call("case_history"; path="b.toml")["can_undo"]
            revise(edits...; author) = call("case_edit"; path="b.toml", revision=call("case_read"; path="b.toml")["revision"], author=author, edits=collect(Any, edits))
            revise(change("case.name", "c"); author="claude")
            revise(change("x.y", 1); author="gui")
            history = call("case_history"; path="b.toml")
            @test [entry["author"] for entry in history["changes"]] == ["gui", "claude"] && history["can_undo"]
            @test (history["changes"][2]["removed"], history["changes"][2]["added"]) == (["name = \"b\""], ["name = \"c\""])
            @test history["changes"][1]["added"] == ["[x]", "y = 1"] && isempty(history["changes"][1]["removed"])
            @test length(call("case_history"; path="b.toml", limit=1)["changes"]) == 1
            write(joinpath(folder, "b.toml"), "# 손으로 고침\n")
            after_hand = call("case_history"; path="b.toml")
            @test !after_hand["can_undo"] && !haskey(Dict(after_hand["changes"][1].entries), "added")
            @test NuriOperations.changed_lines("a\na\nb", "a\na\na\nb") == (String[], ["a"])
            @test NuriOperations.changed_lines("a", "a") == (String[], String[])
        end
    end
end
