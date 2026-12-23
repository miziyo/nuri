# 자동으로 지운 작은 특징의 목록과, [[protect]]로 되살려 다시 풀기.

@testset "지운 특징의 목록과 되살리기" begin
    tabs_case = """
    [case]
    name = "돌기가 있는 보"
    solver = "solid3d_static"
    [geometry]
    step = "beam_tabs.step"
    [material]
    youngs_modulus = 200e9
    poisson_ratio = 0.3
    [mesh]
    element_size = 0.01
    [[fixed]]
    faces = [1]
    [[load]]
    faces = [6]
    force = [0.0, 0.0, -1000.0]
    """
    defeaturing = """
    [defeaturing]
    mode = "auto"
    [goal]
    type = "displacement"
    direction = [0.0, 0.0, 1.0]
    region = { type = "box", center = [0.195, 0.025, 0.025], size = [0.01, 0.05, 0.05] }
    """
    mktempdir() do folder
        project = Project(folder)
        call(name; input...) = call_operation(project, name, Dict{String, Any}(String(key) => value for (key, value) in input))
        cp(joinpath(REPOSITORY, "examples", "step", "beam_tabs.step"), joinpath(folder, "beam_tabs.step"))
        start(name, text) = (write(joinpath(folder, name), text); call("run_start"; path=name, threads=1)["run_id"])
        function finished(run_id)
            @test wait_for_run(project, run_id)["state"] == "done"
            return call("result_read"; run_id=run_id)
        end
        deflection(result) = only(entry["value"] for entry in result["quantities"] if entry["name"] == "max_displacement")
        check_names(result) = [check["name"] for check in result["checks"]]

        runs = start("whole.toml", tabs_case), start("removed.toml", tabs_case * defeaturing)
        whole, removed = finished.(runs)
        @test isempty(whole["features"])
        @test "removed_features" ∉ check_names(whole)

        features = removed["features"]
        @test [feature["number"] for feature in features] == [1, 2, 3]
        @test [feature["kind"] for feature in features] == ["protrusion", "protrusion", "cavity"]
        @test all(feature["state"] == "removed" for feature in features)
        # 추정한 상한이 실제로 바뀐 비율보다 크고, 문턱 (1%)보다 작다.
        change = abs(deflection(removed) / deflection(whole) - 1)
        @test 0 < change < maximum(feature["change"] for feature in features) < 0.01
        # 지름 8 mm, 길이 50 mm인 구멍. 표본 격자의 간격 (4 mm)만큼 다를 수 있다.
        @test all(abs.(features[3]["size_m"] .- (0.008, 0.05, 0.008)) .<= 0.004 + 1e-9)
        @test all(abs.(features[3]["center_m"] .- (0.17, 0.025, 0.025)) .<= 0.002)
        # 지운 자리의 응력을 모르므로 기준으로 판정하지 않는다.
        @test only(check["status"] for check in removed["checks"] if check["name"] == "removed_features") == "unknown"

        protection(feature) = """
        [[protect]]
        name = "되살린 특징 $(feature["number"])"
        type = "box"
        center = $(Float64.(feature["lower_m"] .+ feature["size_m"] ./ 2))
        size = $(Float64.(feature["size_m"]))
        """
        runs = start("one.toml", tabs_case * defeaturing * protection(features[1])),
               start("all.toml", tabs_case * defeaturing * join(protection.(features)))
        one, all_restored = finished.(runs)
        @test [feature["state"] for feature in one["features"]] == ["kept", "removed", "removed"]
        @test occursin("되살린 특징 1", one["features"][1]["reason"])
        @test all(feature["state"] == "kept" for feature in all_restored["features"])
        @test deflection(all_restored) == deflection(whole)
        @test "removed_features" ∉ check_names(all_restored)
    end
end
