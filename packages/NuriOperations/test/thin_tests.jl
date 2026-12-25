# 막대로 된 뼈대: 키 검사, 결과표, 판정.

const HANGING_FRAME = """
[case]
name = "매단 뼈대"
solver = "thin3d_static"
[geometry]
points = [[0, 0, 0], [1, 0, 0], [1, 0, 1]]
[material]
youngs_modulus = 200e9
poisson_ratio = 0.3
yield_strength = 355e6
[[beam]]
name = "arm"
lines = [[1, 2]]
section = { shape = "rectangle", width = 0.02, height = 0.04 }
[[beam]]
name = "rod"
lines = [[2, 3]]
joints = "pinned"
section = { shape = "circle", diameter = 0.01 }
[[fixed]]
points = [1, 3]
[[load]]
points = [2]
force = [-500.0, 0.0, -2000.0]
[[point]]
name = "corner"
position = [1, 0, 0]
"""

@testset "뼈대의 키 검사" begin
    check(text) = check_case_text(EXAMPLES, text)
    @test check(HANGING_FRAME)["ok"]
    messages(text) = join([issue["message"] for issue in check(text)["errors"]], "\n")
    @test occursin("width", messages(replace(HANGING_FRAME, "width = 0.02, " => "")))
    @test !check(replace(HANGING_FRAME, "\"pinned\"" => "\"pined\""))["ok"]
    @test !check(replace(HANGING_FRAME, "[[load]]\npoints = [2]" => "[[load]]\nbeam = \"arm\""))["ok"]
    for name in ("crane_truss", "crane_frame", "slender_beams", "rc_wall_2d", "rc_cantilever", "wrinkled_sheet", "crossed_tubes")
        @test check(example_text("structural_tutorials/$(name).toml"))["ok"]
    end
end

@testset "뼈대의 결과표와 판정" begin
    params = TOML.parse(HANGING_FRAME)
    case = NuriCore.Case("frame", "thin3d_static", params)
    result = NuriCore.run_case(case)
    stored = parse_json(json_text(result_record(case, result)))
    values = Dict(entry["name"] => entry["value"] for entry in stored["quantities"])
    @test values["max_von_mises"] == max(values["arm_max_von_mises"], values["rod_max_von_mises"])
    @test values["arm_max_compression"] ≈ 500 rtol = 1e-3
    @test values["support_1_force"][3] + values["support_3_force"][3] ≈ 2000
    @test values["corner_displacement"][3] < 0
    @test only(stored["checks"])["status"] == "ok"
    verdict = judge(params, stored)
    strongest = minimum(355e6 / values["$(name)_max_von_mises"] for name in ("arm", "rod"))
    @test verdict["safety_factor"] ≈ min(strongest, values["column_load_factor"])
    @test verdict["verdict"] == "ok"
    # 항복 강도가 없으면 판정하지 못한다. 눌린 막대가 좌굴하면 항복 강도가 없어도 불합격이다.
    delete!(params["material"], "yield_strength")
    @test judge(params, stored)["verdict"] == "unknown"
    params["criteria"] = Dict("safety_factor" => 2 * values["column_load_factor"])
    @test judge(params, stored)["verdict"] == "fail"
end

const SHELF = """
[case]
name = "선반"
solver = "thin3d_static"
[geometry]
points = [[0, 0, 0], [0.4, 0, 0], [0.4, 1, 0], [0, 1, 0]]
[material]
youngs_modulus = 200e9
poisson_ratio = 0.3
yield_strength = 235e6
[[shell]]
name = "shelf"
corners = [[1, 2, 3, 4]]
thickness = 0.004
[[fixed]]
edges = [[1, 4]]
[[load]]
shells = ["shelf"]
pressure = 200.0
[mesh]
element_size = 0.1
[[point]]
name = "middle"
position = [0.2, 0.5, 0]"""

@testset "껍질의 키 검사" begin
    check(text) = check_case_text(EXAMPLES, text)
    @test check(SHELF)["ok"]
    @test !check(replace(SHELF, "[1, 2, 3, 4]" => "[1, 2, 3]"))["ok"]
    @test !check(replace(SHELF, "thickness = 0.004" => ""))["ok"]
    @test !check(replace(SHELF, "pressure = 200.0" => "pressure = 200.0\nforce = [0, 0, 1]"))["ok"]
    @test !check(replace(SHELF, "edges = [[1, 4]]" => "edges = [[1, 4]]\npoints = [1]"))["ok"]
end

@testset "껍질의 결과표와 판정" begin
    run_text(text) = begin
        params = TOML.parse(text)
        case = NuriCore.Case("shelf", "thin3d_static", params)
        return params, parse_json(json_text(result_record(case, NuriCore.run_case(case))))
    end
    params, stored = run_text(SHELF)
    values = Dict(entry["name"] => entry["value"] for entry in stored["quantities"])
    @test values["max_von_mises"] == values["shelf_max_von_mises"]
    @test values["support_fixed_1_force"][3] ≈ 200 * 0.4
    @test values["middle_top_von_mises"] ≈ values["middle_bottom_von_mises"]
    @test only(stored["checks"])["status"] == "ok"
    verdict = judge(params, stored)
    @test verdict["safety_factor"] ≈ 235e6 / values["shelf_max_von_mises"]
    # 층마다 자기 강도로 판정한다. 한 층의 강도만 있으면 판정하지 못한다.
    layered = replace(SHELF, "thickness = 0.004" => "layer = [{ thickness = 0.002, material = { yield_strength = 1e6 } }, { thickness = 0.002 }]")
    params, stored = run_text(layered)
    values = Dict(entry["name"] => entry["value"] for entry in stored["quantities"])
    @test judge(params, stored)["safety_factor"] ≈ 1e6 / values["shelf_layer1_max_von_mises"]
    # 철근 콘크리트는 콘크리트의 압축 강도로 판정하고 필요한 철근을 알린다.
    params, stored = run_text(SHELF * "\n[[reinforcement]]\nshell = \"shelf\"\nyield_stress = 400e6\ncompressive_strength = 30e6\n")
    values = Dict(entry["name"] => entry["value"] for entry in stored["quantities"])
    verdict = judge(params, stored)
    @test verdict["safety_factor"] ≈ 30e6 / -values["shelf_concrete_stress"]
    @test any(reason -> occursin("철근", reason), verdict["reasons"])
end
