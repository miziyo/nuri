# 접촉 해석: 맞닿은 부품 찾기, 판정, 부품마다의 결과와 접촉 압력의 그림.

const PRESSED_RINGS = """
[case]
name = "억지 끼움"
solver = "solid3d_contact"
[geometry]
step = "rings.step"
[material]
youngs_modulus = 200e9
poisson_ratio = 0.3
yield_strength = 355e6
[mesh]
element_size = 0.005
[[part]]
solid = 1
name = "inner"
[[part]]
solid = 2
name = "outer"
[[fixed]]
faces = [3, 9]
components = ["x"]
[[fixed]]
faces = [5, 11]
components = ["y"]
[[fixed]]
faces = [4, 10]
components = ["z"]
[[contact]]
parts = ["inner", "outer"]
type = "frictionless"
[[section]]
name = "hoop"
part = "inner"
position = [0.018, 0.018, 0.005]
normal = [-1.0, 1.0, 0.0]
"""

@testset "접촉 해석의 판정" begin
    quantity(name, value) = record("name" => name, "value" => value)
    quantity(name, value, parts) = record("name" => name, "value" => value, "parts" => parts)
    checks(status; change=0.0) = [record("name" => "stress_convergence", "status" => status, "text" => "이유", "change" => change)]
    stored(checks) = Dict("quantities" => [quantity("max_von_mises", 200e6), quantity("shaft_max_von_mises", 100e6), quantity("hub_max_von_mises", 200e6)], "checks" => checks)
    params(changes...) = merge(Dict{String, Any}("case" => Dict("solver" => "solid3d_contact"), "material" => Dict("yield_strength" => 400e6)), Dict{String, Any}(changes...))
    good = judge(params(), stored(checks("ok"; change=0.05)))
    @test (good["verdict"], good["part"]) == ("ok", "hub")
    @test good["safety_factor"] ≈ 400 / (200 * 1.05)
    # 부품의 재질이 따로 있으면 그 항복 강도로 잰다. 부품은 이름이나 번호로 적는다.
    for solid in ("shaft", 1)
        weak_shaft = params("part" => Any[Dict("solid" => solid, "material" => Dict("yield_strength" => 120e6))])
        weak = judge(weak_shaft, stored(checks("ok")))
        @test (weak["verdict"], weak["part"]) == ("fail", "shaft")
        @test weak["safety_factor"] ≈ 1.2
    end
    # 항복 강도를 모르거나 응력을 확인하지 못하면 판정하지 않는다.
    unknown = judge(params("material" => Dict()), stored(checks("ok")))
    @test unknown["verdict"] == "unknown" && any(occursin("shaft, hub", reason) for reason in unknown["reasons"])
    @test judge(params(), stored(checks("warning")))["verdict"] == "unknown"
    # 변위의 변화가 한도 (2%)는 넘어도 응력의 한도 (5%) 안이면, 그만큼을 오차로 더해서 판정한다.
    moved(change) = [checks("ok"); record("name" => "displacement_convergence", "status" => "warning", "text" => "이유", "change" => change)]
    @test judge(params(), stored(moved(0.03)))["verdict"] == "ok"
    @test judge(params(), stored(moved(0.03)))["safety_factor"] ≈ 400 / (200 * 1.03)
    @test judge(params(), stored(moved(0.06)))["verdict"] == "unknown"
    # 맞닿은 면의 평균 압력도 약한 쪽의 항복 강도와 견준다. 뺀 자리는 이유에 알린다.
    function pressed(pressure_pa)
        result = stored(checks("ok"))
        push!(result["quantities"], quantity("shaft-hub_mean_pressure", pressure_pa, ["shaft", "hub"]), quantity("excluded_von_mises_1", 9e9))
        return judge(params(), result)
    end
    @test pressed(100e6)["verdict"] == "ok" && any(occursin("1곳", reason) for reason in pressed(100e6)["reasons"])
    @test pressed(300e6)["verdict"] == "fail" && any(occursin("shaft-hub", reason) for reason in pressed(300e6)["reasons"])
    # 이름에 "-"가 있어도 맞닿은 두 부품의 항복 강도만 쓴다. "plate"는 이 접촉과 무관하다.
    strengths = Dict("plate" => 1e6, "plate-upper" => 400e6, "bolt" => 300e6)
    pressures = Dict("quantities" => [quantity("plate-upper-bolt_mean_pressure", 100e6, ["plate-upper", "bolt"])])
    @test NuriOperations.contact_pressure_margin(pressures, strengths, 0.0)[1] ≈ 3
    # 믿을 근거를 적지 않던 때의 결과도 판정하지 않는다.
    old = judge(params(), stored(JsonRecord[]))
    @test old["verdict"] == "unknown" && any(occursin("다시 풀면", reason) for reason in old["reasons"])
end

# 억지 끼움한 고리 (반지름 20 ~ 30 ~ 45 mm)의 안쪽 응력. 길이 방향의 응력은 0이다.
function ring_stress(pressure_pa, radius_m)
    inner_m, middle_m, outer_m = 0.02, 0.03, 0.045
    wall_m, share = radius_m < middle_m ? (inner_m, -middle_m^2 / (middle_m^2 - inner_m^2)) : (outer_m, middle_m^2 / (outer_m^2 - middle_m^2))
    radial_pa, hoop_pa = [share * pressure_pa * (1 + sign * (wall_m / radius_m)^2) for sign in (-1, 1)]
    return sqrt(radial_pa^2 + hoop_pa^2 - radial_pa * hoop_pa)
end

@testset "안쪽의 값: 부품이 여럿일 때 자를 자리와 겹친 자리" begin
    box(lo, hi) = (lo=lo, hi=hi)
    # 넓은 판 두 장과, 두 판을 지나는 볼트 두 개. y의 가운데가 넷을 모두 지난다.
    plates = [box((0.0, 0.0, 0.0), (10.0, 4.0, 1.0)), box((0.0, 0.0, 1.0), (10.0, 4.0, 2.0))]
    bolts = [box((1.0, 1.5, -1.0), (2.0, 2.5, 3.0)), box((8.0, 1.5, -1.0), (9.0, 2.5, 3.0))]
    @test NuriOperations.widest_cut([plates; bolts]) == (2, 2.0)
    # 길이 1의 격자 두 개가 x = 1.5 ~ 2에서 겹친다. 더 깊이 들어간 쪽의 번호가 나온다.
    grid(x) = Dict{String, Any}("lower_m" => [x, 0.0, 0.0], "spacing_m" => 1.0, "counts" => [2, 2, 2])
    volume = Dict{String, Any}("grids" => [grid(1.0), grid(1.5)])
    numbers, weights = NuriOperations.inner_cell(volume, [fill(-1.0, 8); fill(-2.0, 8)], (1.75, 0.5, 0.5))
    @test extrema(numbers) == (9, 16) && sum(weights) ≈ 1
    @test extrema(NuriOperations.inner_cell(volume, [fill(-1.0, 8); fill(1.0, 8)], (1.75, 0.5, 0.5))[1]) == (1, 8)
    @test NuriOperations.inner_cell(volume, fill(1.0, 16), (1.75, 0.5, 0.5)) === nothing
end

@testset "맞닿은 부품 찾기와 접촉 해석의 결과" begin
    mktempdir() do folder
        project = Project(folder)
        call(name; input...) = call_operation(project, name, Dict{String, Any}(String(key) => value for (key, value) in input))
        cp(joinpath(REPOSITORY, "examples", "step", "press_fit.step"), joinpath(folder, "rings.step"))
        write(joinpath(folder, "a.toml"), PRESSED_RINGS)
        for path in ("rings.step", "a.toml")
            found = call("contact_find"; path=path)
            contact = only(found["contacts"])
            @test length(found["parts"]) == 2 && contact["parts"] == found["parts"]
            @test contact["state"] == "overlapping" && contact["automatic"] == "bonded"
            @test contact["lowest_gap_m"] ≈ -3e-5 rtol = 0.02
            # 둘째 부품의 면 번호는 첫 부품의 면 6개 다음부터다.
            @test only(contact["faces"][1]) <= 6 < only(contact["faces"][2]) <= 12
        end
        @test call("contact_find"; path="a.toml")["parts"] == ["inner", "outer"]
        @test failure_code(project, "contact_find", Dict("path" => "none.step")) == "not_found"
        write(joinpath(folder, "note.txt"), "글")
        @test failure_code(project, "contact_find", Dict("path" => "note.txt")) == "invalid_path"
        write(joinpath(folder, "broken.toml"), "[case")
        @test failure_code(project, "contact_find", Dict("path" => "broken.toml")) == "invalid_toml"
        @test call("case_check"; path="a.toml")["errors"] == []

        run_id = call("run_start"; path="a.toml", threads=1)["run_id"]
        @test wait_for_run(project, run_id)["state"] == "done"
        result = call("result_read"; run_id=run_id)
        amount(name) = only(entry["value"] for entry in result["quantities"] if entry["name"] == name)
        lame_pa = 38.46e6
        @test amount("inner-outer_mean_pressure") ≈ lame_pa rtol = 0.01
        # 안쪽 고리의 단면은 둘레로 눌린다: N = −p × 닿은 반지름 30 mm × 두께 10 mm
        @test amount("hoop_normal_force") ≈ -lame_pa * 0.03 * 0.01 rtol = 0.01
        @test amount("hoop_area") ≈ 0.01 * 0.01 rtol = 5e-3
        @test amount("max_von_mises") == max(amount("inner_max_von_mises"), amount("outer_max_von_mises"))
        @test amount("max_contact_pressure") == amount("inner-outer_max_pressure")
        @test [check["name"] for check in result["checks"]] == ["displacement_convergence", "stress_convergence"]
        @test result["judgement"]["part"] == "inner"

        # 크게 돌아간 부품이 있으면 작은 변형 가정이 깨지므로 주의를 남긴다.
        solved = cd(() -> NuriCore.run_case(NuriCore.load_case("a.toml")), folder)
        push!(solved.decisions, NuriCore.SettingDecision("result.large_rotation", "outer", :auto, "경고: 돌아감"))
        turned = only(check for check in NuriOperations.result_checks(solved) if check["name"] == "small_rotation")
        @test turned["status"] == "warning" && occursin("outer", turned["text"])

        field = call("result_field"; run_id=run_id)
        bytes = read(joinpath(folder, field["data_file"]))
        function numbers(name, type)
            entry = only(item for item in field["arrays"] if item["name"] == name)
            return ltoh.(reinterpret(type, bytes[entry["offset"]+1:entry["offset"]+4*entry["length"]]))
        end
        @test [item["name"] for item in field["fields"]] == ["von_mises", "displacement", "contact_pressure", "von_mises_inside", "displacement_inside"]
        pressures_pa = numbers("contact_pressure", Float32)
        @test length(pressures_pa) == field["vertex_count"]
        faces = numbers("vertex_face", UInt32)
        @test sort(unique(faces)) == 1:12
        # 맞닿은 두 면에만 압력이 있고, 그 값은 라메 식에 가깝다.
        touching = [only(numbers) for numbers in only(call("contact_find"; path="rings.step")["contacts"])["faces"]]
        for face in 1:12
            shown = pressures_pa[faces .== face]
            if face in touching
                @test sum(shown) / length(shown) ≈ lame_pa rtol = 0.05
            else
                @test all(==(Float32(NuriOperations.NO_VALUE)), shown)
            end
        end
        @testset "부품 안쪽의 응력은 라메 식과 같다" begin
            @test length(field["volume"]["grids"]) == 2
            @test length(numbers("von_mises_inside", Float32)) == sum(grid -> prod(grid["counts"]), field["volume"]["grids"])
            at(radius_m, angle) = Dict{String, Any}("point_m" => [radius_m * cosd(angle), radius_m * sind(angle), 0.005])
            radii_m, angles = (0.023, 0.026, 0.029, 0.031, 0.036, 0.042), (20, 45, 70)
            probed = call("result_probe"; run_id=run_id, points=Any[at(radius_m, angle) for radius_m in radii_m for angle in angles])["points"]
            expected_pa = [ring_stress(lame_pa, radius_m) for radius_m in radii_m for angle in angles]
            found_pa = [only(value["value"] for value in point["values"] if value["name"] == "von_mises_inside") for point in probed]
            @test found_pa ≈ expected_pa rtol = 0.02
            @test all(isapprox.(found_pa, expected_pa; rtol=0.04))
        end
    end
end

@testset "항복한 부품이 있는 조립품의 판정" begin
    amount(name, value) = record("name" => name, "value" => value)
    checked(status="ok") = [record("name" => "plastic_convergence", "status" => status, "text" => "이유", "change" => 0.02)]
    function stored(strain; hub_pa=100e6, checks=checked())
        quantities = [amount("shaft_max_von_mises", 125e6), amount("hub_max_von_mises", hub_pa), amount("shaft_max_plastic_strain", strain), amount("max_plastic_strain", strain)]
        return Dict("quantities" => quantities, "checks" => checks)
    end
    params(changes...) = merge(Dict{String, Any}("case" => Dict("solver" => "solid3d_contact"), "material" => Dict("yield_strength" => 300e6),
                                                 "part" => Any[Dict("solid" => 1, "name" => "shaft", "material" => Dict("name" => "soft", "plastic_stress" => [120e6]))]), Dict{String, Any}(changes...))
    # 하중 없이 끼우기만 하면 하중을 키워서 풀 필요가 없다.
    good = judge(params(), stored(0.01))
    @test (good["verdict"], good["part"], good["safety_factor"], good["plastic_strain"]) == ("ok", "shaft", nothing, 0.01)
    @test occursin("1.0%", first(good["reasons"]))
    @test judge(params(), stored(0.06))["verdict"] == "fail"
    @test judge(params("criteria" => Dict("plastic_strain" => 0.005)), stored(0.01))["verdict"] == "fail"
    @test judge(params(), stored(0.01; checks=checked("warning")))["verdict"] == "unknown"
    # 탄성으로 푼 부품은 항복 강도로 잰다: 300 / 250 = 1.2 < 1.5.
    weak = judge(params(), stored(0.01; hub_pa=250e6))
    @test (weak["verdict"], weak["part"]) == ("fail", "hub")
    @test judge(params("material" => Dict()), stored(0.01))["verdict"] == "unknown"
    # 재질을 부품의 번호로 적으면 조립품의 차례로 찾는다. 사전의 차례에 따르지 않는지 여러 이름으로 본다.
    for name in ("a", "bracket", "cover", "zinc")
        numbered = Dict("quantities" => [amount("$(name)_max_von_mises", 125e6), amount("hub_max_von_mises", 250e6), amount("$(name)_max_plastic_strain", 0.01)], "checks" => checked())
        parts = Any[Dict("solid" => 1, "material" => Dict("name" => "soft", "plastic_stress" => [120e6])), Dict("solid" => 2, "material" => Dict("name" => "hard", "yield_strength" => 500e6))]
        @test judge(params("part" => parts), numbered)["verdict"] == "ok"
    end
    # 하중이 있으면 1.5배로 키워서 풀어야 만족한다. 그때 탄성인 부품은 키운 응력으로 1배만 버티면 된다.
    loaded(factors...) = params("load" => Any[Dict("faces" => [1])], "analysis" => Dict("load_factors" => collect(Float64, factors)))
    @test judge(loaded(1.0), stored(0.01))["verdict"] == "unknown"
    # 정한 변위로 누르거나 온도를 올리는 것도 하중이다.
    @test judge(params("fixed" => Any[Dict("faces" => [1], "displacement" => [1e-3, 0.0, 0.0])]), stored(0.01))["verdict"] == "unknown"
    @test judge(params("fixed" => Any[Dict("faces" => [1], "displacement" => [0.0, 0.0, 0.0])]), stored(0.01))["verdict"] == "ok"
    @test judge(params("temperature" => Dict("rise" => 50.0)), stored(0.01))["verdict"] == "unknown"
    @test judge(loaded(1.5), stored(0.01; hub_pa=250e6))["verdict"] == "ok"
    @test judge(loaded(1.5, 0.0), stored(0.01))["verdict"] == "unknown"
    @test occursin("항복하는 부품이 없습니다", first(judge(loaded(1.0), stored(0.0))["reasons"]))
end

@testset "항복하는 고리의 결과" begin
    mktempdir() do folder
        project = Project(folder)
        call(name; input...) = call_operation(project, name, Dict{String, Any}(String(key) => value for (key, value) in input))
        cp(joinpath(REPOSITORY, "examples", "step", "press_fit.step"), joinpath(folder, "rings.step"))
        example = read(joinpath(REPOSITORY, "examples", "solid3d", "press_fit_yielding.toml"), String)
        # 점의 이름이 "inner_max"여도 부품 "inner"의 최댓값과 섞이지 않는다.
        point = "\n[[point]]\nname = \"inner_max\"\npart = \"inner\"\nposition = [0.018, 0.018, 0.005]\n"
        write(joinpath(folder, "a.toml"), replace(example, "examples/step/press_fit.step" => "rings.step") * point)
        @test call("case_check"; path="a.toml")["errors"] == []
        run_id = call("run_start"; path="a.toml", threads=1)["run_id"]
        @test wait_for_run(project, run_id)["state"] == "done"
        result = call("result_read"; run_id=run_id)
        amounts = Dict(entry["name"] => entry["value"] for entry in result["quantities"])
        @test 0 < amounts["inner_max_plastic_strain"] < 0.01
        @test amounts["max_plastic_strain"] == amounts["inner_max_plastic_strain"] && !haskey(amounts, "outer_max_plastic_strain")
        @test 60e6 < amounts["inner_max_von_mises"] < 65e6
        @test [check["name"] for check in result["checks"]] == ["displacement_convergence", "stress_convergence", "plastic_convergence"]
        @test result["judgement"]["verdict"] == "ok" && result["judgement"]["part"] == "inner"
        # 정한 점의 값은 3D에서 같은 자리를 누른 값과 같다.
        probed = only(call("result_probe"; run_id=run_id, points=Any[Dict{String, Any}("point_m" => [0.018, 0.018, 0.005])])["points"])["values"]
        shown(name) = only(value["value"] for value in probed if value["name"] == name)
        @test amounts["inner_max_point_von_mises"] ≈ shown("von_mises_inside") rtol = 0.02
        @test hypot(amounts["inner_max_point_displacement"]...) ≈ shown("displacement_inside") rtol = 0.02
        @test amounts["inner_max_point_plastic_strain"] ≈ shown("plastic_strain_inside") rtol = 0.1
        @test result["judgement"]["plastic_strain"] == amounts["max_plastic_strain"]
        field = call("result_field"; run_id=run_id)
        @test [item["name"] for item in field["fields"]] ⊇ ["plastic_strain", "plastic_strain_inside", "contact_pressure"]
        bytes = read(joinpath(folder, field["data_file"]))
        function numbers(name, type)
            entry = only(item for item in field["arrays"] if item["name"] == name)
            return ltoh.(reinterpret(type, bytes[entry["offset"]+1:entry["offset"]+4*entry["length"]]))
        end
        strains, faces = numbers("plastic_strain", Float32), numbers("vertex_face", UInt32)
        @test maximum(strains[faces .<= 6]) ≈ amounts["max_plastic_strain"] rtol = 0.1
        # 탄성인 바깥 고리에는 값이 0이거나 없다.
        @test maximum(strains[faces .> 6]) <= 0
    end
end
