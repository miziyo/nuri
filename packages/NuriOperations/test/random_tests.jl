# 불규칙한 진동 (solid3d_random): 피로 손상과 판정, 케이스의 검사와 자동 설정, 결과의 값과 3D.

# 한 진동수 (100 Hz)로만 흔들려 크기가 레일리 분포인 자리.
narrow_place(rms_pa; mean_pa=0.0) = record("moments" => rms_pa^2 .* [1.0, 1e2, 1e4, 1e8], "mean_Pa" => mean_pa)

@testset "불규칙한 진동의 피로 손상" begin
    strength = NuriOperations.FatigueStrength(100e6, nothing, "시험")
    moments(place) = NuriOperations.NuriSolid3D.SpectralMoments(place["moments"]...)
    rate(rms_pa; sensitivity=0.0, mean_pa=0.0, factor=1.0) = NuriOperations.damage_rate(strength, sensitivity, moments(narrow_place(rms_pa)), mean_pa, factor)
    # 되풀이가 모두 백만 번의 강도보다 크면 손상은 100 × (σ/σ_D)⁵ × √2⁵ Γ(7/2) / 10⁶이다.
    @test rate(10e9) ≈ 100 * 100.0^5 * 15 * sqrt(pi / 2) / 1e6 rtol = 1e-3
    # 모두 작으면 기울기가 9다: √2⁹ Γ(11/2) = 945 √(π/2)
    @test rate(1e6) ≈ 100 * 0.01^9 * 945 * sqrt(pi / 2) / 1e6 rtol = 1e-3
    @test rate(50e6; factor=2.0) ≈ rate(100e6)
    @test rate(0.0) == 0
    # 당기는 응력은 손상을 키우고, 누르는 응력은 그대로 본다.
    @test rate(50e6; sensitivity=0.2, mean_pa=50e6) > rate(50e6)
    @test rate(50e6; sensitivity=0.2, mean_pa=NuriOperations.NuriSolid3D.mean_stress([-50e6 0 0; 0 0 0; 0 0 0])) == rate(50e6)
    margin(rms_pa, time_s) = NuriOperations.damage_margin(factor -> rate(rms_pa; factor=factor), time_s)
    @test rate(20e6; factor=margin(20e6, 3600)) * 3600 ≈ NuriOperations.ALLOWED_DAMAGE rtol = 1e-6
    @test margin(40e6, 3600) ≈ margin(20e6, 3600) / 2 rtol = 1e-9
    @test margin(20e6, 36000) < margin(20e6, 3600)
end

@testset "불규칙한 진동의 판정" begin
    function stored(rms_pa; half_pa=sqrt(2) * rms_pa, steady_pa=0.0, damping="unknown", status="ok")
        check = record("name" => "random_stress", "status" => "ok", "text" => "3σ", "has_steady" => steady_pa > 0, "total_Pa" => steady_pa + 3 * rms_pa,
                       "half_damping_total_Pa" => steady_pa + 3 * half_pa, "places" => [narrow_place(rms_pa; mean_pa=steady_pa)], "half_damping_places" => [narrow_place(half_pa; mean_pa=steady_pa)])
        return Dict("quantities" => [], "checks" => [record("name" => "stress_convergence", "status" => status, "text" => "이유", "change" => 0.03),
                                                     record("name" => "damping", "status" => damping, "text" => "감쇠"), check])
    end
    function params(; time_s=3600.0, material...)
        steel = Dict{String, Any}("yield_strength" => 330e6, "tensile_strength" => 470e6, "fatigue_group" => "steel")
        return Dict("case" => Dict("solver" => "solid3d_random"), "criteria" => time_s === nothing ? Dict() : Dict("shaking_time" => time_s),
                    "material" => merge(steel, Dict{String, Any}(String(key) => value for (key, value) in material)))
    end
    good = judge(params(), stored(10e6))
    @test good["verdict"] == "ok"
    @test good["safety_factor"] ≈ 330 / (30 * 1.03)
    fatigue = good["fatigue"]
    @test fatigue["safety_factor"] > 1.5 && fatigue["damage"] < 0.3 && fatigue["shaking_time_s"] == 3600
    # 견디는 시간은 응력을 안전 기준만큼 키우고 감쇠비가 절반일 때의 시간이다.
    @test fatigue["life_s"] > 3600
    @test any(occursin("감쇠비가 가정한 값의 절반이면", reason) for reason in good["reasons"])
    # 견디는 시간만큼 흔들면 감쇠비가 절반일 때의 여유가 기준과 같다. 조금 더 흔들면 판정하지 못한다.
    middle = judge(params(), stored(25e6))["fatigue"]["life_s"]
    @test judge(params(; time_s=0.99 * middle), stored(25e6))["verdict"] == "ok"
    longer = judge(params(; time_s=1.01 * middle), stored(25e6))
    @test longer["verdict"] == "unknown" && any(occursin("잰 감쇠비", reason) for reason in longer["reasons"])
    @test judge(params(; time_s=1e3 * middle), stored(25e6))["verdict"] == "fail"
    # 감쇠비를 직접 적으면 절반을 보지 않는다.
    @test judge(params(; time_s=1.01 * middle), stored(25e6; damping="ok"))["verdict"] == "ok"
    # 항복: 일정한 응력 + 3σ
    @test judge(params(), stored(10e6; steady_pa=250e6))["verdict"] == "fail"
    # 일정하게 당기는 응력은 피로를 앞당긴다.
    pulled = judge(params(), stored(10e6; steady_pa=100e6))
    @test pulled["fatigue"]["safety_factor"] < fatigue["safety_factor"] && any(occursin("평균 응력 민감도", reason) for reason in pulled["reasons"])
    # 시간이나 피로 강도를 모르면 판정하지 않는다. 시간을 몰라도 견디는 시간은 알린다.
    timeless = judge(params(; time_s=nothing), stored(10e6))
    @test timeless["verdict"] == "unknown" && timeless["fatigue"]["safety_factor"] === nothing && timeless["fatigue"]["life_s"] ≈ fatigue["life_s"]
    @test judge(params(; fatigue_group=nothing), stored(10e6))["verdict"] == "unknown"
    # 시험한 피로 강도만 있으면 평균 응력의 영향을 모른다.
    tested = Dict("fatigue_strength" => 100e6, "tensile_strength" => nothing, "fatigue_group" => nothing)
    only_tested = merge(params(), Dict("material" => merge(params()["material"], tested)))
    @test judge(only_tested, stored(10e6))["verdict"] == "ok"
    @test judge(only_tested, stored(10e6; steady_pa=50e6))["verdict"] == "unknown"
    @test judge(params(), stored(10e6; status="warning"))["verdict"] == "unknown"
    @test judge(params(), Dict("quantities" => [], "checks" => []))["verdict"] == "unknown"
end

const RANDOM_PLATE = """
[case]
name = "트럭에 실은 판"
solver = "solid3d_random"
[geometry]
step = "plate.step"
[material]
youngs_modulus = 200e9
poisson_ratio = 0.3
density = 7800.0
yield_strength = 235e6
tensile_strength = 360e6
fatigue_group = "steel"
[mesh]
element_size = 0.01
[[fixed]]
face = "x_min"
[[load]]
face = "x_max"
force = [0.0, 0.0, -30.0]
[base]
direction = [0.0, 0.0, 1.0]
acceleration_spectrum = [[20.0, 2.0], [2000.0, 2.0]]
[[point]]
name = "tip"
position = [0.05, 0.0, 0.0]
[analysis]
response_tolerance = 0.2
[criteria]
shaking_time = 3600.0
"""

@testset "불규칙한 진동의 케이스와 결과" begin
    @test isempty(error_codes(replace(RANDOM_PLATE, "plate.step" => "examples/step/plate_hole.step")))
    broken(table) = error_codes(replace(RANDOM_PLATE, "plate.step" => "examples/step/plate_hole.step", "[[20.0, 2.0], [2000.0, 2.0]]" => table))
    @test broken("[[20.0, 2.0, 1.0]]") == ["wrong_type"]
    @test broken("[20.0, 2.0]") == ["wrong_type"]
    @test broken("[[20.0, 2.0], [2000.0, 0.0]]") == ["out_of_range"]
    mktempdir() do folder
        project = Project(folder)
        call(name; input...) = call_operation(project, name, Dict{String, Any}(String(key) => value for (key, value) in input))
        cp(joinpath(REPOSITORY, "examples", "step", "plate_hole.step"), joinpath(folder, "plate.step"))
        write(joinpath(folder, "a.toml"), RANDOM_PLATE)
        settings = Dict(entry["path"] => entry for entry in call("case_settings"; path="a.toml")["settings"])
        @test settings["analysis.damping_ratio"]["value"] == 0.02
        @test settings["analysis.load_stress"]["value"] == "on" && occursin("피로", settings["analysis.load_stress"]["reason"])
        run_id = call("run_start"; path="a.toml", threads=1)["run_id"]
        @test wait_for_run(project, run_id)["state"] == "done"
        result = call("result_read"; run_id=run_id, series=["base_acceleration_density", "peak_point_von_mises_density", "tip_acceleration_density"])
        amounts = Dict(entry["name"] => entry for entry in result["quantities"])
        amount(name) = amounts[name]["value"]
        @test amount("base_rms_acceleration") ≈ sqrt(2.0 * 1980)
        @test 0 < amount("max_peak_von_mises") - amount("peak_point_steady_von_mises") <= 3 * amount("max_rms_von_mises") * (1 + 1e-9)
        @test amount("resonance_1") ≈ 790 rtol = 0.05
        @test amount("tip_rms_displacement") <= amount("max_rms_displacement") * (1 + 1e-9)
        @test [check["name"] for check in result["checks"]] == ["response_convergence", "stress_convergence", "damping", "random_stress"]
        @test all(length(series["values"]) == length(series["along_values"]) for series in result["series"])
        judgement = result["judgement"]
        @test judgement["fatigue"]["damage"] > 0
        @test judgement["safety_factor"] ≈ 235e6 / (amount("max_peak_von_mises") * (1 + result["checks"][2]["change"])) rtol = 1e-6
        view = call("result_field"; run_id=run_id)
        types = Dict(entry["name"] => entry["type"] for entry in view["arrays"])
        @test types["triangles"] == types["edges"] == "uint32" && types["normals"] == "int8" && types["displacement"] == "float32"
        fields = Dict(entry["name"] => entry for entry in view["fields"])
        names = ("peak_von_mises", "rms_von_mises", "rms_displacement")
        @test Set(keys(fields)) == Set(name * ending for name in names for ending in ("", "_inside"))
        for name in names
            place = amounts["max_$(name)"]["location_m"]
            values = Dict(entry["name"] => entry["value"] for entry in only(call("result_probe"; run_id=run_id, points=[Dict{String, Any}("point_m" => place)])["points"])["values"])
            @test values[name] ≈ amount("max_$(name)") rtol = 0.05
            @test fields[name]["limit"] == amount("max_$(name)")
        end
    end
end
