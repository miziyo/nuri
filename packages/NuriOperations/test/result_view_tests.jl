# 결과의 판정, 지금 케이스의 결과인지, 화면에 그릴 표면의 값.

import NuriOperations: judge
import NuriSolid3D

const PULLED_PLATE = """
[case]
name = "당긴 판"
solver = "solid3d_static"
[geometry]
step = "plate.step"
[material]
name = "S355"
youngs_modulus = 210e9
poisson_ratio = 0.3
yield_strength = 355e6
[mesh]
element_size = 0.006
[[fixed]]
face = "x_min"
[[load]]
face = "x_max"
pressure = -100e6
[analysis]
buckling_check = "off"
"""

@testset "판정" begin
    quantity(name, value) = record("name" => name, "value" => value)
    checked(status; change=0.0) = [record("name" => "stress_convergence", "status" => status, "text" => "이유", "change" => change)]
    stored(stress_pa, checks; more=JsonRecord[]) = Dict("quantities" => [quantity("max_von_mises", stress_pa); more], "checks" => checks)
    params = Dict("case" => Dict("solver" => "solid3d_static"), "material" => Dict("yield_strength" => 300e6))
    with(changes...) = merge(params, Dict(changes...))
    good = judge(params, stored(100e6, checked("ok"; change=0.02)))
    @test good["verdict"] == "ok" && good["required"] == 1.5
    @test good["safety_factor"] ≈ 300 / (100 * 1.02)
    # 응력의 오차까지 더하면 기준에 못 미친다.
    @test judge(params, stored(199e6, checked("ok")))["verdict"] == "ok"
    @test judge(params, stored(199e6, checked("ok"; change=0.02)))["verdict"] == "fail"
    @test judge(with("criteria" => Dict("safety_factor" => 4)), stored(100e6, checked("ok")))["verdict"] == "fail"
    # 응력을 확인하지 못했거나 항복 강도를 모르면 만족한다고도, 약하다고도 하지 않는다.
    for (case, checks) in ((params, checked("unknown")), (params, checked("warning")), (params, JsonRecord[]), (with("material" => Dict()), checked("ok")))
        @test judge(case, stored(100e6, checks))["verdict"] == "unknown"
        @test judge(case, stored(900e6, checks))["verdict"] == "unknown"
    end
    @test judge(with("material" => Dict()), stored(100e6, checked("ok")))["safety_factor"] === nothing
    # 좌굴은 응력과 따로 본다.
    @test judge(params, stored(1e6, checked("ok"); more=[quantity("buckling_load_factor", 1.2)]))["verdict"] == "fail"
    # 특징을 지우고 풀었으면 좌굴로도 판정하지 않는다.
    simplified = [checked("ok"); record("name" => "removed_features", "status" => "unknown", "text" => "특징을 지우고 풀었습니다.")]
    @test judge(params, stored(1e6, simplified; more=[quantity("buckling_load_factor", 1.2)]))["verdict"] == "unknown"
    @test judge(params, stored(1e6, checked("ok"); more=[quantity("buckling_load_factor", -3.0)]))["verdict"] == "ok"
    excluded = judge(params, stored(1e6, checked("ok"); more=[quantity("excluded_von_mises_1", 9e9)]))
    @test excluded["verdict"] == "ok" && any(occursin("1곳", reason) for reason in excluded["reasons"])
    # 영구 변형을 풀었으면 응력이 아니라 영구 변형률과 풀어 본 하중의 배수로 판정한다.
    strained(strain, checks=checked("ok")) = stored(310e6, checks; more=[quantity("max_plastic_strain", strain)])
    raised = with("analysis" => Dict("load_factors" => [1.5]))
    yielded = judge(raised, strained(0.012))
    @test yielded["verdict"] == "ok" && yielded["plastic_limit"] == 0.05 && any(occursin("1.2%", reason) for reason in yielded["reasons"])
    @test judge(raised, strained(0.051))["verdict"] == "fail"
    @test judge(merge(raised, Dict("criteria" => Dict("plastic_strain" => 0.01))), strained(0.012))["verdict"] == "fail"
    @test judge(merge(raised, Dict("criteria" => Dict("safety_factor" => 2.0))), strained(0.012))["verdict"] == "unknown"
    # 하중을 키워 보지 않았으면 여유를 모른다. 영구 변형률이 이미 넘었으면 약하다.
    once = judge(params, strained(0.012))
    @test once["verdict"] == "unknown" && once["load_factor"] == 1.0 && any(occursin("1.5배", reason) for reason in once["reasons"])
    @test judge(params, strained(0.06))["verdict"] == "fail"
    # 하중을 반대로 키운 것은 여유가 아니다.
    reversed = judge(with("analysis" => Dict("load_factors" => [1.0, -1.5])), strained(0.012))
    @test reversed["verdict"] == "unknown" && reversed["load_factor"] == 1.0
    # 좌굴은 따로 본다.
    buckled(factor) = judge(raised, stored(310e6, checked("ok"); more=[quantity("max_plastic_strain", 0.012), quantity("buckling_load_factor", factor)]))
    @test buckled(1.2)["verdict"] == "fail" && any(occursin("좌굴", reason) for reason in buckled(1.2)["reasons"])
    @test buckled(2.0)["verdict"] == "ok"
    for checks in (checked("warning"), checked("unknown"), JsonRecord[])
        @test judge(raised, strained(0.012, checks))["verdict"] == "unknown"
    end
    @test !any(occursin("남습니다", reason) for reason in judge(params, strained(0.0))["reasons"])
    @test judge(Dict("case" => Dict("solver" => "heat1d_transient")), stored(1.0, checked("ok"))) === nothing
end

@testset "온도의 판정" begin
    checks(status) = [record("name" => "temperature_convergence", "status" => status, "text" => "이유", "highest_change_K" => 2.0)]
    stored(status) = Dict("quantities" => [record("name" => "max_temperature", "value" => 350.0)], "checks" => checks(status))
    params(criteria...) = Dict("case" => Dict("solver" => "heat3d_steady"), "criteria" => Dict{String, Any}(criteria...))
    @test judge(params(), stored("ok"))["verdict"] == "unknown"
    good = judge(params("max_temperature" => 360.0), stored("ok"))
    @test good["verdict"] == "ok" && good["margin_K"] ≈ 8.0
    # 온도의 오차를 더하면 넘는다.
    @test judge(params("max_temperature" => 351.0), stored("ok"))["verdict"] == "fail"
    @test judge(params("max_temperature" => 360.0), stored("warning"))["verdict"] == "unknown"
    # 가장 높은 온도를 재지 않던 때의 결과도 읽는다.
    old = Dict("quantities" => [record("name" => "A", "value" => 350.0)])
    @test judge(params("max_temperature" => 360.0), old)["verdict"] == "unknown"
    @test judge(params("max_temperature" => 360.0), old)["limit_K"] == 360.0
end

const HEATED_BLOCK = """
[case]
name = "데운 블록"
solver = "heat3d_steady"
[geometry]
step = "plate.step"
[material]
name = "S355"
conductivity = 50.0
[mesh]
root_cells = 4
[[boundary]]
kind = "temperature"
temperature = 400.0
faces = [HOT]
[[boundary]]
kind = "convection"
h = 1000.0
ambient = 300.0
faces = [COLD]"""

@testset "고유 진동의 판정" begin
    modes(values...) = [record("name" => "frequency_$(mode)", "value" => value) for (mode, value) in enumerate(values)]
    checks(status) = [record("name" => "frequency_convergence", "status" => status, "text" => "이유", "change" => 0.01)]
    stored(status="ok") = Dict("quantities" => [modes(100.0, 300.0); record("name" => "frequency_change", "value" => 0.01)], "checks" => checks(status))
    params(criteria...) = Dict("case" => Dict("solver" => "solid3d_modal"), "criteria" => Dict{String, Any}(criteria...))
    @test judge(params(), stored())["verdict"] == "unknown"
    far = judge(params("avoid_frequency" => 200.0), stored())
    @test far["verdict"] == "ok" && far["nearest_mode"] == 2
    @test far["distance"] ≈ (100 - 3) / 200 # 진동수의 오차 1%만큼 가깝게 본다.
    @test judge(params("avoid_frequency" => 110.0), stored())["verdict"] == "fail"
    @test judge(params("avoid_frequency" => 110.0, "frequency_margin" => 0.05), stored())["verdict"] == "ok"
    @test judge(params("avoid_frequency" => 200.0), stored("warning"))["verdict"] == "unknown"
    # 근거를 적지 않던 때의 결과는 판정하지 않는다.
    @test judge(params("avoid_frequency" => 200.0), Dict("quantities" => modes(100.0, 300.0)))["verdict"] == "unknown"
    # 구한 것보다 높은 진동수는 판정하지 않는다. 구하지 않은 모드가 가까이 있을 수 있다.
    high = judge(params("avoid_frequency" => 1000.0), stored())
    @test high["verdict"] == "unknown" && any(occursin("mode_count", reason) for reason in high["reasons"])

    # 도는 부품은 서 있는 사람이 보는 진동수로 판정한다. 1초에 50번 돌면 함께 돌며 본 5 Hz가 55 Hz로 보인다.
    turning = Dict("quantities" => [modes(5.0, 105.0, 300.0); record("name" => "turns", "value" => 50.0);
                                    [record("name" => "standing_frequency_$(mode)", "value" => value) for (mode, value) in enumerate((55.0, 55.0, 250.0))]],
                   "checks" => checks("ok"))
    near = judge(params("avoid_frequency" => 50.0), turning)
    @test near["verdict"] == "fail" && near["nearest_mode"] == 1 && near["distance"] ≈ (5 - 0.55) / 50
    @test judge(params("avoid_frequency" => 100.0), turning)["verdict"] == "ok"
    # 구한 모드는 300 Hz까지다. 서 있는 사람에게 250 Hz로 보이는 모드가 더 있을 수 있다.
    @test judge(params("avoid_frequency" => 220.0, "frequency_margin" => 0.1), turning)["verdict"] == "ok"
    @test judge(params("avoid_frequency" => 230.0, "frequency_margin" => 0.05), turning)["verdict"] == "ok"
    @test judge(params("avoid_frequency" => 400.0), turning)["verdict"] == "unknown"
end

@testset "흔들리는 하중의 판정" begin
    settled(change, status, step_count) = NuriOperations.is_stress_settled(change, status === nothing ? nothing : (; steps=1:step_count, status))
    @test settled(0.10, nothing, 0) && !settled(0.20, nothing, 0)
    @test settled(0.01, :converged, 3)
    # 나누다가 한도에서 멈추면 마지막 변화가 작아도 아직 정해지지 않은 값이다.
    @test !settled(0.10, :limit, 2) && !settled(0.01, :growing, 4)
    # 한 번도 나누지 못했으면 두 격자의 차이로 본다.
    @test settled(0.10, :limit, 1) && !settled(0.20, :limit, 1)
    function stored(stress_pa; half_pa=nothing, status="ok")
        damping = record("name" => "damping", "status" => half_pa === nothing ? "ok" : "unknown", "text" => "감쇠", "half_damping_stress_Pa" => half_pa)
        return Dict("quantities" => [record("name" => "max_von_mises", "value" => stress_pa)],
                    "checks" => [record("name" => "stress_convergence", "status" => status, "text" => "이유", "change" => 0.1), damping])
    end
    params = Dict("case" => Dict("solver" => "solid3d_harmonic"), "material" => Dict("yield_strength" => 330e6, "fatigue_strength" => 330e6))
    good = judge(params, stored(100e6))
    @test good["verdict"] == "ok" && good["safety_factor"] ≈ 3.0
    @test any(occursin("피로", reason) for reason in good["reasons"])
    @test judge(params, stored(250e6))["verdict"] == "fail"
    # 감쇠비를 가정했으면 절반일 때의 응력으로도 견뎌야 한다.
    @test judge(params, stored(100e6; half_pa=190e6))["verdict"] == "ok"
    @test judge(params, stored(100e6; half_pa=250e6))["verdict"] == "unknown"
    @test judge(params, stored(250e6; half_pa=500e6))["verdict"] == "fail"
    @test judge(params, stored(100e6; status="warning"))["verdict"] == "unknown"
    @test judge(Dict("case" => Dict("solver" => "solid3d_harmonic")), stored(100e6))["verdict"] == "unknown"
end

@testset "피로 판정" begin
    strength(; values...) = NuriOperations.fatigue_strength(Dict{String, Any}(String(key) => value for (key, value) in values))
    steel(; roughness=2e-4) = strength(tensile_strength=470e6, fatigue_group="steel", surface_roughness=roughness)
    aluminium = strength(tensile_strength=290e6, fatigue_group="aluminium", surface_roughness=1e-6)
    at = NuriOperations.strength_at

    @testset "FKM 식의 손계산" begin
        # 1 µm보다 매끈하면 표면의 영향이 없다: 0.45 · 470 MPa.
        @test steel(roughness=1e-7).limit_pa ≈ 0.45 * 470e6 rtol = 1e-12
        # K_R = 1 − 0.22 · 2.30103 · lg(2 · 470 / 400) = 1 − 0.22 · 2.30103 · 0.371068 = 0.812154
        @test steel().limit_pa ≈ 0.45 * 470e6 * 0.812154 rtol = 1e-5
        @test strength(tensile_strength=470e6, fatigue_group="steel").limit_pa == steel().limit_pa
        # 강은 백만 번 뒤로 그대로이고, 알루미늄은 1억 번까지 (1/100)^(1/15) = 0.7356배로 준다.
        @test at(steel(), 1e9) == at(steel(), 1e6) == at(steel(), Inf)
        @test at(aluminium, 1e6) ≈ 0.3 * 290e6
        @test at(aluminium, 1e8) ≈ 0.3 * 290e6 * 0.735642 rtol = 1e-5
        @test at(aluminium, Inf) == at(aluminium, 1e8)
        # 기울기 5: 10만 번은 10^(1/5) = 1.584893배. 1만 번보다 적으면 1만 번의 값이다.
        @test at(steel(), 1e5) / steel().limit_pa ≈ 1.584893 rtol = 1e-6
        @test at(steel(), 10) == at(steel(), 1e4)
    end
    @testset "횟수는 강도의 거꾸로다" begin
        for strength in (steel(), aluminium), cycles in (2e4, 5e5, 1e6, 3e7)
            if cycles <= 1e6 || strength.group.has_late_knee
                @test NuriOperations.cycles_to_failure(strength, at(strength, cycles) * (1 + 1e-12)) ≈ cycles rtol = 1e-6
            end
        end
        @test NuriOperations.cycles_to_failure(steel(), 0.9 * steel().limit_pa) == Inf
        @test NuriOperations.cycles_to_failure(steel(), 3 * steel().limit_pa) === nothing
        @test NuriOperations.cycles_to_failure(strength(fatigue_strength=100e6), 101e6) === nothing
    end
    @testset "재질" begin
        table = Dict(entry.name => entry for entry in NuriOperations.MATERIALS)
        @test all(entry -> entry.tensile_strength_pa > entry.yield_strength_pa, values(table))
        # 앞에서 만든 케이스에는 이름과 항복 강도만 있다. 항복 강도를 고쳤으면 표의 재질이 아니다.
        @test strength(name="S355", yield_strength=355e6).limit_pa == steel().limit_pa
        @test strength(name="S355", yield_strength=400e6) === nothing
        # 티타늄은 FKM 식에 없다. 시험한 값이 있어야 한다.
        @test strength(name="Ti-6Al-4V", yield_strength=828e6, tensile_strength=895e6) === nothing
        @test strength(tensile_strength=895e6, fatigue_strength=400e6).limit_pa == 400e6
    end
    @testset "판정" begin
        stored(stress_pa; half_pa=nothing) = Dict("quantities" => [record("name" => "max_von_mises", "value" => stress_pa), record("name" => "max_von_mises_frequency", "value" => 100.0)],
            "checks" => [record("name" => "stress_convergence", "status" => "ok", "text" => "이유", "change" => 0.0),
                         record("name" => "damping", "status" => "ok", "text" => "감쇠", "half_damping_stress_Pa" => half_pa)])
        params(; time_s=nothing, changes...) = Dict("case" => Dict("solver" => "solid3d_harmonic"), "criteria" => time_s === nothing ? Dict() : Dict("shaking_time" => time_s),
            "material" => merge(Dict{String, Any}("yield_strength" => 355e6, "tensile_strength" => 470e6, "fatigue_group" => "steel"),
                                Dict{String, Any}(String(key) => value for (key, value) in changes)))
        limit_pa = steel().limit_pa # 171.8 MPa
        @test judge(params(), stored(limit_pa / 1.51))["verdict"] == "ok"
        weak = judge(params(), stored(limit_pa / 1.49))
        # 항복으로는 여유가 3배인데 피로로 약하다.
        @test weak["verdict"] == "fail" && weak["safety_factor"] > 3 && weak["fatigue"]["safety_factor"] ≈ 1.49
        # 짧게 흔들면 견딘다: 1만 초 · 100 Hz = 백만 번, 1000초 = 10만 번.
        long = judge(params(), stored(limit_pa))
        @test long["fatigue"]["life_s"] ≈ 1e6 / 1.5^5 / 100 && any(occursin("22분", reason) for reason in long["reasons"])
        @test judge(params(time_s=1000), stored(limit_pa))["verdict"] == "ok"
        @test judge(params(time_s=10000), stored(limit_pa))["verdict"] == "fail"
        # 견디는 시간은 다른 기준도 만족할 때만 알린다. 항복이 약하면 짧게 흔들어도 안전하지 않다.
        yielding = judge(params(yield_strength=235e6), stored(200e6))
        @test yielding["verdict"] == "fail" && yielding["fatigue"]["life_s"] === nothing && !any(occursin("흔들 수 있는 시간", reason) for reason in yielding["reasons"])
        # 감쇠비를 가정했으면 절반일 때의 응력으로 시간을 구한다.
        assumed = judge(params(), stored(limit_pa / 2; half_pa=limit_pa))
        @test assumed["fatigue"]["life_s"] ≈ long["fatigue"]["life_s"]
        @test judge(params(time_s=0.99 * assumed["fatigue"]["life_s"]), stored(limit_pa / 2; half_pa=limit_pa))["verdict"] == "ok"
        @test judge(params(), stored(limit_pa / 2; half_pa=300e6))["fatigue"]["life_s"] === nothing
        # 감쇠비가 절반일 때의 응력이 피로로 약하면 만족하지 않는다.
        @test judge(params(), stored(limit_pa / 2; half_pa=limit_pa))["verdict"] == "unknown"
        # 피로 강도를 모르면 항복의 여유가 커도 만족이라고 하지 않는다.
        unknown = judge(Dict("case" => Dict("solver" => "solid3d_harmonic"), "material" => Dict("yield_strength" => 355e6)), stored(10e6))
        @test unknown["verdict"] == "unknown" && any(occursin("material.fatigue_strength", reason) for reason in unknown["reasons"])
        @test judge(params(), stored(300e6))["verdict"] == "fail"
    end
    @testset "일정한 하중이 함께 있을 때" begin
        # 강 470 MPa: M = 0.35 · 0.47 − 0.1 = 0.0645. 알루미늄 290 MPa: 1.0 · 0.29 − 0.04 = 0.25. 약한 강은 0이다.
        sensitivity(tensile_pa, group) = NuriOperations.mean_stress_sensitivity(Dict{String, Any}("tensile_strength" => tensile_pa, "fatigue_group" => group))
        @test sensitivity(470e6, "steel") ≈ 0.0645
        @test sensitivity(290e6, "aluminium") ≈ 0.25
        @test sensitivity(200e6, "steel") == 0
        @test NuriOperations.mean_stress_sensitivity(Dict{String, Any}("fatigue_strength" => 1e8)) === nothing
        pair(amplitude_pa, mean_pa, frequency_hz=100.0) = record("amplitude_Pa" => amplitude_pa, "mean_Pa" => mean_pa, "frequency_Hz" => frequency_hz)
        function stored(pairs, total_pa; half=nothing, change=0.0)
            half_pairs, half_total_pa = half === nothing ? (pairs, total_pa) : half
            return Dict("quantities" => [record("name" => "max_von_mises", "value" => pairs[1]["amplitude_Pa"]), record("name" => "max_von_mises_frequency", "value" => 100.0)],
                "checks" => [record("name" => "stress_convergence", "status" => "ok", "text" => "이유", "change" => change),
                             record("name" => "damping", "status" => "ok", "text" => "감쇠", "half_damping_stress_Pa" => half === nothing ? nothing : half_pairs[1]["amplitude_Pa"]),
                             record("name" => "steady_stress", "status" => "ok", "text" => "합침", "total_Pa" => total_pa, "pairs" => pairs, "half_damping_total_Pa" => half_total_pa, "half_damping_pairs" => half_pairs)])
        end
        params(; changes...) = Dict("case" => Dict("solver" => "solid3d_harmonic"), "material" => merge(Dict{String, Any}("yield_strength" => 355e6, "tensile_strength" => 470e6, "fatigue_group" => "steel"),
                                                                                                          Dict{String, Any}(String(key) => value for (key, value) in changes)))
        limit_pa = steel().limit_pa # 171.8 MPa
        # 흔들림 80 MPa, 일정한 응력 100 MPa (비율 1.25): 80 · 1.0645 (3 + 0.0645 · 1.25) / 3.0645 = 85.608 MPa
        found = judge(params(), stored([pair(80e6, 100e6)], 180e6))
        @test found["safety_factor"] ≈ 355 / 180
        @test found["fatigue"]["equivalent_amplitude_Pa"] ≈ 85.6077e6 rtol = 1e-5
        @test found["fatigue"]["safety_factor"] ≈ limit_pa / 85.6077e6 rtol = 1e-5
        @test found["verdict"] == "ok" && any(occursin("일정하게 당기면", reason) for reason in found["reasons"])
        @test judge(params(), stored([pair(80e6, 100e6)], 180e6; change=0.1))["fatigue"]["safety_factor"] ≈ found["fatigue"]["safety_factor"] / 1.1
        # 피로는 괜찮아도 합친 응력이 항복에 가까우면 약하다.
        @test judge(params(), stored([pair(20e6, 230e6)], 250e6))["verdict"] == "fail"
        # 흔들림이 가장 큰 자리가 아니라 일정한 응력까지 넣어 가장 나쁜 자리로 판정한다.
        worst = judge(params(tensile_strength=290e6, fatigue_group="aluminium", yield_strength=250e6), stored([pair(30e6, 0.0), pair(29e6, 80e6)], 110e6))
        @test worst["fatigue"]["mean_Pa"] == 80e6
        # 1000초 흔들면 10 Hz의 110 MPa는 1만 번, 1000 Hz의 100 MPa는 백만 번이다. 응력이 작아도 횟수가 많은 쪽이 더 나쁘다.
        slow, fast = pair(110e6, 0.0, 10.0), pair(100e6, 0.0, 1000.0)
        timed = merge(params(), Dict("criteria" => Dict("shaking_time" => 1000.0)))
        @test judge(timed, stored([slow, fast], 110e6))["fatigue"]["safety_factor"] ≈ limit_pa / 100e6
        # 흔들 수 있는 시간도 모든 짝에서 가장 짧은 것이다: 1.5 · 130 MPa에서 견디는 횟수를 1000 Hz로 나눈다.
        slow, fast = pair(140e6, 0.0, 10.0), pair(130e6, 0.0, 1000.0)
        @test judge(params(), stored([slow, fast], 140e6))["fatigue"]["life_s"] ≈ 1e6 * (limit_pa / 195e6)^5 / 1000
        # 누르기만 하는 응력은 피로를 바꾸지 않는다.
        @test judge(params(), stored([pair(80e6, 0.0)], 180e6))["fatigue"]["safety_factor"] ≈ limit_pa / 80e6
        # 감쇠비를 가정했으면 절반일 때의 두 응력으로도 견뎌야 한다.
        @test judge(params(), stored([pair(50e6, 60e6)], 110e6; half=([pair(100e6, 60e6)], 160e6)))["verdict"] == "ok"
        @test judge(params(), stored([pair(50e6, 200e6)], 236e6; half=([pair(70e6, 200e6)], 270e6)))["verdict"] == "unknown"
        # 시험한 피로 강도만 있으면 일정한 응력의 영향을 모른다.
        only_strength = Dict("case" => Dict("solver" => "solid3d_harmonic"), "material" => Dict{String, Any}("yield_strength" => 355e6, "fatigue_strength" => 170e6))
        unknown = judge(only_strength, stored([pair(50e6, 60e6)], 110e6))
        @test unknown["verdict"] == "unknown" && any(occursin("material.tensile_strength", reason) for reason in unknown["reasons"])
        @test judge(only_strength, stored([pair(50e6, 0.0)], 110e6))["verdict"] == "ok"
    end
end

@testset "흔들리는 조립품은 부품마다 판정한다" begin
    pair(amplitude_pa, mean_pa) = record("amplitude_Pa" => amplitude_pa, "mean_Pa" => mean_pa, "frequency_Hz" => 100.0)
    function part(name, amplitude_pa, mean_pa; change=0.02, is_at_edge=false)
        total_pa, pairs = amplitude_pa + mean_pa, [pair(amplitude_pa, mean_pa)]
        return record("name" => name, "max_von_mises_Pa" => amplitude_pa, "frequency_Hz" => 100.0, "half_damping_stress_Pa" => 2 * amplitude_pa, "total_change" => change, "fatigue_change" => change,
                      "is_at_excluded_edge" => is_at_edge, "total_Pa" => total_pa, "pairs" => pairs, "half_damping_total_Pa" => total_pa, "half_damping_pairs" => pairs)
    end
    stored(parts...; pressure_pa=1e6, checks=[]) = Dict("quantities" => [record("name" => "plate-block_mean_pressure", "value" => pressure_pa, "parts" => ["plate", "block"])],
        "checks" => [record("name" => "part_stress_convergence", "status" => "warning", "text" => "이유", "parts" => collect(parts)), record("name" => "damping", "status" => "ok", "text" => "감쇠"), checks...])
    steel_plate = Dict{String, Any}("youngs_modulus" => 210e9, "yield_strength" => 355e6, "tensile_strength" => 470e6, "fatigue_group" => "steel")
    soft = Dict{String, Any}("youngs_modulus" => 70e9, "yield_strength" => 110e6, "tensile_strength" => 200e6, "fatigue_group" => "aluminium")
    params(; block=soft, more...) = merge(Dict{String, Any}("case" => Dict("solver" => "solid3d_harmonic"), "material" => steel_plate, "part" => Any[Dict("name" => "plate"), Dict("name" => "block", "material" => block)]),
                                          Dict{String, Any}(String(key) => value for (key, value) in more))
    verdicts(found) = [entry["verdict"] for entry in found["parts"]]
    calm = stored(part("plate", 20e6, 80e6), part("block", 5e6, 45e6))
    good = judge(params(), calm)
    @test good["verdict"] == "ok" && good["part"] == "block"
    @test good["safety_factor"] ≈ 110 / (50 * 1.05) # 오차를 5%보다 작게 보지 않는다.
    # 응력은 판이 더 커도 약한 재질의 토막이 먼저 나쁘다.
    weak = judge(params(), stored(part("plate", 20e6, 100e6), part("block", 5e6, 75e6)))
    @test weak["verdict"] == "fail" && weak["part"] == "block" && verdicts(weak) == ["ok", "fail"]
    # 응력이 정해지지 않은 부품은 변화의 3배를 오차로 본다. 그래도 견디면 견딘다고 하고, 아니면 판정하지 않는다.
    unsettled(mean_pa) = judge(params(), stored(part("plate", 20e6, 80e6), part("block", 1e6, mean_pa; change=0.3)))
    @test unsettled(20e6)["verdict"] == "ok" && unsettled(60e6)["verdict"] == "unknown"
    @test unsettled(20e6)["safety_factor"] ≈ 110 / (21 * 1.9)
    # 요소를 나눠 수렴했으면 오차를 3%까지 줄여 본다. 한도에서 멈췄으면 마지막 변화의 3배로 본다.
    with_refinement(is_settled) = record(part("block", 1e6, 44e6; change=0.01).entries..., "refinements" => 3, "is_settled" => is_settled)
    refined(is_settled) = judge(params(), stored(part("plate", 20e6, 80e6), with_refinement(is_settled)))
    @test refined(true)["safety_factor"] ≈ 110 / (45 * 1.03) && refined(false)["safety_factor"] ≈ 110 / (45 * 1.05)
    @test NuriOperations.assembly_stress_error(Dict("refinements" => 2, "is_settled" => false), 0.04) ≈ 0.12
    # 조인 볼트는 나사가 모형에 없어 견딘다고 하지 않는다. 그래도 약하면 약하다고 한다.
    @test judge(params(; bolt=[Dict("part" => "block", "force" => 1.0)]), calm)["verdict"] == "unknown"
    @test judge(params(; bolt=[Dict("part" => "block", "force" => 1.0)]), stored(part("plate", 1e6, 1e6), part("block", 5e6, 100e6)))["verdict"] == "fail"
    # 이음을 믿을 수 없거나, 최대 응력이 뺀 구역의 경계에 있으면 판정하지 않는다.
    @test judge(params(), stored(part("plate", 20e6, 80e6), part("block", 5e6, 45e6); checks=[record("name" => "joints", "status" => "warning", "text" => "미끄러짐")]))["verdict"] == "unknown"
    @test verdicts(judge(params(), stored(part("plate", 20e6, 80e6; is_at_edge=true), part("block", 5e6, 45e6)))) == ["unknown", "ok"]
    # 흔들리는 응력의 자리가 멀어도, 합친 응력이나 피로에 나쁜 자리가 뺀 구역의 경계에 있으면 알린다.
    exclusion = NuriSolid3D.StressExclusion(NuriSolid3D.Box((0.0, 0.0, 0.0), (0.1, 0.01, 0.01)), 1e-3)
    push!(exclusion.faces, NuriSolid3D.FaceSelector(1, 0.0, nothing))
    push!(exclusion.spots, NuriSolid3D.ExcludedStress("고정 면", 1e8, (0.0, 0.0, 0.0)))
    spot(x_m) = NuriSolid3D.StressPair(NuriSolid3D.ShakingStress(1e7, 1e7, 2e7), (x_m, 0.01, 0.005), 100.0)
    is_at_edge(points_x_m...) = NuriOperations.is_at_excluded_edge(NuriSolid3D.VibrationStressCheck(1e7, (0.05, 0.01, 0.005), 100.0, 0.01, exclusion, 1e7, nothing,
        NuriSolid3D.CombinedStress(spot(points_x_m[1]), [spot(points_x_m[2])], spot(points_x_m[3]), [spot(points_x_m[4])])))
    far, near = 0.05, 1.1e-3
    @test !is_at_edge(far, far, far, far)
    @test is_at_edge(near, far, far, far) && is_at_edge(far, near, far, far) && is_at_edge(far, far, near, far) && is_at_edge(far, far, far, near)
    # 맞닿은 면의 평균 압력이 약한 쪽의 항복 강도에 가까우면 약하다.
    crushed = judge(params(), stored(part("plate", 20e6, 80e6), part("block", 5e6, 45e6); pressure_pa=100e6))
    @test crushed["verdict"] == "fail" && occursin("평균 압력", crushed["reasons"][end])
    # 재질이 다른 부품은 [material]의 피로 강도를 물려받지 않는다.
    bare = judge(params(; block=Dict{String, Any}("youngs_modulus" => 70e9, "yield_strength" => 110e6)), calm)
    @test bare["verdict"] == "unknown" && bare["part"] == "block" && bare["fatigue"]["safety_factor"] === nothing
end

const SHAKEN_PLATE = """
[case]
name = "떨리는 판"
solver = "solid3d_modal"
[geometry]
step = "plate.step"
[material]
youngs_modulus = 200e9
poisson_ratio = 0.3
density = 7800.0
[mesh]
element_size = 0.01
[[fixed]]
face = "x_min"
[analysis]
mode_count = 2
frequency_tolerance = 0.05   # 시험 시간을 줄이려고 요소를 크게 했다."""

@testset "진동 모양과 믿을 근거" begin
    mktempdir() do folder
        project = Project(folder)
        call(name; input...) = call_operation(project, name, Dict{String, Any}(String(key) => value for (key, value) in input))
        cp(joinpath(REPOSITORY, "examples", "step", "plate_hole.step"), joinpath(folder, "plate.step"))
        write(joinpath(folder, "a.toml"), SHAKEN_PLATE)
        settings = Dict(entry["path"] => entry for entry in call("case_settings"; path="a.toml")["settings"])
        @test settings["mesh.element_size"]["automatic_value"] ≈ 0.005
        @test settings["analysis.load_stress"]["value"] == "off"
        run_id = call("run_start"; path="a.toml", threads=1)["run_id"]
        @test wait_for_run(project, run_id)["state"] == "done"
        result = call("result_read"; run_id=run_id)
        @test result["judgement"]["verdict"] == "unknown" && first(result["checks"])["name"] == "frequency_convergence"
        field = call("result_field"; run_id=run_id)
        @test [entry["name"] for entry in field["fields"]] == ["mode_1", "mode_2"]
        bytes = read(joinpath(folder, field["data_file"]))
        function triples(name)
            entry = only(filter(entry -> entry["name"] == name, field["arrays"]))
            return eachcol(reshape(Float64.(ltoh.(reinterpret(Float32, bytes[entry["offset"]+1:entry["offset"]+4*entry["length"]]))), 3, :))
        end
        x_m = [point[1] + field["origin_m"][1] for point in triples("positions")]
        for name in ("mode_1", "mode_2")
            sizes = [sqrt(sum(abs2, move)) for move in triples(name)]
            @test maximum(sizes) ≈ 1 atol=1e-6
            @test maximum(sizes[x_m .< -0.0499]) < 1e-3 # 고정한 면은 움직이지 않는다.
        end
        # 첫 모드는 판의 두께 방향 굽힘이다. 끝이 가장 크게 움직인다.
        first_mode = collect(triples("mode_1"))
        @test all(abs(move[3]) > 0.95 for (move, x) in zip(first_mode, x_m) if x > 0.0499)
        call("case_edit"; path="a.toml", revision=call("case_read"; path="a.toml")["revision"], edits=Any[Dict{String, Any}("set" => "criteria.avoid_frequency", "value" => 760.0)])
        again = call("result_read"; run_id=run_id)
        @test again["is_current"] && again["judgement"]["verdict"] == "fail" # 답을 바꾸지 않고 판정만 바꾼다.
    end
end

@testset "조립품의 진동 모양" begin
    mktempdir() do folder
        project = Project(folder)
        call(name; input...) = call_operation(project, name, Dict{String, Any}(String(key) => value for (key, value) in input))
        cp(joinpath(REPOSITORY, "examples", "step", "lap_joint.step"), joinpath(folder, "plate.step"))
        text = replace(SHAKEN_PLATE, "face = \"x_min\"" => "part = \"solid #37\"\nfaces = [5]", "element_size = 0.01" => "element_size = 0.005")
        write(joinpath(folder, "a.toml"), text)
        run_id = call("run_start"; path="a.toml", threads=1)["run_id"]
        @test wait_for_run(project, run_id)["state"] == "done"
        field = call("result_field"; run_id=run_id)
        @test [entry["name"] for entry in field["fields"]] == ["mode_1", "mode_2"]
        bytes = read(joinpath(folder, field["data_file"]))
        function numbers(name, type=Float32)
            entry = only(filter(entry -> entry["name"] == name, field["arrays"]))
            return ltoh.(reinterpret(type, bytes[entry["offset"]+1:entry["offset"]+4*entry["length"]]))
        end
        z_m = numbers("positions")[3:3:end] .+ field["origin_m"][3]
        sizes = [sqrt(sum(abs2, move)) for move in eachcol(reshape(numbers("mode_1"), 3, :))]
        # 두 부품의 면 12개가 모두 있고, 두 부품의 움직임을 같은 배수로 줄인다. 맞닿은 자리에서는 함께 움직인다.
        @test sort(unique(numbers("vertex_face", UInt32))) == 1:12
        @test maximum(sizes) ≈ 1 atol = 1e-6
        @test maximum(sizes[z_m .< 1e-6]) < 1e-3 && minimum(sizes[z_m .> 0.16 - 1e-6]) > 0.99
        lower = numbers("vertex_face", UInt32) .<= 6
        middle(is_lower) = (near = (lower .== is_lower) .& (abs.(z_m .- 0.08) .< 0.004); sum(sizes[near]) / count(near))
        @test middle(true) ≈ middle(false) rtol = 0.05
    end
    # 떨어진 이음과, 빠뜨린 하중의 효과를 알린다.
    decision(name, value, reason) = NuriCore.SettingDecision(name, value, :auto, reason)
    checks = NuriOperations.joint_checks([decision("contact.a - b", "open", "경고: 밀지 않음"), decision("contact.b - c", "bonded", "붙임"),
                                          decision("result.load_stiffening", 0.2, "경고: 큼")])
    @test [check["name"] for check in checks] == ["joints", "load_stiffening"]
    @test occursin("a - b", checks[1]["text"]) && !occursin("b - c", checks[1]["text"])
    @test isempty(NuriOperations.joint_checks([decision("result.load_stiffening", 0.01, "작음")]))
end

@testset "흔들리는 부품의 표면 값" begin
    mktempdir() do folder
        project = Project(folder)
        call(name; input...) = call_operation(project, name, Dict{String, Any}(String(key) => value for (key, value) in input))
        cp(joinpath(REPOSITORY, "examples", "step", "plate_hole.step"), joinpath(folder, "plate.step"))
        shaken = replace(SHAKEN_PLATE, "solid3d_modal" => "solid3d_harmonic", r"mode_count.*\n.*" => "frequency_range = [100.0, 1500.0]\nresponse_tolerance = 0.2\n[base]\nacceleration = [0.0, 0.0, 10.0]")
        write(joinpath(folder, "a.toml"), shaken)
        settings = Dict(entry["path"] => entry for entry in call("case_settings"; path="a.toml")["settings"])
        @test settings["analysis.damping_ratio"]["value"] == 0.02 && occursin("가정", settings["analysis.damping_ratio"]["reason"])
        run_id = call("run_start"; path="a.toml", threads=1)["run_id"]
        @test wait_for_run(project, run_id)["state"] == "done"
        result = call("result_read"; run_id=run_id, series=["max_displacement", "peak_point_von_mises"])
        amount(name) = only(entry for entry in result["quantities"] if entry["name"] == name)
        @test [check["name"] for check in result["checks"]] == ["response_convergence", "stress_convergence", "damping"]
        # 그래프의 가장 큰 값이 표의 값과 같다.
        for (series, name) in zip(result["series"], ("max_displacement", "max_von_mises"))
            @test maximum(series["values"]) ≈ amount(name)["value"] rtol = 1e-3
        end
        field = call("result_field"; run_id=run_id)
        @test all(entry["frequency_Hz"] > 700 for entry in field["fields"])
        probed(name, place) = only(entry for entry in only(call("result_probe"; run_id=run_id, points=[Dict{String, Any}("point_m" => place)])["points"])["values"] if entry["name"] == name)
        @test probed("displacement", amount("max_displacement")["location_m"])["value"] ≈ amount("max_displacement")["value"] rtol = 1e-3
        @test probed("von_mises", amount("max_von_mises")["location_m"])["value"] ≈ amount("max_von_mises")["value"] rtol = 0.05
    end
    # 일정한 하중이 함께 있으면 합친 응력도 그린다. 움직임은 흔들리는 몫만이다.
    mktempdir() do folder
        project = Project(folder)
        call(name; input...) = call_operation(project, name, Dict{String, Any}(String(key) => value for (key, value) in input))
        cp(joinpath(REPOSITORY, "examples", "step", "plate_hole.step"), joinpath(folder, "plate.step"))
        write(joinpath(folder, "a.toml"), replace(SHAKEN_PLATE, "solid3d_modal" => "solid3d_harmonic", r"mode_count.*\n.*" => "frequency_range = [100.0, 1500.0]\nresponse_tolerance = 0.2\n[base]\nacceleration = [0.0, 0.0, 10.0]") *
                                         "\n[[load]]\nface = \"x_max\"\nforce = [6000.0, 0.0, 0.0]\nsteady = true\n")
        run_id = call("run_start"; path="a.toml", threads=1)["run_id"]
        @test wait_for_run(project, run_id)["state"] == "done"
        amounts = Dict(entry["name"] => entry for entry in call("result_read"; run_id=run_id)["quantities"])
        fields = Dict(entry["name"] => entry for entry in call("result_field"; run_id=run_id)["fields"])
        @test Set(keys(fields)) == Set(name * ending for name in ("von_mises", "combined_von_mises", "displacement") for ending in ("", "_inside"))
        highest = amounts["combined_max_von_mises"]
        @test fields["combined_von_mises"]["limit"] == fields["combined_von_mises_inside"]["limit"] == highest["value"]
        values = Dict(entry["name"] => entry["value"] for entry in only(call("result_probe"; run_id=run_id, points=[Dict{String, Any}("point_m" => highest["location_m"])])["points"])["values"])
        @test values["combined_von_mises"] ≈ highest["value"] rtol = 0.05
        # 합친 응력은 흔들리는 응력보다 크고, 두 응력의 합보다 크지 않다.
        @test values["von_mises"] < values["combined_von_mises"] <= 1.05 * (amounts["max_von_mises"]["value"] + amounts["steady_max_von_mises"]["value"])
    end
    # 억지로 끼운 고리 두 개를 흔든다: 부품마다의 응력, 이은 표면, 단면이 나온다.
    mktempdir() do folder
        project = Project(folder)
        call(name; input...) = call_operation(project, name, Dict{String, Any}(String(key) => value for (key, value) in input))
        cp(joinpath(REPOSITORY, "examples", "step", "press_fit.step"), joinpath(folder, "rings.step"))
        fixed(faces, axis) = "[[fixed]]\nfaces = $(faces)\ncomponents = [\"$(axis)\"]\n"
        write(joinpath(folder, "a.toml"), """
              [case]
              name = "고리"
              solver = "solid3d_harmonic"
              [geometry]
              step = "rings.step"
              [material]
              youngs_modulus = 210e9
              poisson_ratio = 0.3
              density = 7850.0
              yield_strength = 355e6
              tensile_strength = 470e6
              fatigue_group = "steel"
              [mesh]
              element_size = 0.005
              [[part]]
              solid = 1
              name = "inner"
              [[part]]
              solid = 2
              name = "outer"
              [[contact]]
              parts = ["inner", "outer"]
              type = "frictionless"
              [[load]]
              faces = [7]
              pressure = 10e6
              [analysis]
              frequency_range = [100.0, 1000.0]
              response_tolerance = 0.2
              """ * fixed([3, 9], "x") * fixed([5, 11], "y") * fixed([4, 10], "z"))
        run_id = call("run_start"; path="a.toml", threads=1)["run_id"]
        @test wait_for_run(project, run_id)["state"] == "done"
        result = call("result_read"; run_id=run_id, series=["peak_point_von_mises"])
        amounts = Dict(entry["name"] => entry["value"] for entry in result["quantities"])
        names = [part["name"] for part in result["judgement"]["parts"]]
        @test length(names) == 2 && result["judgement"]["verdict"] == "ok"
        # 라메 식: 안쪽 고리의 안쪽 면에서 끼운 응력 145.4 MPa, 흔들리는 응력 24.9 MPa
        @test amounts["$(names[1])_combined_max_von_mises"] ≈ 170.3e6 rtol = 0.03
        @test amounts["max_von_mises"] ≈ 24.92e6 rtol = 0.03
        @test maximum(only(result["series"])["values"]) ≈ amounts["max_von_mises"] rtol = 0.02
        @test amounts["steady_max_displacement"] > 0 && haskey(amounts, "$(join(names, "-"))_mean_pressure")
        view = call("result_field"; run_id=run_id)
        @test length(view["volume"]["grids"]) == 2
        @test Set(entry["name"] for entry in view["fields"]) == Set(name * ending for name in ("von_mises", "combined_von_mises", "displacement") for ending in ("", "_inside"))
        place = only(entry for entry in result["quantities"] if entry["name"] == "combined_max_von_mises")["location_m"]
        values = Dict(entry["name"] => entry["value"] for entry in only(call("result_probe"; run_id=run_id, points=[Dict{String, Any}("point_m" => place)])["points"])["values"])
        @test values["combined_von_mises"] ≈ amounts["combined_max_von_mises"] rtol = 0.03
    end
    # 일정한 하중의 응력은 강성에 넣지 않아도 (load_stress = "off") 있다고 알리고 판정하지 않는다.
    mktempdir() do folder
        text = replace(SHAKEN_PLATE, "solid3d_modal" => "solid3d_harmonic", "density = 7800.0" => "density = 7800.0\nyield_strength = 355e6",
                       r"mode_count.*\n.*" => "frequency_range = [100.0, 1500.0]\nresponse_tolerance = 0.2\ndamping_ratio = 0.02\nload_stress = \"off\"\n[base]\nacceleration = [0.0, 0.0, 1.0]")
        # 역슬래시, 공백이 있는 절대 경로도 일반 TOML 문자열로 기록한다.
        step_path = joinpath(REPOSITORY, "examples", "step", "plate_hole.step")
        steady = "\n[[load]]\nface = \"x_max\"\nforce = [1.0e6, 0.0, 0.0]\nsteady = true\n"
        steady_statuses = map((text, text * steady)) do case_text
            data = TOML.parse(case_text)
            data["geometry"]["step"] = step_path
            open(joinpath(folder, "a.toml"), "w") do file
                TOML.print(file, data)
            end
            @test TOML.parsefile(joinpath(folder, "a.toml"))["geometry"]["step"] == step_path
            case = NuriCore.load_case(joinpath(folder, "a.toml"))
            checks = NuriOperations.result_checks(NuriOperations.NuriSolid3D.run_solid3d_harmonic_case(case))
            return [check["status"] for check in checks if check["name"] == "steady_stress"]
        end
        @test steady_statuses == (String[], ["unknown"]) # "ok"가 아닌 근거가 있으면 judge_shaking이 판정하지 않는다.
    end
    # 두 방향이 90° 어긋나 돌면서 떨리는 점도 가장 멀리 간 순간을 찾는다.
    for displacement in ((1.0 + 2.0im, 0.5im, -1.0 + 0.0im), (0.0im, 3.0 + 0.0im, 1.0im))
        size_at(turn) = sqrt(sum(value -> abs2(real(value * turn)), displacement))
        @test size_at(NuriOperations.farthest_turn(displacement)) ≈ maximum(size_at(cispi(step / 1000)) for step in 0:2000) rtol = 1e-5
    end
end

@testset "부품 안쪽의 표본" begin
    shape = NuriGeometry.Box((0.0, 0.0, 0.0), (0.1, 0.05, 0.01))
    # 굽힘 응력처럼 두께에 비례하는 값. x가 0.03보다 큰 쪽은 지운 특징이라서 재료가 없다.
    value(point) = point[1] > 0.03 ? nothing : (1.0 + 100 * point[3],)
    samples = NuriOperations.inner_samples(shape, value, 1)
    @test prod(samples.counts) <= 300_000 && samples.counts[3] > 15
    volume = Dict("lower_m" => samples.lower_m, "spacing_m" => samples.spacing_m, "counts" => samples.counts)
    read_at(point, list) = NuriOperations.blend(list, NuriOperations.sample_cell(volume, point)...)
    for z in (-0.005, -0.0021, 0.0, 0.0033, 0.005) # 표면에서도 맞는 값이 나온다.
        @test read_at((0.01, 0.01, z), vec(samples.values)) ≈ 1 + 100z atol = 1e-6
    end
    @test read_at((0.01, 0.01, 0.0), samples.distance_m) < 0
    @test read_at((0.04, 0.01, 0.0), samples.distance_m) > 0 # 재료가 없는 자리는 바깥이다.
    @test read_at((0.0299, 0.0, 0.002), vec(samples.values)) ≈ 1.2 atol = 0.02 # 경계에서 0으로 흐려지지 않는다.
end

@testset "열전도의 표면 온도와 믿을 근거" begin
    mktempdir() do folder
        project = Project(folder)
        call(name; input...) = call_operation(project, name, Dict{String, Any}(String(key) => value for (key, value) in input))
        cp(joinpath(REPOSITORY, "examples", "step", "stepped_plate.step"), joinpath(folder, "plate.step"))
        faces = call("shape_inspect"; path="plate.step")["faces"]
        ends = [face["number"] for face in faces if haskey(face, "normal") && abs(face["normal"][1]) > 0.9]
        x_of(number) = only(face["center_m"][1] for face in faces if face["number"] == number)
        hot, cold = argmin(x_of, ends), argmax(x_of, ends)
        write(joinpath(folder, "a.toml"), replace(HEATED_BLOCK, "HOT" => hot, "COLD" => cold))

        settings = Dict(entry["path"] => entry for entry in call("case_settings"; path="a.toml")["settings"])
        @test settings["mesh.root_cells"]["value"] == 4 && settings["mesh.root_cells"]["automatic_value"] == 8
        @test settings["mesh.surface_level"]["automatic"] && settings["mesh.surface_level"]["value"] isa Integer

        run_id = call("run_start"; path="a.toml", threads=1)["run_id"]
        @test wait_for_run(project, run_id)["state"] == "done"
        result = call("result_read"; run_id=run_id)
        amount(name) = only(entry["value"] for entry in result["quantities"] if entry["name"] == name)
        @test amount("max_temperature") ≈ 400.0 atol = 0.1
        @test amount("heat_in_1") ≈ -amount("heat_in_2") rtol = 1e-6
        @test only(check["status"] for check in result["checks"] if check["name"] == "heat_balance") == "ok"
        @test result["judgement"]["verdict"] == "unknown"

        field = call("result_field"; run_id=run_id)
        bytes = read(joinpath(folder, field["data_file"]))
        read_floats(name) = (entry = only(item for item in field["arrays"] if item["name"] == name);
                             ltoh.(reinterpret(Float32, bytes[entry["offset"]+1:entry["offset"]+4*entry["length"]])))
        x = read_floats("positions")[1:3:end] .+ field["origin_m"][1]
        temperatures = read_floats("temperature")
        @test length(x) == length(temperatures) == field["vertex_count"]
        @test all(item -> item["name"] != "displacement", field["arrays"])
        only_field, inner_field = field["fields"]
        # 안쪽: 단면이 고른 판의 앞쪽에서는 온도가 x에만 달렸다. 표본을 이은 값이 표면의 값과 같다.
        @test inner_field["name"] == "temperature_inside"
        at(x) = call("result_probe"; run_id=run_id, points=Any[Dict{String, Any}("point_m" => [x, 0.0, z]) for z in (0.0, maximum(face["center_m"][3] for face in faces))])["points"]
        inside, outside = at(0.05)
        inner_K(entry) = only(value["value"] for value in entry["values"] if value["name"] == "temperature_inside")
        @test inner_K(inside) ≈ only(value["value"] for value in outside["values"] if value["name"] == "temperature") atol = 0.3
        @test only_field["lowest"] ≈ minimum(temperatures) atol = 1e-3
        @test only_field["limit"] ≈ maximum(temperatures) atol = 1e-3
        # 뜨거운 끝은 400 K다. 식는 끝은 나간 열 / (h A)만큼 주위보다 뜨겁다.
        @test all(isapprox(400.0; atol=0.5), temperatures[x .< minimum(x) + 1e-6])
        cold_ends = temperatures[x .> maximum(x) - 1e-6]
        ends = [Dict{String, Any}("point_m" => collect(only(face["center_m"] for face in faces if face["number"] == number))) for number in (hot, cold)]
        probed = [first(entry["values"]) for entry in call("result_probe"; run_id=run_id, points=Any[ends...])["points"]]
        @test all(value -> value["name"] == "temperature" && value["unit"] == "K", probed)
        @test probed[1]["value"] ≈ 400.0 atol = 0.5
        @test minimum(cold_ends) <= probed[2]["value"] <= maximum(cold_ends)
        area_m2 = only(face["area_m2"] for face in faces if face["number"] == cold)
        @test sum(cold_ends) / length(cold_ends) ≈ 300 + amount("heat_in_1") / (1000 * area_m2) atol = 0.5
    end
end

@testset "조립품의 온도와 그 온도로 휘는 모양" begin
    mktempdir() do folder
        project = Project(folder)
        call(name; input...) = call_operation(project, name, Dict{String, Any}(String(key) => value for (key, value) in input))
        cp(joinpath(REPOSITORY, "examples", "step", "two_layer_strip.step"), joinpath(folder, "strip.step"))
        moved(path) = replace(example_text(path), "examples/step/two_layer_strip.step" => "strip.step", "examples/heat3d/two_layer_strip.toml" => "heat.toml")
        heat = moved("heat3d/two_layer_strip.toml")
        write(joinpath(folder, "heat.toml"), heat)
        write(joinpath(folder, "stress.toml"), moved("solid3d/two_layer_strip_heat.toml"))
        write(joinpath(folder, "timed.toml"), replace(heat, "heat3d_steady" => "heat3d_transient", r"(?m)^conductivity = .*$" => s"\0\ndensity = 5000.0\nspecific_heat = 500.0") *
                                              "\n[time]\nend_time = 100.0\ntime_step = 10.0\ninitial_temperature = 293.15\n[mesh]\nsurface_level = 3\ninterior_level = 3\n")
        solve(path) = (run_id = call("run_start"; path=path, threads=2)["run_id"]; (wait_for_run(project, run_id)["state"], run_id))
        amounts(run_id) = Dict(entry["name"] => entry["value"] for entry in call("result_read"; run_id=run_id)["quantities"])
        state, run_id = solve("heat.toml")
        @test state == "done"
        # 직렬 열저항의 식
        flux_W_m2 = 100 / (1 / 1000 + 0.002 / 53.3 + 1 / 5000 + 0.002 / 167)
        lower_K = 293.15 + flux_W_m2 * (1 / 1000 + 0.002 / 53.3)
        upper_K = 393.15 - flux_W_m2 * 0.002 / 167
        found = amounts(run_id)
        @test found["steel_joint"] ≈ lower_K atol = 0.01
        @test found["aluminium_joint"] ≈ upper_K atol = 0.01
        @test found["heat_in_1"] ≈ -1e-3 * flux_W_m2 rtol = 1e-4
        @test found["heat_in_2"] ≈ 1e-3 * flux_W_m2 rtol = 1e-4
        @test all(check -> check["status"] == "ok", call("result_read"; run_id=run_id)["checks"])

        # 맞닿은 두 면은 같은 자리에 있지만 저마다 자기 부품의 온도로 그린다. 면 번호는 조립품 전체의 번호다.
        function surface_values(run_id)
            field = call("result_field"; run_id=run_id)
            bytes = read(joinpath(folder, field["data_file"]))
            values(name, type) = (entry = only(item for item in field["arrays"] if item["name"] == name);
                                  ltoh.(reinterpret(type, bytes[entry["offset"]+1:entry["offset"]+sizeof(type)*entry["length"]])))
            return field, values("vertex_face", UInt32), values
        end
        field, faces, values = surface_values(run_id)
        temperatures = values("temperature", Float32)
        for (face, expected_K) in ((5, 293.15 + flux_W_m2 / 1000), (6, lower_K), (11, upper_K), (12, 393.15))
            @test all(isapprox(expected_K; atol=0.05), temperatures[faces .== face])
        end
        @test length(field["volume"]["grids"]) == 2
        inside(z) = only(entry["value"] for entry in only(call("result_probe"; run_id=run_id, points=Any[Dict{String, Any}("point_m" => [0.05, 0.005, z])])["points"])["values"] if entry["name"] == "temperature_inside")
        @test inside(0.001) ≈ lower_K - flux_W_m2 * 0.001 / 53.3 atol = 0.05
        @test inside(0.003) ≈ 393.15 - flux_W_m2 * 0.001 / 167 atol = 0.05

        state, run_id = solve("stress.toml")
        @test state == "done"
        # CalculiX의 끝 (100, 5, 4) mm의 변위 (benchmarks/calculix/solid3d_heated_strip)
        field, _, values = surface_values(run_id)
        positions, moves = [reshape(values(name, Float32), 3, :) for name in ("positions", "displacement")]
        tip = argmin(vertex -> sum(abs2, positions[:, vertex] .+ field["origin_m"] .- (0.1, 0.005, 0.004)), axes(positions, 2))
        @test moves[3, tip] ≈ -2.4486e-3 rtol = 1e-2
        @test moves[1, tip] ≈ 0.25476e-3 rtol = 1e-2
        println("  열로 휜 띠 끝의 변위 (mm): ", 1000 .* moves[:, tip], " / CalculiX: 0.25476, 0, -2.4486")

        # 비정상이면 시각마다의 온도도 부품의 순서대로 잇는다.
        state, run_id = solve("timed.toml")
        @test state == "done"
        field, faces, values = surface_values(run_id)
        in_time = reshape(values("temperature_times", Float32), length(faces), length(field["times_s"]))
        @test in_time[:, end] == values("temperature", Float32)
        @test all(isapprox(293.15; atol=0.01), in_time[faces .== 6, 1])
        @test maximum(in_time[faces .== 6, end]) ≈ lower_K atol = 0.5
        @test length(values("temperature_inside_times", Float32)) == length(field["times_s"]) * length(values("wall_distance", Float32))
    end
end

@testset "시간에 따라 변하는 온도" begin
    mktempdir() do folder
        project = Project(folder)
        call(name; input...) = call_operation(project, name, Dict{String, Any}(String(key) => value for (key, value) in input))
        cp(joinpath(REPOSITORY, "examples", "step", "stepped_plate.step"), joinpath(folder, "plate.step"))
        # 좁은 쪽 끝을 갑자기 400 K로 만든다. 열이 넓은 쪽에 닿기 전에는 끝없이 긴 막대와 같다: T = T₀ + (T₁ − T₀) erfc(x / (2√(αt))).
        faces = call("shape_inspect"; path="plate.step")["faces"]
        hot = argmax(face -> haskey(face, "normal") ? face["center_m"][1] : -Inf, faces)
        case = replace(split(HEATED_BLOCK, "[[boundary]]")[1], "heat3d_steady" => "heat3d_transient", "root_cells = 4" => "root_cells = 8", "conductivity = 50.0" => "conductivity = 50.0\ndensity = 7850.0\nspecific_heat = 480.0") *
               "[[boundary]]\nkind = \"temperature\"\ntemperature = 400.0\nfaces = [$(hot["number"])]\n[time]\nend_time = 20.0\ninitial_temperature = 300.0\n[criteria]\nmax_temperature = 390.0\n" *
               "[[probe]]\nname = \"끝 옆\"\npoint = [$(hot["center_m"][1] - 0.01), 0.0, 0.0]\n"
        write(joinpath(folder, "a.toml"), case)
        @test call("case_check"; path="a.toml")["ok"]
        settings = Dict(entry["path"] => entry for entry in call("case_settings"; path="a.toml")["settings"])
        @test settings["time.time_step"]["automatic"] && !haskey(settings, "time.save_every")

        run_id = call("run_start"; path="a.toml", threads=1)["run_id"]
        @test wait_for_run(project, run_id)["state"] == "done"
        result = call("result_read"; run_id=run_id, series=["max_temperature", "끝 옆"])
        @test all(check -> check["status"] == "ok", result["checks"]) && length(result["checks"]) == 2
        @test result["judgement"]["verdict"] == "fail"
        series = Dict(entry["name"] => entry for entry in result["series"])
        @test issorted(series["끝 옆"]["values"]) && series["끝 옆"]["along_values"][end] == 20.0

        point = [hot["center_m"][1] - 0.01, 0.0, 0.0]
        probed = call("result_probe"; run_id=run_id, points=Any[Dict{String, Any}("point_m" => point)])
        inner = only(value for value in only(probed["points"])["values"] if value["name"] == "temperature_inside")
        @test length(inner["history"]) == length(probed["times_s"]) == 51 && inner["history"][end] ≈ inner["value"]
        # erfc(0.01 / (2√(αt)))의 값, α = 50 / (7850 · 480)
        for (time_s, share) in ((4.0, 0.3319), (10.0, 0.5394), (20.0, 0.6642))
            number = findfirst(value -> isapprox(value, time_s), probed["times_s"])
            @test inner["history"][number] ≈ 300 + 100 * share atol = 1.0
            @test series["끝 옆"]["values"][number] ≈ 300 + 100 * share atol = 1.0
        end
        @test only(inner["history"][1:1]) ≈ 300.0 atol = 0.01
    end
end

@testset "표면의 값과 지금 케이스의 결과" begin
    mktempdir() do folder
        project = Project(folder)
        call(name; input...) = call_operation(project, name, Dict{String, Any}(String(key) => value for (key, value) in input))
        cp(joinpath(REPOSITORY, "examples", "step", "stepped_plate.step"), joinpath(folder, "plate.step"))
        write(joinpath(folder, "a.toml"), PULLED_PLATE)
        write(joinpath(folder, "box.toml"), SOLID_CASE)
        run_id = call("run_start"; path="a.toml", threads=1)["run_id"]
        box = call("run_start"; path="box.toml", threads=1)["run_id"]
        @test wait_for_run(project, run_id)["state"] == "done"
        @test wait_for_run(project, box)["state"] == "done"

        field = call("result_field"; run_id=run_id)
        bytes = read(joinpath(folder, field["data_file"]))
        types = Dict("float32" => Float32, "int8" => Int8, "uint32" => UInt32)
        arrays = Dict(entry["name"] => ltoh.(reinterpret(types[entry["type"]], bytes[entry["offset"]+1:entry["offset"]+entry["length"]*sizeof(types[entry["type"]])])) for entry in field["arrays"])
        triples(name) = eachcol(reshape(Float64.(arrays[name]), 3, :))
        points, moves, stresses = collect(triples("positions")), collect(triples("displacement")), Float64.(arrays["von_mises"])
        @test length(points) == length(moves) == length(stresses) == field["vertex_count"]
        @test maximum(arrays["triangles"]) < field["vertex_count"]

        @testset "당긴 쪽의 응력은 100 MPa, 늘어난 길이도 맞다" begin
            far = [stress for (point, stress) in zip(points, stresses) if 0.035 < point[1] + field["origin_m"][1] < 0.055]
            @test length(far) > 50
            @test all(stress -> isapprox(stress, 100e6; rtol=0.03), far)
            at(x) = [move[1] for (point, move) in zip(points, moves) if abs(point[1] + field["origin_m"][1] - x) < 1e-6]
            # 고르게 당긴 곳의 변형률은 σ / E다.
            @test sum(at(0.06)) / length(at(0.06)) > 100e6 / 210e9 * 0.06
            @test maximum(abs, at(-0.06)) < 1e-7
        end
        @testset "정한 자리의 응력과 변위" begin
            probe(points...) = call("result_probe"; run_id=run_id, points=Any[Dict{String, Any}("point_m" => collect(point)) for point in points])["points"]
            top_m = maximum(point -> point[3], points) + field["origin_m"][3]
            middle_m = field["origin_m"][2]
            pulled, near, far = probe((0.045, middle_m, top_m), (0.045, middle_m, top_m + 1e-4), (0.045, middle_m, top_m + 0.02))
            stress, move = pulled["values"]
            @test [stress["name"], move["name"]] == ["von_mises", "displacement"]
            # 부품 안: 고르게 당긴 곳의 응력은 안쪽도 100 MPa다.
            inner = Dict(value["name"] => value for value in only(probe((0.045, middle_m, 0.6 * top_m)))["values"])
            @test inner["von_mises_inside"]["value"] ≈ 100e6 rtol = 0.02
            @test inner["displacement_inside"]["vector"][1] ≈ move["vector"][1] rtol = 0.02
            @test stress["value"] ≈ 100e6 rtol = 0.03
            @test pulled["surface_distance_m"] < 1e-8
            @test near["surface_distance_m"] ≈ 1e-4 rtol = 1e-3
            @test near["values"][1]["value"] ≈ stress["value"] rtol = 1e-9
            @test move["value"] ≈ sqrt(sum(abs2, move["vector"])) && move["vector"][1] > 0
            # 두 자리의 변위 차이는 고른 변형률 σ / E에서 나온다.
            other = only(probe((0.035, middle_m, top_m)))["values"][2]
            @test move["vector"][1] - other["vector"][1] ≈ 100e6 / 210e9 * 0.01 rtol = 0.03
            @test isempty(far["values"]) && occursin("표면에서", far["message"])
            # 꼭짓점에서는 화면에 그린 값과 같다.
            at = argmax(stresses .* (stresses .<= field["fields"][1]["limit"]))
            @test only(probe(points[at] .+ field["origin_m"]))["values"][1]["value"] ≈ stresses[at] rtol = 1e-3
            @test failure_code(project, "result_probe", Dict("run_id" => run_id, "points" => Any[Dict{String, Any}("point_m" => [1.0, 2.0])])) == "invalid_input"
        end
        @testset "면이 만나는 모서리가 벌어지지 않는다" begin
            groups = Dict{NTuple{3, Int}, Vector{Int}}()
            for (vertex, point) in enumerate(points)
                push!(get!(groups, Tuple(round.(Int, point .* 1e7)), Int[]), vertex)
            end
            shared = [group for group in values(groups) if length(group) > 1]
            @test length(shared) > 100
            largest = maximum(move -> sqrt(sum(abs2, move)), moves)
            @test all(group -> all(vertex -> maximum(abs, moves[vertex] .- moves[group[1]]) < 1e-3 * largest, group), shared)
        end
        @testset "판정과 근거" begin
            result = call("result_read"; run_id=run_id)
            @test result["is_current"]
            @test result["judgement"]["verdict"] == "unknown" # 요소 크기를 직접 정해서 최대 응력을 확인하지 않았다.
            @test only(result["checks"])["status"] == "unknown"
        end
        @testset "답을 바꾸지 않는 고치기 뒤에도 지금 결과다" begin
            edit(path, value) = call("case_edit"; path="a.toml", revision=call("case_read"; path="a.toml")["revision"], edits=Any[Dict{String, Any}("set" => path, "value" => value)])
            now() = call("result_read"; run_id=run_id)
            edit("criteria.safety_factor", 2.5)
            edit("material.yield_strength", 200e6)
            edit("case.name", "새 이름")
            @test now()["is_current"] && now()["judgement"]["required"] == 2.5
            @test occursin("200.0 MPa", now()["judgement"]["reasons"][1])
            listed = call("run_list"; path="a.toml")
            @test listed["count"] == 1 && only(listed["runs"])["is_current"]
            edit("load[1].pressure", -120e6)
            @test !now()["is_current"] && now()["judgement"]["required"] == 1.5 # 그때의 케이스로 판정한다.
            @test !only(call("run_list"; path="a.toml")["runs"])["is_current"]
            edit("load[1].pressure", -100e6)
            @test now()["is_current"]
            write(joinpath(folder, "plate.step"), read(joinpath(REPOSITORY, "examples", "step", "bracket.step")))
            @test !now()["is_current"]
        end
        @testset "그릴 값이 없는 실행" begin
            @test failure_code(project, "result_field", Dict("run_id" => box)) == "no_result" # 기본 도형에는 면 번호가 없다.
            @test failure_code(project, "result_field", Dict("run_id" => "none")) == "not_found"
        end
    end
end
