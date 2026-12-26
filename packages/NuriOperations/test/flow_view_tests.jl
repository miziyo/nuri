# 내부 유동을 화면에서 쓰기: 유체 표, 갈래 고르기, 풀기 전의 자동 설정, 판정, 단면의 표본.

import NuriOperations: judge, solved_content

const PIPE_CASE = """
[case]
name = "곧은 관"
solver = "flow3d"
[geometry]
step = "pipe.step"
"""

@testset "내부 유동의 판정" begin
    params(criteria...) = Dict("case" => Dict("solver" => "flow3d"), "criteria" => Dict{String, Any}(criteria...))
    stored(drop_pa, status; change=0.01) = Dict("quantities" => [record("name" => "max_pressure_drop", "value" => drop_pa)],
        "checks" => [record("name" => "laminar_flow", "status" => status, "text" => "이유"), record("name" => "flow_convergence", "status" => "ok", "text" => "", "change" => change)])
    @test judge(params(), stored(10.0, "ok"))["verdict"] == "unknown"
    allowed = judge(params("max_pressure_drop" => 11.0), stored(10.0, "ok"))
    @test allowed["verdict"] == "ok" && allowed["margin_Pa"] ≈ 0.9
    @test judge(params("max_pressure_drop" => 10.05), stored(10.0, "ok"))["verdict"] == "fail" # 오차만큼 키우면 넘는다.
    @test judge(params("max_pressure_drop" => 1000.0), stored(10.0, "warning"))["verdict"] == "unknown"
    @test judge(params("max_pressure_drop" => 1000.0), Dict("quantities" => [record("name" => "max_pressure_drop", "value" => 1.0)]))["verdict"] == "unknown"
    @test judge(params("max_pressure_drop" => 1.0), Dict("quantities" => [record("name" => "drag", "value" => 1.0)])) === nothing # 외부 유동
end

@testset "난류로 푼 흐름의 근거" begin
    params = TOML.parsefile(joinpath(REPOSITORY, "examples", "flow3d", "turbulent_pipe.toml"))
    params["grid"]["cell_size"] = 0.0015
    params["time"]["steady_tolerance"] = 0.05
    delete!(params, "output")
    result = NuriFlow3D.run_flow3d_internal(params; base_directory=REPOSITORY)
    check = NuriOperations.turbulence_check(result)
    @test check["status"] == "ok" && occursin("난류 모형을 켜고", check["text"])
    result.simulation.turbulence.friction_velocity ./= 100 # 벽 옆 칸이 벽 법칙이 맞는 층보다 가늘 때
    @test NuriOperations.turbulence_check(result)["status"] == "warning"
    coarse, _ = NuriFlow3D.solve_coarser(result.simulation, 1.2, (end_time=1e-4, steady_tolerance=0.05), nothing)
    @test NuriFlow3D.solves_turbulence(coarse) # 층류로 견주면 칸의 오차가 아니라 모형의 차이가 나온다.
end

@testset "관 속 흐름: 유체 표, 자동 설정, 풀이, 단면" begin
    mktempdir() do folder
        project = Project(folder)
        call(name; input...) = call_operation(project, name, Dict{String, Any}(String(key) => value for (key, value) in input))
        change(path, value) = Dict{String, Any}("set" => path, "value" => value)
        edit(edits...) = call("case_edit"; path="a.toml", revision=call("case_read"; path="a.toml")["revision"], edits=collect(Any, edits))
        cp(joinpath(REPOSITORY, "examples", "step", "straight_pipe.step"), joinpath(folder, "pipe.step"))
        created = call("case_create"; path="a.toml", text=PIPE_CASE)
        @test created["check"]["variant"] == "internal" # 포트를 정하기 전에도 내부 유동이다.
        settings() = Dict(entry["path"] => entry for entry in call("case_settings"; path="a.toml")["settings"])
        @test settings()["grid.cell_size"]["value"] === nothing

        fluids = call("fluid_list")["fluids"]
        @test length(fluids) >= 4 && all(entry -> !isempty(entry["source"]), fluids)
        for fluid in fluids
            keys = Dict{String, Any}(parse_json(json_text(fluid["case"])))
            errors = edit((change("fluid.$(name)", value) for (name, value) in keys)...)["check"]["errors"]
            @test !any(problem -> startswith(problem["where"], "fluid"), errors)
        end
        water = only(call("fluid_list"; search="water-20")["fluids"])["case"]
        edit(change("fluid.name", water["name"]), change("fluid.density", water["density"]), change("fluid.viscosity", water["viscosity"]),
             Dict{String, Any}("append" => "port", "value" => Dict{String, Any}("name" => "들어옴", "faces" => [3], "type" => "inflow", "velocity" => 5e-4)),
             Dict{String, Any}("append" => "port", "value" => Dict{String, Any}("name" => "나감", "faces" => [2], "type" => "pressure", "pressure" => 1.0e6)))
        automatic = settings()
        @test automatic["grid.cell_size"]["value"] ≈ 0.01 / 16 rtol = 0.01
        @test automatic["grid.type"]["value"] == "uniform"
        @test automatic["port[1].profile"]["value"] == "developed" # 판단 기록의 이름은 번호가 아니라 포트의 이름이다.
        edit(change("grid.cell_size", 0.01 / 11))
        chosen = settings()
        @test !chosen["grid.cell_size"]["automatic"]
        @test chosen["grid.cell_size"]["automatic_value"] ≈ 0.01 / 16 rtol = 0.01

        params() = TOML.parsefile(joinpath(folder, "a.toml"))
        renamed = params()
        renamed["fluid"]["name"] = "다른 이름"
        @test solved_content(project, renamed) == solved_content(project, params())

        run_id = call("run_start"; path="a.toml", threads=1)["run_id"]
        @test wait_for_run(project, run_id)["state"] == "done"
        result = call("result_read"; run_id=run_id)
        amount(name) = only(entry["value"] for entry in result["quantities"] if entry["name"] == name)
        drop_pa = 32 * water["viscosity"] * water["density"] * 5e-4 / 0.01^2 * 0.04 # Poiseuille
        @test amount("max_pressure_drop") ≈ drop_pa rtol = 0.02
        @test amount("max_speed") ≈ 1e-3 rtol = 0.03
        @test Dict(check["name"] => check["status"] for check in result["checks"]) == Dict("laminar_flow" => "ok", "steady_flow" => "ok", "flow_convergence" => "ok", "flow_balance" => "ok")
        @test result["judgement"]["verdict"] == "unknown"
        edit(change("criteria.max_pressure_drop", 0.01))
        again = call("result_read"; run_id=run_id)
        @test again["is_current"] && again["judgement"]["verdict"] == "ok"

        field = call("result_field"; run_id=run_id)
        @test [entry["name"] for entry in field["fields"]] == ["speed", "pressure", "wall_pressure"]
        bytes = read(joinpath(folder, field["data_file"]))
        read_floats(name) = (entry = only(item for item in field["arrays"] if item["name"] == name);
                             ltoh.(reinterpret(Float32, bytes[entry["offset"]+1:entry["offset"]+4*entry["length"]])))
        volume = field["volume"]
        counts = Tuple(volume["counts"])
        distance, speed, pressure = [reshape(read_floats(name), counts) for name in ("wall_distance", "speed", "pressure")]
        @test volume["axis"] in (2, 3)
        inside = distance .< 0
        @test 0.95e-3 < maximum(speed[inside]) < 1.05e-3
        @test all(value -> -0.1 * drop_pa < value < 1.1 * drop_pa, pressure[inside])
        @test maximum(pressure[inside]) - minimum(pressure[inside]) > 0.85 * drop_pa # 1 MPa에서도 작은 압력 차이가 남는다.
        @test [get(entry, "base", nothing) for entry in field["fields"][2:3]] ≈ [1.0e6, 1.0e6]
        # 관의 축은 x다. 이론 (하겐-푸아죄유)의 속도 2U(1 - r²/R²)와 견준다.
        middle_m = field["origin_m"]
        away(r) = Dict{String, Any}("point_m" => [middle_m[1], middle_m[2], middle_m[3] + r])
        center, half, wall, outside = call("result_probe"; run_id=run_id, points=Any[away(0.0), away(0.0025), away(0.005), away(0.02)])["points"]
        value_of(entry, name) = only(value["value"] for value in entry["values"] if value["name"] == name)
        @test value_of(center, "speed") ≈ 1e-3 rtol = 0.03
        @test value_of(half, "speed") ≈ 0.75e-3 rtol = 0.03
        @test value_of(center, "pressure") ≈ 1.0e6 + drop_pa / 2 atol = 0.05 * drop_pa
        @test value_of(wall, "wall_pressure") ≈ 1.0e6 + drop_pa / 2 atol = 0.05 * drop_pa
        @test [value["name"] for value in center["values"]] == ["speed", "pressure"] && isempty(outside["values"])
        walls = read_floats("wall_pressure")
        @test maximum(walls) - minimum(walls) ≈ drop_pa rtol = 0.1
    end
end

const CHANGING_PIPE = """
$(PIPE_CASE)
[fluid]
viscosity = 1e-6
density = 1000.0
[[port]]
name = "들어옴"
faces = [3]
type = "inflow"
velocity = 1e-3
time_profile = {type = "table", times = [0.0, 1.0, 2.0], factors = [0.5, 1.0, 0.8]}
[[port]]
name = "나감"
faces = [2]
type = "pressure"
pressure = 1.0e6
[grid]
cell_size = 0.91e-3
[criteria]
max_pressure_drop = 1.0"""

@testset "시간에 따라 변하는 흐름: 가장 큰 값, 시간의 목록, 시각마다의 그림, 판정" begin
    mktempdir() do folder
        project = Project(folder)
        call(name; input...) = call_operation(project, name, Dict{String, Any}(String(key) => value for (key, value) in input))
        cp(joinpath(REPOSITORY, "examples", "step", "straight_pipe.step"), joinpath(folder, "pipe.step"))
        @test isempty(call("case_create"; path="a.toml", text=CHANGING_PIPE)["check"]["errors"])
        settings = Dict(entry["path"] => entry["value"] for entry in call("case_settings"; path="a.toml")["settings"])
        @test (settings["time.mode"], settings["time.initial"], settings["time.end_time"]) == ("transient", "steady", 2.0)

        run_id = call("run_start"; path="a.toml", threads=1)["run_id"]
        @test wait_for_run(project, run_id)["state"] == "done"
        names = ["pressure_drop", "들어옴_flow_rate_m3_s"]
        result = call("result_read"; run_id=run_id, series=names)
        amount(name) = only(entry["value"] for entry in result["quantities"] if entry["name"] == name)
        # 유량이 늘다가 줄므로 압력 강하는 1초에 가장 크다. 마찰과 관성 (ρ L dU/dt)을 이긴다.
        friction_pa, inertia_pa = 32 * 1e-6 * 1000 * 1e-3 / 0.01^2 * 0.04, 1000 * 0.04 * 0.5e-3
        @test amount("max_pressure_drop_time") ≈ 1.0
        @test friction_pa + inertia_pa < amount("max_pressure_drop") < 2 * friction_pa + 4 / 3 * inertia_pa
        @test amount("max_speed_time") >= 1.0
        # 유량이 빨리 늘면 가운데는 평균의 두 배 (2.0e-3)까지 빨라지지 못한다. 둥근 관의 정확한 답은 1.685e-3 m/s다 (반지름 방향 식을 칸 1000개로 풂).
        @test amount("max_speed") ≈ 1.685e-3 rtol = 0.01
        @test Dict(check["name"] => check["status"] for check in result["checks"]) == Dict("laminar_flow" => "ok", "flow_start" => "ok", "flow_convergence" => "ok", "flow_balance" => "ok")
        @test result["judgement"]["verdict"] == "ok"
        @test occursin("1.0초에 가장 크고", result["judgement"]["reasons"][1])
        drops, flow_rates = result["series"]
        @test [drops["name"], flow_rates["name"]] == names && drops["unit"] == "Pa" && flow_rates["unit"] == "m³/s"
        @test maximum(drops["values"]) == amount("max_pressure_drop")
        @test drops["along_values"][1] == 0 && drops["along_values"][end] ≈ 2.0
        @test flow_rates["values"][1] ≈ 0.5e-3 * pi * 0.005^2 rtol = 1e-3

        field = call("result_field"; run_id=run_id)
        lengths = Dict(entry["name"] => entry["length"] for entry in field["arrays"])
        count = length(field["times_s"])
        @test count == 41 && field["times_s"][1] == 0
        @test all(name -> lengths["$(name)_times"] == count * lengths[name], ("speed", "pressure", "wall_pressure"))
        probed = call("result_probe"; run_id=run_id, points=Any[Dict{String, Any}("point_m" => [0.02, 0.0, 0.0])])
        speeds = only(value["history"] for value in probed["points"][1]["values"] if value["name"] == "speed")
        @test length(speeds) == count
        @test speeds[1] ≈ 1e-3 rtol = 0.06 # 시각 0에는 정상 층류다: 가운데는 평균의 두 배
        @test maximum(speeds) <= amount("max_speed") * 1.001
        # 압력은 나가는 곳의 1 MPa를 빼고 저장한다. 시각마다의 값에도 다시 더해야 한다.
        on_wall = call("result_probe"; run_id=run_id, points=Any[Dict{String, Any}("point_m" => [0.02, 0.005, 0.0])])["points"][1]["values"]
        for (values, name) in ((probed["points"][1]["values"], "pressure"), (on_wall, "wall_pressure"))
            found = only(value for value in values if value["name"] == name)
            @test length(found["history"]) == count && found["history"][end] ≈ found["value"]
            @test all(pressure -> abs(pressure - 1.0e6) < 1, found["history"])
        end
    end
end
