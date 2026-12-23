# 결과의 판정, 지금 케이스의 결과인지, 화면에 그릴 표면의 값.

import NuriOperations: judge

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
    @test judge(params, stored(1e6, checked("ok"); more=[quantity("buckling_load_factor", -3.0)]))["verdict"] == "ok"
    excluded = judge(params, stored(1e6, checked("ok"); more=[quantity("excluded_von_mises_1", 9e9)]))
    @test excluded["verdict"] == "ok" && any(occursin("1곳", reason) for reason in excluded["reasons"])
    @test judge(Dict("case" => Dict("solver" => "heat3d")), stored(1.0, checked("ok"))) === nothing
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
