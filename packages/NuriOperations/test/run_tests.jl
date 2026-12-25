# 풀이를 따로 켠 프로세스에서 돌리기, 구조화된 결과, 멈추기, 명령줄.

const SOLID_CASE = """
[case]
name = "외팔보"
solver = "solid3d_static"
[[geometry.shapes]]
type = "box"
center = [0.05, 0.0, 0.0]
size = [0.1, 0.01, 0.01]
[material]
youngs_modulus = 200e9
poisson_ratio = 0.3
[mesh]
element_size = 0.005
[[fixed]]
face = "x_min"
[[load]]
face = "x_max"
force = [0.0, 0.0, -100.0]
[[section]]
name = "middle"
position = [0.05, 0.0, 0.0]
normal = [1.0, 0.0, 0.0]
[output]
vtk = "결과/외팔보.vtu"
"""

function wait_for_run(project, run_id; limit_s=600)
    deadline = time() + limit_s
    status = call_operation(project, "run_status", Dict{String, Any}("run_id" => run_id, "wait_s" => 20))
    while status["state"] in ("starting", "running") && time() < deadline
        status = call_operation(project, "run_status", Dict{String, Any}("run_id" => run_id, "wait_s" => 20))
    end
    return status
end

function cli_output(args, folder; input=devnull)
    command = `$(Base.julia_cmd()) --startup-file=no --project=$(REPOSITORY) $(joinpath(REPOSITORY, "bin", "nuri.jl")) $args`
    output, errors = IOBuffer(), IOBuffer()
    process = run(pipeline(ignorestatus(Cmd(command; dir=folder)); stdin=input, stdout=output, stderr=errors))
    return process.exitcode, String(take!(output)), String(take!(errors))
end

@testset "풀이와 결과" begin
    mktempdir() do folder
        project = Project(folder)
        call(name; input...) = call_operation(project, name, Dict{String, Any}(String(key) => value for (key, value) in input))
        write(joinpath(folder, "beam.toml"), SOLID_CASE)
        write(joinpath(folder, "heat.toml"), HEAT_CASE)
        write(joinpath(folder, "wrong.toml"), replace(SOLID_CASE, "youngs_modulus" => "young_modulus"))
        write(joinpath(folder, "fails.toml"), replace(SOLID_CASE, "[[fixed]]\nface = \"x_min\"" => ""))
        @test failure_code(project, "run_start", Dict("path" => "wrong.toml")) == "check_failed"
        @test failure_code(project, "run_start", Dict("path" => "beam.toml", "revision" => "0")) == "conflict"
        @test failure_code(project, "run_start", Dict("path" => "beam.toml", "threads" => 0)) == "invalid_input"
        @test !isdir(joinpath(folder, "runs"))

        beam = call("run_start"; path="beam.toml", threads=1)["run_id"]
        heat = call("run_start"; path="heat.toml", threads=1)["run_id"]
        failing = call("run_start"; path="fails.toml", threads=1)["run_id"]
        @test occursin(r"^\d{8}-\d{6}-[A-Za-z0-9_-]+-[a-z]{4}$", beam)

        @testset "같은 케이스를 직접 푼 값과 같다" begin
            @test wait_for_run(project, beam)["state"] == "done"
            result = call("result_read"; run_id=beam, summary=true)
            params = TOML.parse(SOLID_CASE)
            delete!(params, "output")
            delete!(params, "case")
            case = NuriCore.Case("외팔보", "solid3d_static", params)
            direct = result_record(case, NuriCore.run_case(case))
            value_of(object, name) = only(entry for entry in object["quantities"] if entry["name"] == name)["value"]
            for name in ("max_displacement", "max_von_mises", "buckling_load_factor_above", "node_count")
                @test value_of(result, name) ≈ value_of(direct, name) rtol=1e-9
            end
            # 외팔보의 처짐 P L³ / (3 E I)과 견준다 (굵은 격자라 5% 안).
            @test value_of(result, "max_displacement") ≈ 100 * 0.1^3 / (3 * 200e9 * 0.01^4 / 12) rtol=0.05
            # 가운데 단면은 끝의 힘을 버틴다: 전단력 100 N, 굽힘 모멘트 100 N × 0.05 m
            @test value_of(result, "middle_shear_force") ≈ 100 rtol=1e-3
            @test value_of(result, "middle_bending_moment") ≈ 5 rtol=1e-3
            @test abs(value_of(result, "middle_normal_force")) < 0.1
            @test result["files"] == ["fields/외팔보.vtu"]
            @test !ispath(joinpath(folder, "결과"))
            @test !isempty(result["decisions"]) && occursin("Max displacement", result["summary"])
            only_one = call("result_read"; run_id=beam, names=["max_von_mises"], decisions=false)
            @test length(only_one["quantities"]) == 1 && !haskey(only_one, "decisions")
            @test failure_code(project, "result_read", Dict("run_id" => beam, "names" => ["없음"])) == "not_found"
        end
        @testset "열전도: 1D 이론값" begin
            @test wait_for_run(project, heat)["state"] == "done"
            top = only(entry for entry in call("result_read"; run_id=heat)["quantities"] if entry["name"] == "top")
            # T = 300 + q z / k, 바닥에서 9.9 mm 위
            @test top["value"] ≈ 300 + 1e4 * 0.0099 / 50 rtol=1e-6
            @test top["unit"] == "K"
        end
        @testset "부품이 여럿인 열전도도 결과를 읽는다" begin
            layer(name, z, conductivity) = """
                [[part]]
                name = "$(name)"
                [part.geometry]
                shapes = [{ type = "box", center = [0.0, 0.0, $(z)], size = [0.02, 0.02, 0.01] }]
                [part.material]
                conductivity = $(conductivity)
                """
            boundary = replace(HEAT_CASE[findfirst("[[boundary]]", HEAT_CASE)[1]:end], "center = [0.0, 0.0, 0.005]" => "center = [0.0, 0.0, 0.015]",
                               "kind = \"temperature\"" => "part = \"low\"\nkind = \"temperature\"", "kind = \"heat_flux\"" => "part = \"high\"\nkind = \"heat_flux\"")
            write(joinpath(folder, "layers.toml"), "[case]\nname = \"layers\"\nsolver = \"heat3d_steady\"\n" * layer("low", 0.0, 50.0) * layer("high", 0.01, 5.0) * boundary)
            run_id = call("run_start"; path="layers.toml", threads=1)["run_id"]
            @test wait_for_run(project, run_id)["state"] == "done"
            found = call("result_read"; run_id=run_id)["quantities"]
            # q = 1e4 W/m²: 아래층의 윗면 가까이 (z = 4.9 mm)까지 T = 300 + q · 9.9 mm / k
            @test only(entry for entry in found if entry["name"] == "top")["value"] ≈ 300 + 1e4 * 0.0099 / 50 rtol = 1e-5
        end
        @testset "풀 수 없는 케이스는 이유를 남긴다" begin
            status = wait_for_run(project, failing)
            @test status["state"] == "failed" && !isempty(status["message"])
            @test failure_code(project, "result_read", Dict("run_id" => failing)) == "no_result"
        end
        @testset "멈추기" begin
            write(joinpath(folder, "long.toml"), """
            [case]
            name = "long"
            solver = "flow3d"
            [fluid]
            viscosity = 1e-3
            [domain]
            lower = [0.0, 0.0, 0.0]
            upper = [1.0, 1.0, 1.0]
            [boundary]
            z_max = { type = "wall", velocity = [1.0, 0.0, 0.0] }
            [grid]
            cell_size = 0.025
            [time]
            mode = "transient"
            end_time = 1e6
            """)
            run_id = call("run_start"; path="long.toml", threads=1)["run_id"]
            while call("run_status"; run_id=run_id, wait_s=0)["state"] == "starting"
                sleep(0.2)
            end
            sleep(3)
            @test failure_code(project, "result_read", Dict("run_id" => run_id)) == "no_result"
            seconds = @elapsed stopped = call("run_stop"; run_id=run_id)
            @test stopped["state"] == "stopped"
            @test seconds < 20
            @test call("run_list")["count"] == 5
        end
        @testset "소식이 끊긴 풀이는 실패로 적는다" begin
            silent = joinpath(folder, "runs", "silent")
            mkpath(silent)
            write(joinpath(silent, "status.json"), json_text(record("run_id" => "silent", "state" => "running", "started_at" => "2020-01-01T00:00:00Z")))
            write(joinpath(silent, "heartbeat"), "")
            file = Base.Filesystem.open(joinpath(silent, "heartbeat"), Base.Filesystem.JL_O_RDWR)
            Base.Filesystem.futime(file, time() - 3600, time() - 3600)
            close(file)
            @test call("run_status"; run_id="silent")["state"] == "failed"
        end
        @testset "명령줄" begin
            code, output, _ = cli_output(["case", "check", "beam.toml"], folder)
            @test code == 0 && parse_json(output)["ok"]
            code, output, _ = cli_output(["case", "check", "wrong.toml"], folder)
            @test code == 1 && parse_json(output)["errors"][1]["code"] == "unknown_key"
            code, output, _ = cli_output(["result", "read", beam, "--names", "max_von_mises", "--decisions", "false"], folder)
            @test code == 0 && length(parse_json(output)["quantities"]) == 1
            code, _, errors = cli_output(["case", "read", "없음.toml"], folder)
            @test code == 1 && parse_json(errors)["error"]["code"] == "not_found"
            code, output, _ = cli_output(["case", "read", "--input", "-", "--project", folder], REPOSITORY; input=IOBuffer("{\"path\": \"beam.toml\"}"))
            @test code == 0 && parse_json(output)["text"] == SOLID_CASE
        end
    end
end

@testset "명령줄 인자 읽기" begin
    parse_input(name, args...) = NuriOperations.parse_cli_input(find_operation(name), collect(String, args), "/뿌리")
    @test parse_input("case_edit", "a.toml", "abc", "--edits", "[{\"remove\": \"x\"}]") ==
          (Dict{String, Any}("path" => "a.toml", "revision" => "abc", "edits" => [Dict{String, Any}("remove" => "x")]), "/뿌리")
    @test parse_input("case_create", "a.toml", "--overwrite", "--text", "x")[1] == Dict{String, Any}("path" => "a.toml", "overwrite" => true, "text" => "x")
    @test parse_input("run_status", "r", "--wait-s", "5", "--project", "p") == (Dict{String, Any}("run_id" => "r", "wait_s" => 5), "p")
    @test_throws OperationError parse_input("case_read", "a", "b")
    @test_throws OperationError parse_input("case_read", "a", "--없음", "b")
    @test_throws OperationError parse_input("case_read", "a", "--path")
    @test operations_cli(["version"]) === nothing
    # 모든 조작에 설명과 입력 칸 설명이 있다 (MCP가 그대로 보인다).
    for operation in available_operations()
        @test !isempty(operation.text) && all(field -> !isempty(field.text), operation.fields)
    end
end

@testset "결과 파일은 실행 폴더로만 간다" begin
    params = Dict{String, Any}("export" => Dict{String, Any}("motion_csv" => "../../motion.csv"), "part" => Any[Dict{String, Any}("output" => Dict{String, Any}("vtk" => "/tmp/a.vtk", "frames" => 3))])
    redirect_output!(params, "fields")
    @test params["export"]["motion_csv"] == joinpath("fields", "motion.csv")
    @test params["part"][1]["output"] == Dict("vtk" => joinpath("fields", "a.vtk"), "frames" => 3)
end

# 당기면 좌굴이 없다. 좌굴 계수의 목록이 비어도 나머지 결과를 써야 한다.
@testset "당기는 하중의 결과" begin
    params = TOML.parse(SOLID_CASE)
    params["fixed"] = [Dict{String, Any}("face" => "$(axis)_min", "components" => [axis]) for axis in ("x", "y", "z")]
    params["load"] = [Dict{String, Any}("face" => "x_max", "pressure" => -1e8)]
    delete!(params, "output")
    mktempdir() do folder
        path = joinpath(folder, "pull.toml")
        params["point"] = [Dict("name" => "x_max", "position" => [0.05, 0.005, 0.005])]
        open(io -> TOML.print(io, params), path, "w")
        case = NuriCore.load_case(path)
        result = NuriCore.run_case(case)
        @test isempty(result.buckling.load_factors)
        values = Dict(entry["name"] => entry["value"] for entry in result_record(case, result)["quantities"])
        @test !haskey(values, "buckling_load_factor")
        # 고르게 당긴 막대: 응력은 압력과 같고, 늘어난 길이는 σL/E다. 옆으로 줄어든 길이를 합친 값이 최대 변위다.
        # 고정은 아주 단단한 스프링 (벌칙 항)이라 면이 조금 따라온다 (여기서는 상대 5e-6).
        @test values["max_von_mises"] ≈ 1e8 rtol=1e-6
        # 정한 점의 값: 변위, 응력, 응력의 성분 (xx, yy, zz, yz, xz, xy)
        @test values["x_max_point_stress"] ≈ [1e8, 0, 0, 0, 0, 0] rtol=1e-5
        @test values["x_max_point_von_mises"] ≈ 1e8 rtol=1e-5
        @test values["x_max_point_displacement"][1] ≈ 1e8 / 200e9 * 0.05 rtol=1e-4
        @test !haskey(values, "x_max_point_plastic_strain")
        @test values["max_displacement"] ≈ 1e8 / 200e9 * hypot(0.1, 0.3 * 0.01, 0.3 * 0.01) rtol=2e-5
    end
end

@testset "소성의 결과" begin
    params = TOML.parse(SOLID_CASE)
    # 표면의 값을 쓰려면 면 번호가 있는 STEP이 필요하다. 0.1 × 0.06 × 0.04 m 상자다.
    params["geometry"] = Dict{String, Any}("step" => joinpath(REPOSITORY, "packages", "NuriGeometry", "test", "data", "box_inch.step"))
    params["mesh"] = Dict{String, Any}("element_size" => 0.02)
    params["fixed"] = [Dict{String, Any}("face" => "$(axis)_min", "components" => [axis]) for axis in ("x", "y", "z")]
    params["load"] = [Dict{String, Any}("face" => "x_max", "pressure" => -255e6)]
    merge!(params["material"], Dict{String, Any}("plastic_stress" => [240e6, 270e6], "plastic_strain" => [0.0, 0.025]))
    params["analysis"] = Dict{String, Any}("load_factors" => [1.0, 0.0], "load_steps" => 5, "geometric_nonlinearity" => "off", "buckling_check" => "off")
    delete!(params, "output")
    errors_of(table) = check_case_text(EXAMPLES, sprint(TOML.print, table))["errors"]
    @test isempty(errors_of(params))
    @test !isempty(errors_of(merge(params, Dict("material" => delete!(copy(params["material"]), "plastic_stress")))))
    mktempdir() do folder
        path = joinpath(folder, "pull.toml")
        open(io -> TOML.print(io, params), path, "w")
        case = NuriCore.load_case(path)
        result = NuriCore.run_case(case)
        stored = result_record(case, result)
        values = Dict(entry["name"] => entry["value"] for entry in stored["quantities"])
        # 하중을 없앤 뒤: 소성 변형률 (255 − 240) / 1200이 남고 응력은 없다.
        @test values["max_plastic_strain"] ≈ 0.0125 rtol = 1e-3
        @test values["max_von_mises"] < 1e6

        # 3D에 그릴 영구 변형률: 표면과 안쪽이 모두 같다.
        NuriOperations.write_result_view(folder, case, result, stored)
        described = NuriOperations.parse_json(read(joinpath(folder, "view", "surface.json"), String))
        arrays = NuriOperations.read_arrays(joinpath(folder, "view", "surface.bin"), described["arrays"])
        @test all(value -> isapprox(value, 0.0125; rtol=1e-2), arrays["plastic_strain"])
        @test all(value -> isapprox(value, 0.0125; rtol=1e-2), arrays["plastic_strain_inside"][arrays["wall_distance"] .<= 0])
        @test Set(field["name"] for field in described["fields"]) ⊇ ["plastic_strain", "plastic_strain_inside"]
    end
end
